import argparse
import io
import os
import time
import wave
from concurrent import futures

import grpc
import numpy as np
from proto_interfaces import tts_pb2, tts_pb2_grpc
from kokoro import KPipeline
from pygame import mixer
from scipy import ndimage, signal

PLAYBACK_TIMEOUT_MARGIN = 2.0
# FRIDA's speaker path mutes on silence and only unmutes after ~0.3 s of
# broadband noise at >= -60 dBFS (sink at 100%); it then stays open through pauses of 2 s+.
PREROLL_S = 0.3
# -70 dBFS worked only with the sink at 150% (+10.6 dB); the sink is now 100%.
PREROLL_LEVEL = 10 ** (-60 / 20)
VOICE_THRESHOLD = 0.01  # ~-40 dBFS
# Louder without raising peaks: the ReSpeaker output distorts at a -1 dBFS peak
# but is clean at -6 dBFS. Tuned by ear on the Orin (+6.8 dB speech RMS).
COMP_THRESHOLD = 10 ** (-30 / 20)
COMP_RATIO = 6
TARGET_PEAK = 10 ** (-6 / 20)
# +3 dB presence peak at 3 kHz: picked by ear on the ReSpeaker (wider treble boosts sounded harsh).
PRESENCE_HZ, PRESENCE_DB, PRESENCE_Q = 3000, 3, 1.4


class TTSService(tts_pb2_grpc.TTSServiceServicer):
    def __init__(self):
        # Initialize device
        device = "cpu"
        try:
            import torch

            if torch.cuda.is_available():
                device = "cuda"
        except Exception:
            pass
        self.device = device

        # Initialize the TTS pipeline
        self.pipeline = KPipeline(
            lang_code="a", repo_id="hexgrad/Kokoro-82M", device=device
        )
        self.original_sample_rate = 24000
        self.target_sample_rate = 48000

        # Initialize pygame mixer
        mixer.pre_init(frequency=self.target_sample_rate, buffer=2048)
        try:
            mixer.init()
            self.playback_available = True
        except Exception as e:
            print(f"Audio playback unavailable ({e}); serving synthesis only.")
            self.playback_available = False

        # Warm up the model
        try:
            warmup_generator = self.pipeline(
                "Hola, soy tu asistente.", voice="af_heart"
            )
            for i, (_, _, audio) in enumerate(warmup_generator):
                if i > 0:
                    break  # Just do one chunk to warm up
        except Exception as e:
            print(f"Warm-up failed: {e}")

    def Synthesize(self, request, context):
        print(f"Received request to synthesize text: {request.text}")
        try:
            output_path = "audios/" + request.output_path

            # Process voice selection - default to af_heart if not specified
            voice = request.model if request.model else "af_heart"

            print(f"Using kokoro with voice: {voice}, speed: {request.speed}")

            # Generate audio chunks using kokoro
            generator = self.pipeline(request.text, voice=voice, speed=request.speed)

            # Create a list to collect all audio samples
            all_audio = []

            # Stream and play each audio chunk
            for i, (gs, ps, audio) in enumerate(generator):
                print(f"Chunk {i}: {gs}, {ps}")

                # Resample if needed
                if self.original_sample_rate != self.target_sample_rate:
                    resampled_audio = signal.resample(
                        audio,
                        int(
                            len(audio)
                            * self.target_sample_rate
                            / self.original_sample_rate
                        ),
                    )
                    audio_chunk = resampled_audio
                else:
                    audio_chunk = audio

                audio_chunk = self._compress(np.asarray(audio_chunk))

                if i == 0:
                    audio_chunk = self._add_preroll(np.asarray(audio_chunk))

                # Add to complete audio collection
                all_audio.append(audio_chunk)

                # Play the audio chunk with pygame mixer
                self._play_audio_chunk(audio_chunk)

            # Concatenate all audio chunks
            complete_audio = np.concatenate(all_audio)

            # Save the complete audio to a WAV file for caching
            self._save_audio_to_wav(
                complete_audio, output_path, self.target_sample_rate
            )

            return tts_pb2.SynthesizeResponse(success=True)

        except Exception as e:
            print(f"Error during kokoro TTS synthesis: {e}")
            return tts_pb2.SynthesizeResponse(success=False, error_message=str(e))

    def _presence(self, audio):
        # RBJ peaking biquad.
        a = 10 ** (PRESENCE_DB / 40)
        w0 = 2 * np.pi * PRESENCE_HZ / self.target_sample_rate
        alpha, cos = np.sin(w0) / (2 * PRESENCE_Q), np.cos(w0)
        b = [1 + alpha * a, -2 * cos, 1 - alpha * a]
        return signal.lfilter(b, [1 + alpha / a, -2 * cos, 1 - alpha / a], audio)

    def _compress(self, audio):
        """Compress a chunk's peaks above COMP_THRESHOLD, then scale it to TARGET_PEAK."""
        peak = np.abs(audio).max(initial=0.0)
        if peak <= VOICE_THRESHOLD:
            return audio
        win = int(0.01 * self.target_sample_rate)
        env = ndimage.maximum_filter1d(np.abs(audio), 2 * win + 1) + 1e-9
        gain = np.where(
            env > COMP_THRESHOLD, (env / COMP_THRESHOLD) ** (1 / COMP_RATIO - 1), 1.0
        )
        audio = audio * ndimage.uniform_filter1d(gain, win)
        audio = self._presence(audio)
        return audio * (TARGET_PEAK / np.abs(audio).max())

    def _add_preroll(self, audio):
        """Fill Kokoro's leading silence with noise that opens the speaker's gate,
        padding it to PREROLL_S if needed; speech and pauses stay untouched (no hiss)."""
        n = int(PREROLL_S * self.target_sample_rate)
        loud = np.flatnonzero(np.abs(audio) > VOICE_THRESHOLD)
        lead = loud[0] if loud.size else len(audio)
        audio = np.concatenate([np.zeros(max(0, n - lead)), audio])
        lead = max(lead, n)
        audio[:lead] += np.random.normal(0, PREROLL_LEVEL, lead)
        return audio

    def _play_audio_chunk(self, audio_data):
        """Play audio chunk using pygame mixer."""
        if not self.playback_available:
            return

        # Normalize audio to int16
        audio_int16 = np.int16(audio_data * 32767)

        # Create a WAV file in memory
        buffer = io.BytesIO()
        with wave.open(buffer, "wb") as wf:
            wf.setnchannels(1)  # Mono
            wf.setsampwidth(2)  # 16 bits per sample
            wf.setframerate(self.target_sample_rate)
            wf.writeframes(audio_int16.tobytes())

        # Reset buffer position
        buffer.seek(0)

        timeout = len(audio_int16) / self.target_sample_rate + PLAYBACK_TIMEOUT_MARGIN

        self._wait_for_mixer(timeout)

        # Load and play from memory buffer
        mixer.music.load(buffer)
        mixer.music.play()

        self._wait_for_mixer(timeout)

    @staticmethod
    def _wait_for_mixer(timeout):
        deadline = time.monotonic() + timeout
        while mixer.music.get_busy() and time.monotonic() < deadline:
            time.sleep(0.05)

    def _save_audio_to_wav(self, audio_data, output_path, sample_rate):
        """Save audio data to WAV file for caching."""
        # Ensure the directory exists
        os.makedirs(os.path.dirname(output_path), exist_ok=True)

        # Normalize audio data to prevent clipping
        audio_data = np.int16(audio_data * 32767)

        # Save as WAV file
        with wave.open(output_path, "wb") as wf:
            wf.setnchannels(1)  # Mono
            wf.setsampwidth(2)  # 16 bits per sample
            wf.setframerate(sample_rate)
            wf.writeframes(audio_data.tobytes())

        print(f"Saved audio to {output_path}")


def serve(port):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    service = TTSService()
    tts_pb2_grpc.add_TTSServiceServicer_to_server(service, server)
    server.add_insecure_port(f"[::]:{port}")
    server.start()
    print(f"TTS ready on :{port} ({service.device})", flush=True)
    server.wait_for_termination()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Kokoro gRPC server")
    parser.add_argument(
        "--port", type=int, default=50050, help="Port to run the gRPC server on"
    )
    args = parser.parse_args()
    serve(args.port)
