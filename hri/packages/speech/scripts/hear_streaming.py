#!/usr/bin/env python3

import collections
import threading
import time

import grpc
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int16, String

from frida_interfaces.action import SpeechStream
from frida_interfaces.msg import AudioData
from proto_interfaces import speech_pb2, speech_pb2_grpc
from speech.dataset_utils import DatasetRecorder

# Minimum buffer length (in chunks) before starting gRPC streaming.
# With CHUNK_SIZE=512 at 16kHz, 10 chunks ≈ 320ms. Keep small so streaming starts promptly.
MIN_BUFFER_CHUNKS = 10


class HearStreaming(Node):
    def __init__(self):
        super().__init__("hear_streaming_node")
        self.get_logger().debug("Starting HearStreaming node")

        server_ip = (
            self.declare_parameter("STT_SERVER_IP", "127.0.0.1:50051")
            .get_parameter_value()
            .string_value
        )

        audio_topic = (
            self.declare_parameter("VAD_AUDIO_TOPIC", "/hri/vadAudioChunk")
            .get_parameter_value()
            .string_value
        )

        # Control verbose audio/buffer logging
        self.declare_parameter("DEBUG_AUDIO_LOGS", False)
        self.debug_audio_logs = (
            self.get_parameter("DEBUG_AUDIO_LOGS").get_parameter_value().bool_value
        )

        self.action_server_name = (
            self.declare_parameter("STT_ACTION_SERVER_NAME", "stt_streaming")
            .get_parameter_value()
            .string_value
        )

        self.default_hotwords = (
            self.declare_parameter("DEFAULT_HOTWORDS", "Frida, RoBorregos")
            .get_parameter_value()
            .string_value
        )

        voice_activity_topic = (
            self.declare_parameter("VOICE_ACTIVITY_TOPIC", "/hri/voice_activity")
            .get_parameter_value()
            .string_value
        )

        doa_topic = (
            self.declare_parameter("RESPEAKER_DOA_TOPIC", "/respeaker/doa")
            .get_parameter_value()
            .string_value
        )

        self.dataset = None
        if self.declare_parameter("HRI_DATASET_ENABLED", False).value:
            self.dataset = DatasetRecorder(
                self.get_logger(),
                max_mb=self.declare_parameter("HRI_DATASET_MAX_MB", 1000).value,
                min_free_gb=self.declare_parameter("HRI_DATASET_MIN_FREE_GB", 5).value,
            )
        self.clip_chunks = []
        self.clip_doa = []

        self.hotwords = self.default_hotwords
        self.initial_prompt = ""
        self.current_transcription = ""
        self.current_words = []
        self.current_scores = {}
        self.stop_flag = threading.Event()
        self.stop_flag.set()
        self.transcript_thread = None
        self.cancel_requested = False
        self._speaker_stopped = False

        # gRPC Stub
        channel = grpc.insecure_channel(server_ip)
        self.stub = speech_pb2_grpc.SpeechStreamStub(channel)

        self.audio_buffer = collections.deque(maxlen=50000)  # ~3 seconds at 16kHz
        self.audio_chunk_count = 0

        subscription_group = MutuallyExclusiveCallbackGroup()
        action_group = MutuallyExclusiveCallbackGroup()

        self.create_subscription(
            AudioData,
            audio_topic,
            self.audio_callback,
            10,
            callback_group=subscription_group,
        )
        self.create_subscription(
            Bool,
            voice_activity_topic,
            self._voice_activity_cb,
            10,
            callback_group=subscription_group,
        )
        if self.dataset:
            self.create_subscription(
                Int16,
                doa_topic,
                self._doa_cb,
                10,
                callback_group=subscription_group,
            )
        self._action_server = ActionServer(
            self,
            SpeechStream,
            self.action_server_name,
            self.execute_callback,
            callback_group=action_group,
            cancel_callback=self.cancel_callback,
        )

        self.transcription_publisher = self.create_publisher(
            String, "/speech/raw_command", 10
        )

        self.get_logger().info("HearStreaming ready")

    def cancel_callback(self, goal_handle):
        """Accept cancellation requests."""
        self.get_logger().info("Received cancel request")
        self.cancel_requested = True
        return CancelResponse.ACCEPT

    def _voice_activity_cb(self, msg: Bool) -> None:
        """React to VAD voice-activity events.

        When the speaker starts talking (msg.data=True) log it.
        When the speaker stops talking (msg.data=False) during an active
        transcription, flag it so execute_callback can exit cleanly.
        """
        if msg.data:
            if self.debug_audio_logs:
                self.get_logger().info("Voice activity: speaker started talking")
        elif not self.stop_flag.is_set():
            if self.debug_audio_logs:
                self.get_logger().info(
                    "Voice activity: speaker stopped — stopping transcription"
                )
            self._speaker_stopped = True

    def audio_callback(self, msg):
        audio_data = np.frombuffer(msg.data, dtype=np.int16)
        self.audio_buffer.append(audio_data)
        if self.dataset and not self.stop_flag.is_set():
            self.clip_chunks.append(audio_data)

    def _doa_cb(self, msg: Int16) -> None:
        if not self.stop_flag.is_set():
            self.clip_doa.append(msg.data)

    def _save_to_dataset(self, reason: str) -> str:
        return self.dataset.save(
            self.clip_chunks,
            {
                "transcription": self.current_transcription.strip(),
                "words": [w["word"] for w in self.current_words],
                "confidences": [w["confidence"] for w in self.current_words],
                "stt_meta": self.current_scores,
                "doa": self.clip_doa,
                "hotwords": self.hotwords,
                "initial_prompt": self.initial_prompt,
                "stop_reason": reason,
            },
        )

    def record_subscribed(self, hotwords, initial_prompt=""):
        self.get_logger().info("HearStreaming node recording.")
        # TODO: unsure if this is the best way to cancel the stream request
        call = None

        def request_generator():
            # Buffer length is in chunks, not frames. Use the module-level
            min_buffer_chunks = MIN_BUFFER_CHUNKS
            buffer_ready = False
            first_chunk = True

            while not self.stop_flag.is_set() and rclpy.ok():
                try:
                    # Wait for minimum buffer before sending
                    if not buffer_ready:
                        if len(self.audio_buffer) < min_buffer_chunks:
                            time.sleep(0.05)
                            continue
                        else:
                            buffer_ready = True
                            if self.debug_audio_logs:
                                self.get_logger().info(
                                    f"Buffer ready with {len(self.audio_buffer)} chunks, starting stream..."
                                )

                    if not self.audio_buffer:
                        time.sleep(0.02)
                        continue
                    local_audio = self.audio_buffer.popleft()

                    # Validate audio length
                    if len(local_audio) < 10:
                        continue

                    grpc_audio = local_audio.tobytes()
                    yield speech_pb2.AudioRequest(
                        audio_data=grpc_audio,
                        hotwords=hotwords if first_chunk else "",
                        initial_prompt=initial_prompt if first_chunk else "",
                    )
                    first_chunk = False
                except IOError as e:
                    self.get_logger().error(f"I/O error({e.errno}): {e.strerror}")
                    break
            # Cancel the grpc request if the stop flag is set
            if call is not None:
                call.cancel()

        def handle_transcripts(responses):
            try:
                for response in responses:
                    if self.stop_flag.is_set():
                        break
                    self.get_logger().info(f"Transcript: {response.text}")
                    self.current_transcription = response.text
                    self.current_words = [
                        {"word": w.word, "confidence": w.confidence}
                        for w in response.words
                    ]
                    self.current_scores = {
                        "avg_logprob": getattr(response, "avg_logprob", 0.0),
                        "no_speech_prob": getattr(response, "no_speech_prob", 0.0),
                    }
            except grpc.RpcError as e:
                if "locally cancelled" not in e.details().lower():
                    self.get_logger().error(f"gRPC stream error: {e}")

        responses = self.stub.Transcribe(request_generator())
        call = responses
        self.transcript_thread = threading.Thread(
            target=handle_transcripts, args=(responses,)
        )
        self.transcript_thread.start()

    def execute_callback(self, goal_handle):
        self.get_logger().info("In execute callback")

        self.clip_chunks = []
        self.clip_doa = []
        self.stop_flag.clear()
        self.audio_buffer.clear()
        self.current_transcription = ""
        self.current_words = []
        self.current_scores = {}
        self.prev_transcription = ""
        self.cancel_requested = False
        self._speaker_stopped = False

        start_time = time.time()
        last_word_time = start_time

        if goal_handle.request.hotwords:
            self.hotwords = goal_handle.request.hotwords
            self.get_logger().info(f"Updated hotwords: {self.hotwords}")
        else:
            self.hotwords = self.default_hotwords

        if goal_handle.request.initial_prompt:
            self.initial_prompt = goal_handle.request.initial_prompt
            self.get_logger().info(f"Updated initial prompt: {self.initial_prompt}")
        else:
            self.initial_prompt = ""

        self.record_subscribed(self.hotwords, self.initial_prompt)

        try:
            while (
                not goal_handle.is_cancel_requested
                and not self.cancel_requested
                and not self._speaker_stopped
                and time.time() - start_time < goal_handle.request.timeout
                and (
                    (
                        time.time() - start_time
                        < goal_handle.request.start_silence_time
                        and (
                            len(self.current_transcription) == 0
                            or self.current_transcription != self.hotwords
                        )
                    )
                    or time.time() - last_word_time < goal_handle.request.silence_time
                )
            ):
                if self.prev_transcription != self.current_transcription:
                    last_word_time = time.time()
                    self.prev_transcription = self.current_transcription
                    self.get_logger().info(
                        f"New transcription: {self.current_transcription}"
                    )
                    feedback_msg = SpeechStream.Feedback()
                    feedback_msg.current_transcription = self.prev_transcription
                    goal_handle.publish_feedback(feedback_msg)
                    self.transcription_publisher.publish(
                        String(data=self.prev_transcription)
                    )

                # Use a short sleep to avoid busy waiting while still being responsive to cancellation
                time.sleep(0.1)
        except Exception as e:
            self.get_logger().error(f"Execution interrupted: {e}")

        if self._speaker_stopped:
            self.get_logger().info("Speaker stopped talking, stopping transcription.")
            reason = "silence"
        elif time.time() - last_word_time >= goal_handle.request.silence_time:
            self.get_logger().info(
                f"Silence detected for more than {goal_handle.request.silence_time}s, stopping transcription."
            )
            reason = "silence"
        elif time.time() - start_time >= goal_handle.request.timeout:
            self.get_logger().info(
                f"Timeout of {goal_handle.request.timeout} seconds reached, stopping transcription."
            )
            reason = "timeout"
        elif goal_handle.is_cancel_requested or self.cancel_requested:
            self.get_logger().info("Action goal cancelled, stopping transcription.")
            reason = "cancelled"
        else:
            self.get_logger().info("Transcription completed successfully.")
            reason = "completed"

        self.stop_flag.set()
        self.transcript_thread.join()

        # Handle the goal result based on the reason for stopping
        if reason == "cancelled":
            goal_handle.canceled()
        else:
            goal_handle.succeed()

        result = SpeechStream.Result()
        result.transcription = self.current_transcription.strip()
        if hasattr(result, "words"):
            result.words = [w["word"] for w in self.current_words]
            result.confidences = [w["confidence"] for w in self.current_words]
        if hasattr(result, "avg_logprob"):
            result.avg_logprob = float(self.current_scores.get("avg_logprob", 0.0))
            result.no_speech_prob = float(
                self.current_scores.get("no_speech_prob", 0.0)
            )
        if self.dataset:
            clip_id = self._save_to_dataset(reason)
            if hasattr(result, "clip_id"):
                result.clip_id = clip_id
        self.get_logger().info(f"Final transcription: {result.transcription}")
        if self.current_words:
            self.get_logger().info(
                "Word confidences: "
                + ", ".join(
                    f"{w['word']}({w['confidence']:.2f})" for w in self.current_words
                )
            )

        return result


def main(args=None):
    rclpy.init(args=args)
    node = HearStreaming()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.stop_flag.set()
        if node.transcript_thread and node.transcript_thread.is_alive():
            node.transcript_thread.join()
        if node.dataset:
            node.dataset.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
