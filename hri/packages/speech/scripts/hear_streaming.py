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
from std_msgs.msg import Bool, String

from frida_interfaces.action import SpeechStream
from frida_interfaces.msg import AudioData
from proto_interfaces import speech_pb2, speech_pb2_grpc

# Minimum buffer length (in chunks) before starting gRPC streaming.
# With CHUNK_SIZE=512 at 16kHz, 10 chunks ≈ 320ms. Keep small so streaming starts promptly.
MIN_BUFFER_CHUNKS = 10
LOOP_PERIOD = 0.05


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
        self.vad_silence_limit = self.declare_parameter("VAD_SILENCE_LIMIT", 1.5).value
        self.transcript_stall = self.declare_parameter("TRANSCRIPT_STALL", 3.0).value
        self.final_timeout = self.declare_parameter("FINAL_TIMEOUT", 5.0).value

        self.hotwords = self.default_hotwords
        self.initial_prompt = ""
        self.current_transcription = ""
        self.current_words = []
        self.stop_flag = threading.Event()
        self.stop_flag.set()
        self.transcript_thread = None
        self.call = None
        self.cancel_requested = False
        self._in_speech = False
        self._voice_end = None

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
        """Track the end of the user's utterance reported by voice_detection."""
        if self.stop_flag.is_set():
            return
        self._in_speech = msg.data
        self._voice_end = None if msg.data else time.time()
        if self.debug_audio_logs:
            self.get_logger().info(f"Voice activity: {msg.data}")

    def audio_callback(self, msg):
        if self.stop_flag.is_set():
            return
        self.audio_buffer.append(np.frombuffer(msg.data, dtype=np.int16))
        # sim_guest publishes speech without a voice_activity True
        if self._voice_end is None:
            self._in_speech = True

    def record_subscribed(self, hotwords, initial_prompt=""):
        self.get_logger().info("HearStreaming node recording.")

        def request_generator():
            buffer_ready = False
            first_chunk = True

            while rclpy.ok():
                stopping = self.stop_flag.is_set()
                if not buffer_ready:
                    if stopping and not self.audio_buffer:
                        return
                    if len(self.audio_buffer) < MIN_BUFFER_CHUNKS and not stopping:
                        time.sleep(0.02)
                        continue
                    buffer_ready = True
                    if self.debug_audio_logs:
                        self.get_logger().info(
                            f"Buffer ready with {len(self.audio_buffer)} chunks, starting stream..."
                        )

                if not self.audio_buffer:
                    # Ending the generator half-closes the stream: the server then runs its final pass
                    if stopping:
                        return
                    time.sleep(0.02)
                    continue
                local_audio = self.audio_buffer.popleft()
                if len(local_audio) < 10:
                    continue

                yield speech_pb2.AudioRequest(
                    audio_data=local_audio.tobytes(),
                    hotwords=hotwords if first_chunk else "",
                    initial_prompt=initial_prompt if first_chunk else "",
                )
                first_chunk = False

        def handle_transcripts(responses):
            try:
                for response in responses:
                    self.get_logger().info(f"Transcript: {response.text}")
                    self.current_transcription = response.text
                    self.current_words = [
                        {"word": w.word, "confidence": w.confidence}
                        for w in response.words
                    ]
            except grpc.RpcError as e:
                if e.code() != grpc.StatusCode.CANCELLED:
                    self.get_logger().error(f"gRPC stream error: {e}")

        self.call = self.stub.Transcribe(request_generator())
        self.transcript_thread = threading.Thread(
            target=handle_transcripts, args=(self.call,)
        )
        self.transcript_thread.start()

    def _publish_transcription(self, goal_handle, text):
        feedback_msg = SpeechStream.Feedback()
        feedback_msg.current_transcription = text
        goal_handle.publish_feedback(feedback_msg)
        self.transcription_publisher.publish(String(data=text))

    def _stop_reason(self, goal_handle, start_time, last_change, transcript):
        """Why the listening should end now, or None to keep listening."""
        request = goal_handle.request
        now = time.time()
        if goal_handle.is_cancel_requested or self.cancel_requested:
            return "cancelled"
        if now - start_time >= request.timeout:
            return "timeout"
        heard = bool(transcript.strip())
        if self._voice_end is not None and now - self._voice_end >= max(
            0.0, request.silence_time - self.vad_silence_limit
        ):
            if heard:
                return "end of speech"
            # A noise burst opened the VAD but no words came out of it
            self._voice_end = None
        if (
            not heard
            and not self._in_speech
            and now - start_time
            >= max(request.start_silence_time, request.silence_time)
        ):
            return "no speech"
        if heard and now - last_change >= max(
            self.transcript_stall, request.silence_time
        ):
            return "transcript stalled"
        return None

    def _finish_stream(self, cancelled):
        """Close the stream and wait for the server's final pass, unless the goal was cancelled."""
        self.stop_flag.set()
        if cancelled:
            self.call.cancel()
        self.transcript_thread.join(timeout=None if cancelled else self.final_timeout)
        if self.transcript_thread.is_alive():
            self.get_logger().warn(
                "Final transcription timed out, keeping the last partial."
            )
            self.call.cancel()
            self.transcript_thread.join()

    def execute_callback(self, goal_handle):
        self.get_logger().info("In execute callback")

        self.audio_buffer.clear()
        self.current_transcription = ""
        self.current_words = []
        self.cancel_requested = False
        self._in_speech = False
        self._voice_end = None
        self.stop_flag.clear()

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

        start_time = time.time()
        last_change = start_time
        published = ""
        reason = None
        try:
            while reason is None:
                time.sleep(LOOP_PERIOD)
                if published != self.current_transcription:
                    published = self.current_transcription
                    last_change = time.time()
                    self.get_logger().info(f"New transcription: {published}")
                    self._publish_transcription(goal_handle, published)
                reason = self._stop_reason(
                    goal_handle, start_time, last_change, published
                )
        except Exception as e:
            self.get_logger().error(f"Execution interrupted: {e}")
            reason = "error"

        self.get_logger().info(f"Stopping transcription: {reason}.")
        self._finish_stream(cancelled=reason == "cancelled")

        if reason == "cancelled":
            goal_handle.canceled()
        else:
            if published != self.current_transcription:
                self._publish_transcription(goal_handle, self.current_transcription)
            goal_handle.succeed()

        result = SpeechStream.Result()
        result.transcription = self.current_transcription.strip()
        if hasattr(result, "words"):
            result.words = [w["word"] for w in self.current_words]
            result.confidences = [w["confidence"] for w in self.current_words]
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
        if node.call is not None:
            node.call.cancel()
        if node.transcript_thread and node.transcript_thread.is_alive():
            node.transcript_thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
