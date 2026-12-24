#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.msg import Bool, Float64MultiArray
from my_robot_interfaces.msg import PoseCommand
from faster_whisper import WhisperModel
import pyaudio
import numpy as np
import re
import time
import webrtcvad
import pyttsx3


class VoiceArmController(Node):
    def __init__(self):
        super().__init__('voice_arm_topic_controller')

        # ROS 2 publishers
        self.gripper_pub = self.create_publisher(Bool, '/open_gripper', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/joint_command', 10)
        self.pose_pub = self.create_publisher(PoseCommand, '/pose_command', 10)

        # Load faster-whisper model (CPU int8 = fast + low memory)
        self.model = WhisperModel("small", device="cpu", compute_type="int8")
        self.get_logger().info("Faster-Whisper model loaded")

        # Initialize offline TTS engine
        self.tts = pyttsx3.init()
        self.tts.setProperty('rate', 150)       # speech speed
        self.tts.setProperty('volume', 0.9)     # 0.0 ~ 1.0
        self.speak("Voice control system ready")

        # Audio parameters
        self.CHUNK = 480          # 30 ms frames for WebRTC VAD at 16 kHz
        self.FORMAT = pyaudio.paInt16
        self.CHANNELS = 1
        self.RATE = 16000

        # VAD settings
        self.VAD_AGGRESSIVENESS = 2
        self.MAX_RECORD_SECONDS = 5
        self.SILENCE_DURATION = 0.8

        # Safety / debounce
        self.MIN_COMMAND_INTERVAL = 1.5
        self.last_command_time = 0.0

        # Preset joint poses
        self.joint_presets = {
            "归零":   [0.0,  0.0,    0.0,   0.0,    0.0, 0.0],
            "回家":   [0.0, -0.785,  1.57, -0.785, 0.0, 0.0],
            "准备位": [0.0, -1.57,   0.0,  -1.57,  0.0, 0.0]
        }

        # Vocabulary bias for Whisper
        self.initial_prompt = (
            "停止 急停 打开夹爪 关闭夹爪 回家 归零 准备位 "
            "移动到 笛卡尔 直线 米 弧度"
        )

        self.p = pyaudio.PyAudio()
        self.start_listening()

    # ------------------------------------------------------------------
    # TTS helper
    # ------------------------------------------------------------------
    def speak(self, text):
        """Speak a text prompt offline."""
        self.tts.say(text)
        self.tts.runAndWait()

    # ------------------------------------------------------------------
    # Audio capture with VAD auto-stop
    # ------------------------------------------------------------------
    def record_with_vad(self):
        vad = webrtcvad.Vad(self.VAD_AGGRESSIVENESS)
        stream = self.p.open(
            format=self.FORMAT,
            channels=self.CHANNELS,
            rate=self.RATE,
            input=True,
            frames_per_buffer=self.CHUNK
        )

        frames = []
        silent_chunks = 0
        speech_detected = False
        max_chunks = int(self.RATE / self.CHUNK * self.MAX_RECORD_SECONDS)
        silence_chunks_threshold = int(self.SILENCE_DURATION * self.RATE / self.CHUNK)

        for _ in range(max_chunks):
            raw_bytes = stream.read(self.CHUNK, exception_on_overflow=False)
            is_speech = vad.is_speech(raw_bytes, self.RATE)
            frames.append(np.frombuffer(raw_bytes, dtype=np.int16))

            if is_speech:
                speech_detected = True
                silent_chunks = 0
            elif speech_detected:
                silent_chunks += 1

            if speech_detected and silent_chunks >= silence_chunks_threshold:
                break

        stream.stop_stream()
        stream.close()

        audio_np = np.concatenate(frames).astype(np.float32) / 32768.0
        peak = np.max(np.abs(audio_np))
        if peak > 0.001:
            audio_np = audio_np / peak * 0.9

        return audio_np

    # ------------------------------------------------------------------
    # Text normalization
    # ------------------------------------------------------------------
    def clean_chinese_text(self, text):
        text = re.sub(r'[，。！？、；：""''（）\.\,\!\?\;\s]', '', text)
        fillers = ["嗯", "啊", "呃", "那个", "就是", "然后", "好的", "请", "请你", "帮我", "一下"]
        for f in fillers:
            text = text.replace(f, "")
        return text.strip()

    def fuzzy_match(self, text, keywords, threshold=2):
        return sum(1 for kw in keywords if kw in text) >= threshold

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def start_listening(self):
        while rclpy.ok():
            input("\nPress Enter to start speaking...")

            # Verbal prompt before listening
            self.speak("Please speak")
            self.get_logger().info("Recording...")

            audio_data = self.record_with_vad()
            self.get_logger().info("Recognizing...")

            # Faster-Whisper transcription
            segments, _ = self.model.transcribe(
                audio_data,
                language="zh",
                beam_size=5,
                temperature=0.0,
                initial_prompt=self.initial_prompt,
                condition_on_previous_text=False,
                without_timestamps=True
            )
            raw_text = "".join(s.text for s in segments).strip()
            clean_text = self.clean_chinese_text(raw_text)

            self.get_logger().info(f"Raw:  {raw_text}")
            self.get_logger().info(f"Clean: {clean_text}")

            self.parse_and_execute(clean_text)

    # ------------------------------------------------------------------
    # Command parser
    # ------------------------------------------------------------------
    def parse_and_execute(self, text):
        now = time.time()
        if now - self.last_command_time < self.MIN_COMMAND_INTERVAL:
            self.get_logger().debug("Command ignored (cooldown)")
            return

        # Emergency stop (highest priority)
        if any(w in text for w in ["停止", "停下", "急停", "停"]):
            self.get_logger().warn("EMERGENCY STOP command received")
            self.speak("Emergency stop, returning home")
            msg = Float64MultiArray()
            msg.data = self.joint_presets["回家"]
            self.joint_pub.publish(msg)
            self.last_command_time = now
            return

        # Gripper control
        if self.fuzzy_match(text, ["打开", "张开", "松开", "夹爪"], threshold=2):
            msg = Bool()
            msg.data = True
            self.gripper_pub.publish(msg)
            self.get_logger().info("Executing: open gripper")
            self.speak("Opening gripper")
            self.last_command_time = now
            return

        if self.fuzzy_match(text, ["关闭", "夹紧", "闭合", "夹爪"], threshold=2):
            msg = Bool()
            msg.data = False
            self.gripper_pub.publish(msg)
            self.get_logger().info("Executing: close gripper")
            self.speak("Closing gripper")
            self.last_command_time = now
            return

        # Preset poses
        for name, angles in self.joint_presets.items():
            if name in text:
                msg = Float64MultiArray()
                msg.data = angles
                self.joint_pub.publish(msg)
                self.get_logger().info(f"Executing: move to {name} pose")
                self.speak(f"Moving to {name} position")
                self.last_command_time = now
                return

        # Cartesian position
        pos_match = re.findall(r"[-+]?\d*\.\d+|\d+", text)
        if len(pos_match) >= 3 and ("移动" in text or "到" in text or "笛卡尔" in text):
            x, y, z = float(pos_match[0]), float(pos_match[1]), float(pos_match[2])
            msg = PoseCommand()
            msg.x = x
            msg.y = y
            msg.z = z
            msg.roll = 0.0
            msg.pitch = 0.0
            msg.yaw = 0.0
            msg.cartesian_path = "直线" in text
            mode = "Cartesian straight line" if msg.cartesian_path else "joint space"
            self.pose_pub.publish(msg)
            self.get_logger().info(f"Executing: move to ({x}, {y}, {z}) [{mode}]")
            self.speak("Moving to target position")
            self.last_command_time = now
            return

        self.get_logger().warn("No valid command matched")
        self.speak("Command not recognized")


def main(args=None):
    rclpy.init(args=args)
    node = VoiceArmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.p.terminate()
        node.tts.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
