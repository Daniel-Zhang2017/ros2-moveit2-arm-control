#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.msg import Bool, Float64MultiArray
from my_robot_interfaces.msg import PoseCommand
import whisper
import alsaaudio
import numpy as np
import re

class VoiceArmController(Node):
    def __init__(self):
        super().__init__('voice_arm_topic_controller_alsa')
        
        # ROS 2 发布者 - 完全复用原有 Topic 接口
        self.gripper_pub = self.create_publisher(Bool, '/open_gripper', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/joint_command', 10)
        self.pose_pub = self.create_publisher(PoseCommand, '/pose_command', 10)
        
        # 加载 Whisper 模型
        self.model = whisper.load_model("base")
        self.get_logger().info("Whisper 模型加载完成，ALSA 音频采集已就绪")
        
        # ========== ALSA 音频配置 ==========
        self.DEVICE = "hw:1,0"       # 改成你的麦克风设备号
        self.CHANNELS = 1
        self.SAMPLE_RATE = 16000     # Whisper 推荐采样率
        self.FORMAT = alsaaudio.PCM_FORMAT_S16_LE
        self.PERIOD_SIZE = 1024      # 缓冲区大小，平衡延迟与稳定性
        self.RECORD_SECONDS = 4      # 单次指令录音时长
        
        # 初始化 ALSA 录音设备
        self.recorder = alsaaudio.PCM(
            type=alsaaudio.PCM_CAPTURE,
            mode=alsaaudio.PCM_NORMAL,
            device=self.DEVICE
        )
        self.recorder.setchannels(self.CHANNELS)
        self.recorder.setrate(self.SAMPLE_RATE)
        self.recorder.setformat(self.FORMAT)
        self.recorder.setperiodsize(self.PERIOD_SIZE)
        
        # 预设指令映射
        self.joint_presets = {
            "归零": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "回家": [0.0, -0.785, 1.57, -0.785, 0.0, 0.0],
            "准备位": [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
        }
        
        self.start_listening()

    def record_audio(self):
        """ALSA 采集音频，返回 Whisper 兼容的 float32 numpy 数组"""
        frames = []
        total_frames = int(self.SAMPLE_RATE / self.PERIOD_SIZE * self.RECORD_SECONDS)
        
        for _ in range(total_frames):
            length, data = self.recorder.read()
            if length:
                frames.append(np.frombuffer(data, dtype=np.int16))
        
        audio_np = np.concatenate(frames).astype(np.float32) / 32768.0
        return audio_np

    def start_listening(self):
        while rclpy.ok():
            input("按回车键开始说话...")
            self.get_logger().info("正在录音...")
            audio_data = self.record_audio()
            self.get_logger().info("识别中...")
            
            result = self.model.transcribe(audio_data, language="zh", fp16=False)
            text = result["text"].strip()
            self.get_logger().info(f"识别结果: {text}")
            
            self.parse_and_execute(text)

    def parse_and_execute(self, text):
        text = text.lower()
        
        # 夹爪控制
        if any(word in text for word in ["打开夹爪", "张开", "松开"]):
            msg = Bool()
            msg.data = True
            self.gripper_pub.publish(msg)
            self.get_logger().info("执行：打开夹爪")
            return
            
        if any(word in text for word in ["关闭夹爪", "夹紧", "闭合"]):
            msg = Bool()
            msg.data = False
            self.gripper_pub.publish(msg)
            self.get_logger().info("执行：关闭夹爪")
            return
        
        # 预设关节位姿
        for name, angles in self.joint_presets.items():
            if name in text:
                msg = Float64MultiArray()
                msg.data = angles
                self.joint_pub.publish(msg)
                self.get_logger().info(f"执行：移动到{name}位姿 {angles}")
                return
        
        # 笛卡尔坐标指令
        pos_match = re.findall(r"[-+]?\d*\.\d+|\d+", text)
        if len(pos_match) >= 3 and ("移动" in text or "到" in text):
            x, y, z = float(pos_match[0]), float(pos_match[1]), float(pos_match[2])
            msg = PoseCommand()
            msg.x = x
            msg.y = y
            msg.z = z
            msg.roll = 0.0
            msg.pitch = 0.0
            msg.yaw = 0.0
            msg.cartesian_path = False
            self.pose_pub.publish(msg)
            self.get_logger().info(f"执行：移动到笛卡尔位置 x={x}, y={y}, z={z}")
            return
        
        self.get_logger().warn("未匹配到有效指令")

def main(args=None):
    rclpy.init(args=args)
    node = VoiceArmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.recorder.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
