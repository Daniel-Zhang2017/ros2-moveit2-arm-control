#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from example_interfaces.msg import Bool, Float64MultiArray
from my_robot_interfaces.msg import PoseCommand
import whisper
import pyaudio
import numpy as np
import re

class VoiceArmController(Node):
    def __init__(self):
        super().__init__('voice_arm_topic_controller')
        
        # 初始化发布者 - 复用你现有Topic接口
        self.gripper_pub = self.create_publisher(Bool, '/open_gripper', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/joint_command', 10)
        self.pose_pub = self.create_publisher(PoseCommand, '/pose_command', 10)
        
        # 加载Whisper模型 (base/small/medium 按需选择)
        self.model = whisper.load_model("base")
        self.get_logger().info("Whisper 模型加载完成，等待语音指令...")
        
        # 音频参数
        self.CHUNK = 1024
        self.FORMAT = pyaudio.paInt16
        self.CHANNELS = 1
        self.RATE = 16000  # Whisper推荐采样率
        self.RECORD_SECONDS = 4  # 单次录音时长
        
        # 预设指令映射
        self.joint_presets = {
            "归零": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "回家": [0.0, -0.785, 1.57, -0.785, 0.0, 0.0],
            "准备位": [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
        }
        
        self.p = pyaudio.PyAudio()
        self.start_listening()

    def start_listening(self):
        """循环监听语音指令（按回车开始录音，适合调试）"""
        while rclpy.ok():
            input("按回车键开始说话...")
            self.get_logger().info("正在录音...")
            audio_data = self.record_audio()
            self.get_logger().info("识别中...")
            
            # Whisper 识别
            result = self.model.transcribe(audio_data, language="zh", fp16=False)
            text = result["text"].strip()
            self.get_logger().info(f"识别结果: {text}")
            
            # 解析并执行指令
            self.parse_and_execute(text)

    def record_audio(self):
        """录制一段音频并返回numpy数组"""
        stream = self.p.open(format=self.FORMAT,
                            channels=self.CHANNELS,
                            rate=self.RATE,
                            input=True,
                            frames_per_buffer=self.CHUNK)
        frames = []
        for _ in range(0, int(self.RATE / self.CHUNK * self.RECORD_SECONDS)):
            data = stream.read(self.CHUNK)
            frames.append(np.frombuffer(data, dtype=np.int16))
        
        stream.stop_stream()
        stream.close()
        
        # 转换为Whisper需要的float32格式
        audio_np = np.concatenate(frames).astype(np.float32) / 32768.0
        return audio_np

    def parse_and_execute(self, text):
        """解析语音文本，匹配并执行对应指令"""
        text = text.lower()
        
        # 1. 夹爪控制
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
        
        # 2. 预设关节位姿
        for name, angles in self.joint_presets.items():
            if name in text:
                msg = Float64MultiArray()
                msg.data = angles
                self.joint_pub.publish(msg)
                self.get_logger().info(f"执行：移动到{name}位姿 {angles}")
                return
        
        # 3. 笛卡尔坐标指令（例如：移动到 0.4 0 0.3）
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
            msg.cartesian_path = False  # 默认关节空间规划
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
        node.p.terminate()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
