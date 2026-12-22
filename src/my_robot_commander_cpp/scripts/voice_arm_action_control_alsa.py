#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from my_robot_interfaces.action import ArmCommand
import whisper
import alsaaudio
import numpy as np
import re

class VoiceArmActionController(Node):
    def __init__(self):
        super().__init__('voice_arm_action_controller_alsa')
        
        # Action 客户端 - 复用原有 /arm_command 接口
        self._action_client = ActionClient(self, ArmCommand, '/arm_command')
        while not self._action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('等待机械臂 Action 服务端...')
        
        # Whisper 模型
        self.model = whisper.load_model("base")
        self.get_logger().info("Whisper 模型加载完成，ALSA 音频采集已就绪")
        
        # ALSA 配置
        self.DEVICE = "hw:1,0"
        self.CHANNELS = 1
        self.SAMPLE_RATE = 16000
        self.FORMAT = alsaaudio.PCM_FORMAT_S16_LE
        self.PERIOD_SIZE = 1024
        self.RECORD_SECONDS = 4
        
        self.recorder = alsaaudio.PCM(
            type=alsaaudio.PCM_CAPTURE,
            mode=alsaaudio.PCM_NORMAL,
            device=self.DEVICE
        )
        self.recorder.setchannels(self.CHANNELS)
        self.recorder.setrate(self.SAMPLE_RATE)
        self.recorder.setformat(self.FORMAT)
        self.recorder.setperiodsize(self.PERIOD_SIZE)
        
        self.start_listening()

    def record_audio(self):
        frames = []
        total_frames = int(self.SAMPLE_RATE / self.PERIOD_SIZE * self.RECORD_SECONDS)
        for _ in range(total_frames):
            length, data = self.recorder.read()
            if length:
                frames.append(np.frombuffer(data, dtype=np.int16))
        return np.concatenate(frames).astype(np.float32) / 32768.0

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
        goal_msg = ArmCommand.Goal()
        
        if any(word in text for word in ["打开夹爪", "张开"]):
            goal_msg.command_type = 4
            goal_msg.gripper_open = True
            self._send_goal(goal_msg, "打开夹爪")
            return
            
        if any(word in text for word in ["关闭夹爪", "夹紧"]):
            goal_msg.command_type = 4
            goal_msg.gripper_open = False
            self._send_goal(goal_msg, "关闭夹爪")
            return
        
        if "回家" in text:
            goal_msg.command_type = 3
            goal_msg.named_target = "home"
            self._send_goal(goal_msg, "回到 home 位姿")
            return
        
        pos_match = re.findall(r"[-+]?\d*\.\d+|\d+", text)
        if len(pos_match) >= 3 and ("直线" in text or "笛卡尔" in text):
            goal_msg.command_type = 2
            goal_msg.x = float(pos_match[0])
            goal_msg.y = float(pos_match[1])
            goal_msg.z = float(pos_match[2])
            goal_msg.cartesian_path = True
            self._send_goal(goal_msg, f"笛卡尔直线移动到 {pos_match[:3]}")
            return

        self.get_logger().warn("未匹配到有效指令")

    def _send_goal(self, goal_msg, cmd_name):
        self.get_logger().info(f"发送 Action 指令: {cmd_name}")
        future = self._action_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('指令被拒绝（机械臂正在执行其他任务）')
            return
        self.get_logger().info('指令已接受，机械臂开始运动')
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        result = future.result().result
        self.get_logger().info(f'指令执行完成: {"成功" if result.success else "失败"} - {result.message}')

def main(args=None):
    rclpy.init(args=args)
    node = VoiceArmActionController()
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
