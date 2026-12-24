# Voice-Controlled Robotic Arm (ROS 2 + MoveIt 2)

> 
> Offline voice command interface for the [ros2-moveit2-arm-control](https://github.com/Daniel-Zhang2017/ros2-moveit2-arm-control) stack. Fully local speech recognition with VAD auto-stop and text-to-speech feedback.

## Overview

This module adds **fully offline voice control** to a 6-DoF manipulator running on ROS 2 Humble + MoveIt 2. It uses **Faster-Whisper** for on-device speech-to-text, **WebRTC VAD** for intelligent auto-stop recording, and **pyttsx3 / eSpeak** for audible TTS feedback. Commands are dispatched through the existing ROS 2 topic interface — no changes to the underlying MoveIt 2 planner or commander node are required.

The voice control node is completely decoupled from the motion planning layer and shares the same C++ commander backend as the hand-gesture teleoperation pipeline.

## Features

- ✅ **100% offline** — no cloud API, no internet required after first model download
- ✅ **Faster-Whisper** engine — 2–4× faster than openai-whisper on CPU with int8 quantization
- ✅ **WebRTC VAD auto-stop** — automatically ends recording when speech stops, no fixed timer
- ✅ **Text-to-speech feedback** — audible prompts before listening and after each command
- ✅ **Emergency stop voice command** — highest priority safety keyword
- ✅ **Gripper open / close** voice control
- ✅ **Named preset poses** (home, zero, ready)
- ✅ **Cartesian position control** with optional straight-line path
- ✅ **Command cooldown** to prevent double-triggering
- ✅ **Audio peak normalization** for consistent recognition accuracy
- ✅ **Chinese command support** with text cleaning and fuzzy matching
- ✅ Works in simulation (FakeSystem) and on physical hardware

## System Architecture

```
Microphone Audio Input
        ↓
WebRTC VAD (voice activity detection → auto-stop)
        ↓
Faster-Whisper (local STT, int8 quantized)
        ↓
Chinese text cleaning + fuzzy keyword matching
        ↓
ROS 2 Topic Publishers (/open_gripper, /joint_command, /pose_command)
        ↓
C++ Commander Node (MoveGroupInterface)
        ↓
MoveIt 2 Motion Planner
        ↓
ros2_control → Robot Hardware / Simulation
        ↓
TTS Audio Feedback (pyttsx3 + eSpeak)
```

## Prerequisites

- Ubuntu 22.04 / ROS 2 Humble
- Working `ros2-moveit2-arm-control` workspace built and functional
- Python 3.10+
- Built-in laptop microphone or USB audio input/output
- The `my_robot_commander_cpp` commander node running with topic interface

## Installation

### 1. System dependencies

```
sudo apt update
sudo apt install portaudio19-dev python3-pyaudio espeak ffmpeg
```

### 2. Python packages

```
pip install faster-whisper webrtcvad pyaudio pyttsx3 numpy
```

> 
> **Note:** First run will auto-download the Whisper model from Hugging Face. See [Troubleshooting](#troubleshooting) for the `HF_TOKEN` warning.

### 3. Add the script to your workspace

Place `voice_arm_topic_control.py` inside your existing commander package:

```
src/my_robot_commander_cpp/scripts/
└── voice_arm_topic_control.py
```

Make it executable:

```
chmod +x src/my_robot_commander_cpp/scripts/voice_arm_topic_control.py
```

### 4. Source your workspace

```
cd ~/ros2-moveit2-arm-control
source install/setup.bash
```

## Quick Start

### Step 1 — Launch the full robot stack

```
# Terminal 1: MoveIt 2 + ros2_control + RViz
ros2 launch my_robot_bringup my_robot.launch.xml use_sim_time:=true
```

### Step 2 — Launch the topic commander node

```
# Terminal 2: C++ commander node
ros2 run my_robot_commander_cpp commander_template --ros-args -p use_sim_time:=true
```

### Step 3 — Launch the voice control node

```
# Terminal 3: Voice control interface
cd ~/ros2-moveit2-arm-control
source install/setup.bash
python3 src/my_robot_commander_cpp/scripts/voice_arm_topic_control.py
```

### Step 4 — Control by voice

1. Press **Enter** in the voice terminal
2. Wait for the *"Please speak"* audio prompt
3. Say your command (e.g. *"打开夹爪"*, *"回家"*)
4. The system automatically stops recording when you finish speaking
5. Listen for execution confirmation

## Supported Voice Commands (Chinese)

表格

| Category | Command Examples | Action |
| --- | --- | --- |
| **Emergency** | 停止 / 停下 / 急停 / 停 | Immediately returns arm to home pose |
| Gripper open | 打开夹爪 / 张开夹爪 / 松开夹爪 | Opens the parallel gripper |
| Gripper close | 关闭夹爪 / 夹紧夹爪 / 闭合夹爪 | Closes the parallel gripper |
| Preset pose | 归零 | Moves to all-zero joint position |
| Preset pose | 回家 | Moves to home pose |
| Preset pose | 准备位 | Moves to ready position |
| Cartesian move | 移动到 0.4 0 0.3 | Moves end-effector to XYZ via joint-space planning |
| Cartesian line | 直线移动到 0.4 0 0.3 | Executes Cartesian straight-line path |

## Package Layout

```
src/my_robot_commander_cpp/
└── scripts/
    ├── voice_arm_topic_control.py      # Voice controller (this module)
    ├── hand_gesture_arm_action_ctl.py
    ├── hand_gesture_arm_topic_ctl.py
    └── hand_landmarker.task
```

## Configuration

All key parameters are defined at the top of `__init__` and can be tuned:

表格

| Parameter | Default | Description |
| --- | --- | --- |
| Whisper model | `small` | Model size: `tiny` / `base` / `small` / `medium` |
| Compute type | `int8` | Quantization: `int8` / `float16` / `float32` |
| VAD aggressiveness | `2` | 0 = lenient, 3 = strict |
| Max record seconds | `5` | Hard maximum recording duration |
| Silence duration | `0.8 s` | How much silence triggers auto-stop |
| Command cooldown | `1.5 s` | Minimum interval between commands |
| TTS rate | `150` | Speech speed (words per minute) |
| TTS volume | `0.9` | Output volume 0.0–1.0 |

### Model selection guide

表格

| Model | Speed | Accuracy | RAM | Recommendation |
| --- | --- | --- | --- | --- |
| `tiny` | Fastest | Lowest | ~1 GB | Embedded / very fast CPU |
| `base` | Fast | Good | ~1.5 GB | Default for low-end laptops |
| **`small`** | Moderate | **Great** | ~2 GB | **Recommended for most laptops** |
| `medium` | Slow | Best | ~4 GB | High accuracy / workstation |

## Customization

### Add custom preset poses

Extend the `self.joint_presets` dictionary:

```
self.joint_presets = {
    "归零":   [0.0,  0.0,    0.0,   0.0,    0.0, 0.0],
    "回家":   [0.0, -0.785,  1.57, -0.785, 0.0, 0.0],
    "准备位": [0.0, -1.57,   0.0,  -1.57,  0.0, 0.0],
    "拾取位": [0.5, -0.8,    1.2,  -0.4,   0.0, 0.0]  # add your own
}
```

### Add new command keywords

Add keywords to the matching lists in `parse_and_execute()`.

### Switch to English commands

1. Change `language="zh"` → `language="en"` in the transcribe call
2. Update the `initial_prompt` with English command vocabulary
3. Replace Chinese keyword lists with English equivalents
4. Update TTS prompts to English

## Safety Notes

- **Always validate in simulation first** before running on physical hardware.
- Voice recognition can produce false positives. **Never rely solely on voice control for safety**.
- Keep the hardware emergency stop accessible at all times.
- Enforce workspace and joint limits in your URDF / MoveIt configuration.
- The emergency stop voice command returns the arm to home pose — it is not a substitute for a hardware E-Stop.
- For surgical or high-precision use cases, add an explicit voice confirmation step before execution.
