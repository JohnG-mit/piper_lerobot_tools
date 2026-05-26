# Piper + Pika LeRobot Tools

这个目录提供 Piper + Pika Gripper 接入 LeRobot 的两条流程：

1. `lerobot_robot_piper_pika`：LeRobot 插件，用 leader Piper+Pika 遥操 follower Piper+Pika，并可直接用 `lerobot-record` 录制 LeRobotDataset。
2. `record_piper_teach.py` / `convert_piper_raw_to_lerobot.py`：旧的单臂示教 raw 采集，再转换成 LeRobot v3 数据集。


## 当前代码状态

```text
piper_lerobot_tools/
  lerobot_robot_piper_pika/
    __init__.py
    config_piper_pika.py          # 当前 piper_pika.py 导入的配置类
    config_piper_pika_old.py      # 旧版 piper_pika.py 导入的配置类
    piper_pika.py                 # 当前 pyAgxArm 主从遥操插件实现
    piper_pika_old.py             # 旧版 piper_sdk/C_PiperInterface_V2 实现
  start_leader_follower_teleop.sh # 主从遥操启动示例
  start_single_teach.sh           # 单臂 raw 采集启动示例
  debug_pika_gripper_reader.py    # Pika 夹爪只读调试工具
  record_piper_teach.py           # 单臂 raw 采集
  convert_piper_raw_to_lerobot.py # raw -> LeRobotDataset 转换
```

注意：当前活动的 `piper_pika.py` 通过 `pyAgxArm` 创建 Piper 对象，调用 `set_leader_mode()`、`set_follower_mode()`、`set_motion_mode()`、`enable()`、`move_js()` 等接口；并通过 `/home/dhy/pika_sdk` 的 Python SDK 控制 Pika Gripper。`piper_pika_old.py` 中的 `/home/dhy/piper_sdk` 路径是历史实验实现，不是当前主线文件。

## 环境安装

```bash
mamba activate lerobot
pip install -e /home/dhy/pyAgxArm
pip install -e /home/dhy/pika_sdk
pip install -e /home/dhy/piper_lerobot_tools --no-deps --no-build-isolation
```

静态检查：

```bash
python -m compileall /home/dhy/piper_lerobot_tools
```

如果统一配置导入关系后，需要重新做插件导入检查：

```bash
python - <<'PY'
from lerobot_robot_piper_pika import PiperPikaFollowerConfig, PiperPikaLeaderConfig
from lerobot_robot_piper_pika.piper_pika import PiperPikaFollower, PiperPikaLeader

leader = PiperPikaLeaderConfig()
follower = PiperPikaFollowerConfig()

print("leader type:", leader.type)
print("follower type:", follower.type)
print("leader class:", PiperPikaLeader.__name__)
print("follower class:", PiperPikaFollower.__name__)
PY
```

## 硬件默认连接

当前启动脚本里的设备名如下：

```text
follower Piper: can_left
leader Piper:   can_right

follower Pika Gripper: /dev/ttyUSB81
leader Pika Gripper:   /dev/ttyUSB82

follower Pika RGB RealSense: 427622271734
follower Pika fisheye:       /dev/video81
global D435i:                134222076998
```

RealSense 序列号可用下面命令确认：

```bash
rs-enumerate-devices -s
```

Pika 鱼眼相机建议使用 V4L2 + MJPG：

```text
type=opencv
index_or_path=/dev/video81
fourcc=MJPG
backend=200
```

## 主从遥操链路

LeRobot 注册类型：

```text
robot.type  = piper_pika_follower
teleop.type = piper_pika_leader
```

leader 侧：

```text
Piper:
  connect()
  set_leader_mode()
  get_leader_joint_angles()

Pika:
  connect()
  get_gripper_distance() 或 get_motor_position()
```

follower 侧：

```text
Piper:
  connect()
  set_follower_mode()
  可选 set_motion_mode(j/js)
  enable(1..6)
  move_js(joint_targets)

Pika:
  connect()
  enable()
  set_motor_torque(1.0)
  set_gripper_distance(width_mm)
```

LeRobot 数据字段：

```text
observation/action keys:
  joint1.pos
  joint2.pos
  joint3.pos
  joint4.pos
  joint5.pos
  joint6.pos
  gripper.width_mm
```

`PiperPikaLeader.get_action()` 读取 leader 关节和 leader Pika 开合宽度，经过关节限位、低通滤波和速度限幅后生成 action。`PiperPikaFollower.send_action()` 检查起始姿态差、下发 `move_js()`，再用 `set_gripper_distance()` 下发 follower Pika 目标宽度。第一次下发前，如果 leader/follower 任一关节差超过 `--robot.max_start_delta_rad`，会拒绝运动。

## 无相机短测

先做无相机、低风险、短时间测试：

```bash
lerobot-teleoperate \
  --robot.type=piper_pika_follower \
  --robot.can_channel=can_left \
  --robot.pika_gripper_port=/dev/ttyUSB81 \
  --robot.piper_prepare_motion_mode=none \
  --robot.piper_enable_timeout_s=10 \
  --robot.cameras='{}' \
  --teleop.type=piper_pika_leader \
  --teleop.can_channel=can_right \
  --teleop.pika_gripper_port=/dev/ttyUSB82 \
  --teleop.gripper_source=pika_gripper_distance \
  --teleop.feedback_timeout_s=5 \
  --teleop.control_fps=10 \
  --teleop.joint_alpha=0.35 \
  --teleop.max_joint_speed_rad_s=0.8 \
  --fps=10 \
  --teleop_time_s=3 \
  --display_data=false
```

测试前把 leader/follower 两台 Piper 摆到相近关节姿态，急停保持在手边，首次建议空载、低速、避开奇异/碰撞姿态。

## 带相机遥操

```bash
lerobot-teleoperate \
  --robot.type=piper_pika_follower \
  --robot.can_channel=can_left \
  --robot.pika_gripper_port=/dev/ttyUSB81 \
  --robot.piper_prepare_motion_mode=none \
  --robot.piper_enable_timeout_s=10 \
  --robot.cameras='{"pika_rgb":{"type":"intelrealsense","serial_number_or_name":"427622271734","fps":30,"width":640,"height":480},"pika_fisheye":{"type":"opencv","index_or_path":"/dev/video81","fps":30,"width":640,"height":480,"fourcc":"MJPG","backend":200},"global_d435i":{"type":"intelrealsense","serial_number_or_name":"134222076998","fps":30,"width":640,"height":480}}' \
  --teleop.type=piper_pika_leader \
  --teleop.can_channel=can_right \
  --teleop.pika_gripper_port=/dev/ttyUSB82 \
  --teleop.gripper_source=pika_gripper_distance \
  --teleop.feedback_timeout_s=5 \
  --teleop.control_fps=30 \
  --teleop.joint_alpha=0.35 \
  --teleop.max_joint_speed_rad_s=0.8 \
  --fps=50 \
  --display_data=true
```

也可以直接运行仓库里的示例脚本：

```bash
bash /home/dhy/piper_lerobot_tools/start_leader_follower_teleop.sh
```

## 直接录制 LeRobotDataset

```bash
lerobot-record \
  --robot.type=piper_pika_follower \
  --robot.can_channel=can_left \
  --robot.pika_gripper_port=/dev/ttyUSB81 \
  --robot.piper_prepare_motion_mode=none \
  --robot.piper_enable_timeout_s=10 \
  --robot.cameras='{"pika_rgb":{"type":"intelrealsense","serial_number_or_name":"427622271734","fps":30,"width":640,"height":480},"pika_fisheye":{"type":"opencv","index_or_path":"/dev/video81","fps":30,"width":640,"height":480,"fourcc":"MJPG","backend":200},"global_d435i":{"type":"intelrealsense","serial_number_or_name":"134222076998","fps":30,"width":640,"height":480}}' \
  --teleop.type=piper_pika_leader \
  --teleop.can_channel=can_right \
  --teleop.pika_gripper_port=/dev/ttyUSB82 \
  --teleop.gripper_source=pika_gripper_distance \
  --teleop.feedback_timeout_s=5 \
  --teleop.control_fps=50 \
  --teleop.joint_alpha=0.35 \
  --teleop.max_joint_speed_rad_s=0.8 \
  --dataset.repo_id=dhy/piper_pick \
  --dataset.root=/home/dhy/data/lerobot_piper_pick \
  --dataset.single_task="pick the object and place it in the target area" \
  --dataset.num_episodes=50 \
  --dataset.episode_time_s=30 \
  --dataset.fps=50 \
  --dataset.streaming_encoding=true \
  --dataset.encoder_threads=2 \
  --display_data=true
```

LeRobot 录制快捷键沿用默认交互：右方向键提前结束当前 episode，左方向键重录当前 episode，`Esc` 结束并保存。

## 数据检查和训练

可视化：

```bash
lerobot-dataset-viz \
  --repo-id dhy/piper_pick \
  --root /home/dhy/data/lerobot_piper_pick \
  --episode-index 0
```

检查样本字段：

```bash
python - <<'PY'
from lerobot.datasets.lerobot_dataset import LeRobotDataset

ds = LeRobotDataset("dhy/piper_pick", root="/home/dhy/data/lerobot_piper_pick")
print(ds.features)
sample = ds[0]
print(sample["observation.state"].shape, sample["action"].shape)
PY
```

ACT 训练 smoke test：

```bash
lerobot-train \
  --dataset.repo_id=dhy/piper_pick \
  --dataset.root=/home/dhy/data/lerobot_piper_pick \
  --policy.type=act \
  --policy.device=cuda \
  --output_dir=outputs/train/act_piper_pick \
  --job_name=act_piper_pick \
  --batch_size=8 \
  --steps=10 \
  --wandb.enable=false
```

正式训练时把 `--steps` 调整到覆盖约 5 到 10 个 epoch 的步数。

## Pika Gripper 诊断

只读 leader Pika 输入：

```bash
python /home/dhy/piper_lerobot_tools/debug_pika_gripper_reader.py \
  --port /dev/ttyUSB82 \
  --duration-s 10 \
  --fps 10
```

如果需要连接后释放保持力再手动拖动：

```bash
python /home/dhy/piper_lerobot_tools/debug_pika_gripper_reader.py \
  --port /dev/ttyUSB82 \
  --disable-on-connect \
  --duration-s 10 \
  --fps 10
```

检查 follower Pika 是否能独立响应 SDK：

```bash
python /home/dhy/pika_sdk/examples/gripper/quickly_ctrl_gripper.py
```

如果 `quickly_ctrl_gripper.py` 在遥操前正常、遥操后不动，但 enable/disable 仍能切换指示灯，优先怀疑 Piper 末端供电/CAN 线束或 `set_motion_mode()` 触发了 Pika 驱动器异常。先断电重启 Pika，再把遥操命令中的 `piper_prepare_motion_mode` 设为 `none` 复测。

## 单臂 Raw 采集

这条流程是旧流程：Piper 使用 `/home/dhy/pyAgxArm` 进入 leader/示教模式；Pika 只读反馈，不主动 enable、disable 或控制。

```bash
python /home/dhy/piper_lerobot_tools/record_piper_teach.py \
  --raw-root /home/dhy/data/piper_raw/pick_task \
  --task "pick the object and place it in the target area" \
  --num-episodes 50 \
  --episode-time-s 30 \
  --fps 30 \
  --can-channel can0 \
  --gripper-port /dev/ttyUSB81 \
  --pika-fisheye-index /dev/video81 \
  --pika-rs-serial 427622271734 \
  --global-rs-serial 134222076998
```

raw 输出结构：

```text
/home/dhy/data/piper_raw/pick_task/
  episode_000/
    meta.json
    frames.jsonl
    images/
      pika_rgb/000000.jpg
      pika_fisheye/000000.jpg
      global_d435i/000000.jpg
```

转换为 LeRobotDataset：

```bash
python /home/dhy/piper_lerobot_tools/convert_piper_raw_to_lerobot.py \
  --raw-root /home/dhy/data/piper_raw/pick_task \
  --root /home/dhy/data/lerobot_piper_pick \
  --repo-id dhy/piper_pick \
  --fps 30 \
  --image-width 640 \
  --image-height 480 \
  --action-shift-frames 1
```

如果目标目录已存在，加入 `--overwrite` 重建。

## 无硬件 Raw 测试

生成一集合成 raw 数据并转换：

```bash
python /home/dhy/piper_lerobot_tools/record_piper_teach.py \
  --mock \
  --raw-root /tmp/piper_raw_mock \
  --task "mock task" \
  --num-episodes 1 \
  --episode-time-s 1 \
  --fps 5 \
  --camera-width 160 \
  --camera-height 120 \
  --start-index 0 \
  --no-prompts \
  --overwrite

python /home/dhy/piper_lerobot_tools/convert_piper_raw_to_lerobot.py \
  --raw-root /tmp/piper_raw_mock \
  --root /tmp/lerobot_piper_mock \
  --repo-id dhy/piper_mock \
  --fps 5 \
  --image-width 64 \
  --image-height 48 \
  --overwrite
```
