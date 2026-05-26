#!/usr/bin/env bash
set -euo pipefail

# teleop
lerobot-teleoperate \
  --robot.type=piper_pika_follower \
  --robot.can_channel=can_left \
  --robot.pika_gripper_port=/dev/ttyUSB81 \
  --robot.piper_prepare_motion_mode=j \
  --robot.cameras='{"pika_rgb":{"type":"intelrealsense","serial_number_or_name":"427622271734","fps":30,"width":640,"height":480},"pika_fisheye":{"type":"opencv","index_or_path":"/dev/video81","fps":30,"width":640,"height":480,"fourcc":"MJPG","backend":200},"global_d435i":{"type":"intelrealsense","serial_number_or_name":"134222076998","fps":30,"width":640,"height":480}}' \
  --teleop.type=piper_pika_leader \
  --teleop.can_channel=can_right \
  --teleop.pika_gripper_port=/dev/ttyUSB82 \
  --teleop.gripper_source=pika_gripper_distance \
  --teleop.feedback_timeout_s=5 \
  --teleop.control_fps=50 \
  --teleop.joint_alpha=0.35 \
  --teleop.max_joint_speed_rad_s=0.8 \
  --fps=50 \
  --display_data=true

# lerobot-record \
#   --robot.type=piper_pika_follower \
#   --robot.can_channel=can1 \
#   --robot.pika_gripper_port=/dev/ttyUSB82 \
#   --robot.piper_enable_timeout_s=10 \
#   --robot.cameras='{"pika_rgb":{"type":"intelrealsense","serial_number_or_name":"<FOLLOWER_PIKA_RS_SERIAL>","fps":30,"width":640,"height":480},"pika_fisheye":{"type":"opencv","index_or_path":"/dev/video82","fps":30,"width":640,"height":480,"fourcc":"MJPG","backend":200},"global_d435i":{"type":"intelrealsense","serial_number_or_name":"<GLOBAL_D435I_SERIAL>","fps":30,"width":640,"height":480}}' \
#   --teleop.type=piper_pika_leader \
#   --teleop.can_channel=can0 \
#   --teleop.pika_gripper_port=/dev/ttyUSB81 \
#   --teleop.control_fps=30 \
#   --dataset.repo_id=dhy/piper_pick \
#   --dataset.root=/home/dhy/data/lerobot_piper_pick \
#   --dataset.single_task="pick the object and place it in the target area" \
#   --dataset.num_episodes=50 \
#   --dataset.episode_time_s=30 \
#   --dataset.fps=30 \
#   --dataset.streaming_encoding=true \
#   --dataset.encoder_threads=2 \
#   --display_data=true
