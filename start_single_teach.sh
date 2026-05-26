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

# smoke test
# python /home/dhy/piper_lerobot_tools/record_piper_teach.py \
#   --raw-root /home/dhy/data/piper_raw/smoke \
#   --task "hardware smoke test" \
#   --num-episodes 1 \
#   --episode-time-s 3 \
#   --fps 10 \
#   --can-channel can0 \
#   --gripper-port /dev/ttyUSB81 \
#   --pika-fisheye-index /dev/video81 \
#   --pika-rs-serial 427622271734 \
#   --global-rs-serial 134222076998