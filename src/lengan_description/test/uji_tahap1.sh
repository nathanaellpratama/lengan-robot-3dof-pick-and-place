#!/usr/bin/env bash
# Uji otomatis tahap 1 tanpa GUI: xacro -> URDF, check_urdf, lalu TF world->tool0.
# Jalankan dari mana saja: bash src/lengan_description/test/uji_tahap1.sh
set -e
source /opt/ros/jazzy/setup.bash
# Domain ROS terpisah agar tidak tercampur node lain (mis. joint_state_publisher_gui yang sedang jalan)
export ROS_DOMAIN_ID="${UJI_DOMAIN:-77}"
DIR="$(cd "$(dirname "$0")/.." && pwd)"
URDF="$(mktemp --suffix=.urdf)"
PARAM="$(mktemp --suffix=.yaml)"
trap 'kill $RSP_PID 2>/dev/null || true; rm -f "$URDF" "$PARAM"' EXIT

echo "== 1. xacro -> URDF dan check_urdf"
xacro "$DIR/urdf/lengan.urdf.xacro" > "$URDF"
check_urdf "$URDF"

echo "== 2. robot_state_publisher + TF world->tool0"
# URDF multi-baris tidak bisa lewat "-p", jadi lewat file parameter YAML
python3 -c "import sys, yaml; print(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'robot_description': open(sys.argv[1]).read()}}}))" "$URDF" > "$PARAM"
# Jalankan biner langsung (bukan "ros2 run") agar kill di trap benar-benar menghentikan node
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" --ros-args --params-file "$PARAM" > /dev/null 2>&1 &
RSP_PID=$!
sleep 2
python3 "$DIR/test/uji_tf_tahap1.py"
