#!/usr/bin/env bash
# Uji tahap 2: unit test pytest + uji silang FK/IK dengan TF robot_state_publisher.
# Prasyarat: workspace sudah di-build. Jalankan: bash src/lengan_kinematika/test/uji_tahap2.sh
set -e
source /opt/ros/jazzy/setup.bash
# Domain ROS terpisah agar tidak tercampur node lain (mis. joint_state_publisher_gui yang sedang jalan)
export ROS_DOMAIN_ID="${UJI_DOMAIN:-77}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$WS/install/setup.bash"
DIR="$(cd "$(dirname "$0")/.." && pwd)"
URDF="$(mktemp --suffix=.urdf)"
PARAM="$(mktemp --suffix=.yaml)"
trap 'kill $RSP_PID 2>/dev/null || true; rm -f "$URDF" "$PARAM"' EXIT

echo "== 1. Unit test (pytest)"
(cd "$DIR" && python3 -m pytest -q test/)

echo "== 2. Uji silang dengan TF"
xacro "$(ros2 pkg prefix lengan_description)/share/lengan_description/urdf/lengan.urdf.xacro" > "$URDF"
python3 -c "import sys, yaml; print(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'robot_description': open(sys.argv[1]).read()}}}))" "$URDF" > "$PARAM"
"$(ros2 pkg prefix robot_state_publisher)/lib/robot_state_publisher/robot_state_publisher" \
  --ros-args --params-file "$PARAM" > /dev/null 2>&1 &
RSP_PID=$!
ros2 run lengan_kinematika uji_silang_tf
