#!/usr/bin/env bash
# Uji tahap 4: unit test (kinematika, validasi, dinamika, trajektori, eksperimen), lalu semua
# skenario di Gazebo (tanpa GUI), masing-masing ULANG kali dengan Gazebo baru per run.
#   bash src/lengan_eksperimen/test/uji_tahap4.sh            # ULANG=3
#   ULANG=5 bash src/lengan_eksperimen/test/uji_tahap4.sh
set -e
source /opt/ros/jazzy/setup.bash
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$WS"
colcon build --symlink-install --packages-select lengan_description lengan_kinematika lengan_gazebo \
  lengan_kontroler lengan_eksperimen > /dev/null
source install/setup.bash
echo "== 1. Unit test"
python3 -m pytest -q src/lengan_kinematika/test src/lengan_eksperimen/test
echo "== 2. Skenario Gazebo (domain ROS ${UJI_DOMAIN:-85}, GZ_PARTITION unik per run)"
ros2 run lengan_eksperimen jalankan --ulang "${ULANG:-3}" --label "${LABEL:-pid}"
echo "== 3. Sisa proses Gazebo"
if pgrep -af "gz sim" ; then echo "PERINGATAN: masih ada proses gz sim"; exit 1; else echo "bersih"; fi
