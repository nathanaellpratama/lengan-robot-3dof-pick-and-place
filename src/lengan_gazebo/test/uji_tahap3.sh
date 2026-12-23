#!/usr/bin/env bash
# Uji tahap 3: Gazebo server (tanpa GUI) + ros2_control effort, dibanding model dinamika.
# Jalankan: bash src/lengan_gazebo/test/uji_tahap3.sh   (hasil di hasil/tahap3)
set -e
source /opt/ros/jazzy/setup.bash
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$WS/install/setup.bash"
# Isolasi: domain ROS 2 terpisah DAN partisi transport Gazebo terpisah. Tanpa
# GZ_PARTITION, robot uji bisa muncul di Gazebo lain yang sedang berjalan.
export ROS_DOMAIN_ID="${UJI_DOMAIN:-77}"
export GZ_PARTITION="uji_tahap3_$$"
DIR="$(cd "$(dirname "$0")" && pwd)"
LOG="$(mktemp --suffix=.log)"

# setsid --wait tidak dipakai; jalankan di process group baru lalu catat PGID-nya
setsid ros2 launch lengan_gazebo gazebo.launch.py gui:=false > "$LOG" 2>&1 &
LAUNCH_PID=$!
sleep 1
PGID="$(ps -o pgid= "$LAUNCH_PID" 2>/dev/null | tr -d ' ')"
[ -n "$PGID" ] || PGID="$LAUNCH_PID"

bersihkan() {
  kill -INT -- -"$PGID" 2>/dev/null || true
  for _ in $(seq 10); do
    pgrep -g "$PGID" > /dev/null || break
    sleep 1
  done
  kill -KILL -- -"$PGID" 2>/dev/null || true
  sleep 1
  if pgrep -g "$PGID" > /dev/null; then
    echo "PERINGATAN: proses tersisa di PGID $PGID:"; pgrep -ag "$PGID"
  fi
  echo "log launch: $LOG"
}
trap bersihkan EXIT

python3 "$DIR/uji_tahap3.py"
