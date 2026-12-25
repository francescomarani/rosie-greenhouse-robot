#!/usr/bin/env bash
# Compares SLAM with and without the Kalman filter, on one recorded drive with slipping wheels.
# Usage: run.sh [output folder] [repetitions]. Build and source the workspace first.
set -euo pipefail
set -m # every background job gets its own process group, so stop() reaches its children

here=$(cd "$(dirname "$0")" && pwd)
out=${1:-localisation_test}
repetitions=${2:-4}

stop() {
  for pid in "$@"; do
    kill -INT -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
}
trap 'stop $(jobs -p)' EXIT

mkdir -p "$out"
if [ ! -d "$out/drive" ]; then
  ros2 launch mirte_greenhouse_world greenhouse_gazebo.launch.py gui:=false > "$out/gazebo.log" 2>&1 &
  gazebo=$!
  until timeout 5 ros2 topic echo /scan --once > /dev/null 2>&1; do sleep 1; done
  ros2 bag record -o "$out/drive" /clock /scan /odom /imu_plugin/out /tf_static > "$out/record.log" 2>&1 &
  recorder=$!
  sleep 4
  python3 "$here/drive_route.py"
  stop $recorder $gazebo
fi

rm -f "$out/results.csv"
for seed in $(seq "$repetitions"); do
  for ekf in false true; do
    python3 "$here/sensor_errors.py" --seed "$seed" $([ $ekf = false ] && echo --publish-tf) &
    errors=$!
    ros2 launch mirte_greenhouse_world greenhouse_slam.launch.py rviz:=false ekf:=$ekf > "$out/slam.log" 2>&1 &
    slam=$!
    python3 "$here/measure.py" --out "$out/results.csv" --label "$ekf" "$seed" &
    measure=$!
    sleep 6
    ros2 bag play "$out/drive" --rate 2 \
      --remap /odom:=/true/odom /imu_plugin/out:=/true/imu > "$out/play.log" 2>&1
    wait $measure
    stop $errors $slam
  done
done
python3 "$here/measure.py" --summary "$out/results.csv"
