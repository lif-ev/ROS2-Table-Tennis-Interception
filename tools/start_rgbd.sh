#!/usr/bin/env bash
# Gazebo scene and ROS2 RGB-D bridge for manual inspection.
set -eo pipefail
cd "$(dirname "$0")/.."
source tools/rgbd_env.sh
gui_config=/opt/ros/jazzy/opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config
gz sim --gui-config "$gui_config" worlds/table_tennis_rgbd.sdf &
gazebo_pid=$!
children=("$gazebo_pid")
cleanup() {
    kill -TERM "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
until gz service -l | grep -Fx /world/hw4_table_tennis/control >/dev/null; do
    kill -0 "$gazebo_pid" || exit 1
    sleep 0.25
done
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge --ros-args -p "config_file:=$PWD/config/rgbd_bridge.yaml" &
children+=("$!")
wait -n "${children[@]}"
