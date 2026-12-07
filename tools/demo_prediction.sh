#!/usr/bin/env bash
# Stage 07 manual replay of the unchanged stage 06 low-speed throw, with RViz.
set -eo pipefail
cd "$(dirname "$0")/.."
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-68}"
export GZ_PARTITION="hw4_prediction_demo_$$"
source tools/rgbd_env.sh
source install/local_setup.bash
output="${1:-results/stage07/demo_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$output")"
mkdir "$output"
world=/world/hw4_table_tennis
predictor=install/hw4_ball_prediction/lib/hw4_ball_prediction
children=()
cleanup() {
    kill -TERM "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM

launch() {
    local log="$1"
    shift
    "$@" >"$output/$log.log" 2>&1 &
    children+=("$!")
}

wait_for() {
    for _ in {1..100}; do
        if "$@"; then return; fi
        sleep 0.20
    done
    printf 'Startup timed out. Check %s\n' "$output" >&2
    return 1
}

world_ready() { gz service -l | grep -Fx "$world/control" >/dev/null; }
control() {
    local response
    response=$(gz service -s "$world/control" --reqtype gz.msgs.WorldControl \
        --reptype gz.msgs.Boolean --timeout 3000 --req "$1")
    [[ "$response" == *'data: true'* ]]
}

launch gazebo gz sim -s -v 3 worlds/table_tennis_rgbd.sdf
wait_for world_ready
launch bridge /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge --ros-args -p "config_file:=$PWD/config/rgbd_bridge.yaml"
launch vision install/hw4_ball_vision/lib/hw4_ball_vision/ball_vision --ros-args --params-file src/hw4_ball_vision/config/vision.yaml
launch prediction "$predictor/ball_prediction" --ros-args --params-file src/hw4_ball_prediction/config/prediction.yaml
launch monitor "$predictor/prediction_monitor" "$output" demo --ros-args -p use_sim_time:=true
launch rviz /opt/ros/jazzy/lib/rviz2/rviz2 -d config/prediction.rviz --ros-args -p use_sim_time:=true
wait_for test -f "$output/ready.txt"
sleep 2
gz topic -t "$world/wrench" -m gz.msgs.EntityWrench \
    -p 'entity: {name: "ping_pong_ball::ball_link" type: LINK} wrench: {force: {x: 3.24 z: 0.81}}'
for steps in 40 40 40 40 40 40; do
    control "pause: true multi_step: $steps"
    sleep 0.18
done
printf 'Paused at 0.24 s, before first contact. Inspect RViz and %s/decisions.csv.\n' "$output"
read -r -p 'Press Enter to finish the throw (Ctrl+C ends the demo). ' || exit 0
for steps in 60 75 50 50 75 100 100; do
    control "pause: true multi_step: $steps"
    sleep 0.45
done
read -r -p 'Replay complete. Press Enter to close the session. ' || true
