#!/usr/bin/env bash
# Start one isolated full-system demonstration without changing the stage 07 entries.
set -eo pipefail
cd "$(dirname "$0")/.."
mode=${1:-pause}
if [[ "$mode" != pause && "$mode" != play ]]; then
    printf 'Usage: bash tools/demo_robot.sh [pause|play]\n' >&2
    exit 2
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-84}"
source tools/rgbd_env.sh
source install/local_setup.bash

exec python3 -u tools/check_robot.py --demo "$mode" "results/stage10/demo_$(date +%Y%m%d_%H%M%S)"
