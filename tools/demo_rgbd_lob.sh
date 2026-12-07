#!/usr/bin/env bash
# Play one low-speed throw in the already open stage 05 demo world.
set -eo pipefail
cd "$(dirname "$0")/.."
source tools/rgbd_env.sh
world=/world/hw4_table_tennis
control() {
    local result
    result=$(gz service -s "$world/control" --reqtype gz.msgs.WorldControl \
        --reptype gz.msgs.Boolean --timeout 3000 --req "$1")
    if [[ "$result" != *'data: true'* ]]; then
        printf '%s\n' "$result" >&2
        return 1
    fi
}
control 'pause: true reset: {all: true}'
sleep 1
gz topic -t "$world/wrench" -m gz.msgs.EntityWrench \
    -p 'entity: {name: "ping_pong_ball::ball_link" type: LINK} wrench: {force: {x: 3.24 z: 0.81}}'
for steps in 100 100 100 75 52 32 66 100 125; do
    control "pause: true multi_step: $steps"
    sleep 0.6
done
