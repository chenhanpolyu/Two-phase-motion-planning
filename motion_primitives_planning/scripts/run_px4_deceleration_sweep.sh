#!/usr/bin/env bash
set -euo pipefail

recordings=${1:-"${ROS_HOME:-$HOME/.ros}/px4-deceleration-sweep-$(date +%Y%m%d-%H%M%S)"}
mkdir -p -- "$recordings"
recordings=$(realpath -- "$recordings")
package=$(rospack find motion_primitives_planning)
printf 'PX4 deceleration recordings: %s\n' "$recordings"

shopt -s nullglob
recorded() {
    local directory=$1
    local bags=("$directory"/px4_response*.bag)
    (( ${#bags[@]} == 1 )) && [[ -s "${bags[0]}" ]] &&
        grep -Fq 'PX4 deceleration test complete' "$directory/console.log"
}

failed=()
for speed in 50 60 40 30; do
    run_dir="$recordings/$speed"
    mkdir -p -- "$run_dir"
    if recorded "$run_dir"; then
        printf '\n%s → %s m/s already recorded\n' "$speed" "$((speed - 10))"
        continue
    fi
    if [[ -e "$run_dir/console.log" ]]; then
        mv -- "$run_dir" "$(mktemp -d "$recordings/$speed.previous.XXXXXX")/run"
        mkdir -- "$run_dir"
    fi
    printf '\nTesting %s → %s m/s\n' "$speed" "$((speed - 10))"
    status=0
    ROS_HOME="$run_dir" ROS_LOG_DIR="$run_dir/log" PYTHONUNBUFFERED=1 \
        timeout --signal=INT --kill-after=15s 420s roslaunch motion_primitives_planning \
        px4_level_flight_test.launch deceleration_test:=true propulsion:=high_speed \
        "response_speed:=$speed" 2>&1 | tee "$run_dir/console.log" || status=$?
    if (( status == 130 )); then exit 130; fi
    if ! recorded "$run_dir"; then failed+=("$speed"); fi
done

fit_status=0
/usr/bin/python3 "$package/scripts/fit_px4_deceleration.py" "$recordings" || fit_status=$?
if (( ${#failed[@]} != 0 )); then
    printf 'Incomplete reductions from these speeds (m/s): %s\n' "${failed[*]}" >&2
    exit 1
fi
exit "$fit_status"
