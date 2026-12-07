#!/usr/bin/env bash
set -euo pipefail

recordings=${1:-"${ROS_HOME:-$HOME/.ros}/px4-response-sweep-$(date +%Y%m%d-%H%M%S)"}
mkdir -p -- "$recordings"
recordings=$(realpath -- "$recordings")
package=$(rospack find motion_primitives_planning)
printf 'PX4 response sweep recordings: %s\n' "$recordings"

shopt -s nullglob
failed=()
for speed in 10 20 30 40 50 60; do
    run_dir="$recordings/$speed"
    mkdir -p -- "$run_dir"
    bags=("$run_dir"/px4_response*.bag)
    if (( ${#bags[@]} == 1 )) && [[ -s "${bags[0]}" ]] &&
       [[ -f "$run_dir/console.log" ]] && grep -Fq 'PX4 flight response test complete' "$run_dir/console.log"; then
        printf '\n%s m/s already recorded\n' "$speed"
        continue
    fi

    if [[ -e "$run_dir/console.log" ]]; then
        mv -- "$run_dir" "$(mktemp -d "$recordings/$speed.previous.XXXXXX")/run"
        mkdir -- "$run_dir"
    fi
    printf '\nTesting %s m/s\n' "$speed"
    status=0
    ROS_HOME="$run_dir" ROS_LOG_DIR="$run_dir/log" PYTHONUNBUFFERED=1 \
        timeout --signal=INT --kill-after=15s 360s roslaunch motion_primitives_planning \
        px4_level_flight_test.launch response_test:=true propulsion:=high_speed \
        "response_speed:=$speed" 2>&1 | tee "$run_dir/console.log" || status=$?
    if (( status == 130 )); then exit 130; fi
    bags=("$run_dir"/px4_response*.bag)
    if (( ${#bags[@]} != 1 )) || [[ ! -s "${bags[0]}" ]] ||
       ! grep -Fq 'PX4 flight response test complete' "$run_dir/console.log"; then
        failed+=("$speed")
    fi
done

if (( ${#failed[@]} != 0 )); then
    printf 'Incomplete recordings at these speeds (m/s): %s\n' "${failed[*]}" >&2
    exit 1
fi

/usr/bin/python3 "$package/scripts/fit_px4_response.py" "$recordings" \
    --install "$package/launch/config/px4_response_calibration.yaml"
