#!/usr/bin/env bash

source /workspace/scripts/container/source.sh

set -euo pipefail

usage() {
    echo "Usage: ./swathline mission [WIDTH [HEIGHT [SWATH_WIDTH [ALTITUDE]]]]" >&2
}

values=(20 20 4 10)
names=(WIDTH HEIGHT SWATH_WIDTH ALTITUDE)

if (( $# > 4 )); then
    usage
    exit 2
fi

for ((i = 1; i <= $#; i++)); do
    values[i - 1]="${!i}"
done

for i in "${!values[@]}"; do
    value="${values[$i]}"
    if [[ ! "$value" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][+-]?[0-9]+)?$ ]] \
        || ! awk -v value="$value" 'BEGIN { exit !(value > 0 && value < 1e308) }'; then
        echo "Invalid ${names[$i]}: '$value' must be finite and positive." >&2
        usage
        exit 2
    fi
done

width="${values[0]}"
height="${values[1]}"
ros2 service call /swathline_mission_node/start_search swathline_interfaces/srv/StartSearch \
    "{corners: [{x: 0.0, y: 0.0}, {x: ${width}, y: 0.0}, {x: ${width}, y: ${height}}, {x: 0.0, y: ${height}}], swath_width: ${values[2]}, altitude: ${values[3]}}"
