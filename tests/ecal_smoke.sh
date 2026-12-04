#!/bin/sh
set -eu

cli=$1
examples=$2
topic="vehicle-interface/ctest/$$"
export ECAL_DATA="$examples"
server_log=$(mktemp)
if [ "$#" -eq 3 ]; then
    "$cli" ecal-server --topic "$topic" --protobuf >"$server_log" 2>&1 &
else
    "$cli" ecal-server --topic "$topic" >"$server_log" 2>&1 &
fi
server=$!
trap 'kill "$server" 2>/dev/null || true; wait "$server" 2>/dev/null || true; rm -f "$server_log"' EXIT

if [ "$#" -eq 3 ]; then
    if ! "$3" "$topic"; then
        cat "$server_log" >&2
        exit 1
    fi
else
    if ! output=$("$cli" ecal-client --topic "$topic" --steps 4); then
        cat "$server_log" >&2
        exit 1
    fi
    printf '%s\n' "$output" |
        awk '/^\{/ {
                 rows++
                 if ($0 ~ /"backend":"simulation"/ && $0 ~ /"front_wheel_angle_rad":0.1/) valid++
                 last = $0
             }
             END { if (rows != 4 || valid != 4 || last !~ /"time_s":0.4/) exit 1 }'
fi
