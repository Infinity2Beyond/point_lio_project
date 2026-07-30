#!/bin/bash
# Kill all gzserver and gzclient processes

for proc in gzserver gzclient; do
    pids=$(pgrep $proc)
    if [ -n "$pids" ]; then
        kill -9 $pids
    fi
done