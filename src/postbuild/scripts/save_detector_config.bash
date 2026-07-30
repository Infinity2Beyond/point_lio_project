#!/bin/bash
if [ "$1" == "sim" ]; then
    ros2 param dump pattern_finder > /overlay_ws/src/postbuild/simulation_pkg/config/marker_detector.yaml
elif [ "$1" == "real" ]; then
    ros2 param dump pattern_finder > /overlay_ws/src/postbuild/realworld_pkg/config/marker_detector.yaml
fi