#!/bin/bash
if [ "$1" == "sim" ]; then
    ros2 param dump markers_tracker > /overlay_ws/src/postbuild/simulation_pkg/config/tracker_detector.yaml
elif [ "$1" == "real" ]; then
    ros2 param dump markers_tracker > /overlay_ws/src/postbuild/realworld_pkg/config/tracker_detector.yaml
fi