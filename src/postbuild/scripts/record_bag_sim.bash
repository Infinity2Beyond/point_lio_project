#!/bin/bash
ros2 bag record --storage mcap --use-sim-time -o /overlay_ws/bags/simbag_$1 \
/camera_front/points \
/clock \
/cmd_vel \
/imu \
/joint_states \
/odom \
/parameter_events \
/performance_metrics \
/robot_description \
/rosout \
/scan \
/tf \
/tf_static