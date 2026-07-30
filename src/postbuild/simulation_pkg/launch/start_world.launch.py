#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_prefix
from launch.actions import SetEnvironmentVariable

def append_env_path(env_var, new_paths):
    """Append a list of paths to an environment variable, separated by ':'."""
    current = os.environ.get(env_var, "")
    paths = [p for p in new_paths if p]
    if current:
        os.environ[env_var] = current + ":" + ":".join(paths)
    else:
        os.environ[env_var] = ":".join(paths)

def generate_launch_description():

    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_turtlebot2_gazebo = get_package_share_directory('turtlebot2_gazebo')
    pkg_simulation_pkg = get_package_share_directory('simulation_pkg')

    gazebo_verbose = SetEnvironmentVariable('GAZEBO_VERBOSE', '1')

    # List of description packages to add to GAZEBO_MODEL_PATH and GAZEBO_PLUGIN_PATH
    description_packages = ["turtlebot2_description", "kobuki_description", "simulation_pkg", "turtlebot2_gazebo"]

    for description_package_name in description_packages:
        gazebo_models_path = os.path.join(description_package_name, 'models')
        install_dir = get_package_prefix(description_package_name)
        model_paths = [os.path.join(install_dir, "share"), gazebo_models_path]
        plugin_paths = [os.path.join(install_dir, "lib")]
        append_env_path("GAZEBO_MODEL_PATH", model_paths)
        append_env_path("GAZEBO_PLUGIN_PATH", plugin_paths)
        if description_package_name == "simulation_pkg":
            # Add additional model path for simulation_pkg
            model_paths = [os.path.join(install_dir, "share/") +  gazebo_models_path]
            append_env_path("GAZEBO_MODEL_PATH", model_paths)

    print("----- GAZEBO ENVIRONMENT VARIABLES -----")
    print("GAZEBO MODELS PATH=="+str(os.environ["GAZEBO_MODEL_PATH"]))
    print('\n')
    print("GAZEBO PLUGINS PATH=="+str(os.environ["GAZEBO_PLUGIN_PATH"]))
    print("----------------------------------------")

    # Gazebo launch
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py'),
        ),
        launch_arguments={'verbose': 'true'}.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
          'world',
          default_value=[os.path.join(pkg_simulation_pkg, 'worlds', 'robofinist_map2.world'), ''],
          description='SDF world file'),
        gazebo_verbose,
        gazebo
    ])

