from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os 
from ament_index_python import get_package_share_directory

def generate_launch_description():
    ld = LaunchDescription()


    mapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('solution'),
                         'launch', 'mapping.launch.py')
        )
    )

    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('solution'),
                         'launch', 'static_transforms_pub.launch.py')
        )
    )

    play_bag_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('solution'),
                         'launch', 'play_bag.launch.py')
        )
    )

    find_pattern_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('pd_find_pattern'),
                         'launch', 'find_pattern.launch.py')
        )
    )

    # ld.add_action(mapping_launch)
    ld.add_action(static_transforms_launch)
    ld.add_action(play_bag_launch)
    ld.add_action(find_pattern_launch)

    return ld