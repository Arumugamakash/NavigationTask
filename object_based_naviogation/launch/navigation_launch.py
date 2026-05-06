import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

    nav2_navigation_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),'launch','bringup_launch.py'
    )

    navigation_params_path_1 = os.path.join(
        get_package_share_directory('object_based_naviogation'),'config','params.yaml'
    )

    navigation_launch1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch_path),
        launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'namespace': '', 
                'params_file': navigation_params_path_1,
                'slam': 'False',
                'use_localization': 'True',
                'use_composition': 'False',
                'autostart': 'True',
                'use_namespace': 'True',
        }.items()
    )

    ld=LaunchDescription()
    ld.add_action(navigation_launch1)
    return ld
