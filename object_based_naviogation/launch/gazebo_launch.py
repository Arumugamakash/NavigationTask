import os
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command,LaunchConfiguration,TextSubstitution
from pathlib import Path
from launch.actions import SetEnvironmentVariable

from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_path=os.path.join(get_package_share_directory('object_based_naviogation'))
    urdf_path=os.path.join(pkg_path,'urdf','tortoisebot.urdf') 
    xacro_path = os.path.join(pkg_path, 'urdf', 'agv.urdf.xacro')
    world_path=os.path.join(pkg_path,'worlds','warehouse2.world')  
    # robot_description_config = Command(['xacro ', xacro_path])
    # robot_description_config = ParameterValue(
    #     Command(['xacro ', xacro_path]),
    #     value_type=str
    # )
    robot_description_config=TextSubstitution(text=Path(urdf_path).read_text())

    mesh_path ='/home/arz--1016/Desktop/Evaluation5/Navigation/src'
    model_path1 ='/home/arz--1016/Desktop/Evaluation5/Navigation/src/object_based_naviogation/models'
    gz_resource_path=f"{mesh_path}:{model_path1}"

    open_gazebo=IncludeLaunchDescription(   
        PythonLaunchDescriptionSource(  
            os.path.join(get_package_share_directory('ros_gz_sim'),'launch','gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args':f'-r {world_path}',
            #  'gz_args':'-r empty.sdf',
            'on_exit_shutdown':'true'
        }.items()
    )

    rsp_node=Node(
        package='robot_state_publisher',    
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description':robot_description_config,
            'use_sim_time':True
            }]
    )

    spawn_bot=Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic','robot_description',   
            '-name','tortoisebot',
            '-allow_renaming','true',
            '-x','1.3','-y','12.0','-z','0.5'
            # '-x','2.5','-y','5.0','-z','0.5'
        ]
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[ 
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            
            '/front_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/front_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/front_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/front_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',

            '/ir/ir1@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir2@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir3@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir4@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir5@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir6@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir7@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/ir/ir8@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',  
            
            ]
    )

    rviz_node=Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
    )


    ld=LaunchDescription()
    ld.add_action(SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH',value=gz_resource_path))
    ld.add_action(open_gazebo)
    ld.add_action(rsp_node)
    ld.add_action(spawn_bot)
    ld.add_action(bridge_node)
    ld.add_action(rviz_node)

    return ld     