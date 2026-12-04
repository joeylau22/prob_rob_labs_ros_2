import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('prob_rob_labs')
    map_file = LaunchConfiguration('map_file')
    variance_model = LaunchConfiguration('variance_model')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the simulation clock',
        ),
        DeclareLaunchArgument(
            'map_file',
            default_value=os.path.join(share, 'config', 'landmarks.json'),
            description='Landmark map keyed by color',
        ),
        DeclareLaunchArgument(
            'variance_model',
            default_value=os.path.join(share, 'config', 'variance_model.json'),
            description='Lab 5 measurement variance model',
        ),
        DeclareLaunchArgument(
            'initial_x',
            default_value='-1.5',
            description='Spawn x of base_link in the map frame',
        ),
        DeclareLaunchArgument(
            'initial_y',
            default_value='0.0',
            description='Spawn y of base_link in the map frame',
        ),
        DeclareLaunchArgument(
            'initial_yaw',
            default_value='0.0',
            description='Spawn yaw of base_link in the map frame',
        ),
        Node(
            package='prob_rob_labs',
            executable='ekf_localization',
            name='ekf_localization',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'map_file': map_file,
                'variance_model': variance_model,
                'initial_x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
                'initial_y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
                'initial_yaw': ParameterValue(LaunchConfiguration('initial_yaw'), value_type=float),
            }],
            output='screen',
        ),
        Node(
            package='prob_rob_labs',
            executable='ekf_error',
            name='ekf_error',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
        Node(
            package='prob_rob_labs',
            executable='map_odom_tf',
            name='map_odom_tf',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_map',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'world',
                '--child-frame-id', 'map',
            ],
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
