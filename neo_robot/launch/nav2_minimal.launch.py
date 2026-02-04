from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    params = ['/home/neorobot/ros2_ws/src/ap_uart_rx/nav2/nav2.yaml']

    return LaunchDescription([

        Node(
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            parameters=params
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            output='screen',
            parameters=params
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            output='screen',
            parameters=params
        ),

        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            output='screen',
            parameters=params
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'bt_navigator',
                    'behavior_server',
                    'waypoint_follower'
                ]
            }]
        ),
    ])
