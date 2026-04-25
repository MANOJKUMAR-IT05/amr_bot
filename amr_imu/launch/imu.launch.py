from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_imu',
            executable='imu_node',
            name='imu_node',
            parameters=[
                {'port': '/dev/ttyACM0'},
                {'baud': 9600}
            ],
            output='screen'
        )
    ])
