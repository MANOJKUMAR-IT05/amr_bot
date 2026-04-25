from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Camera driver
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='camera',
            output='screen',
            parameters=[{
                'video_device': '/dev/video2',
                'image_size': [640, 480],
                'pixel_format': 'YUYV',
                'output_encoding': 'mono8'   # instead of rgb8
            }]

        ),

        # Person detector node
        Node(
            package='amr_sensors',
            executable='person_detector',
            name='person_detector',
            output='screen'
        ),

        # Show marked image
        Node(
               package='image_tools',
               executable='showimage',
               name='showimage',
               remappings=[('/image', '/image_marked')],
               output='screen'
        ),

        # person follower node (detect + track + publish /cmd_vel)
        Node(
            package='amr_sensors',
            executable='person_follower',
            name='person_follower',
            output='screen'
        ),
    ])
