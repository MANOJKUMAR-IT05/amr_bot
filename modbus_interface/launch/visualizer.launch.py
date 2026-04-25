from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Daly BMS Battery Node
        Node(
            package="modbus_interface",
            executable="battery_node",
            name="daly_battery_node",
            output="screen",
            # This ensures if the USB wiggles loose, the node restarts automatically
            respawn=True, 
            respawn_delay=2.0
        ),

        # 2. GUI and Modbus controller
        Node(
            package="modbus_interface",
            executable="gui_app",
            name="gui_app",
            output="screen"
        ),
    ])