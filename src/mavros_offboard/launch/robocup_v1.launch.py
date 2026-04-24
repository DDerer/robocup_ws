from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="mavros_offboard",
            executable="robocup_v1",
            name="mavros_offboard_node",
            output="screen",
            parameters=[
                {"param1": 2},   # 你想传的参数1
                {"param2": 3},   # 你想传的参数1
                {"param3": 2}    # 你想传的参数2
            ]
        )
    ])
