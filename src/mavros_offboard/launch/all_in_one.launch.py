from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    ld = LaunchDescription()

    # 1. 启动 MAVROS (飞控连接)
    mavros = Node(
        package="mavros",
        executable="mavros_node",
        output="screen",
        parameters=[{
            "fcu_url": "/dev/ttyACM0:115200",
            "gcs_url": "",
        }]
    )

    # 2. 启动 Livox 雷达
    livox = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("livox_ros_driver2"),
            "msg_MID360_launch.py"
        )
    )

    # 3. 启动 FAST-LIO2
    fastlio2 = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("fastlio2"),
            "lio_launch.py"
        )
    )

    # 4. 启动 PGO
    pgo = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("pgo"),
            "pgo_launch.py"
        )
    )

    # 5. 启动 odom2px4 位姿发送
    odom2px4 = Node(
        package="odom2px4_cpp",
        executable="odom2px4_node",
        output="screen"
    )

    # 6. 启动 自动起飞控制节点
    offboard = Node(
        package="mavros_offboard",
        executable="mavros_offboard_node",
        output="screen"
    )

    ld.add_action(mavros)
    ld.add_action(livox)
    ld.add_action(fastlio2)
    ld.add_action(pgo)
    ld.add_action(odom2px4)
    ld.add_action(offboard)

    return ld

