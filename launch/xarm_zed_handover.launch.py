# arm_handover/launch/xarm_zed_handover.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ===== Launch parameter =====
    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.225',
        description='IP address of xArm robot'
    )

    robot_ip = LaunchConfiguration('robot_ip')

    # ===== 机械臂 handover 节点（固定交接点版本） =====
    handover_node = Node(
        package='xarm_zed_handover',
        executable='handover_node',
        name='handover_node',
        output='screen',
        parameters=[{
            'robot_ip': robot_ip,   # 节点里 declare_parameter('robot_ip', ...) 用
        }]
    )

    # 返回 LaunchDescription
    return LaunchDescription([
        robot_ip_arg,
        handover_node,
    ])

