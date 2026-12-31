"""모든 노드를 한 번에 실행: ros2 launch self_drive self_drive.launch.py

AR 태그까지 쓰려면 뒤에 use_tags:=true, 창 없이 실행하려면 gui:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    tags, gui = LaunchConfiguration("use_tags"), LaunchConfiguration("gui")

    def node(name, **more):
        return Node(package="self_drive", executable=name, name=name, output="screen", emulate_tty=True, **more)

    return LaunchDescription([
        DeclareLaunchArgument("use_tags", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("camera", default_value="0"),
        node("camera_node", parameters=[{"device_id": ParameterValue(LaunchConfiguration("camera"), value_type=int)}]),
        node("lane_node"),
        node("sign_node"),
        node("tag_node", condition=IfCondition(tags)),       # 지금은 꺼 둠
        node("imu_node"),
        node("motor_node", respawn=True, respawn_delay=0.3),  # 죽어도 다시 켜져 바퀴를 세움
        node("odom_node"),
        node("mission_node", parameters=[{"use_tags": ParameterValue(tags, value_type=bool)}]),
        node("llm_node"),
        node("gui_node", parameters=[{"open_window": ParameterValue(gui, value_type=bool)}]),
    ])
