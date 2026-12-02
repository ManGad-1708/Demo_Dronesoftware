"""ros2 launch sar_bringup sar_stack.launch.py descriptor:=/path/airframes/drone_a.yaml  (built in WSL 2 / ROS 2 Jazzy; not yet run against PX4)"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("descriptor", default_value=""),
        ExecuteProcess(cmd=["MicroXRCEAgent", "udp4", "-p", "8888"], output="screen"),
        Node(package="flight_interface_px4", executable="sar_autonomy_node", output="screen",
             parameters=[{"descriptor": LaunchConfiguration("descriptor")}]),
    ])
