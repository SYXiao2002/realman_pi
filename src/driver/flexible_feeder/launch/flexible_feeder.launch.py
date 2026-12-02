import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("flexible_feeder"))
    config_root = Path(os.environ.get("REALMAN_CONFIG_ROOT", share / "config"))
    log_root = Path(os.environ.get("REALMAN_LOG_ROOT", Path.cwd() / "logs"))
    log_dir = log_root / datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir.mkdir(parents=True, exist_ok=True)
    return LaunchDescription([
        SetEnvironmentVariable("ROS_LOG_DIR", str(log_dir)),
        SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"),
        DeclareLaunchArgument("config_file", default_value=str(config_root / "ros" / "flexible_feeder.yaml")),
        Node(package="flexible_feeder", executable="flexible_feeder_node", name="flexible_feeder",
             output="screen", parameters=[LaunchConfiguration("config_file")]),
    ])
