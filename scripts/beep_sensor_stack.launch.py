"""Pi ROS Foxy: launch MS200 and static robot geometry, never a motor SDK node."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory  # pyright: ignore[reportMissingImports]
from launch import LaunchDescription  # pyright: ignore[reportMissingImports]
from launch.actions import IncludeLaunchDescription  # pyright: ignore[reportMissingImports]
from launch.launch_description_sources import PythonLaunchDescriptionSource  # pyright: ignore[reportMissingImports]
from launch_ros.actions import Node  # pyright: ignore[reportMissingImports]
import xacro  # pyright: ignore[reportMissingImports]


def generate_launch_description():
    lidar = Path(get_package_share_directory('oradar_lidar')) / 'launch' / 'ms200_scan.launch.py'
    model = Path(get_package_share_directory('xgo_description')) / 'urdf' / 'xgo_rviz.xacro'
    # The vendor MS200 launch also owns base_link -> laser_frame. Reuse its
    # serial parameters and geometry exactly; don't start a second publisher.
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(lidar))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', parameters=[{'robot_description': xacro.process_file(str(model)).toxml()}]),
    ])
