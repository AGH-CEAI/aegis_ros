from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    rviz_config = (
        Path(get_package_share_directory("aegis_utils"))
        / "rviz"
        / "target_box_hologram.rviz"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "seed", default_value="0", description="First target pose."
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="Start RViz."
            ),
            Node(
                package="aegis_utils",
                executable="target_box_hologram",
                output="screen",
                parameters=[
                    {
                        "seed": ParameterValue(
                            LaunchConfiguration("seed"), value_type=int
                        )
                    }
                ],
            ),
            Node(
                condition=IfCondition(LaunchConfiguration("rviz")),
                package="rviz2",
                executable="rviz2",
                name="rviz2_target_box",
                arguments=["-d", str(rviz_config)],
            ),
        ]
    )
