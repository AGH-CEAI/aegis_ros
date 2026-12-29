from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

GOAL = {"goal_x": "0.47", "goal_y": "0.0", "goal_yaw_deg": "0.0"}


def generate_launch_description() -> LaunchDescription:
    rviz_config = (
        Path(get_package_share_directory("aegis_utils"))
        / "rviz"
        / "tee_goal_hologram.rviz"
    )
    return LaunchDescription(
        [
            *(
                DeclareLaunchArgument(
                    name,
                    default_value=value,
                    description="Goal of the T in base_link ([m], [deg]).",
                )
                for name, value in GOAL.items()
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="Start RViz."
            ),
            Node(
                package="aegis_utils",
                executable="tee_goal_hologram",
                output="screen",
                parameters=[
                    {
                        name: ParameterValue(
                            LaunchConfiguration(name), value_type=float
                        )
                        for name in GOAL
                    }
                ],
            ),
            Node(
                condition=IfCondition(LaunchConfiguration("rviz")),
                package="rviz2",
                executable="rviz2",
                name="rviz2_tee_goal",
                arguments=["-d", str(rviz_config)],
            ),
        ]
    )
