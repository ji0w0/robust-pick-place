"""motion_check 실행. Isaac Sim(Play)과 isaac_moveit.launch.xml이 먼저 떠 있어야 한다."""

from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # move_group과 같은 로봇 모델을 써야 TCP 계산이 어긋나지 않는다.
    urdf = Path(get_package_share_directory("isaac_moveit"), "config", "panda_isaac.urdf.xacro")
    srdf = Path(
        get_package_share_directory("moveit_resources_panda_moveit_config"), "config", "panda.srdf"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("planner", default_value="ptp", description="ptp 또는 ompl"),
            DeclareLaunchArgument("velocity_scale", default_value="0.3"),
            DeclareLaunchArgument("csv", default_value="motion_check.csv"),
            Node(
                package="pick_moveit",
                executable="motion_check",
                output="screen",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            xacro.process_file(str(urdf)).toxml(), value_type=str
                        ),
                        "robot_description_semantic": ParameterValue(
                            srdf.read_text(), value_type=str
                        ),
                        "use_sim_time": True,
                        "planner": LaunchConfiguration("planner"),
                        "velocity_scale": ParameterValue(
                            LaunchConfiguration("velocity_scale"), value_type=float
                        ),
                        "csv": LaunchConfiguration("csv"),
                    }
                ],
            ),
        ]
    )
