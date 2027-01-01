"""큐브 1개 집기 실행. pick_scene.py와 isaac_moveit.launch.xml이 먼저 떠 있어야 한다."""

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
            DeclareLaunchArgument("trials", default_value="5"),
            DeclareLaunchArgument("controller", default_value="A", description="A, B, C, D"),
            DeclareLaunchArgument("pose_source", default_value="sim", description="sim 또는 camera"),
            DeclareLaunchArgument("disturbance", default_value="none", description="disturbance.hpp 참고"),
            DeclareLaunchArgument("push_distance", default_value="0.05", description="[m]"),
            DeclareLaunchArgument("push_direction", default_value="-1.0", description="[도] 음수면 90도씩 돌림"),
            DeclareLaunchArgument("slip_friction", default_value="0.02"),
            DeclareLaunchArgument("cube_x", default_value="0.45", description="[m]"),
            DeclareLaunchArgument("cube_y", default_value="0.0", description="[m]"),
            DeclareLaunchArgument("cube_yaw", default_value="0.0", description="[rad]"),
            DeclareLaunchArgument("csv", default_value="pick_cube.csv"),
            Node(
                package="pick_moveit",
                executable="pick_cube",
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
                        "trials": ParameterValue(LaunchConfiguration("trials"), value_type=int),
                        "controller": ParameterValue(
                            LaunchConfiguration("controller"), value_type=str
                        ),
                        "pose_source": LaunchConfiguration("pose_source"),
                        "disturbance": LaunchConfiguration("disturbance"),
                        "push_distance": ParameterValue(
                            LaunchConfiguration("push_distance"), value_type=float
                        ),
                        **{
                            name: ParameterValue(LaunchConfiguration(name), value_type=float)
                            for name in ("slip_friction", "push_direction", "cube_x", "cube_y", "cube_yaw")
                        },
                        "csv": LaunchConfiguration("csv"),
                    }
                ],
            ),
        ]
    )
