"""The ROS stack's simulator on the MuJoCo plant (spec 3, design 5.1): the plant bridge on one cell and the
description launch (robot_state_publisher, the static map -> odom transform), as Unity Play and simulation.launch.py
gave them. One run per launch.

  ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py cell:=v2_open_yard_nav run_dir:=/tmp/run \
      [seed:=1] [real_time_factor:=1.0] [arm_control:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("cell", description="a scenarios_site_v2.yaml cell"),
        DeclareLaunchArgument("run_dir", description="where the bridge writes plant_truth.json"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        DeclareLaunchArgument("arm_control", default_value="false"),
    ]
    bridge = Node(
        package="mobile_manipulator_plant_ros", executable="plant_bridge", name="plant_bridge", output="screen",
        parameters=[{
            "cell": LaunchConfiguration("cell"),
            "run_dir": LaunchConfiguration("run_dir"),
            "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
            "real_time_factor": ParameterValue(LaunchConfiguration("real_time_factor"), value_type=float),
            "arm_control": ParameterValue(LaunchConfiguration("arm_control"), value_type=bool),
        }])
    description = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare("mobile_manipulator_description"), "launch", "simulation.launch.py"])))
    # the arm's description topic and spawners; the bridge hosts the controller manager (design 5.2)
    arm_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("mobile_manipulator_control"), "launch", "arm_control.launch.py"])),
        launch_arguments={"plant_hardware": "true"}.items(), condition=IfCondition(LaunchConfiguration("arm_control")))
    return LaunchDescription(arguments + [bridge, description, arm_control])
