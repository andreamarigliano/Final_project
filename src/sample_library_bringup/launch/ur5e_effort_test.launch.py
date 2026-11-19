import subprocess
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = Path(
        get_package_share_directory("sample_library_description")
    )
    bringup_share = Path(
        get_package_share_directory("sample_library_bringup")
    )
    simulation_share = Path(
        get_package_share_directory("ros_gz_sim")
    )

    controllers = bringup_share / "config/ur5e_effort_controllers.yaml"
    generator = description_share / "scripts/ur5e_effort_description.py"

    with tempfile.TemporaryDirectory(prefix="library_ur5e_") as directory:
        output = Path(directory) / "robot.urdf"
        subprocess.run(
            [
                sys.executable,
                str(generator),
                "--controllers", str(controllers),
                "--output", str(output),
            ],
            check=True,
        )
        robot_description = output.read_text()
        Path("/tmp/library_ur5e_effort.urdf").write_text(robot_description, encoding="utf-8")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(simulation_share / "launch/gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-r -v 3 empty.sdf"}.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "robot_description": ParameterValue(
                    robot_description, value_type=str
                ),
            }
        ],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", "empty",
            "-name", "library_ur5e",
            "-topic", "/robot_description",
            "-allow_renaming", "false",
        ],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ur5e_clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
    )

    joint_states = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
    )

    effort_controller = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "arm_effort_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
    )

    return LaunchDescription([
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=[joint_states],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_states,
                on_exit=[effort_controller],
            )
        ),
        gazebo,
        state_publisher,
        clock_bridge,
        spawn,
    ])
