import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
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

    controllers = bringup_share / "config/ur5e_scene_controllers.yaml"
    generator = description_share / "scripts/ur5e_effort_description.py"

    with tempfile.TemporaryDirectory(prefix="library_arm_scene_") as directory:
        output = Path(directory) / "robot.urdf"
        subprocess.run(
            [
                sys.executable,
                str(generator),
                "--controllers", str(controllers),
                "--output", str(output),
                "--gripper",
            ],
            check=True,
        )
        robot_description = output.read_text()

    # The controller reads the same model used by Gazebo.
    Path("/tmp/library_ur5e_effort.urdf").write_text(
        robot_description, encoding="utf-8"
    )

    robot = ET.fromstring(robot_description)
    children = {
        joint.find("child").get("link")
        for joint in robot.findall("joint")
    }
    roots = [
        link.get("name")
        for link in robot.findall("link")
        if link.get("name") not in children
    ]
    if len(roots) != 1:
        raise RuntimeError(f"Unexpected URDF roots: {roots}")
    root_frame = roots[0]
    if root_frame == "map":
        raise RuntimeError("The arm root frame must differ from map.")

    # Arm mounting pose in the Gazebo world and map coordinates.
    x, y, z = "0.95", "0.65", "0.45"
    yaw = "-1.57079632679"

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "robot_description": ParameterValue(
                robot_description, value_type=str
            ),
        }],
    )

    mount_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="ur5e_mount_tf",
        output="screen",
        arguments=[
            "--x", x, "--y", y, "--z", z,
            "--roll", "0", "--pitch", "0", "--yaw", yaw,
            "--frame-id", "map",
            "--child-frame-id", root_frame,
        ],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", "sample_library",
            "-name", "library_ur5e",
            "-topic", "/robot_description",
            "-allow_renaming", "false",
            "-x", x, "-y", y, "-z", z,
            "-Y", yaw,
        ],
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

    gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "sample_gripper_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
    )

    # Start waiting for the effort interfaces while Gazebo creates the arm.
    # Activate the remaining controllers after the arm is held in place.
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(
            target_action=effort_controller,
            on_exit=lambda event, context: [joint_states] if event.returncode == 0 else [],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_states,
            on_exit=lambda event, context: [gripper_controller] if event.returncode == 0 else [],
        )),
        state_publisher,
        mount_tf,
        spawn,
        effort_controller,
    ])
