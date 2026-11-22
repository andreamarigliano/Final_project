#!/usr/bin/env python3
"""Generate the official UR5e description with effort command interfaces."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory


JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

HOME_INITIAL_POSITIONS = {
    "shoulder_pan_joint": "0.0",
    "shoulder_lift_joint": "-1.57079632679",
    "elbow_joint": "1.57079632679",
    "wrist_1_joint": "-1.57079632679",
    "wrist_2_joint": "-1.57079632679",
    "wrist_3_joint": "0.0",
}


def add_gripper_box(link, name, xyz, size):
    for kind in ("visual", "collision"):
        part = ET.SubElement(link, kind, name=name)
        ET.SubElement(part, "origin", xyz=xyz)
        ET.SubElement(ET.SubElement(part, "geometry"), "box", size=size)
        if kind == "visual":
            material = ET.SubElement(part, "material", name="gripper_aluminium")
            ET.SubElement(material, "color", rgba="0.72 0.8 0.88 1")


def add_open_gripper(root):
    gripper = ET.SubElement(root, "link", name="sample_gripper")
    inertial = ET.SubElement(gripper, "inertial")
    ET.SubElement(inertial, "origin", xyz="0 0 0.02")
    ET.SubElement(inertial, "mass", value="0.037")
    ET.SubElement(
        inertial, "inertia", ixx="0.00005", ixy="0", ixz="0",
        iyy="0.00002", iyz="0", izz="0.00004",
    )
    add_gripper_box(gripper, "palm", "0 0 0.007", "0.034 0.092 0.014")

    control = root.find("ros2_control")
    for side, offset, direction in (("left", "0.038", "-1"), ("right", "-0.038", "1")):
        name = f"sample_{side}_jaw"
        jaw = ET.SubElement(root, "link", name=name)
        inertia = ET.SubElement(jaw, "inertial")
        ET.SubElement(inertia, "mass", value="0.004")
        ET.SubElement(
            inertia, "inertia", ixx="0.00000123", ixy="0", ixz="0",
            iyy="0.00000185", iyz="0", izz="0.00000068",
        )
        add_gripper_box(jaw, f"{side}_jaw", "0 0 0", "0.044 0.010 0.060")

        joint = ET.SubElement(root, "joint", name=f"{name}_joint", type="prismatic")
        ET.SubElement(joint, "parent", link="sample_gripper")
        ET.SubElement(joint, "child", link=name)
        ET.SubElement(joint, "origin", xyz=f"0 {offset} 0.040")
        ET.SubElement(joint, "axis", xyz=f"0 {direction} 0")
        ET.SubElement(joint, "limit", lower="0", upper="0.022", effort="8", velocity="0.025")
        interface = ET.SubElement(control, "joint", name=f"{name}_joint")
        ET.SubElement(interface, "command_interface", name="effort")
        position = ET.SubElement(interface, "state_interface", name="position")
        ET.SubElement(position, "param", name="initial_value").text = "0"
        ET.SubElement(interface, "state_interface", name="velocity")

    mount = ET.SubElement(root, "joint", name="sample_gripper_mount", type="fixed")
    ET.SubElement(mount, "parent", link="tool0")
    ET.SubElement(mount, "child", link="sample_gripper")


def generate_description(controllers_file, *, gripper=False):
    description_share = Path(
        get_package_share_directory("ur_description")
    )

    document = xacro.process_file(
        str(description_share / "urdf" / "ur.urdf.xacro"),
        mappings={
            "name": "ur",
            "ur_type": "ur5e",
            "prefix": "",
            "sim_ignition": "true",
            "simulation_controllers": str(controllers_file),
        },
    )

    root = ET.fromstring(document.toxml())

    # Resolve the Ignition control plugin.
    from ament_index_python.packages import get_package_prefix
    plugin_prefix = Path(get_package_prefix("ign_ros2_control"))

    for plugin in root.findall(".//gazebo/plugin"):
        filename = plugin.get("filename", "")
        if "ros2_control" not in filename:
            continue
        candidate = plugin_prefix / "lib" / Path(filename).name
        if not candidate.is_file():
            matches = list(
                (plugin_prefix / "lib").rglob(Path(filename).name)
            )
            if not matches:
                raise RuntimeError(
                    f"Simulator control plugin not found: {filename}"
                )
            candidate = matches[0]
        plugin.set("filename", str(candidate))

    modified = set()

    for control in root.findall("ros2_control"):
        for joint in control.findall("joint"):
            name = joint.get("name")
            if name not in JOINTS:
                continue

            for interface in list(joint.findall("command_interface")):
                joint.remove(interface)

            ET.SubElement(joint, "command_interface", name="effort")

            pos_interface = None
            for state in joint.findall("state_interface"):
                if state.get("name") == "position":
                    pos_interface = state
                    break
            if pos_interface is None:
                pos_interface = ET.SubElement(joint, "state_interface", name="position")
            param = pos_interface.find("param[@name='initial_value']")
            if param is None:
                param = ET.SubElement(pos_interface, "param", name="initial_value")
            param.text = HOME_INITIAL_POSITIONS.get(name, "0.0")

            modified.add(name)

    if modified != set(JOINTS):
        missing = sorted(set(JOINTS) - modified)
        raise RuntimeError(f"Missing ros2_control joints: {missing}")

    for joint_name, pos in HOME_INITIAL_POSITIONS.items():
        gz = ET.SubElement(root, "gazebo", reference=joint_name)
        ET.SubElement(gz, "initial_position").text = pos

    if gripper:
        add_open_gripper(root)

    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controllers", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--gripper", action="store_true", help="Mount the open sample gripper")
    args = parser.parse_args()

    controllers = Path(args.controllers).resolve()
    if not controllers.is_file():
        parser.error(f"Controller configuration not found: {controllers}")

    description = generate_description(controllers, gripper=args.gripper)
    output = Path(args.output).resolve()
    output.write_text(description + "\n", encoding="utf-8")

    print(f"Description generated: {output}")
    root = ET.fromstring(description)

    for joint in root.findall("./ros2_control/joint"):
        if joint.get("name") in JOINTS:
            commands = [
                item.get("name")
                for item in joint.findall("command_interface")
            ]
            print(f'{joint.get("name")}: {", ".join(commands)}')


if __name__ == "__main__":
    main()
