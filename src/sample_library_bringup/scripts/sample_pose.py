#!/usr/bin/env python3
"""Estimate the magenta sample's top center from the fixed overhead camera."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from check_tray_target import rotation, scene_geometry, sdf_pose


class SamplePose(Node):
    def __init__(self):
        super().__init__("sample_pose")
        world_file = self.declare_parameter("world_file", "").value
        world = ET.parse(Path(world_file)).getroot().find("world")
        camera = world.find("model[@name='grasp_camera']")
        sample = world.find("model[@name='library_sample']")
        if sample is None:
            sample = world.find("model[@name='library_sample_b']")
        size = sample.findtext("link/collision/geometry/box/size") if sample is not None else "0.06 0.04 0.04"
        self.top_z = scene_geometry()[2][2] + float(size.split()[2])
        self.camera = sdf_pose(camera)
        self.info = None
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(PointStamped, "/grasp_camera/sample_top", 10)
        self.pose_publisher = self.create_publisher(PoseStamped, "/grasp_camera/sample_pose", 10)
        self.type_publisher = self.create_publisher(String, "/grasp_camera/sample_type", 10)
        self.create_subscription(
            CameraInfo, "/grasp_camera/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/grasp_camera/image_raw", self.on_image, qos_profile_sensor_data
        )

    def on_info(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            self.info = msg

    def on_image(self, msg):
        info = self.info
        if info is None or (info.width, info.height) != (msg.width, msg.height):
            return

        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask_m = cv2.inRange(hsv, (140, 80, 50), (179, 255, 255))
        mask_y = cv2.inRange(hsv, (18, 70, 70), (42, 255, 255))
        mask_c = cv2.inRange(hsv, (75, 40, 50), (105, 255, 255))
        contours_m, _ = cv2.findContours(mask_m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_y, _ = cv2.findContours(mask_y, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_c, _ = cv2.findContours(mask_c, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        def valid_block(c):
            area = cv2.contourArea(c)
            if not (200 <= area <= 4000):
                return False
            rect = cv2.minAreaRect(c)
            rw, rh = rect[1]
            if rw == 0 or rh == 0:
                return False
            side_max = max(rw, rh)
            side_min = min(rw, rh)
            # The sample block is ~48x32 px. Tray rims are much longer (>120 px) or very thin (<10 px).
            if side_max > 90 or side_min < 12:
                return False
            # Rotated rectangle solidity (extent)
            if (area / (rw * rh)) < 0.55:
                return False
            m = cv2.moments(c)
            if m["m00"] == 0:
                return False
            cx = m["m10"] / m["m00"]
            cy = m["m01"] / m["m00"]
            # The sample block is anywhere on the tray floor (Y in 40..440, X in 150..490)
            return 150 <= cx <= 490 and 40 <= cy <= 440

        candidates_m = [c for c in contours_m if valid_block(c)]
        candidates_y = [c for c in contours_y if valid_block(c)]
        candidates_c = [c for c in contours_c if valid_block(c)]

        candidates_other = candidates_y if len(candidates_y) >= 1 else candidates_c
        other_type = "yellow" if len(candidates_y) >= 1 else "cyan"

        if len(candidates_m) >= 1 and len(candidates_other) == 0:
            sample_type = "magenta"
            candidates = [max(candidates_m, key=cv2.contourArea)]
        elif len(candidates_other) >= 1 and len(candidates_m) == 0:
            sample_type = other_type
            candidates = [max(candidates_other, key=cv2.contourArea)]
        elif len(candidates_m) >= 1 and len(candidates_other) >= 1:
            best_m = max(candidates_m, key=cv2.contourArea)
            best_o = max(candidates_other, key=cv2.contourArea)
            if cv2.contourArea(best_m) >= cv2.contourArea(best_o):
                sample_type = "magenta"
                candidates = [best_m]
            else:
                sample_type = other_type
                candidates = [best_o]
        else:
            return

        type_msg = String()
        type_msg.data = sample_type
        self.type_publisher.publish(type_msg)

        moments = cv2.moments(candidates[0])
        pixel = np.array([[[moments["m10"] / moments["m00"],
                            moments["m01"] / moments["m00"]]]])
        x, y = cv2.undistortPoints(
            pixel, np.asarray(info.k).reshape(3, 3), np.asarray(info.d) if info.d else None
        )[0, 0]

        # Gazebo camera axes are forward/left/up. Optical axes are right/down/forward.
        ray = self.camera[:3, :3] @ np.array([1.0, -x, -y])
        origin = self.camera[:3, 3]
        if ray[2] >= -1e-6:
            return
        point_map = origin + ((self.top_z - origin[2]) / ray[2]) * ray

        try:
            transform = self.tf.lookup_transform("base_link", "map", Time()).transform
        except TransformException:
            return
        translation = transform.translation
        point = rotation(transform.rotation) @ point_map
        point += [translation.x, translation.y, translation.z]
        target = PointStamped()
        target.header.stamp = msg.header.stamp
        target.header.frame_id = "base_link"
        target.point.x, target.point.y, target.point.z = map(float, point)
        self.publisher.publish(target)

        # Project the contour on the same horizontal plane before fitting its long axis.
        pixels = cv2.undistortPoints(
            candidates[0].astype(np.float64), np.asarray(info.k).reshape(3, 3),
            np.asarray(info.d) if info.d else None,
        ).reshape(-1, 2)
        optical_rays = np.column_stack((np.ones(len(pixels)), -pixels))
        rays = optical_rays @ self.camera[:3, :3].T
        if np.any(rays[:, 2] >= -1e-6):
            return
        contour_map = origin + rays * ((self.top_z - origin[2]) / rays[:, 2])[:, None]
        contour_base = contour_map @ rotation(transform.rotation).T
        corners = cv2.boxPoints(cv2.minAreaRect(contour_base[:, :2].astype(np.float32)))
        edges = np.roll(corners, -1, axis=0) - corners
        lengths = np.linalg.norm(edges, axis=1)
        if lengths.max() <= 0:
            return
        if lengths.min() / lengths.max() > 0.85:
            # Symmetrical or near-square contour: default yaw aligned with robot tray
            yaw = 0.0
        else:
            axis = edges[np.argmax(lengths)]
            yaw = (math.atan2(axis[1], axis[0]) + math.pi / 2) % math.pi - math.pi / 2
        pose = PoseStamped()
        pose.header = target.header
        pose.pose.position = target.point
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self.pose_publisher.publish(pose)


def main():
    rclpy.init()
    node = SamplePose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
