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
        size = sample.findtext("link/collision/geometry/box/size")
        self.top_z = scene_geometry()[2][2] + float(size.split()[2])
        self.camera = sdf_pose(camera)
        self.info = None
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(PointStamped, "/grasp_camera/sample_top", 10)
        self.pose_publisher = self.create_publisher(PoseStamped, "/grasp_camera/sample_pose", 10)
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
        mask = cv2.inRange(hsv, (140, 100, 60), (179, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = [c for c in contours if 200 <= cv2.contourArea(c) <= 4500]
        if len(candidates) != 1:
            return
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
        if lengths.max() <= 0 or lengths.min() / lengths.max() > .8:
            return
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
