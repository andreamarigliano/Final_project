#!/usr/bin/env python3
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class DockMarkerPose(Node):
    def __init__(self):
        super().__init__("dock_marker_pose")
        aruco = cv2.aruco
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
        self.params = (
            aruco.DetectorParameters()
            if hasattr(aruco, "DetectorParameters")
            else aruco.DetectorParameters_create()
        )
        self.params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.params.cornerRefinementWinSize = 3
        self.params.cornerRefinementMaxIterations = 50
        self.params.cornerRefinementMinAccuracy = 0.01
        self.detector = (
            aruco.ArucoDetector(self.dictionary, self.params)
            if hasattr(aruco, "ArucoDetector") else None
        )

        half = 0.24 / 2.0
        self.marker_points = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float64)

        # Assi ottici (destra, basso, avanti) -> assi della base.
        self.base_from_optical = np.array([
            [ 0.0,  0.0, 1.0],
            [-1.0,  0.0, 0.0],
            [ 0.0, -1.0, 0.0],
        ])
        self.camera_in_base = np.array([0.22, 0.0, 0.18])
        self.standoff = 0.60
        self.bridge = CvBridge()
        self.camera_info = None

        self.pose_pub = self.create_publisher(PoseStamped, "/dock_marker/pose", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/dock_marker/goal_pose", 10)
        self.create_subscription(
            CameraInfo, "/dock_camera/camera_info",
            self.on_camera_info, qos_profile_sensor_data,
        )
        self.create_subscription(
            Image, "/dock_camera/image_raw", self.on_image, qos_profile_sensor_data,
        )
        self.get_logger().info("Cerco Original ArUco ID 7.")

    def on_camera_info(self, msg):
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.camera_info = msg

    def on_image(self, msg):
        info = self.camera_info
        if info is None or (info.width, info.height) != (msg.width, msg.height):
            return

        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        if self.detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.params
            )
        else:
            corners, ids, _ = self.detector.detectMarkers(gray)

        if ids is None:
            return
        matches = np.flatnonzero(ids.ravel() == 7)
        if matches.size == 0:
            return

        image_points = corners[int(matches[0])].reshape(4, 2).astype(np.float64)
        camera_matrix = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64) if len(info.d) else None
        ok, rotation, translation = cv2.solvePnP(
            self.marker_points, image_points, camera_matrix, distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not ok or not np.isfinite(rotation).all() or not np.isfinite(translation).all():
            return
        if translation[2, 0] <= 0.0:
            return

        marker_in_optical, _ = cv2.Rodrigues(rotation)
        marker_in_base = self.base_from_optical @ marker_in_optical
        position = self.camera_in_base + self.base_from_optical @ translation.ravel()

        rotation_vector, _ = cv2.Rodrigues(marker_in_base)
        axis_angle = rotation_vector.ravel()
        angle = float(np.linalg.norm(axis_angle))
        scale = 0.5 if angle < 1e-9 else math.sin(angle / 2.0) / angle

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = "library_mobile/base_link"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, position)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z = map(
            float, scale * axis_angle
        )
        pose.pose.orientation.w = math.cos(angle / 2.0)
        self.pose_pub.publish(pose)

        # Il muso punta verso il banco, in direzione opposta alla normale del tag.
        heading = -marker_in_base[:2, 2]
        if np.linalg.norm(heading) < 1e-6:
            return
        yaw = math.atan2(heading[1], heading[0])

        goal = PoseStamped()
        goal.header = pose.header
        goal.pose.position.x = float(position[0] - self.standoff * math.cos(yaw))
        goal.pose.position.y = float(position[1] - self.standoff * math.sin(yaw))
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(goal)


def main():
    rclpy.init()
    node = DockMarkerPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
