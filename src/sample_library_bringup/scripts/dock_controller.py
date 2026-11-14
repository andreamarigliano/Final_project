#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class DockController(Node):
    def __init__(self):
        super().__init__("dock_controller")
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            PoseStamped, "/dock_marker/goal_pose", self.on_goal, 1
        )
        self.goal = None
        self.last_received = 0.0
        self.last_stamp = None
        self.aligning = False
        self.recentering = False
        self.marker_bearing = None
        self.last_marker_received = 0.0
        self.create_subscription(
            PoseStamped, "/dock_marker/pose", self.on_marker, 1
        )

    def on_marker(self, msg):
        if msg.header.frame_id != "library_mobile/base_link":
            return
        p = msg.pose.position
        # La camera è 0.22 m davanti all'origine di base_link.
        camera_forward = p.x - 0.22
        if not math.isfinite(camera_forward) or not math.isfinite(p.y):
            return
        if camera_forward <= 0.0:
            return
        self.marker_bearing = math.atan2(p.y, camera_forward)
        self.last_marker_received = time.monotonic()

    def on_goal(self, msg):
        if msg.header.frame_id != "library_mobile/base_link":
            return

        p = msg.pose.position
        q = msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w)):
            return

        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return

        yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z**2)
        self.goal = (p.x, p.y, yaw)
        self.last_stamp = stamp
        self.last_received = time.monotonic()

    def run(self):
        deadline = time.monotonic() + 35.0
        next_log = 0.0

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if self.goal is None or self.marker_bearing is None:
                continue
            if (
                now - self.last_received > 0.40
                or now - self.last_marker_received > 0.40
            ):
                return "Arresto: posa del tag non aggiornata."
            if self.publisher.get_subscription_count() == 0:
                continue

            x, y, yaw = self.goal
            distance = math.hypot(x, y)
            bearing = math.atan2(y, x)

            # Mantieni l'allineamento finale finché l'errore resta piccolo.
            if distance <= 0.03:
                self.aligning = True
            elif distance > 0.05:
                self.aligning = False

            marker_angle = abs(self.marker_bearing)
            if marker_angle >= math.radians(20.0):
                self.recentering = True
            elif marker_angle <= math.radians(12.0):
                self.recentering = False

            command = Twist()
            if self.recentering:
                angular = self.marker_bearing
            elif self.aligning:
                if distance <= 0.03 and abs(yaw) <= math.radians(3.0):
                    return (
                        f"Docking completato | errore {distance:.3f} m | "
                        f"yaw {math.degrees(yaw):+.2f} deg"
                    )
                angular = yaw
            else:
                angular = 1.4 * bearing
                if abs(bearing) < math.radians(25.0):
                    command.linear.x = min(0.08, 0.6 * distance)

            command.angular.z = max(-0.20, min(0.20, angular))
            self.publisher.publish(command)

            if now >= next_log:
                next_log = now + 1.0
                phase = "Avvicinamento"
                if self.recentering:
                    phase = "Ricentraggio tag"
                elif self.aligning:
                    phase = "Allineamento"
                self.get_logger().info(
                    f"{phase} | x {x:+.3f} m | y {y:+.3f} m | "
                    f"yaw {math.degrees(yaw):+.2f} deg"
                )

        return "Arresto: tempo massimo raggiunto."



def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DockController()
    try:
        result = node.run()
        print(result, flush=True)
        return 0 if result.startswith("Docking completato |") else 1
    except KeyboardInterrupt:
        print("Prova interrotta.", flush=True)
        return 130
    finally:
        for _ in range(3):
            node.publisher.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
