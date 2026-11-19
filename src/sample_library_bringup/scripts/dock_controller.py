#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions


class DockController(Node):
    def __init__(self):
        super().__init__(
            "dock_controller", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.pre_dock_standoff = self.declare_parameter("pre_dock_standoff", 0.0).value
        if not 0 <= self.pre_dock_standoff <= 0.10:
            raise ValueError("Distanza aggiuntiva di pre-docking fuori intervallo")
        self.position_tolerance = self.declare_parameter("position_tolerance", 0.03).value
        self.yaw_tolerance = math.radians(self.declare_parameter("yaw_tolerance_deg", 3.0).value)
        if not (0 < self.position_tolerance <= 0.05 and 0 < self.yaw_tolerance <= math.radians(5)):
            raise ValueError("Tolleranze di docking fuori intervallo")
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
        started = time.monotonic()
        sim_start = None
        next_log = 0.0
        stable_since = None
        waiting_for_vision = False

        while rclpy.ok() and time.monotonic() - started < 180.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if self.goal is None or self.marker_bearing is None:
                if now - started >= 35.0:
                    return "Arresto: tempo massimo raggiunto senza pose visive."
                continue
            sim_now = self.get_clock().now().nanoseconds
            if sim_now == 0:
                self.publisher.publish(Twist())
                continue
            if sim_start is None:
                sim_start = sim_now
            elif sim_now < sim_start or sim_now - sim_start >= 45_000_000_000:
                return "Arresto: clock simulato azzerato o limite di 45 s simulati raggiunto."

            goal_age = now - self.last_received
            marker_age = now - self.last_marker_received
            if goal_age > 0.40 or marker_age > 0.40:
                stable_since = None
                self.publisher.publish(Twist())
                if not waiting_for_vision:
                    waiting_for_vision = True
                    self.get_logger().warn("Visione interrotta: mobile fermo, attendo nuove pose.")
                if max(goal_age, marker_age) > 6.0:
                    return (
                        "Arresto: posa visiva non aggiornata | "
                        f"goal {goal_age:.2f} s | tag {marker_age:.2f} s"
                    )
                continue
            if waiting_for_vision:
                waiting_for_vision = False
                self.get_logger().info("Nuove pose visive ricevute: riprendo il docking.")
            if self.publisher.get_subscription_count() == 0:
                continue

            x, y, yaw = self.goal
            x -= self.pre_dock_standoff * math.cos(yaw)
            y -= self.pre_dock_standoff * math.sin(yaw)
            distance = math.hypot(x, y)
            if distance > self.position_tolerance or abs(yaw) > self.yaw_tolerance:
                stable_since = None
            bearing = math.atan2(y, x)

            # Termina la correzione angolare prima di recuperare la posizione.
            if distance <= self.position_tolerance:
                self.aligning = True
            elif distance > self.position_tolerance + 0.02 or abs(yaw) <= self.yaw_tolerance:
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
                if distance <= self.position_tolerance and abs(yaw) <= self.yaw_tolerance:
                    self.publisher.publish(Twist())
                    if stable_since is None:
                        stable_since = now
                        self.get_logger().info(
                            f"Verifica stabilità: fermo entro {100*self.position_tolerance:g} cm e {math.degrees(self.yaw_tolerance):g}°."
                        )
                    if now - stable_since >= 1.0:
                        return (
                            f"Docking completato | errore {distance:.3f} m | "
                            f"yaw {math.degrees(yaw):+.2f} deg | "
                            "stabile per 1.0 s"
                        )
                    continue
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

        return "Arresto: limite complessivo di 180 s reali raggiunto."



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
