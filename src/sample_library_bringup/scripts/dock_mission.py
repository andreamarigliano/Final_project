#!/usr/bin/env python3
import math
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions


def run_mission(node):
    logger = node.get_logger()
    navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    handle = None
    result_future = None
    controller = None

    try:
        if not navigator.wait_for_server(timeout_sec=15.0):
            logger.error("NavigateToPose non disponibile.")
            return 1

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = -0.30
        goal.pose.pose.position.y = 0.25
        half_yaw = math.radians(-10.0) / 2.0
        goal.pose.pose.orientation.z = math.sin(half_yaw)
        goal.pose.pose.orientation.w = math.cos(half_yaw)

        logger.info("Nav2: invio la posa di ingresso al docking.")
        response = navigator.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, response)
        handle = response.result()

        if not handle.accepted:
            logger.error("Nav2 ha rifiutato il goal.")
            return 1

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=90.0)
        if not result_future.done():
            logger.error("Nav2: tempo massimo raggiunto.")
            return 1
        if result_future.result().status != GoalStatus.STATUS_SUCCEEDED:
            logger.error("Nav2 non ha raggiunto la posa di ingresso.")
            return 1

        logger.info("Nav2 SUCCEEDED. Attendo una posa visiva aggiornata.")
        earliest_stamp = node.get_clock().now().nanoseconds
        marker_ready = False

        def on_visual_goal(msg):
            nonlocal marker_ready
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if (
                msg.header.frame_id == "library_mobile/base_link"
                and stamp > earliest_stamp
                and math.isfinite(msg.pose.position.x)
                and math.isfinite(msg.pose.position.y)
            ):
                marker_ready = True

        node.create_subscription(
            PoseStamped, "/dock_marker/goal_pose", on_visual_goal, 1
        )
        deadline = time.monotonic() + 8.0
        while not marker_ready and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        if not marker_ready:
            logger.error("Nessuna posa visiva aggiornata. Docking non avviato.")
            return 1

        logger.info("Tag acquisito. Avvio il controller di docking.")
        controller = subprocess.Popen(
            ["ros2", "run", "sample_library_bringup", "dock_controller.py"],
            start_new_session=True,
        )
        return controller.wait()

    finally:
        if handle is not None and handle.accepted and (
            result_future is None or not result_future.done()
        ):
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)

        if controller is not None and controller.poll() is None:
            # SIGINT permette al controller di pubblicare lo stop nel finally.
            try:
                controller.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
            controller.wait()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node(
        "dock_mission",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    try:
        return run_mission(node)
    except KeyboardInterrupt:
        node.get_logger().info("Missione interrotta.")
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
