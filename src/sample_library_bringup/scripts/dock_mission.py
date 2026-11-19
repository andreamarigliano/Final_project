#!/usr/bin/env python3
import argparse
import math
import signal
import subprocess
import time

import rclpy
from arm_approach import DOCK_CORRECTION_REQUIRED
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions


def run_mission(node, *, collaborate=True, grasp_approach=False, pick=False):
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
        goal.pose.pose.position.y = 0.10
        half_yaw = 0.0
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
        dock_command = ["ros2", "run", "sample_library_bringup", "dock_controller.py"]
        if collaborate:
            logger.info("Il mobile si ferma alla posa preliminare, 9 cm prima della posa di presa.")
            dock_command += ["--ros-args", "-p", "pre_dock_standoff:=0.09"]
        controller = subprocess.Popen(dock_command, start_new_session=True)
        dock_result = controller.wait()
        if dock_result != 0 or not collaborate:
            return dock_result

        logger.info("Il mobile ha confermato lo stop. Il braccio valuta la posa preliminare.")
        approach_command = [
            "ros2", "run", "sample_library_bringup", "arm_approach.py", "--sample", "--execute",
        ]
        if pick:
            approach_command.append("--pick")
        elif grasp_approach:
            approach_command.append("--grasp-approach")
        controller = subprocess.Popen(approach_command, start_new_session=True)
        arm_result = controller.wait()
        if arm_result != DOCK_CORRECTION_REQUIRED:
            return arm_result

        logger.info("Il braccio ha chiesto una correzione. Avvio il docking locale di precisione.")
        controller = subprocess.Popen(
            ["ros2", "run", "sample_library_bringup", "dock_controller.py",
             "--ros-args", "-p", "position_tolerance:=0.025", "-p", "yaw_tolerance_deg:=2.5"],
            start_new_session=True,
        )
        dock_result = controller.wait()
        if dock_result != 0:
            return dock_result

        logger.info("Mobile fermo dopo la correzione. Il braccio misura nuovamente il campione.")
        controller = subprocess.Popen(approach_command, start_new_session=True)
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
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dock-only", action="store_true", help="Esegui solo navigazione e docking")
    mode.add_argument("--collaborate", action="store_true", help="Missione collaborativa (modalità predefinita)")
    mode.add_argument("--demo-correction", action="store_true", help=argparse.SUPPRESS)
    arm_mode = parser.add_mutually_exclusive_group()
    arm_mode.add_argument("--pick", action="store_true", help="Prendi il campione e verifica il sollevamento")
    arm_mode.add_argument("--grasp-approach", action="store_true", help="Scendi alla quota di presa con ganasce aperte")
    args, ros_args = parser.parse_known_args()
    if (args.grasp_approach or args.pick) and args.dock_only:
        parser.error("--grasp-approach e --pick richiedono la missione con il braccio")
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node(
        "dock_mission",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    try:
        return run_mission(
            node, collaborate=not args.dock_only,
            grasp_approach=args.grasp_approach, pick=args.pick,
        )
    except KeyboardInterrupt:
        node.get_logger().info("Missione interrotta.")
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
