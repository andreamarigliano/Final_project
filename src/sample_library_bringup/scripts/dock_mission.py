#!/usr/bin/env python3
import argparse
import math
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from arm_approach import DOCK_CORRECTION_REQUIRED, sample_position_in_gazebo
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions


def run_mission(node, *, collaborate=True, grasp_approach=False, pick=False, deposit=False, resume_docked=False, reload_sample_name="library_sample_b"):
    logger = node.get_logger()
    navigator = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    controller = None

    try:
        if not resume_docked:
            if navigate_to(node, navigator, -.30, .10, 0., "ingresso al docking") != 0:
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

        else:
            logger.info("Riprendo con mobile già fermo: verifica della posa e correzione se necessaria.")

        logger.info("Il mobile ha confermato lo stop. Il braccio valuta la posa preliminare.")
        approach_command = [
            "ros2", "run", "sample_library_bringup", "arm_approach.py", "--sample", "--execute",
        ]
        if deposit:
            approach_command.append("--deposit")
        elif pick:
            approach_command.append("--pick")
        elif grasp_approach:
            approach_command.append("--grasp-approach")
        controller = subprocess.Popen(approach_command, start_new_session=True)
        arm_result = controller.wait()
        if arm_result == 0 and deposit:
            logger.info("Deposito riuscito. Il mobile avvia il disimpegno dalla postazione.")
            return finish_deposit(node, navigator, reload_sample_name=reload_sample_name)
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
        arm_result = controller.wait()
        if arm_result == 0 and deposit:
            logger.info("Deposito riuscito. Il mobile avvia il disimpegno dalla postazione.")
            return finish_deposit(node, navigator, reload_sample_name=reload_sample_name)
        return arm_result

    finally:
        if controller is not None and controller.poll() is None:
            # SIGINT permette al controller di pubblicare lo stop nel finally.
            try:
                controller.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
            controller.wait()


def navigate_to(node, navigator, x, y, yaw, destination):
    logger = node.get_logger()
    handle = None
    result_future = None
    try:
        if not navigator.wait_for_server(timeout_sec=15.0):
            logger.error("NavigateToPose non disponibile.")
            return 1
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        handle = None
        for attempt in range(1, 4):
            logger.info(f"Nav2: invio la posa di {destination} (tentativo {attempt}/3)...")
            response = navigator.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, response, timeout_sec=8.0)
            if response.done():
                handle = response.result()
                if handle is not None and handle.accepted:
                    break
                logger.warn(f"Nav2: goal di {destination} non accettato al tentativo {attempt}.")
            else:
                logger.warn(f"Nav2: timeout risposta al goal al tentativo {attempt} (DDS handshake in corso).")
            time.sleep(1.0)

        if handle is None or not handle.accepted:
            logger.error(f"Nav2: goal di {destination} non accettato dopo 3 tentativi.")
            return 1
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=90.0)
        if not result_future.done():
            logger.error(f"Nav2: tempo massimo per {destination} raggiunto.")
            return 1
        result = result_future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            logger.error(f"Nav2: posa di {destination} non raggiunta.")
            return 1
        return 0
    finally:
        if handle is not None and handle.accepted and (
            result_future is None or not result_future.done()
        ):
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)


def reload_sample(node, sample_name="library_sample_b", x=-2.0, y=0.0, z=0.282):
    logger = node.get_logger()
    try:
        mpos = sample_position_in_gazebo("library_mobile")
        x, y = float(mpos[0]), float(mpos[1])
    except Exception:
        pass
    logger.info(f"RICARICA VASSOIO: generazione campione {sample_name} su vassoio a [{x:.3f}, {y:.3f}, {z:.3f}] m...")
    candidates = [
        Path(get_package_share_directory("sample_library_description")) / "models" / sample_name / "model.sdf",
        Path("/home/user/ros2_ws/src/src/sample_library_description/models") / sample_name / "model.sdf",
        Path("/home/andre/FinalPJ/src/sample_library_description/models") / sample_name / "model.sdf",
    ]
    model_file = None
    for c in candidates:
        if c.is_file():
            model_file = str(c)
            break
    if model_file is None:
        logger.error(f"File SDF per {sample_name} non trovato nei percorsi noti.")
        return 1

    cmd = [
        "ros2", "run", "ros_gz_sim", "create",
        "-world", "sample_library",
        "-file", model_file,
        "-name", sample_name,
        "-x", str(x),
        "-y", str(y),
        "-z", str(z),
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15.0)
        if proc.returncode != 0:
            logger.error(f"Errore generazione campione Gazebo: {proc.stderr.strip() or proc.stdout.strip()}")
            return 1
    except Exception as exc:
        logger.error(f"Eccezione durante la generazione del campione: {exc}")
        return 1

    time.sleep(0.8)
    try:
        pos = sample_position_in_gazebo(sample_name)
        logger.info(f"RICARICA COMPLETATA: campione {sample_name} posizionato sul vassoio a [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m.")
        return 0
    except Exception as e:
        logger.warn(f"Campione generato ma verifica posizione non riuscita: {e}")
        return 0


def finish_deposit(node, navigator, reload_sample_name="library_sample_b"):
    if undock_mobile(node) != 0:
        return 1
    # Initial mobile pose in sample_library.sdf and AMCL, used as the loading point.
    if navigate_to(node, navigator, -2.0, 0.0, 0.0, "ritorno alla stazione di carico") != 0:
        return 1
    node.get_logger().info("RITORNO COMPLETATO: mobile alla stazione di carico.")
    if reload_sample_name:
        if reload_sample(node, sample_name=reload_sample_name) != 0:
            node.get_logger().warn("Ricarica del vassoio non completata.")
    return 0


def undock_mobile(node):
    logger = node.get_logger()
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    latest = None

    def on_odom(msg):
        nonlocal latest
        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        z, w = pose.orientation.z, pose.orientation.w
        if all(map(math.isfinite, (x, y, z, w))) and math.hypot(z, w) > .9:
            yaw = math.atan2(2 * w * z, 1 - 2 * z * z)
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if latest is None or stamp > latest[4]:
                latest = x, y, yaw, time.monotonic(), stamp

    subscription = node.create_subscription(
        Odometry, "/model/library_mobile/odometry", on_odom, qos_profile_sensor_data
    )
    try:
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if latest is not None and publisher.get_subscription_count():
                break
        else:
            logger.error("Disimpegno fermo: odometria o bridge dei comandi assente.")
            return 1

        x0, y0, yaw0, _, _ = latest
        c, s = math.cos(yaw0), math.sin(yaw0)
        deadline = time.monotonic() + 55.0
        logger.info("Retromarcia controllata: obiettivo 0,70 m misurati dall’odometria.")
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            x, y, yaw, received, _ = latest
            if time.monotonic() - received > 1.0:
                logger.error("Disimpegno interrotto: odometria non aggiornata.")
                return 1
            dx, dy = x - x0, y - y0
            retreat = -(dx*c + dy*s)
            lateral = -dx*s + dy*c
            heading_error = math.atan2(math.sin(yaw-yaw0), math.cos(yaw-yaw0))
            if retreat < -.02 or abs(lateral) > .08 or abs(heading_error) > math.radians(8):
                logger.error("Disimpegno interrotto: deviazione dalla retromarcia prevista.")
                return 1
            if retreat >= .70:
                logger.info(f"DISIMPEGNO COMPLETATO: {retreat:.3f} m misurati in retromarcia.")
                return 0
            command = Twist()
            command.linear.x = -min(.28, max(.06, .9 * (.70 - retreat)))
            publisher.publish(command)
        logger.error("Disimpegno interrotto: distanza non raggiunta entro il limite.")
        return 1
    finally:
        for _ in range(4):
            publisher.publish(Twist())
            time.sleep(.05)
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dock-only", action="store_true", help="Esegui solo navigazione e docking")
    mode.add_argument("--collaborate", action="store_true", help="Missione collaborativa (modalità predefinita)")
    mode.add_argument("--demo-correction", action="store_true", help=argparse.SUPPRESS)
    arm_mode = parser.add_mutually_exclusive_group()
    arm_mode.add_argument("--deposit", action="store_true", help="Prendi e deposita il campione")
    arm_mode.add_argument("--pick", action="store_true", help="Prendi il campione e verifica il sollevamento")
    arm_mode.add_argument("--grasp-approach", action="store_true", help="Scendi alla quota di presa con ganasce aperte")
    parser.add_argument("--resume-docked", action="store_true",
                        help="Riparti dalla verifica con il mobile già dockato e il braccio in HOME")
    parser.add_argument("--reload-sample", default="library_sample_b",
                        help="Nome del modello da generare sul vassoio al rientro alla stazione di carico (default: library_sample_b)")
    parser.add_argument("--no-reload", action="store_true",
                        help="Non generare un nuovo campione al ritorno")
    args, ros_args = parser.parse_known_args()
    if args.resume_docked and args.dock_only:
        parser.error("--resume-docked richiede la missione collaborativa")
    if (args.grasp_approach or args.pick or args.deposit) and args.dock_only:
        parser.error("--grasp-approach, --pick e --deposit richiedono la missione con il braccio")
    reload_name = None if args.no_reload else args.reload_sample
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node(
        "dock_mission",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    try:
        return run_mission(
            node, collaborate=not args.dock_only,
            grasp_approach=args.grasp_approach, pick=args.pick, deposit=args.deposit,
            resume_docked=args.resume_docked, reload_sample_name=reload_name,
        )
    except KeyboardInterrupt:
        node.get_logger().info("Missione interrotta.")
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
