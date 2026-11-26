#!/usr/bin/env python3
"""Visual tray estimate, numerical preflight, optional effort-controller command."""
import argparse
import math
import re
import subprocess
import xml.etree.ElementTree as ET
import time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from tf2_ros import TransformBroadcaster
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from check_tray_target import CheckTray, rotation, rz, sdf_pose, wrap
from tray_kinematics import Model, obstacles, check_path, check_waypoints, check_joint_path


DOCK_CORRECTION_REQUIRED = 42
JAW_JOINTS = ('sample_left_jaw_joint', 'sample_right_jaw_joint')
HOME_JOINTS = np.array([0., -1.57, 1.57, -1.57, -1.57, 0.])


class DockCorrectionRequired(ValueError):
    pass


class Approach(CheckTray):
    def __init__(self, *, use_sample=False):
        super().__init__()
        self.sample = None
        self.sample_yaw = None
        self.sample_type = 'magenta'
        self.sample_received = None
        if use_sample:
            self.create_subscription(
                PoseStamped, '/grasp_camera/sample_pose', self.on_sample, qos_profile_sensor_data
            )
            self.create_subscription(
                String, '/grasp_camera/sample_type', self.on_sample_type, qos_profile_sensor_data
            )
        self.model = Model('/tmp/library_ur5e_effort.urdf')
        self.q = None
        self.q_velocity = None
        self.q_received = 0.
        self.odom_pose = None
        self.jaw_positions = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.command = self.create_publisher(PoseStamped, '/arm_effort_controller/approach_pose', 1)
        self.abort_pub = self.create_publisher(Empty, '/arm_effort_controller/abort_approach', 1)
        self.heartbeat = self.create_publisher(Empty, '/arm_effort_controller/approach_heartbeat', 1)
        self.controller_completed = False
        self.controller_failed = False
        self.controller_accepted = False
        self.create_subscription(
            Bool, '/arm_effort_controller/approach_accepted', self.on_accepted, 1
        )
        self.completion_subscription = self.create_subscription(
            Bool, '/arm_effort_controller/approach_complete', self.on_complete, 1
        )
        self.tf_pub = TransformBroadcaster(self)

    def on_accepted(self, msg):
        self.controller_accepted = msg.data

    def on_complete(self, msg):
        self.controller_completed = msg.data
        self.controller_failed = not msg.data

    def on_sample(self, msg):
        if msg.header.frame_id != 'base_link':
            return
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        p = msg.pose.position
        if not -.1 <= age <= .75 or not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            return
        try:
            orientation = rotation(msg.pose.orientation)
        except ValueError:
            return
        yaw = math.atan2(orientation[1, 0], orientation[0, 0])
        if not math.isfinite(yaw):
            return
        self.sample = np.array([p.x, p.y, p.z])
        self.sample_yaw = yaw
        self.sample_received = time.monotonic()

    def on_sample_type(self, msg):
        if msg.data in ('magenta', 'cyan', 'yellow'):
            self.sample_type = msg.data

    def check_docked_pose(self, visual):
        # Nominal base pose is the dock marker's horizontal normal at 0.60 m.
        heading = np.array([math.cos(self.world_heading), math.sin(self.world_heading)])
        nominal = self.world_marker[:2] - .60 * heading
        distance = np.linalg.norm(visual[:2] - nominal)
        yaw_error = abs(wrap(visual[2] - self.world_heading))
        if distance > .03 or yaw_error > math.radians(3):
            raise DockCorrectionRequired(
                f'Mobile fuori tolleranza per la presa: {100 * distance:.1f} cm, '
                f'{math.degrees(yaw_error):.1f}° rispetto al docking nominale'
            )

    def sample_is_fresh(self):
        return self.sample_received is not None and time.monotonic() - self.sample_received <= 1.5

    def wait_for_sample(self, timeout_sec):
        if self.sample_is_fresh():
            return
        print('Attendo una posa fresca del blocchetto dalla camera dall’alto...', flush=True)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            if self.sample_is_fresh():
                return
        if self.count_publishers('/grasp_camera/sample_pose') == 0:
            raise ValueError('Camera presa assente: avvia la scena con grasp_vision:=true')
        raise ValueError('Camera attiva ma blocchetto senza posa valida: controlla la vista dall’alto')

    def sample_target(self, tray_target, *, height):
        if not self.sample_is_fresh():
            raise ValueError('Posa del campione assente o vecchia: controlla grasp_vision e la vista del vassoio')
        target = self.sample + np.array([0., 0., height])
        if np.linalg.norm(target[:2] - tray_target[:2]) > .18 or abs(self.sample[2] - (tray_target[2] - .15) - .04) > .01:
            raise ValueError('Il punto della camera non è coerente con il vassoio e il campione attesi')
        return target

    def jaws_are_open(self):
        return self.jaw_positions is not None and max(map(abs, self.jaw_positions)) <= .0025

    def open_jaws(self):
        self.move_jaws(0.0, 'apertura')
        if not self.jaws_are_open():
            raise ValueError('Giunti della pinza fuori tolleranza dopo l’apertura')
        print('Ganasce aperte, confermate dai giunti.', flush=True)

    def jaws_at_sample(self):
        return self.jaw_positions is not None and all(.010 <= jaw <= .016 for jaw in self.jaw_positions)

    def move_jaws(self, position, operation):
        closing = position > 0.0
        client = ActionClient(self, FollowJointTrajectory,
                              '/sample_gripper_controller/follow_joint_trajectory')
        handle = None
        result = None
        try:
            if not client.wait_for_server(timeout_sec=5.0):
                raise ValueError('Controller della pinza non disponibile')
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(JAW_JOINTS)
            goal.trajectory.points = [
                JointTrajectoryPoint(
                    positions=[position, position], time_from_start=Duration(sec=2 if closing else 1)
                )
            ]
            goal.goal_tolerance = [
                JointTolerance(name=name, position=.009 if closing else .002)
                for name in JAW_JOINTS
            ]
            goal.goal_time_tolerance = Duration(sec=3 if closing else 12)
            print(f'Pinza: {operation}, attendo conferma del controller...', flush=True)
            response = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, response, timeout_sec=5.0)
            if not response.done() or not response.result().accepted:
                raise ValueError(f'Comando di {operation} delle ganasce non confermato')
            handle = response.result()
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=20.0 if closing else 60.0)
            if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise ValueError(f'Pinza: {operation} non confermata dal controller')
            deadline = time.monotonic() + 2.0
            is_at_target = self.jaws_at_sample if closing else self.jaws_are_open
            while not is_at_target() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.1)
            if not is_at_target():
                raise ValueError(
                    f'Giunti della pinza fuori tolleranza dopo {operation} (pos: {self.jaw_positions})'
                )
        finally:
            if handle is not None and (result is None or not result.done()) and rclpy.ok():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=2.0)
            client.destroy()

    def on_joints(self, msg):
        values = dict(zip(msg.name,msg.position))
        jaws = [values.get(name) for name in JAW_JOINTS]
        if all(value is not None and math.isfinite(value) for value in jaws):
            self.jaw_positions = jaws
        if all(name in values for name in self.model.names):
            q = np.array([values[name] for name in self.model.names])
            if np.isfinite(q).all():
                self.q = q
                speeds = dict(zip(msg.name, msg.velocity))
                self.q_velocity = np.array([speeds.get(name, np.nan) for name in self.model.names])
                self.q_received = time.monotonic()

    def on_odom(self, msg):
        super().on_odom(msg)
        pose = msg.pose.pose
        self.odom_pose = None
        if not all(math.isfinite(value) for value in (pose.position.x, pose.position.y)):
            return
        try:
            matrix = rotation(pose.orientation)
        except ValueError:
            return
        yaw = math.atan2(matrix[1, 0], matrix[0, 0])
        if math.isfinite(yaw):
            self.odom_pose = np.array([pose.position.x, pose.position.y, yaw])

    def fresh(self, *, require_tag=True):
        now = time.monotonic()
        if self.q is None or now - self.q_received > 5.0:
            raise ValueError('Joint states mancanti o vecchi')
        if self.last_odom is None:
            raise ValueError('Nessun messaggio di odometria del mobile')
        odom_age = now - self.last_odom
        if odom_age > 5.0:
            raise ValueError(f'Odometria del mobile ferma da {odom_age:.2f} s reali')
        if self.odom_pose is None:
            raise ValueError('Odometria del mobile ricevuta con posa non valida')
        if self.moving:
            vx, vy, wz = self.odom_twist
            raise ValueError(f'Mobile in movimento: vx={vx:.4f}, vy={vy:.4f} m/s, wz={wz:.4f} rad/s')
        if require_tag and (self.last_pose_received is None or now - self.last_pose_received > 3.0):
            raise ValueError('Pose del tag non aggiornate')

    def visual_target(self):
        data = np.array(self.samples[-15:])
        reference = math.atan2(np.mean(np.sin(data[:,2])),np.mean(np.cos(data[:,2])))
        angles = np.array([reference+wrap(a-reference) for a in data[:,2]])
        v = np.array([np.median(data[:,0]),np.median(data[:,1]),np.median(angles)])
        spread = np.percentile(np.linalg.norm(data[:,:2]-v[:2],axis=1),95)
        angular_spread = np.percentile(np.abs(angles-v[2]),95)
        if spread > 0.02 or angular_spread > math.radians(2):
            raise ValueError('Stima visiva instabile: nessun movimento')
        tf = self.buffer.lookup_transform('map','base_link',Time()).transform
        arm = np.eye(4)
        arm[:3,:3] = rotation(tf.rotation)
        arm[:3,3] = [tf.translation.x,tf.translation.y,tf.translation.z]
        world = np.array([v[0],v[1],0])+rz(v[2])@(self.surface+np.array([0,0,.15]))
        target = arm[:3,:3].T@(world-arm[:3,3])
        # This first trial adapts position; tool orientation stays at its measured HOME value.
        return v,world,target,arm

    def publish_frames(self,v):
        frames=[]
        for name,lift in [('tray_visual',0.),('tray_approach_visual',.15)]:
            point = np.array([v[0],v[1],0])+rz(v[2])@(self.surface+np.array([0,0,lift]))
            tf=TransformStamped()
            tf.header.frame_id='map'
            tf.header.stamp=self.get_clock().now().to_msg()
            tf.child_frame_id='library_mobile/'+name
            tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=map(float,point)
            tf.transform.rotation.z=math.sin(v[2]/2)
            tf.transform.rotation.w=math.cos(v[2]/2)
            frames.append(tf)
        self.tf_pub.sendTransform(frames)

    def stop_command(self):
        for _ in range(3):
            self.abort_pub.publish(Empty())
            rclpy.spin_once(self,timeout_sec=.05)


def positions_in_gazebo(*names):
    try:
        sample = subprocess.run(
            ['ign', 'topic', '-e', '-n', '1', '-t', '/world/sample_library/pose/info'],
            capture_output=True, text=True, check=True, timeout=4,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise ValueError('Impossibile verificare la posizione del campione in Gazebo') from exc
    positions = []
    for name in names:
        match = re.search(
            rf'name: "{re.escape(name)}"[^{{}}]*position\s*\{{([^}}]*)\}}', sample.stdout
        )
        if match is None:
            raise ValueError(f'{name} assente dal messaggio delle pose di Gazebo')
        components = dict(re.findall(r'([xyz]):\s*([-+0-9.eE]+)', match.group(1)))
        positions.append(np.array([float(components.get(axis, 0.0)) for axis in 'xyz']))
    return positions


def sample_position_in_gazebo(name=None):
    if name is not None:
        return positions_in_gazebo(name)[0]
    for candidate in ('library_sample_b', 'library_sample'):
        try:
            return positions_in_gazebo(candidate)[0]
        except ValueError:
            continue
    return positions_in_gazebo('library_sample')[0]


def active_sample_name(node):
    detected = getattr(node, 'sample_type', 'magenta')
    candidates = ['library_sample_b', 'library_sample'] if detected in ('cyan', 'yellow') else ['library_sample', 'library_sample_b']
    # 1. Prefer sample currently on the mobile robot tray (X < 0.95 in world)
    for c in candidates:
        try:
            pos = positions_in_gazebo(c)[0]
            if pos[0] < 0.95:
                return c
        except ValueError:
            continue
    # 2. Fallback to whichever model actually exists in Gazebo
    for c in candidates:
        try:
            positions_in_gazebo(c)
            return c
        except ValueError:
            continue
    return 'library_sample'


def pick_sample(node):
    if not node.count_subscribers('/arm_effort_controller/lift_request'):
        raise ValueError('Carica il controller con lift_request prima della presa automatica')
    node.fresh(require_tag=False)
    sample_name = active_sample_name(node)
    before = sample_position_in_gazebo(sample_name)
    if abs(before[2] - (node.surface[2] + .02)) > .012:
        raise ValueError('Il campione non risulta appoggiato sul vassoio prima della presa')
    node.move_jaws(.019, 'chiusura sul campione')
    print('Ganasce a contatto: sollevo il campione.', flush=True)
    lift_sample(node)
    first = sample_position_in_gazebo(sample_name)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    second = sample_position_in_gazebo(sample_name)
    rise = second[2] - before[2]
    if rise < .04 or abs(second[2] - first[2]) > .005:
        raise ValueError(f'Il campione non è rimasto sollevato: incremento finale {100*rise:.1f} cm')
    print(f'PRESA VERIFICATA: il campione è rimasto sollevato di {100*rise:.1f} cm.', flush=True)
    return 0


def deposit_sample(node):
    request = node.create_publisher(PointStamped, '/arm_effort_controller/deposit_target', 1)
    discovery_end = time.monotonic() + 5.0
    while not request.get_subscription_count() and time.monotonic() < discovery_end:
        rclpy.spin_once(node, timeout_sec=.1)
    if not request.get_subscription_count():
        raise ValueError('Controller senza ingresso deposit_target: carica la nuova build')
    # Let pending callbacks arrive before checking freshness (slow sim).
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.fresh(require_tag=False)
    if not node.jaws_at_sample():
        raise ValueError('Il campione deve essere ancora tra le ganasce')

    sample_name = active_sample_name(node)
    storage_name = 'sample_storage_b' if sample_name == 'library_sample_b' else 'sample_storage'
    color_label = 'giallo' if getattr(node, 'sample_type', '') == 'yellow' else ('ciano' if sample_name == 'library_sample_b' else 'magenta')
    print(f'SMISTAMENTO: campione {color_label} -> {storage_name}', flush=True)

    world = Path(get_package_share_directory('sample_library_description')) / 'worlds/sample_library.sdf'
    model = ET.parse(world).find(f"./world/model[@name='{storage_name}']")
    if model is None:
        raise ValueError(f'Scomparto {storage_name} assente dal mondo Gazebo')
    link = model.find('link')
    floor = link.find("collision[@name='storage_floor_collision']")
    deck = (sdf_pose(model) @ sdf_pose(link) @ sdf_pose(floor))[:3, 3]
    dimensions = np.fromstring(floor.findtext('geometry/box/size'), sep=' ')
    deck[2] += dimensions[2] / 2

    transform = node.buffer.lookup_transform('map', 'base_link', Time()).transform
    arm = np.eye(4)
    arm[:3, :3] = rotation(transform.rotation)
    arm[:3, 3] = [transform.translation.x, transform.translation.y, transform.translation.z]
    seed = node.q.copy()
    start = node.model.fk(seed)[0][:3, 3]
    node.retreat_xy = start[:2].copy()
    sample = sample_position_in_gazebo(sample_name)
    tool_height = (arm[:3, :3] @ start + arm[:3, 3])[2]
    tool_above_sample = tool_height - sample[2]
    if not .045 <= tool_above_sample <= .075:
        raise ValueError('Quota relativa della pinza e del campione anomala dopo la presa')
    # Finger tips extend 70 mm below tool0. Leave at least 15 mm above the deck.
    release_height = max(.086, .030 + tool_above_sample)
    release = deck + np.array([0., 0., release_height])
    target = arm[:3, :3].T @ (release - arm[:3, 3])
    high = target + np.array([0., 0., .12])
    above_tray = np.array([start[0], start[1], high[2]])
    if high[2] <= start[2]:
        raise ValueError('Quota di trasferimento insufficiente')
    docked = node.odom_pose.copy()

    def check_stationary():
        node.fresh(require_tag=False)
        delta = node.odom_pose - docked
        if np.linalg.norm(delta[:2]) > .01 or abs(wrap(delta[2])) > math.radians(1):
            raise ValueError('Mobile spostato durante il deposito')

    def progress():
        rclpy.spin_once(node, timeout_sec=0.)
        check_stationary()

    count, _, _, _ = check_waypoints(
        node.model, seed, (above_tray, high, target), arm,
        obstacles(world, include_storage=True), progress,
    )
    if np.max(np.abs(node.q - seed)) > .005 or not node.jaws_at_sample():
        raise ValueError('Braccio o ganasce spostati durante il preflight del deposito')
    print(f'DEPOSITO: percorso verificato su {count} punti. Trasferisco nello scomparto.', flush=True)
    msg = PointStamped()
    msg.header.frame_id = 'base_link'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.point.x, msg.point.y, msg.point.z = map(float, target)
    sim_start = Time.from_msg(msg.header.stamp).nanoseconds
    node.controller_completed = False
    node.controller_failed = False
    def grip_offset():
        block, left, right = positions_in_gazebo(
            sample_name, 'sample_left_jaw', 'sample_right_jaw'
        )
        # Fortress publishes the sample model in world coordinates and these arm links
        # in the spawned arm model frame, which matches base_link in this scene.
        jaws = arm[:3, :3] @ ((left + right) / 2) + arm[:3, 3]
        return block - jaws

    original_offset = grip_offset()
    if np.linalg.norm(original_offset) > .055:
        raise ValueError('Campione fuori dalle ganasce prima del trasferimento')
    check_stationary()
    if np.max(np.abs(node.q - seed)) > .005 or not node.jaws_at_sample():
        raise ValueError('Braccio o ganasce spostati prima del trasferimento')
    msg.header.stamp = node.get_clock().now().to_msg()
    sim_start = Time.from_msg(msg.header.stamp).nanoseconds
    request.publish(msg)
    try:
        deadline = time.monotonic() + 150.0
        disagreements = 0
        with ThreadPoolExecutor(max_workers=1) as observer:
            observed = observer.submit(grip_offset)
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                elapsed = node.get_clock().now().nanoseconds - sim_start
                if node.controller_failed:
                    raise ValueError('Controller effort ha interrotto il deposito: controlla il log del launch')
                if not 0 <= elapsed < 55_000_000_000:
                    raise ValueError('Tempo simulato del deposito fuori limite')
                check_stationary()
                node.heartbeat.publish(Empty())
                actual = node.model.fk(node.q)[0][:3, 3]
                if observed.done():
                    slip = observed.result() - original_offset
                    outside = np.linalg.norm(slip[:2]) > .045 or abs(slip[2]) > .035
                    disagreements = disagreements + 1 if outside else 0
                    if disagreements >= 3:
                        raise ValueError(f'Blocco scivolato durante il deposito: scarto relativo {1000 * np.linalg.norm(slip):.0f} mm')
                    observed = observer.submit(grip_offset)
                if node.controller_completed and np.linalg.norm(actual - target) < .008:
                    break
            else:
                raise ValueError('Trasferimento allo scomparto senza conferma')
    except BaseException:
        if rclpy.ok():
            node.stop_command()
        raise

    def inside_storage(point):
        # Allow for the block's half-size plus clearance to the inner rims.
        return np.all(np.abs(point[:2] - deck[:2]) < dimensions[:2]/2 - .010)

    held = sample_position_in_gazebo(sample_name)
    if not inside_storage(held) or abs(held[2] - deck[2] - .030) > .022:
        raise ValueError('Campione fuori dalla zona di rilascio: ganasce mantenute chiuse')
    check_stationary()
    node.open_jaws()
    first = sample_position_in_gazebo(sample_name)
    wait = time.monotonic() + 0.8
    while time.monotonic() < wait:
        rclpy.spin_once(node, timeout_sec=.1)
        check_stationary()
    settled = sample_position_in_gazebo(sample_name)
    if (not inside_storage(settled) or abs(settled[2] - deck[2] - .02) > .007 or
            np.linalg.norm(settled - first) > .005):
        raise ValueError('Il campione non risulta fermo nello scomparto')
    print('DEPOSITO VERIFICATO: il campione è fermo nello scomparto, ganasce aperte.', flush=True)
    retreat_arm(node)
    return 0


def retreat_arm(node):
    request = node.create_publisher(Empty, '/arm_effort_controller/retreat_request', 1)
    deadline = time.monotonic() + 5.0
    while not request.get_subscription_count() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if not request.get_subscription_count():
        raise ValueError('Ritiro non disponibile: il mobile resta parcheggiato')
    node.fresh(require_tag=False)
    docked = node.odom_pose.copy()
    world = Path(get_package_share_directory('sample_library_description')) / 'worlds/sample_library.sdf'
    transform = node.buffer.lookup_transform('map', 'base_link', Time()).transform
    arm = np.eye(4)
    arm[:3, :3] = rotation(transform.rotation)
    arm[:3, 3] = [transform.translation.x, transform.translation.y, transform.translation.z]
    boxes = obstacles(world, include_storage=True)
    def progress():
        rclpy.spin_once(node, timeout_sec=0.)
        node.fresh(require_tag=False)
        delta = node.odom_pose - docked
        if np.linalg.norm(delta[:2]) > .01 or abs(wrap(delta[2])) > math.radians(1):
            raise ValueError('Mobile spostato prima del ritiro')

    for attempt in range(3):
        settle_end = time.monotonic() + 0.5
        while time.monotonic() < settle_end:
            rclpy.spin_once(node, timeout_sec=.02)
            progress()
        if not node.jaws_are_open():
            raise ValueError(f'Ganasce fuori tolleranza prima del ritiro: {node.jaw_positions} m')
        seed = node.q.copy()
        clearance = node.model.fk(seed)[0][:3, 3] + np.array([0., 0., .14])
        target = node.model.fk(HOME_JOINTS)[0][:3, 3]
        check_waypoints(node.model, seed, (clearance, target), arm, boxes, progress)
        progress()
        if not node.jaws_are_open():
            raise ValueError(f'Ganasce fuori tolleranza dopo la verifica del ritiro: {node.jaw_positions} m')
        drift = float(np.max(np.abs(node.q - seed)))
        if drift <= .005:
            break
        print(f'RITIRO: assestamento giunti {drift:.5f} rad, verifica {attempt + 1}/3.', flush=True)
    else:
        raise ValueError(f'Braccio variato di {drift:.5f} rad durante il preflight del ritiro (limite 0.005 rad)')
    print('RITIRO BRACCIO: libero lo scomparto e torno in HOME...', flush=True)
    node.controller_completed = False
    node.controller_failed = False
    sim_start = node.get_clock().now().nanoseconds
    request.publish(Empty())
    try:
        deadline = time.monotonic() + 120.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = node.get_clock().now().nanoseconds - sim_start
            if node.controller_failed:
                raise ValueError('Controller effort ha interrotto il ritiro: il mobile resta parcheggiato')
            if not 0 <= elapsed < 48_000_000_000:
                raise ValueError('Ritiro senza conferma entro 48 s simulati')
            node.fresh(require_tag=False)
            delta = node.odom_pose - docked
            if np.linalg.norm(delta[:2]) > .01 or abs(wrap(delta[2])) > math.radians(1):
                raise ValueError('Mobile spostato durante il ritiro')
            node.heartbeat.publish(Empty())
            if (node.controller_completed
                    and node.q_velocity is not None and np.max(np.abs(node.q_velocity)) < .02):
                print('RITIRO COMPLETATO: braccio rientrato in HOME. Via libera al mobile.', flush=True)
                return
        raise ValueError('Ritiro senza conferma: il mobile resta parcheggiato')
    except BaseException:
        if rclpy.ok():
            node.stop_command()
        raise


def lift_sample(node):
    request = node.create_publisher(Empty, '/arm_effort_controller/lift_request', 1)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if node.q is not None and node.odom_pose is not None and request.get_subscription_count():
            break
    if not request.get_subscription_count():
        raise ValueError('Controller senza ingresso lift_request: carica la nuova build')
    node.fresh(require_tag=False)
    if not node.jaws_at_sample():
        raise ValueError('Prima del sollevamento chiudi entrambe le ganasce sul campione')

    transform = node.buffer.lookup_transform('map', 'base_link', Time()).transform
    arm = np.eye(4)
    arm[:3, :3] = rotation(transform.rotation)
    arm[:3, 3] = [transform.translation.x, transform.translation.y, transform.translation.z]
    seed = node.q.copy()
    start = node.model.fk(seed)[0][:3, 3]
    node.retreat_xy = start[:2].copy()
    height = (arm[:3, :3] @ start + arm[:3, 3])[2]
    if abs(height - (node.surface[2] + .08)) > .012:
        raise ValueError('Prima del sollevamento porta tool0 alla quota di presa')
    target = start + np.array([0., 0., .05])
    share = Path(get_package_share_directory('sample_library_description'))
    check_path(node.model, seed, target, arm, obstacles(share / 'worlds/sample_library.sdf'))
    rclpy.spin_once(node, timeout_sec=.1)
    node.fresh(require_tag=False)
    if np.max(np.abs(node.q - seed)) > .005:
        raise ValueError('Braccio spostato durante il preflight di sollevamento')
    docked = node.odom_pose.copy()
    node.controller_completed = False
    node.controller_failed = False

    print('Sollevamento di 5 cm: controlla se il blocchetto si stacca dal vassoio.', flush=True)
    sim_start = node.get_clock().now().nanoseconds
    request.publish(Empty())
    try:
        deadline = time.monotonic() + 90.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            sim_elapsed = node.get_clock().now().nanoseconds - sim_start
            if node.controller_failed:
                raise ValueError('Controller effort ha interrotto il sollevamento: controlla il log del launch')
            if not 0 <= sim_elapsed < 16_000_000_000:
                raise ValueError('Clock azzerato o limite di 16 s simulati per il sollevamento')
            node.fresh(require_tag=False)
            displacement = node.odom_pose - docked
            if np.linalg.norm(displacement[:2]) > .01 or abs(wrap(displacement[2])) > math.radians(1):
                raise ValueError('Mobile spostato durante il sollevamento')
            node.heartbeat.publish(Empty())
            actual = node.model.fk(node.q)[0][:3, 3]
            if node.controller_completed and np.linalg.norm(actual - target) < .008:
                print(f'LIFT verificato: tool0 salito di {(actual[2]-start[2])*100:.1f} cm.', flush=True)
                return 0
        raise ValueError('Sollevamento senza conferma entro il tempo massimo')
    except BaseException:
        if rclpy.ok():
            node.stop_command()
        raise


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--execute',action='store_true',help='Invia il bersaglio SOLO dopo tutti i controlli')
    parser.add_argument('--sample', action='store_true', help='Centra tool0 15 cm sopra il campione visto dalla camera')
    parser.add_argument('--grasp-approach', action='store_true',
                        help='Con --sample, porta la pinza aperta alla quota di presa')
    parser.add_argument('--deposit', action='store_true', help='Prendi e deposita il campione nello scomparto')
    parser.add_argument('--pick', action='store_true', help='Centra, chiudi, solleva e verifica il campione in Gazebo')
    parser.add_argument('--lift-only', action='store_true', help='Solleva di 5 cm dopo la chiusura sul campione')
    args,ros_args=parser.parse_known_args()
    if args.lift_only and (args.sample or args.grasp_approach or args.execute or args.pick or args.deposit):
        parser.error('--lift-only si usa da solo')
    if args.deposit:
        args.pick = True
    if args.pick:
        args.sample = args.grasp_approach = args.execute = True
    if args.grasp_approach and not args.sample:
        parser.error('--grasp-approach richiede --sample')
    approach_height = .04 if args.grasp_approach else .15
    rclpy.init(args=ros_args)
    node=None
    started=False
    completed=False
    try:
        node=Approach(use_sample=args.sample)
        if args.lift_only:
            return lift_sample(node)
        print('Raccolgo 15 pose del tag a mobile fermo...', flush=True)
        deadline = time.monotonic() + 50.0
        next_log = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if (len(node.samples) >= 15 and node.q is not None and node.odom_pose is not None
                    and node.buffer.can_transform('base_link', 'map', Time())
                    and node.buffer.can_transform('map', 'library_mobile/base_link', Time())):
                break
            now = time.monotonic()
            if now >= next_log:
                status = 'mobile in movimento' if node.moving else 'attendo tag'
                print(f'Pose valide: {len(node.samples)}/15 | {status}', flush=True)
                next_log = now + 5.0
        if len(node.samples) < 15:
            raise ValueError(f'Pose del tag insufficienti: {len(node.samples)}/15 dopo 50 s')
        node.fresh()
        node.report()  # The expected AMCL discrepancy is reported, not used for the target.
        visual,world,target,arm=node.visual_target()
        if args.sample:
            node.check_docked_pose(visual)
            node.wait_for_sample(20.0)
            node.fresh()
            visual, world, target, arm = node.visual_target()
            node.check_docked_pose(visual)
            target = node.sample_target(target, height=approach_height)
        nominal = HOME_JOINTS
        if args.grasp_approach and not node.jaws_are_open():
            if not args.execute:
                raise ValueError('Ganasce non aperte: con --execute verranno aperte prima della discesa')
            if node.q is None or np.max(np.abs(node.q - nominal)) > .08:
                raise ValueError(f'La pinza deve essere aperta con il braccio in HOME (scarto {np.max(np.abs(node.q - nominal)):.3f} rad)')
            node.open_jaws()
            node.wait_for_sample(5.0)
            node.fresh()
            visual, world, target, arm = node.visual_target()
            node.check_docked_pose(visual)
            target = node.sample_target(target, height=approach_height)
        seed=node.q.copy()
        tool = node.model.fk(seed)[0]
        tool_yaw = math.atan2(tool[1, 0], tool[0, 0])
        yaw_delta = 0.0
        if args.sample:
            yaw_delta = math.remainder(node.sample_yaw - tool_yaw, math.pi)
        target_yaw = tool_yaw + yaw_delta
        home_err = float(np.max(np.abs(seed - nominal)))
        if home_err > .08:
            raise ValueError(f'Questa prima prova richiede il braccio in HOME (scarto giunti {home_err:.4f} rad > 0.080 rad)')
        if not (.2<np.linalg.norm(target[:2])<.9 and -.3<target[2]<.4):
            raise ValueError('Bersaglio fuori dalla zona prevista')
        share=Path(get_package_share_directory('sample_library_description'))
        def progress():
            rclpy.spin_once(node,timeout_sec=0.)
            node.fresh()
        count,margin,step=check_path(node.model,seed,target,arm,
            obstacles(share/'worlds/sample_library.sdf'), progress, yaw_delta=yaw_delta)
        node.fresh()
        if args.sample:
            node.wait_for_sample(5.0)
            node.fresh()
        visual2,world2,target2,_=node.visual_target()
        if args.sample:
            target2 = node.sample_target(target2, height=approach_height)
            node.check_docked_pose(visual2)
            if abs(math.remainder(node.sample_yaw - target_yaw, math.pi)) > math.radians(2):
                raise ValueError('Orientamento del campione cambiato durante la verifica')
        if np.linalg.norm(target2-target)>.01 or abs(wrap(visual2[2]-visual[2]))>math.radians(1):
            raise ValueError('Stima visiva cambiata durante la verifica')
        if np.max(np.abs(node.q-seed))>.005:
            raise ValueError('Braccio spostato durante la verifica')
        print(f'PREFLIGHT OK | {count} campioni | margine giunti {margin:.3f} rad | salto max {step:.4f} rad',flush=True)
        reference = 'campione' if args.sample else 'vassoio'
        print(f'Target visivo in base_link, {100 * approach_height:g} cm sopra il {reference}: {target.round(4).tolist()} m', flush=True)
        print(f'Percorso: trasferimento in quota con correzione yaw di {math.degrees(yaw_delta):+.2f}°, poi discesa verticale.', flush=True)
        print('Controllo ingombri approssimato: capsule da 6.5 cm contro banco/piedistallo/pavimento; non e un controllo completo delle mesh o di autocollisione.',flush=True)
        if not args.execute:
            print('SOLO VERIFICA: nessun comando di movimento inviato.',flush=True)
            return 0
        wait=time.monotonic()+3
        while node.command.get_subscription_count()==0 and time.monotonic()<wait:
            rclpy.spin_once(node,timeout_sec=.05)
        if node.command.get_subscription_count()==0:
            raise ValueError('Controller senza ingresso approach_pose: applicare patch e riavviare la scena')
        node.fresh()
        if args.sample:
            node.wait_for_sample(5.0)
            node.fresh()
            current_visual, _, current_tray_target, _ = node.visual_target()
            current_target = node.sample_target(current_tray_target, height=approach_height)
            node.check_docked_pose(current_visual)
            if (np.linalg.norm(current_target - target) > .01 or
                    abs(math.remainder(node.sample_yaw - target_yaw, math.pi)) > math.radians(2)):
                raise ValueError('Il campione si è spostato dopo il preflight')
        if node.count_publishers('/arm_effort_controller/approach_accepted') == 0:
            raise ValueError('Controller senza conferma di avvio: caricare la nuova build')
        if node.count_publishers('/arm_effort_controller/approach_complete') == 0:
            raise ValueError('Controller senza conferma di completamento: caricare la nuova build')
        if np.max(np.abs(node.q - seed)) > .005:
            raise ValueError('Braccio spostato dopo il preflight')
        if args.grasp_approach and not node.jaws_are_open():
            raise ValueError('Le ganasce si sono mosse dopo il preflight')
        docked_pose = node.odom_pose.copy()
        print('Bersaglio visivo fissato. Durante il moto controllo che il mobile resti fermo.', flush=True)
        msg=PoseStamped()
        msg.header.frame_id='base_link'
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, target)
        msg.pose.orientation.z = math.sin(target_yaw / 2)
        msg.pose.orientation.w = math.cos(target_yaw / 2)
        node.command.publish(msg)
        acceptance_deadline = time.monotonic() + 4.0
        started=True
        sim_start = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        last_sim_time = sim_start
        last_clock_progress = time.monotonic()
        next_log = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.04)
            now = time.monotonic()
            sim_now = node.get_clock().now().nanoseconds / 1e9
            elapsed_sim = sim_now - sim_start
            if sim_now < last_sim_time:
                raise ValueError('Tempo simulato tornato indietro')
            if sim_now > last_sim_time:
                last_sim_time = sim_now
                last_clock_progress = now
            if now - last_clock_progress > 5.0:
                raise ValueError('Clock di Gazebo fermo da 5 secondi reali')
            # Two 7 s segments and up to 8 s settling per segment.
            if elapsed_sim >= 50.0:
                raise ValueError('Tempo massimo di avvicinamento: 50 s simulati')
            if node.controller_failed:
                raise ValueError('Controller effort ha interrotto l’avvicinamento: controlla il log del launch')
            if not node.controller_accepted and now >= acceptance_deadline:
                raise ValueError('Avvicinamento non confermato dal controller: controlla il log APPROACH REJECTED')
            node.fresh(require_tag=False)
            displacement = node.odom_pose - docked_pose
            if np.linalg.norm(displacement[:2]) > .01 or abs(wrap(displacement[2])) > math.radians(1):
                raise ValueError('Mobile spostato dopo il docking: arresto e mantenimento')
            node.heartbeat.publish(Empty())
            node.publish_frames(visual)
            actual=node.model.fk(node.q)[0]
            error=float(np.linalg.norm(actual[:3,3]-target))
            if now >= next_log:
                next_log = now + 2.0
                print(f'APPROACH tracking | {elapsed_sim:.1f} s sim | errore dal bersaglio {1000*error:.1f} mm', flush=True)
            actual_yaw = math.atan2(actual[1, 0], actual[0, 0])
            yaw_error = abs(wrap(actual_yaw - target_yaw))
            if node.controller_completed and error < .008 and yaw_error < .04:
                completed = True
                print(f'Errore yaw finale: {math.degrees(yaw_error):.2f}°', flush=True)
                if args.pick:
                    pick_sample(node)
                    return deposit_sample(node) if args.deposit else 0
                if args.grasp_approach:
                    print('APPROACH verificato: quota di presa raggiunta, ganasce ancora aperte.', flush=True)
                else:
                    print(f'APPROACH verificato: tool0 sopra il {reference}. Nessun contatto/presa.', flush=True)
                return 0
        raise ValueError('Contesto ROS terminato durante l’avvicinamento')
    except DockCorrectionRequired as exc:
        print(f'RICHIESTA AL MOBILE: correggi il docking | {exc}', flush=True)
        return DOCK_CORRECTION_REQUIRED
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'APPROACH NON COMPLETATO: {exc}',flush=True)
        return 1
    finally:
        if node is not None:
            if started and not completed:node.stop_command()
            node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
