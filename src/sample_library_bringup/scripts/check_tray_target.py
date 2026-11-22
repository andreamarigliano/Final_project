#!/usr/bin/env python3
"""Read-only comparison of AMCL and tag localization. Publishes no commands."""
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation(q):
    v = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(v)
    if not np.isfinite(v).all() or norm < 1e-9:
        raise ValueError('Quaternione non valido')
    x, y, z, w = v / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def rz(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def sdf_pose(element):
    values = [float(x) for x in element.findtext('pose', '0 0 0 0 0 0').split()]
    if len(values) != 6:
        raise ValueError('Pose SDF non supportata')
    x, y, z, roll, pitch, yaw = values
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    result = np.eye(4)
    result[:3, :3] = rz(yaw) @ ry @ rx
    result[:3, 3] = [x, y, z]
    return result


def scene_geometry():
    share = Path(get_package_share_directory('sample_library_description'))
    scene = ET.parse(share / 'worlds/sample_library.sdf').getroot()
    bench = scene.find("./world/model[@name='workbench']")
    link = bench.find("link[@name='bench_link']")
    visual = link.find("visual[@name='dock_marker_texture']")
    # This scene uses model-relative link poses and link-relative visual poses.
    for element in (bench, link, visual):
        pose = element.find('pose')
        if pose is not None and pose.get('relative_to'):
            raise ValueError('relative_to inatteso nella geometria del banco')
    marker = sdf_pose(bench) @ sdf_pose(link) @ sdf_pose(visual)
    heading_world = -marker[:2, 2]
    heading_yaw = math.atan2(heading_world[1], heading_world[0])
    mobile = ET.parse(share / 'models/library_mobile/model.sdf').getroot()
    base = mobile.find("./model/link[@name='base_link']")
    tray = mobile.find("./model/link[@name='sample_tray']")
    if tray.find('pose').get('relative_to') != 'base_link':
        raise ValueError('Il vassoio non e relativo al base_link fisico')
    floor = tray.find("collision[@name='tray_floor_collision']")
    surface = sdf_pose(base) @ sdf_pose(tray) @ sdf_pose(floor)
    thickness = float(floor.findtext('geometry/box/size').split()[2])
    surface[:3, 3] += surface[:3, :3] @ np.array([0, 0, thickness/2])
    if not np.allclose(surface[:3, :3], np.eye(3), atol=1e-8):
        raise ValueError('Vassoio inclinato: aggiornare il calcolo planare')
    return marker[:3, 3], heading_yaw, surface[:3, 3]


def localize(marker_xy, marker_normal, world_marker, world_heading):
    heading_base = -np.asarray(marker_normal[:2])
    if np.linalg.norm(heading_base) < 0.5:
        raise ValueError('Normale del tag troppo inclinata')
    yaw = wrap(world_heading - math.atan2(heading_base[1], heading_base[0]))
    xy = world_marker[:2] - rz(yaw)[:2, :2] @ np.asarray(marker_xy)
    return np.array([xy[0], xy[1], yaw])


class CheckTray(Node):
    def __init__(self):
        super().__init__('check_tray_target', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.world_marker, self.world_heading, self.surface = scene_geometry()
        self.samples = []
        self.seen = set()
        self.last_pose_received = None
        self.last_odom = None
        self.moving = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PoseStamped, '/dock_marker/pose', self.on_pose, 10)
        self.create_subscription(Odometry, '/model/library_mobile/odometry', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        self.last_odom = time.monotonic()
        t = msg.twist.twist
        values = [t.linear.x, t.linear.y, t.angular.z]
        self.odom_twist = values
        self.moving = (not all(math.isfinite(v) for v in values)
                       or math.hypot(values[0], values[1]) > 0.015
                       or abs(values[2]) > 0.03)
        if self.moving:
            self.samples.clear()
            self.seen.clear()

    def on_pose(self, msg):
        if msg.header.frame_id != 'library_mobile/base_link' or self.moving:
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds)/1e9
        if stamp in self.seen or age < -0.1 or age > 0.75:
            return
        p = msg.pose.position
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            return
        try:
            sample = localize([p.x, p.y], rotation(msg.pose.orientation)[:, 2],
                              self.world_marker, self.world_heading)
        except ValueError:
            return
        self.seen.add(stamp)
        self.samples.append(sample)
        self.last_pose_received = time.monotonic()

    def report(self):
        now = time.monotonic()
        if (self.last_odom is None or now-self.last_odom > 1.5 or self.moving
                or self.last_pose_received is None or now-self.last_pose_received > 0.75):
            raise ValueError('Mobile non fermo oppure dati non aggiornati: ripetere la lettura')
        data = np.array(self.samples[-40:])
        reference = math.atan2(np.mean(np.sin(data[:, 2])), np.mean(np.cos(data[:, 2])))
        angles = np.array([reference + wrap(a-reference) for a in data[:, 2]])
        visual = np.array([np.median(data[:, 0]), np.median(data[:, 1]), np.median(angles)])
        scatter_xy = float(np.percentile(np.linalg.norm(data[:, :2]-visual[:2], axis=1), 95))
        scatter_yaw = float(np.percentile(np.abs(angles-visual[2]), 95))
        tf = self.buffer.lookup_transform('map', 'library_mobile/base_link', Time())
        tf_age = (self.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)/1e9
        if tf_age > 1.5 or tf_age < -1.5:
            raise ValueError('TF del mobile non aggiornata')
        r = rotation(tf.transform.rotation)
        t = tf.transform.translation
        navigation = np.array([t.x, t.y, math.atan2(r[1, 0], r[0, 0])])
        xy_error = float(np.linalg.norm(navigation[:2]-visual[:2]))
        yaw_error = abs(wrap(navigation[2]-visual[2]))
        arm = self.buffer.lookup_transform('base_link', 'map', Time()).transform
        arm_r = rotation(arm.rotation)
        arm_t = np.array([arm.translation.x, arm.translation.y, arm.translation.z])
        approach = self.surface + np.array([0, 0, 0.15])
        def target(pose):
            world = np.array([pose[0], pose[1], 0.0]) + rz(pose[2]) @ approach
            return arm_r @ world + arm_t
        print('\nVERIFICA SENZA MOVIMENTO (nessun comando pubblicato)', flush=True)
        print(f'Campioni visivi distinti: {len(data)}')
        print(f'Superficie sopra origine planare: {self.surface[2]:.3f} m')
        print(f'Nav2: x={navigation[0]:+.4f} y={navigation[1]:+.4f} yaw={math.degrees(navigation[2]):+.2f} deg')
        print(f'Tag:  x={visual[0]:+.4f} y={visual[1]:+.4f} yaw={math.degrees(visual[2]):+.2f} deg')
        print(f'Scarto Nav2/tag: {1000*xy_error:.1f} mm | {math.degrees(yaw_error):.2f} deg')
        print(f'Dispersione visiva 95%: {1000*scatter_xy:.1f} mm | {math.degrees(scatter_yaw):.2f} deg')
        for name, pose in [('Nav2', navigation), ('tag', visual)]:
            p = target(pose)
            print(f'Bersaglio da {name}, 15 cm sopra vassoio in base_link: '
                  f'[{p[0]:+.4f}, {p[1]:+.4f}, {p[2]:+.4f}] m')
        self.visual = visual
        self.scatter_xy = scatter_xy
        self.scatter_yaw = scatter_yaw
        consistent = (xy_error <= 0.03 and yaw_error <= math.radians(3)
                      and scatter_xy <= 0.02 and scatter_yaw <= math.radians(2))
        print('Esito: ' + ('stime coerenti; cinematica e collisioni ancora da verificare.' if consistent
                          else 'stime discordanti o instabili; bersaglio NON validato.'))
        print('Il tag e una seconda stima visiva, non una misura di verita assoluta.')
        return 0 if consistent else 2


def main():
    rclpy.init()
    node = None
    try:
        node = CheckTray()
        print('Raccolgo 40 pose distinte a mobile fermo (massimo 20 s)...', flush=True)
        deadline = time.monotonic()+20
        while rclpy.ok() and time.monotonic() < deadline and len(node.samples) < 40:
            rclpy.spin_once(node, timeout_sec=0.05)
        if len(node.samples) < 40:
            raise ValueError(f'Solo {len(node.samples)} pose valide; controllare tag, clock e odometria')
        return node.report()
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'Verifica non completata: {exc}', flush=True)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
