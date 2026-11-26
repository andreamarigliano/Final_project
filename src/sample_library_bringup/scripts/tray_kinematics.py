"""URDF FK, damped IK and conservative capsule/box checks; NumPy only."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from check_tray_target import rz, sdf_pose


def axis_rotation(axis, angle):
    axis = np.asarray(axis)/np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)


def rotation_error(desired, actual):
    r = desired@actual.T
    angle = math.acos(float(np.clip((np.trace(r)-1)/2, -1, 1)))
    v = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])
    if angle < 1e-6:
        return v/2
    if angle > math.pi-0.01:
        raise ValueError('Errore di orientamento prossimo a 180 gradi')
    return v*angle/(2*math.sin(angle))


class Model:
    def __init__(self, path):
        robot = ET.parse(path).getroot()
        by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}
        chain, child = [], 'tool0'
        while child != 'base_link':
            j = by_child[child]
            chain.insert(0, j)
            child = j.find('parent').get('link')
        self.chain, self.names, self.bounds = [], [], []
        for j in chain:
            origin = j.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            t = np.eye(4)
            t[:3, :3] = (axis_rotation([0,0,1], rpy[2]) @ axis_rotation([0,1,0], rpy[1])
                         @ axis_rotation([1,0,0], rpy[0]))
            t[:3, 3] = xyz
            axis = None
            if j.get('type') != 'fixed':
                axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
                self.names.append(j.get('name'))
                limit = j.find('limit')
                self.bounds.append([float(limit.get('lower')), float(limit.get('upper'))])
            self.chain.append((t, axis))
        self.bounds = np.array(self.bounds)
        if len(self.names) != 6:
            raise ValueError('Attesa catena UR5e a 6 giunti')

    def fk(self, q):
        t = np.eye(4)
        points, origins, axes = [], [], []
        i = 0
        for origin, axis in self.chain:
            t = t@origin
            if axis is not None:
                points.append(t[:3, 3].copy())
                origins.append(t[:3, 3].copy())
                axes.append(t[:3, :3]@axis)
                motion = np.eye(4)
                motion[:3, :3] = axis_rotation(axis, q[i])
                t = t@motion
                i += 1
        points.append(t[:3, 3].copy())
        jac = np.zeros((6, 6))
        for i, (o, a) in enumerate(zip(origins, axes)):
            jac[:3, i] = np.cross(a, t[:3, 3]-o)
            jac[3:, i] = a
        return t, jac, np.array(points)

    def ik(self, position, orientation, seed):
        q = seed.copy()
        for _ in range(160):
            actual, jac, _ = self.fk(q)
            error = np.r_[position-actual[:3, 3], rotation_error(orientation, actual[:3, :3])]
            if np.linalg.norm(error[:3]) < 0.0002 and np.linalg.norm(error[3:]) < 0.001:
                return q
            step = jac.T@np.linalg.solve(jac@jac.T+0.002**2*np.eye(6), error)
            step *= min(1, 0.12/max(np.max(np.abs(step)), 1e-12))
            q = np.clip(q+step, self.bounds[:, 0]+0.05, self.bounds[:, 1]-0.05)
        raise ValueError('IK non convergente: percorso rifiutato')


def segment_box(a, b, low, high):
    direction = b-a
    near, far = 0., 1.
    for i in range(3):
        if abs(direction[i]) < 1e-12:
            if a[i] < low[i] or a[i] > high[i]:
                return False
        else:
            t1, t2 = sorted([(low[i]-a[i])/direction[i], (high[i]-a[i])/direction[i]])
            near, far = max(near,t1), min(far,t2)
            if near > far:
                return False
    return True


def obstacles(world_path, *, include_storage=False):
    root = ET.parse(world_path).getroot()
    names = ['workbench', 'ur5e_pedestal']
    if include_storage:
        names.extend(['sample_storage', 'sample_storage_b'])
    result = []
    for name in names:
        model = root.find(f"./world/model[@name='{name}']")
        if model is None:
            continue
        link = model.find('link')
        for collision in link.findall('collision'):
            pose = sdf_pose(model) @ sdf_pose(link) @ sdf_pose(collision)
            if not np.allclose(pose[:3, :3], np.eye(3), atol=1e-8):
                raise ValueError('Ostacoli ruotati: controllo AABB non applicabile')
            size = np.fromstring(collision.findtext('geometry/box/size'), sep=' ')
            result.append((name, pose[:3, 3] - size/2, pose[:3, 3] + size/2))
    return result


def check_path(model, seed, target, arm_in_map, boxes, progress=lambda: None, *, yaw_delta=0.0):
    start = model.fk(seed)[0][:3, 3]
    high = np.array([target[0], target[1], start[2]])
    return check_waypoints(model, seed, (high, target), arm_in_map, boxes, progress, yaw_delta=yaw_delta)[:3]


def check_waypoints(model, seed, waypoints, arm_in_map, boxes, progress=lambda: None, *, yaw_delta=0.0):
    actual = model.fk(seed)[0]
    orientation = actual[:3, :3]
    points = (actual[:3, 3], *waypoints)
    q = seed.copy()
    min_margin = float('inf')
    max_step = 0.
    count = 0
    for segment, (begin, end) in enumerate(zip(points, points[1:])):
        for fraction in np.linspace(0,1,101):
            desired = begin+(end-begin)*fraction
            previous = q.copy()
            yaw_fraction = fraction if segment == 0 else 1.0
            desired_orientation = rz(yaw_delta * yaw_fraction) @ orientation
            q = model.ik(desired, desired_orientation, q)
            max_step = max(max_step,float(np.max(np.abs(q-previous))))
            if np.max(np.abs(q-previous)) > 0.08:
                raise ValueError('Salto nella soluzione IK: percorso rifiutato')
            margin = min(np.min(q-model.bounds[:,0]),np.min(model.bounds[:,1]-q))
            min_margin = min(min_margin,float(margin))
            if margin < 0.08:
                raise ValueError('Margine ai limiti dei giunti insufficiente')
            _,jac,points = model.fk(q)
            if np.linalg.svd(jac,compute_uv=False)[-1] < 0.015:
                raise ValueError('Percorso prossimo a singolarita')
            check_clearance(points, arm_in_map, boxes)
            count+=1
            progress()
    return count, min_margin, max_step, q


def check_clearance(points, arm_in_map, boxes):
    world = (arm_in_map[:3,:3]@points.T).T+arm_in_map[:3,3]
    # Skip base-to-shoulder: it is intentionally attached to the pedestal.
    for a,b in zip(world[1:-1],world[2:]):
        if np.linalg.norm(a-b) < 1e-6:
            continue
        radius = 0.065
        if min(a[2],b[2])-radius < 0.02:
            raise ValueError('Margine dal pavimento insufficiente')
        for name,lo,hi in boxes:
            if segment_box(a,b,lo-radius,hi+radius):
                raise ValueError(f'Possibile collisione con {name}')

def check_joint_path(model, start, goal, arm_in_map, boxes, progress=lambda: None):
    for fraction in np.linspace(0, 1, 101):
        q = start + fraction * (goal - start)
        if np.any(q < model.bounds[:, 0] + .08) or np.any(q > model.bounds[:, 1] - .08):
            raise ValueError('Rientro HOME troppo vicino a un limite articolare')
        check_clearance(model.fk(q)[2], arm_in_map, boxes)
        progress()
