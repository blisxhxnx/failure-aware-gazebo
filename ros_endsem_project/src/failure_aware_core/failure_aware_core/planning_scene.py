"""MoveIt planning-scene synchronisation: static furniture from scene.yaml + perceived objects.

Only changes larger than `tol` are sent (apply_planning_scene diffs), held objects are attached to the
TCP by the supervisor and therefore skipped here, LOST objects are removed.
"""
import numpy as np
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive

from failure_aware_core.common import WORLD_FRAME, quat_from_rpy


def box_object(oid, center, size, yaw=0.0, cylinder=False):
    co = CollisionObject()
    co.id = oid
    co.header.frame_id = WORLD_FRAME
    prim = SolidPrimitive()
    if cylinder:
        prim.type = SolidPrimitive.CYLINDER
        prim.dimensions = [float(size[2]), float(max(size[0], size[1])) / 2]
    else:
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(s) for s in size]
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in center)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat_from_rpy(0, 0, yaw)
    co.primitives = [prim]
    co.primitive_poses = [p]
    co.operation = CollisionObject.ADD
    return co


def static_objects(scene):
    sc = scene['scene']
    t = sc['table']
    tz = t['top_z']
    out = [box_object('table', (t['center'][0], t['center'][1], tz - 0.02), (t['size'][0], t['size'][1], 0.04))]
    tr = sc['place_tray']
    cx, cy = tr['center']
    lx, ly, h = tr['size']
    w = tr['wall']
    out.append(box_object('place_tray_base', (cx, cy, tz + 0.002), (lx, ly, 0.004)))
    for i, (dx, dy, sx, sy) in enumerate([(lx / 2 - w / 2, 0, w, ly), (-lx / 2 + w / 2, 0, w, ly),
                                          (0, ly / 2 - w / 2, lx, w), (0, -ly / 2 + w / 2, lx, w)]):
        out.append(box_object(f'place_tray_wall_{i}', (cx + dx, cy + dy, tz + h / 2), (sx, sy, h)))
    return out


class SceneSync:
    def __init__(self, moveit_client, scene, tol=0.005):
        self.mc = moveit_client
        self.scene = scene
        self.tol = tol
        self.known = {}          # id -> (center, size)
        self.static_done = False

    def ensure_static(self):
        if self.static_done:
            return True
        ps = PlanningScene()
        ps.world.collision_objects = static_objects(self.scene)
        self.static_done = self.mc.apply_scene(ps)
        return self.static_done

    def update(self, objects, skip=()):
        """objects: iterable of PerceptionObject. Returns number of changed collision objects."""
        cos = []
        seen = set()
        for o in objects:
            if o.id in skip:
                continue
            if o.detection_status == 3:                # LOST
                continue
            p = o.pose.pose.position
            c = np.array([p.x, p.y, p.z])
            s = np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z])
            seen.add(o.id)
            k = self.known.get(o.id)
            if k is not None and np.linalg.norm(k[0] - c) < self.tol and np.allclose(k[1], s, atol=self.tol):
                continue
            q = o.pose.pose.orientation
            yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            cos.append(box_object(o.id, c, s, yaw, cylinder=(o.object_class == 'cylinder')))
            self.known[o.id] = (c, s)
        for oid in list(self.known):
            if oid not in seen and oid not in skip:
                rm = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
                rm.header.frame_id = WORLD_FRAME
                cos.append(rm)
                del self.known[oid]
        if not cos:
            return 0
        ps = PlanningScene()
        ps.world.collision_objects = cos
        self.mc.apply_scene(ps)
        return len(cos)

    def forget(self, oid):
        self.known.pop(oid, None)
