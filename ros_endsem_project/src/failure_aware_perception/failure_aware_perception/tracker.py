"""Multi-object tracker with occlusion reasoning (pure Python; no ROS).

States (PerceptionObject.STATUS_*): TENTATIVE -> TRACKED <-> OCCLUDED -> LOST, and HELD (object on the
suction cup, reported by the supervisor).

When a tracked object is NOT detected in a frame, the depth image decides why
(visibility(center, size) callback, see depth_visibility()):
  * 'occluded'    something is in front of it (measured depth clearly shorter than expected)
                  -> OCCLUDED, the last pose is kept (temporary detection loss, robot arm in the way);
  * 'out_of_view' projects outside the image                 -> OCCLUDED;
  * 'empty'       the camera sees the surface BEHIND the object's location -> evidence of absence;
                  after `removal_frames` consecutive such frames -> LOST (object removed).
A LOST track that is detected again is revived (it was moved/put back).
"""
import math

import numpy as np

TENTATIVE, TRACKED, OCCLUDED, LOST, HELD = 0, 1, 2, 3, 4
STATUS_NAMES = {0: 'TENTATIVE', 1: 'TRACKED', 2: 'OCCLUDED', 3: 'LOST', 4: 'HELD'}


class Track:
    def __init__(self, det, stamp):
        self.id, self.cls, self.color, self.known = det.id, det.cls, det.color, det.known
        self.center = np.array(det.center, float)
        self.size = np.array(det.size, float)
        self.yaw = float(det.yaw)
        self.confidence = float(det.confidence)
        self.partial = bool(det.partial)
        self.pixels = int(det.pixels)
        self.status = TENTATIVE
        self.hits = 1
        self.empty_frames = 0
        self.first_seen = self.last_seen = self.last_update = stamp
        self.velocity = np.zeros(3)
        self.lost_since = None

    def update(self, det, stamp, alpha):
        dt = max(stamp - self.last_update, 1e-3)
        new = np.array(det.center, float)
        jump = float(np.linalg.norm(new - self.center))
        prev = self.center.copy()
        # small displacement = measurement noise -> smooth; large = real motion -> follow immediately
        self.center = new if jump > 0.01 else (1 - alpha) * self.center + alpha * new
        v = (self.center - prev) / dt
        self.velocity = 0.5 * self.velocity + 0.5 * v
        self.size = np.array(det.size, float)
        self.yaw = float(det.yaw)
        self.confidence = 0.7 * self.confidence + 0.3 * float(det.confidence)
        self.partial = bool(det.partial)
        self.pixels = int(det.pixels)
        self.hits += 1
        self.empty_frames = 0
        self.last_seen = self.last_update = stamp
        self.lost_since = None


class Tracker:
    def __init__(self, confirm_hits=2, removal_frames=3, lost_keep_s=10.0, assoc_dist=0.06, alpha=0.5,
                 occluded_decay=0.97):
        self.tracks = {}
        self.confirm_hits = confirm_hits
        self.removal_frames = removal_frames
        self.lost_keep_s = lost_keep_s
        self.assoc_dist = assoc_dist
        self.alpha = alpha
        self.occluded_decay = occluded_decay
        self.events = []        # (kind, track_id, info) produced by the last update()

    def _match_unknown(self, det):
        best, bd = None, self.assoc_dist
        for t in self.tracks.values():
            if t.known or t.color != det.color:
                continue
            d = float(np.linalg.norm(t.center[:2] - det.center[:2]))
            if d < bd:
                best, bd = t, d
        return best

    def update(self, dets, stamp, visibility=None, held_id='', tcp=None):
        self.events = []
        seen = set()
        for d in dets:
            t = self.tracks.get(d.id) if d.known else self._match_unknown(d)
            if t is None:
                t = Track(d, stamp)
                self.tracks[t.id] = t
                self.events.append(('new', t.id, None))
            else:
                was = t.status
                t.update(d, stamp, self.alpha)
                if was == LOST:
                    self.events.append(('reappeared', t.id, None))
            seen.add(t.id)
            if t.id == held_id:
                t.status = HELD
            elif t.hits >= self.confirm_hits:
                if t.status != TRACKED:
                    self.events.append(('confirmed' if t.status == TENTATIVE else 'visible', t.id, None))
                t.status = TRACKED
        for t in list(self.tracks.values()):
            if t.id in seen:
                continue
            if t.id == held_id:
                t.status = HELD
                if tcp is not None:                         # hangs below the cup
                    t.center = np.asarray(tcp, float) - np.array([0.0, 0.0, t.size[2] / 2])
                t.last_update = stamp
                continue
            if t.status == LOST:
                if stamp - (t.lost_since or stamp) > self.lost_keep_s:
                    del self.tracks[t.id]
                    self.events.append(('dropped', t.id, None))
                continue
            vis = visibility(t.center, t.size) if visibility else 'occluded'
            if vis == 'empty':
                t.empty_frames += 1
                if t.empty_frames >= self.removal_frames or t.status == TENTATIVE:
                    t.status = LOST
                    t.lost_since = stamp
                    self.events.append(('lost', t.id, None))
            else:
                if t.status != OCCLUDED:
                    self.events.append(('occluded', t.id, vis))
                t.status = OCCLUDED
                t.empty_frames = 0
                t.confidence *= self.occluded_decay
            t.velocity *= 0.5
        return self.events


def depth_visibility(depth, K, T_world_opt, center, size, margin=0.025, sample=2):
    """Classify a tracked object's location in the current depth image.
    Returns 'out_of_view' | 'occluded' | 'empty' | 'visible'."""
    T_opt_world = np.linalg.inv(T_world_opt)
    top = np.asarray(center, float) + np.array([0.0, 0.0, size[2] / 2])
    pc = T_opt_world[:3, :3] @ top + T_opt_world[:3, 3]
    if pc[2] <= 0.05:
        return 'out_of_view'
    u = K[0, 0] * pc[0] / pc[2] + K[0, 2]
    v = K[1, 1] * pc[1] / pc[2] + K[1, 2]
    h, w = depth.shape
    if not (sample <= u < w - sample and sample <= v < h - sample):
        return 'out_of_view'
    ui, vi = int(round(u)), int(round(v))
    patch = depth[vi - sample:vi + sample + 1, ui - sample:ui + sample + 1]
    patch = patch[np.isfinite(patch)]
    if patch.size == 0:
        return 'occluded'
    d = float(np.median(patch))
    expected = float(np.linalg.norm(pc))          # range to the object's top centre
    ray_z = pc[2] / expected                      # depth image stores z, not range
    exp_z = expected * ray_z
    if d < exp_z - margin:
        return 'occluded'
    if d > exp_z + 0.006:      # we see through to the table behind
        return 'empty'
    return 'visible'
