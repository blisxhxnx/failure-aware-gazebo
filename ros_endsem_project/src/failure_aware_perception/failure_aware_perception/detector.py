"""RGB-D object detector (pure functions; no ROS) -- colour segmentation + depth back-projection.

Pipeline per frame
  1. HSV segmentation per scene colour (scene.yaml `colors`, two ranges allowed for red), morphological
     opening, connected components (min pixel area).
  2. Depth: only finite pixels inside the sensor clip range are used; components with too little
     valid depth are rejected.
  3. Back-projection of every valid pixel with the camera intrinsics K into the optical frame, then
     into the world frame with T_world_optical (from TF).
  4. Workspace gate in 3-D (bench area, height above the table) -> rejects furniture of the same
     colour (e.g. the yellow/red e-stop box), reflections and far background.
  5. Geometry: top face = points within `top_band` of the highest point (robust 95th percentile);
     centre xy = mean of the top face; footprint and yaw from PCA of the top face; height = top - table.
  6. Classification: colour selects the candidate classes; the size library (scene.yaml) picks the
     best match. A blob of a known colour that matches no known object, or a second blob of an already
     used colour, becomes an 'unknown_<color>_<n>' object (treated as an obstacle downstream).
  7. Confidence = depth validity * size agreement * pixel completeness (observed pixels / pixels the
     object should cover from this viewpoint). Completeness < `occlusion_ratio` => partially occluded.

SAM 2.1 / learned segmentation: not used (no GPU, no torch, no weights in this VM). The backend is a
parameter ('hsv') so a learned mask generator can replace step 1 without touching steps 2-7.
"""
import math

import cv2
import numpy as np


class ObjectModel:
    def __init__(self, oid, cls, color, size, shape='box'):
        self.id, self.cls, self.color, self.shape = oid, cls, color, shape
        self.size = np.asarray(size, float)       # x y z (cylinder: d d h)


def models_from_scene(scene):
    ms = [ObjectModel(o['id'], o['class'], o['color'], o['size'], o.get('shape', 'box')) for o in scene['objects']]
    ob = scene['dynamic_obstacle']
    ms.append(ObjectModel(ob['id'], ob['class'], ob['color'], ob['size'], 'box'))
    return ms


class Detection:
    __slots__ = ('id', 'cls', 'color', 'center', 'size', 'yaw', 'confidence', 'pixels', 'expected_pixels',
                 'valid_depth', 'size_score', 'bbox', 'partial', 'known')

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}


def projected_pixels(model_size, center, yaw, cam_pos, fx, fy):
    """Expected number of image pixels covered by a box seen from cam_pos (sum of |n.d| * face area)."""
    d = np.asarray(center, float) - np.asarray(cam_pos, float)
    dist = float(np.linalg.norm(d))
    if dist < 1e-6:
        return 0.0
    d /= dist
    c, s = math.cos(yaw), math.sin(yaw)
    dx = abs(c * d[0] + s * d[1])      # direction in object frame
    dy = abs(-s * d[0] + c * d[1])
    dz = abs(d[2])
    sx, sy, sz = model_size
    area = sx * sy * dz + sy * sz * dx + sx * sz * dy
    return area * fx * fy / (dist * dist)


class RGBDDetector:
    def __init__(self, scene, min_area=12, top_band=0.006, min_valid_depth=0.5, occlusion_ratio=0.55,
                 depth_range=(0.10, 3.0), workspace=None, max_radius=0.38):
        self.scene = scene
        self.models = models_from_scene(scene)
        self.colors = {c: [np.array(r, np.int32) for r in rngs] for c, rngs in scene['colors'].items()}
        tbl = scene['scene']['table']
        self.table_z = float(tbl['top_z'])
        cx, cy = tbl['center']
        sx, sy = tbl['size']
        # bench area (minus a 2 cm rim) and height band above the table top
        self.ws = workspace or dict(x=(cx - sx / 2 + 0.02, cx + sx / 2 - 0.02),
                                    y=(cy - sy / 2 + 0.02, cy + sy / 2 - 0.02),
                                    z=(self.table_z - 0.01, self.table_z + 0.45))
        self.base_xy = np.asarray(scene['scene']['robot_mount']['xyz'][:2], float)
        self.max_radius = float(max_radius)          # beyond the arm's reach (280 mm) + margin
        self.min_area = int(min_area)
        self.merge_dist = 0.05
        self.top_band = float(top_band)
        self.min_valid = float(min_valid_depth)
        self.occ_ratio = float(occlusion_ratio)
        self.drange = depth_range
        self.kernel = np.ones((3, 3), np.uint8)

    # ------------------------------------------------------------ segmentation
    def masks(self, rgb):
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        out = {}
        for color, ranges in self.colors.items():
            m = np.zeros(hsv.shape[:2], np.uint8)
            for r in ranges:
                m |= cv2.inRange(hsv, r[:3].astype(np.uint8), r[3:].astype(np.uint8))
            out[color] = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.kernel)
        return out

    # ------------------------------------------------------------ main
    def detect(self, rgb, depth, K, T_world_opt):
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        R, t = T_world_opt[:3, :3], T_world_opt[:3, 3]
        valid = np.isfinite(depth) & (depth > self.drange[0]) & (depth < self.drange[1])
        dets = []
        used_colors = {}
        for color, mask in self.masks(rgb).items():
            n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
            comps = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= self.min_area]
            comps.sort(key=lambda i: -stats[i, cv2.CC_STAT_AREA])
            # back-project + gate each component, then MERGE same-colour components that belong to one physical
            # object (e.g. the pillar split in two by the arm in front of it): 3-D centres within merge_dist
            clusters = []
            for i in comps:
                b = self._backproject(labels == i, stats[i], depth, valid, fx, fy, cx, cy, R, t)
                if b is None:
                    continue
                for c in clusters:
                    if np.linalg.norm(np.median(c[0], axis=0)[:2] - np.median(b[0], axis=0)[:2]) < self.merge_dist:
                        x0, y0 = min(c[3][0], b[3][0]), min(c[3][1], b[3][1])
                        x1 = max(c[3][0] + c[3][2], b[3][0] + b[3][2])
                        y1 = max(c[3][1] + c[3][3], b[3][1] + b[3][3])
                        c[0] = np.vstack([c[0], b[0]])
                        c[2] = (c[2] * c[1] + b[2] * b[1]) / (c[1] + b[1])
                        c[1] += b[1]
                        c[3] = (x0, y0, x1 - x0, y1 - y0)
                        break
                else:
                    clusters.append(list(b))
            for P, pix, vfrac, bbox in clusters:
                d = self._analyze(P, pix, vfrac, bbox, color, used_colors, t, fx, fy)
                if d is not None:
                    dets.append(d)
        return dets

    def _backproject(self, comp, st, depth, valid, fx, fy, cx, cy, R, t):
        """Pixels of one component -> world points (valid depth only) or None if rejected by the gates."""
        vs, us = np.nonzero(comp)
        pix = len(us)
        ok = valid[vs, us]
        vfrac = float(ok.mean()) if pix else 0.0
        if vfrac < self.min_valid or ok.sum() < self.min_area // 2:
            return None
        u, v, z = us[ok].astype(np.float64), vs[ok].astype(np.float64), depth[vs[ok], us[ok]].astype(np.float64)
        P_opt = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)
        P = P_opt @ R.T + t
        # 3-D workspace gate (reject furniture / background of the same colour)
        med = np.median(P, axis=0)
        if not (self.ws['x'][0] <= med[0] <= self.ws['x'][1] and self.ws['y'][0] <= med[1] <= self.ws['y'][1]
                and self.ws['z'][0] <= med[2] <= self.ws['z'][1]):
            return None
        if float(np.linalg.norm(med[:2] - self.base_xy)) > self.max_radius:   # e.g. e-stop box on the bench
            return None
        bbox = (int(st[cv2.CC_STAT_LEFT]), int(st[cv2.CC_STAT_TOP]), int(st[cv2.CC_STAT_WIDTH]),
                int(st[cv2.CC_STAT_HEIGHT]))
        return P, pix, vfrac, bbox

    def _analyze(self, P, pix, vfrac, bbox, color, used_colors, t, fx, fy):
        top = float(np.percentile(P[:, 2], 95))
        T = P[P[:, 2] >= top - self.top_band]
        if len(T) < 3:
            T = P
        cxy = T[:, :2].mean(axis=0)
        # footprint + yaw: minimum-area rectangle of the top face (PCA is ill-defined for squares)
        (_, _), (rw, rh), ang = cv2.minAreaRect((T[:, :2] * 1000.0).astype(np.float32))
        ext = np.array([max(rw, rh), min(rw, rh)]) / 1000.0
        yaw = math.radians(ang) + (0.0 if rw >= rh else math.pi / 2)    # yaw of the LONG side
        height = top - self.table_z
        on_table = height < 0.30
        # classification by colour + size
        best, best_score = None, 0.0
        for m in self.models:
            if m.color != color:
                continue
            exp_h = m.size[2]
            exp_fp = np.sort(m.size[:2])[::-1]
            sh = math.exp(-abs(height - exp_h) / 0.015) if on_table else 0.6
            sf = math.exp(-float(np.abs(np.sort(ext)[::-1] - exp_fp).sum()) / 0.03)
            score = 0.6 * sh + 0.4 * sf
            if score > best_score:
                best, best_score = m, score
        det = Detection()
        det.color = color
        det.yaw = yaw
        det.pixels = pix
        det.valid_depth = vfrac
        det.bbox = tuple(int(v) for v in bbox)
        cam_pos = t
        # scene colours are unique per object: the FIRST blob of a known colour is that object even when its
        # size looks wrong (held in the air under the cup, partially occluded); only a second blob of the same
        # colour is a genuinely new/unknown object
        first_of_colour = best is not None and best.id not in used_colors.get(color, set())
        if first_of_colour:
            used_colors.setdefault(color, set()).add(best.id)
            det.id, det.cls, det.known = best.id, best.cls, True
            det.size = best.size.copy()
            if best.size[0] < best.size[1]:                     # measured yaw is along the LONG side
                yaw += math.pi / 2
            # symmetric footprints: report yaw modulo the symmetry (pi/2 square, pi rectangle)
            sym = math.pi / 2 if abs(best.size[0] - best.size[1]) < 1e-6 else math.pi
            yaw = (yaw + sym / 2) % sym - sym / 2
            det.yaw = yaw
            # resting on the table (measured top agrees with the model height): use the known contact
            # plane -- removes the upward bias of the noisy top-face percentile
            if abs(height - best.size[2]) < 0.015:
                cz = self.table_z + best.size[2] / 2
            else:
                cz = top - best.size[2] / 2
            det.size_score = max(best_score, 0.3)
        else:
            k = len(used_colors.setdefault('_unknown_' + color, set()))
            used_colors['_unknown_' + color].add(k)
            det.id, det.cls, det.known = f'unknown_{color}_{k}', 'unknown', False
            det.size = np.array([max(ext[0], 0.01), max(ext[1], 0.01), max(height, 0.01)])
            cz = top - det.size[2] / 2
            det.size_score = 0.5
        det.center = np.array([cxy[0], cxy[1], cz])
        det.expected_pixels = projected_pixels(det.size, det.center, det.yaw, cam_pos, fx, fy)
        completeness = min(1.0, pix / max(det.expected_pixels, 1.0))
        det.partial = completeness < self.occ_ratio
        det.confidence = float(max(0.0, min(1.0, vfrac * det.size_score * (0.4 + 0.6 * completeness))))
        return det


def draw_debug(rgb, dets):
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
    for d in dets:
        x, y, w, h = d.bbox
        col = (0, 200, 0) if d.known and not d.partial else (0, 165, 255)
        cv2.rectangle(img, (x, y), (x + w, y + h), col, 1)
        cv2.putText(img, f'{d.id} {d.confidence:.2f}', (x, max(y - 3, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.33, col, 1)
    return img
