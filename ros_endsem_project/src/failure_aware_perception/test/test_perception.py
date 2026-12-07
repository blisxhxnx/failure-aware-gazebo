"""Perception unit tests on a REAL recorded Gazebo RGB-D frame (test/data/gazebo_frame_home.npz:
rgb, depth (32FC1 m), K, T_world_optical from TF, simulator ground-truth positions for grading only)."""
import math
import os

import numpy as np
import pytest
import yaml

from failure_aware_perception import tracker as trk
from failure_aware_perception.detector import RGBDDetector

HERE = os.path.dirname(__file__)
SCENE = os.path.join(HERE, '..', '..', 'failure_aware_bringup', 'config', 'scene.yaml')


@pytest.fixture(scope='module')
def frame():
    f = np.load(os.path.join(HERE, 'data', 'gazebo_frame_home.npz'))
    return {k: f[k] for k in f.files}


@pytest.fixture(scope='module')
def scene():
    with open(SCENE) as fh:
        return yaml.safe_load(fh)


@pytest.fixture(scope='module')
def dets(frame, scene):
    return RGBDDetector(scene).detect(frame['rgb'], frame['depth'], frame['K'], frame['T'])


def test_detects_all_five_objects_and_nothing_else(dets, scene):
    ids = sorted(d.id for d in dets)
    assert ids == sorted(o['id'] for o in scene['objects'])      # e-stop box (yellow/red) rejected by 3-D gate


def test_localisation_error_below_1cm(dets, frame):
    gt = dict(zip(frame['gt_names'], frame['gt_pos']))
    for d in dets:
        err = np.linalg.norm(d.center - gt[d.id])
        assert err < 0.010, f'{d.id}: {err * 1000:.1f} mm'


def test_classes_and_confidence(dets, scene):
    cls = {o['id']: o['class'] for o in scene['objects']}
    for d in dets:
        assert d.cls == cls[d.id] and d.known
        assert 0.5 < d.confidence <= 1.0 and not d.partial


def test_yaw_of_elongated_objects(dets, scene):
    yaw = {o['id']: o['yaw'] for o in scene['objects']}
    for d in dets:
        if d.id in ('yellow_block', 'purple_plate'):                # rectangular -> yaw mod pi is observable
            e = (d.yaw - yaw[d.id] + math.pi / 2) % math.pi - math.pi / 2
            assert abs(e) < math.radians(12), f'{d.id}: {math.degrees(e):.1f} deg'


def test_invalid_depth_rejects_detection(frame, scene):
    depth = frame['depth'].copy()
    depth[:] = np.nan                                               # sensor returns no depth at all
    assert RGBDDetector(scene).detect(frame['rgb'], depth, frame['K'], frame['T']) == []


def _pixel_box(d, frame):
    x, y, w, h = d.bbox
    return slice(y, y + h), slice(x, x + w)


def test_visibility_classifies_visible_occluded_empty(dets, frame):
    d = next(x for x in dets if x.id == 'red_cube')
    K, T = frame['K'], frame['T']
    assert trk.depth_visibility(frame['depth'], K, T, d.center, d.size) == 'visible'
    occl = frame['depth'].copy()
    ys, xs = _pixel_box(d, frame)
    occl[ys, xs] -= 0.10                                            # something 10 cm in front (arm)
    assert trk.depth_visibility(occl, K, T, d.center, d.size) == 'occluded'
    empty = frame['depth'].copy()
    empty[ys, xs] += d.size[2] * 1.2                                # we see the table behind the cube
    assert trk.depth_visibility(empty, K, T, d.center, d.size) == 'empty'
    far = d.center + np.array([0.0, 2.0, 0.0])
    assert trk.depth_visibility(frame['depth'], K, T, far, d.size) == 'out_of_view'


def test_tracker_occlusion_vs_removal(dets):
    t = trk.Tracker(confirm_hits=2, removal_frames=3)
    t.update(dets, 0.0)
    t.update(dets, 0.25)
    assert all(x.status == trk.TRACKED for x in t.tracks.values())
    others = [d for d in dets if d.id != 'red_cube']
    for k in range(5):                                               # arm in front: never LOST
        t.update(others, 0.5 + 0.25 * k, visibility=lambda c, s: 'occluded')
    assert t.tracks['red_cube'].status == trk.OCCLUDED
    for k in range(2):
        t.update(others, 2.0 + 0.25 * k, visibility=lambda c, s: 'empty')
    assert t.tracks['red_cube'].status == trk.OCCLUDED              # 2 frames of evidence: not yet
    t.update(others, 2.5, visibility=lambda c, s: 'empty')
    assert t.tracks['red_cube'].status == trk.LOST
    assert ('lost', 'red_cube', None) in t.events
    t.update(dets, 3.0)                                              # put back -> revived
    assert ('reappeared', 'red_cube', None) in t.events


def test_tracker_held_object_follows_tcp(dets):
    t = trk.Tracker()
    t.update(dets, 0.0)
    t.update(dets, 0.25)
    others = [d for d in dets if d.id != 'blue_cube']
    t.update(others, 0.5, held_id='blue_cube', tcp=(0.1, 0.1, 0.9))
    b = t.tracks['blue_cube']
    assert b.status == trk.HELD and np.allclose(b.center, (0.1, 0.1, 0.9 - b.size[2] / 2))


def test_tracker_movement_follows_immediately(dets):
    t = trk.Tracker()
    t.update(dets, 0.0)
    moved = []
    for d in dets:
        if d.id == 'green_cylinder':
            import copy
            d = copy.copy(d)
            d.center = d.center + np.array([0.05, 0.0, 0.0])
        moved.append(d)
    t.update(moved, 0.25)
    g = t.tracks['green_cylinder']
    assert g.center[0] == pytest.approx([d for d in moved if d.id == 'green_cylinder'][0].center[0])
    assert g.velocity[0] > 0.05


def test_split_blob_is_merged_into_one_object(scene):
    """Real frame with the pillar standing in the workspace; an occluder band splits its image blob in two.
    Same-colour parts within 5 cm in 3-D must be merged: one pillar, no phantom 'unknown_orange_*'."""
    f = np.load(os.path.join(HERE, 'data', 'gazebo_frame_pillar_arm.npz'))
    rgb = f['rgb'].copy()
    rgb[120:135, 250:300] = (230, 230, 230)
    ids = [d.id for d in RGBDDetector(scene).detect(rgb, f['depth'], f['K'], f['T'])]
    assert ids.count('orange_pillar') == 1 and not any(i.startswith('unknown_') for i in ids)
