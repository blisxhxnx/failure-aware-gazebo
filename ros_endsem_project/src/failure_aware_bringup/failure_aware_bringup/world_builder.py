#!/usr/bin/env python3
"""Generate the Gazebo Fortress laboratory world (SDF 1.8) from config/scene.yaml.

The world is generated (not hand-written) so that object poses, the bench, the tray and the
camera layout have a single source of truth shared with perception, planning and scenarios.

Usage:  ros2 run failure_aware_bringup build_world --scene <scene.yaml> --out <world.sdf>
"""
import argparse
import math
import os
import sys

import yaml

COLORS = {
    'red': (0.80, 0.06, 0.05), 'blue': (0.05, 0.22, 0.85), 'green': (0.06, 0.62, 0.18),
    'yellow': (0.95, 0.80, 0.05), 'purple': (0.50, 0.12, 0.70), 'orange': (1.00, 0.30, 0.00),
}


def _mat(rgb, spec=0.25, emissive=0.0):
    r, g, b = rgb
    return (f'<material><ambient>{r*0.6:.3f} {g*0.6:.3f} {b*0.6:.3f} 1</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>{spec} {spec} {spec} 1</specular>'
            f'<emissive>{r*emissive:.3f} {g*emissive:.3f} {b*emissive:.3f} 1</emissive></material>')


def _box_inertia(m, x, y, z):
    return (f'<inertial><mass>{m}</mass><inertia><ixx>{m*(y*y+z*z)/12:.3e}</ixx><iyy>{m*(x*x+z*z)/12:.3e}</iyy>'
            f'<izz>{m*(x*x+y*y)/12:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


def _cyl_inertia(m, r, h):
    ixx = m * (3 * r * r + h * h) / 12
    return (f'<inertial><mass>{m}</mass><inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy>'
            f'<izz>{m*r*r/2:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')


SURFACE = ('<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction>'
           '<contact><ode><kp>1e5</kp><kd>10</kd><max_vel>0.1</max_vel><min_depth>0.0005</min_depth></ode></contact></surface>')


def static_box(name, xyz, size, rgb, spec=0.2, collide=True, rpy=(0, 0, 0)):
    sx, sy, sz = size
    geo = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    col = f'<collision name="c">{geo}{SURFACE}</collision>' if collide else ''
    return (f'<model name="{name}"><static>true</static><pose>{xyz[0]} {xyz[1]} {xyz[2]} {rpy[0]} {rpy[1]} {rpy[2]}</pose>'
            f'<link name="link">{col}<visual name="v">{geo}{_mat(rgb, spec)}</visual></link></model>')


def graspable(obj, table_z):
    sx, sy, sz = obj['size']
    x, y = obj['xy']
    rgb = COLORS[obj['color']]
    m = obj.get('mass', 0.03)
    if obj['shape'] == 'cylinder':
        r = sx / 2
        geo = f'<geometry><cylinder><radius>{r}</radius><length>{sz}</length></cylinder></geometry>'
        inertia = _cyl_inertia(m, r, sz)
    else:
        geo = f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        inertia = _box_inertia(m, sx, sy, sz)
    z = table_z + sz / 2 + 0.0005
    return (f'<model name="{obj["id"]}"><pose>{x} {y} {z:.4f} 0 0 {obj.get("yaw", 0.0)}</pose>'
            f'<link name="link">{inertia}<collision name="c">{geo}{SURFACE}</collision>'
            f'<visual name="v">{geo}{_mat(rgb, 0.35)}</visual></link></model>')


def build(scene_cfg, shadows=None):
    sc = scene_cfg['scene']
    tz = sc['table']['top_z']
    tcx, tcy = sc['table']['center']
    tsx, tsy = sc['table']['size']
    parts = []
    # ---------------- room ----------------
    parts.append(static_box('lab_floor', (0.4, 0, -0.005), (8, 8, 0.01), (0.42, 0.44, 0.46), 0.05))
    # floor safety marking around the bench (yellow/black lines, visual only)
    for i, (dx, dy, lx, ly) in enumerate([(0, tsy/2+0.35, tsx+0.7, 0.05), (0, -tsy/2-0.35, tsx+0.7, 0.05),
                                           (tsx/2+0.35, 0, 0.05, tsy+0.75), (-tsx/2-0.35, 0, 0.05, tsy+0.75)]):
        parts.append(static_box(f'safety_line_{i}', (tcx+dx, tcy+dy, 0.0006), (lx, ly, 0.001), (0.95, 0.78, 0.05), 0.0, False))
    parts.append(static_box('wall_back', (-1.6, 0, 1.5), (0.1, 8, 3.0), (0.86, 0.87, 0.88), 0.05))
    parts.append(static_box('wall_side_l', (0.4, 3.0, 1.5), (4.0, 0.1, 3.0), (0.80, 0.82, 0.84), 0.05))
    parts.append(static_box('wall_stripe', (-1.54, 0, 1.05), (0.01, 8, 0.12), (0.10, 0.32, 0.58), 0.1, False))
    # ---------------- workbench ----------------
    top_th = 0.04
    parts.append(static_box('bench_top', (tcx, tcy, tz - top_th/2), (tsx, tsy, top_th), (0.30, 0.32, 0.34), 0.3))
    parts.append(static_box('bench_mat', (tcx+0.05, tcy, tz + 0.0005), (tsx-0.25, tsy-0.12, 0.001), (0.16, 0.36, 0.30), 0.05, False))
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        parts.append(static_box(f'bench_leg_{i}', (tcx + sx*(tsx/2-0.05), tcy + sy*(tsy/2-0.05), (tz-top_th)/2),
                                (0.05, 0.05, tz-top_th), (0.55, 0.57, 0.60), 0.4))
    parts.append(static_box('bench_shelf', (tcx, tcy, 0.15), (tsx-0.1, tsy-0.1, 0.02), (0.30, 0.32, 0.34), 0.2))
    parts.append(static_box('bench_rail', (tcx - tsx/2 - 0.0, tcy, tz + 0.02), (0.02, tsy, 0.04), (0.55, 0.57, 0.60), 0.4))
    # ---------------- place tray ----------------
    tr = sc['place_tray']
    cx, cy = tr['center']
    lx, ly, h = tr['size']
    w = tr['wall']
    tray_rgb = (0.85, 0.86, 0.88)
    parts.append(static_box('place_tray_base', (cx, cy, tz + 0.002), (lx, ly, 0.004), tray_rgb, 0.2))
    for i, (dx, dy, sx, sy) in enumerate([(lx/2 - w/2, 0, w, ly), (-lx/2 + w/2, 0, w, ly),
                                           (0, ly/2 - w/2, lx, w), (0, -ly/2 + w/2, lx, w)]):
        parts.append(static_box(f'place_tray_wall_{i}', (cx+dx, cy+dy, tz + h/2), (sx, sy, h), tray_rgb, 0.2))
    # ---------------- objects ----------------
    for obj in scene_cfg['objects']:
        parts.append(graspable(obj, tz))
    # ---------------- dynamic obstacle (kinematic, moved by the scenario runner) -------------
    ob = scene_cfg['dynamic_obstacle']
    ox, oy = ob['parked_xy']
    osx, osy, osz = ob['size']
    geo = f'<geometry><box><size>{osx} {osy} {osz}</size></box></geometry>'
    parts.append(f'<model name="{ob["id"]}"><static>true</static><pose>{ox} {oy} {tz + osz/2 + 0.001} 0 0 0</pose>'
                 f'<link name="link"><collision name="c">{geo}</collision><visual name="v">{geo}{_mat(COLORS[ob["color"]], 0.05)}</visual>'
                 f'</link></model>')
    # ---------------- decorative lab furniture (visual, low poly) ----------------
    parts.append(static_box('side_cabinet', (-1.0, 1.6, 0.45), (0.9, 0.5, 0.9), (0.70, 0.72, 0.75), 0.2))
    parts.append(static_box('side_cabinet_top', (-1.0, 1.6, 0.905), (0.92, 0.52, 0.01), (0.25, 0.27, 0.30), 0.3))
    parts.append(static_box('monitor', (-1.0, 1.65, 1.15), (0.04, 0.55, 0.32), (0.04, 0.04, 0.05), 0.5))
    parts.append(static_box('monitor_stand', (-1.0, 1.65, 0.96), (0.08, 0.08, 0.10), (0.15, 0.15, 0.16), 0.3))
    parts.append(static_box('whiteboard', (-1.54, -1.0, 1.45), (0.02, 1.6, 0.9), (0.97, 0.97, 0.97), 0.1))
    parts.append(static_box('whiteboard_frame', (-1.545, -1.0, 1.45), (0.015, 1.66, 0.96), (0.6, 0.62, 0.65), 0.4, False))
    parts.append(static_box('estop_box', (tcx - tsx/2 + 0.06, -tsy/2 + 0.06, tz + 0.03), (0.07, 0.07, 0.06), (0.95, 0.80, 0.05), 0.3))
    parts.append(static_box('estop_button', (tcx - tsx/2 + 0.06, -tsy/2 + 0.06, tz + 0.07), (0.04, 0.04, 0.02), (0.85, 0.05, 0.05), 0.5))

    # ---------------- lab dressing: VISUAL ONLY (no collision -> no physics cost), low-saturation colours so
    # nothing can match an object's HSV range (and perception gates detections to the bench in 3-D anyway)
    def deco(name, xyz, size, rgb, spec=0.2, emissive=0.0):
        geo = f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
        return (f'<model name="{name}"><static>true</static><pose>{xyz[0]} {xyz[1]} {xyz[2]} 0 0 0</pose>'
                f'<link name="link"><visual name="v">{geo}{_mat(rgb, spec, emissive)}</visual></link></model>')
    for i, y in enumerate((-1.2, 0.0, 1.2)):                      # ceiling light panels
        parts.append(deco(f'ceiling_panel_{i}', (0.3, y, 2.95), (0.6, 0.6, 0.02), (0.95, 0.95, 0.92), 0.0, 0.8))
    parts.append(deco('storage_shelf', (-1.45, 1.0, 1.2), (0.25, 1.2, 0.03), (0.55, 0.57, 0.60), 0.3))
    parts.append(deco('storage_shelf_2', (-1.45, 1.0, 1.6), (0.25, 1.2, 0.03), (0.55, 0.57, 0.60), 0.3))
    for i, (y, z) in enumerate([(0.6, 1.3), (0.95, 1.3), (1.3, 1.3), (0.75, 1.7), (1.15, 1.7)]):
        parts.append(deco(f'storage_bin_{i}', (-1.45, y, z), (0.2, 0.28, 0.16), (0.36, 0.40, 0.46), 0.15))
    parts.append(deco('side_bench', (0.9, -1.7, 0.72), (1.2, 0.6, 0.04), (0.30, 0.32, 0.34), 0.3))
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        parts.append(deco(f'side_bench_leg_{i}', (0.9 + sx * 0.55, -1.7 + sy * 0.25, 0.35), (0.04, 0.04, 0.70),
                          (0.55, 0.57, 0.60), 0.4))
    parts.append(deco('laptop_base', (0.75, -1.65, 0.75), (0.34, 0.24, 0.015), (0.12, 0.12, 0.13), 0.5))
    parts.append(deco('laptop_screen', (0.75, -1.77, 0.87), (0.34, 0.01, 0.22), (0.06, 0.08, 0.12), 0.6, 0.15))
    parts.append(deco('robot_box', (1.2, -1.7, 0.83), (0.35, 0.25, 0.18), (0.60, 0.50, 0.40), 0.05))
    parts.append(deco('floor_mat', (tcx + tsx / 2 + 0.45, tcy, 0.002), (0.6, 1.0, 0.004), (0.10, 0.10, 0.11), 0.0))
    parts.append(deco('door', (1.6, 2.94, 1.05), (0.9, 0.02, 2.1), (0.52, 0.45, 0.38), 0.15))
    parts.append(deco('door_handle', (1.25, 2.92, 1.0), (0.12, 0.02, 0.03), (0.75, 0.75, 0.78), 0.8))

    gui_cam = '1.15 -0.95 1.55 0 0.48 2.42'
    sh = sc.get('render', {}).get('shadows', False) if shadows is None else shadows
    shadows = 'true' if sh else 'false'
    world = f'''<?xml version="1.0" ?>
<!-- AUTO-GENERATED by failure_aware_bringup/world_builder.py from scene.yaml. Do not edit by hand. -->
<sdf version="1.8">
  <world name="{sc['world_name']}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-apply-link-wrench-system" name="ignition::gazebo::systems::ApplyLinkWrench"/>
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.55 0.56 0.58 1</ambient>
      <background>0.78 0.82 0.86 1</background>
      <shadows>{shadows}</shadows>
      <grid>false</grid>
    </scene>
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <ignition-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></ignition-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light><background_color>0.78 0.82 0.86</background_color>
        <camera_pose>{gui_cam}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"><ignition-gui><property key="state" type="string">floating</property><property type="bool" key="showTitleBar">false</property><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property></ignition-gui></plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control"><ignition-gui><property key="state" type="string">floating</property><property type="bool" key="showTitleBar">false</property><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property></ignition-gui></plugin>
      <plugin filename="CameraTracking" name="Camera Tracking"><ignition-gui><property key="state" type="string">floating</property><property type="bool" key="showTitleBar">false</property><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property></ignition-gui></plugin>
      <plugin filename="WorldControl" name="World control">
        <ignition-gui><title>World control</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property><property type="double" key="width">121</property><property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></ignition-gui>
        <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <ignition-gui><title>World stats</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property><property type="double" key="width">290</property><property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors></ignition-gui>
        <sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor><iterations>false</iterations>
      </plugin>
      <plugin filename="ImageDisplay" name="Scenario">
        <ignition-gui><title>Scenario</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property>
          <property type="double" key="height">96</property><property type="double" key="width">540</property><property type="double" key="z">2</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View"><line own="left" target="left"/><line own="top" target="top"/></anchors></ignition-gui>
        <topic>/sim/scenario_banner</topic><topic_picker>false</topic_picker>
      </plugin>
      <plugin filename="ImageDisplay" name="Robot camera">
        <ignition-gui><title>RGB-D camera (perception input)</title><property key="state" type="string">docked</property></ignition-gui>
        <topic>/sim/camera/image</topic><topic_picker>false</topic_picker>
      </plugin>
      <plugin filename="EntityTree" name="Entity tree"><ignition-gui><property key="state" type="string">docked_collapsed</property></ignition-gui></plugin>
    </gui>
    <light type="directional" name="sun">
      <cast_shadows>{shadows}</cast_shadows>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.35 0.25 -0.9</direction>
    </light>
    <light type="point" name="ceiling_light_1">
      <cast_shadows>false</cast_shadows><pose>0.3 0.6 2.6 0 0 0</pose>
      <diffuse>0.45 0.45 0.45 1</diffuse><specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>8</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
    </light>
    <light type="point" name="ceiling_light_2">
      <cast_shadows>false</cast_shadows><pose>0.3 -0.8 2.6 0 0 0</pose>
      <diffuse>0.40 0.40 0.40 1</diffuse><specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>8</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
    </light>
    {chr(10).join('    ' + p for p in parts)}
  </world>
</sdf>
'''
    return world


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--scene', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    with open(a.scene) as f:
        cfg = yaml.safe_load(f)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w') as f:
        f.write(build(cfg))
    print(a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
