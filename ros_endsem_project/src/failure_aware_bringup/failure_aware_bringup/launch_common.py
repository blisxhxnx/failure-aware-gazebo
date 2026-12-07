"""Helpers shared by the launch files (robot description, generated world, bridge config)."""
import os
import tempfile

import yaml
import xacro
from ament_index_python.packages import get_package_share_directory

PKG = 'failure_aware_bringup'
ROBOT_NAME = 'mycobot_280_pi'
ARM_JOINTS = ['joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
              'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6']


def share(*p):
    return os.path.join(get_package_share_directory(PKG), *p)


def scene_file():
    return share('config', 'scene.yaml')


def load_scene(path=None):
    with open(path or scene_file()) as f:
        return yaml.safe_load(f)


def robot_description_xml(use_sim: bool, scene=None) -> str:
    doc = xacro.process_file(
        share('urdf', 'mycobot_280_pi.urdf.xacro'),
        mappings={'use_sim': 'true' if use_sim else 'false',
                  'scene_file': scene or scene_file(),
                  'controllers_file': share('config', 'ros2_controllers.yaml')})
    return doc.toprettyxml(indent='  ')


def semantic_description_xml() -> str:
    with open(share('config', 'mycobot_280_pi.srdf')) as f:
        return f.read()


def runtime_dir() -> str:
    d = os.path.join(tempfile.gettempdir(), 'failure_aware_runtime')
    os.makedirs(d, exist_ok=True)
    return d


def generate_world(scene=None, shadows=None) -> str:
    from failure_aware_bringup.world_builder import build
    cfg = load_scene(scene)
    out = os.path.join(runtime_dir(), cfg['scene']['world_name'] + '.sdf')
    with open(out, 'w') as f:
        f.write(build(cfg, shadows=shadows))
    return out


def generate_bridge_config(scene=None) -> str:
    """ros_gz_bridge YAML. Simulation-specific topics are kept under /sim/* or remapped to the
    hardware-neutral names (/camera/..., /clock) that the rest of the system uses."""
    cfg = load_scene(scene)
    w = cfg['scene']['world_name']
    entries = [
        # raw 500 Hz sim clock -> /sim/clock_raw; failure_aware_tools/clock_throttle republishes /clock at 100 Hz
        dict(ros_topic_name='/sim/clock_raw', gz_topic_name='/clock', ros_type_name='rosgraph_msgs/msg/Clock',
             gz_type_name='ignition.msgs.Clock', direction='GZ_TO_ROS'),
        dict(ros_topic_name='/camera/color/image_raw', gz_topic_name='/sim/camera/image',
             ros_type_name='sensor_msgs/msg/Image', gz_type_name='ignition.msgs.Image', direction='GZ_TO_ROS'),
        dict(ros_topic_name='/camera/depth/image_raw', gz_topic_name='/sim/camera/depth_image',
             ros_type_name='sensor_msgs/msg/Image', gz_type_name='ignition.msgs.Image', direction='GZ_TO_ROS'),
        dict(ros_topic_name='/camera/color/camera_info', gz_topic_name='/sim/camera/camera_info',
             ros_type_name='sensor_msgs/msg/CameraInfo', gz_type_name='ignition.msgs.CameraInfo', direction='GZ_TO_ROS'),
        # scenario name banner (scenario_runner -> Gazebo GUI ImageDisplay "Scenario")
        dict(ros_topic_name='/sim/scenario_banner', gz_topic_name='/sim/scenario_banner',
             ros_type_name='sensor_msgs/msg/Image', gz_type_name='ignition.msgs.Image', direction='ROS_TO_GZ'),
        # simulator ground truth: ONLY consumed by sim-side nodes (suction emulation, metrics)
        dict(ros_topic_name='/sim/ground_truth/poses', gz_topic_name=f'/world/{w}/dynamic_pose/info',
             ros_type_name='tf2_msgs/msg/TFMessage', gz_type_name='ignition.msgs.Pose_V', direction='GZ_TO_ROS',
             lazy=True),
        dict(ros_topic_name=f'/world/{w}/wrench/persistent', gz_topic_name=f'/world/{w}/wrench/persistent',
             ros_type_name='ros_gz_interfaces/msg/EntityWrench', gz_type_name='ignition.msgs.EntityWrench', direction='ROS_TO_GZ'),
        dict(ros_topic_name=f'/world/{w}/wrench/clear', gz_topic_name=f'/world/{w}/wrench/clear',
             ros_type_name='ros_gz_interfaces/msg/Entity', gz_type_name='ignition.msgs.Entity', direction='ROS_TO_GZ'),
    ]
    for obj in cfg['objects']:
        o = obj['id']
        for ev in ('attach', 'detach'):
            entries.append(dict(ros_topic_name=f'/sim/suction/{o}/{ev}', gz_topic_name=f'/sim/suction/{o}/{ev}',
                                ros_type_name='std_msgs/msg/Empty', gz_type_name='ignition.msgs.Empty', direction='ROS_TO_GZ'))
        entries.append(dict(ros_topic_name=f'/sim/suction/{o}/state', gz_topic_name=f'/sim/suction/{o}/state',
                            ros_type_name='std_msgs/msg/String', gz_type_name='ignition.msgs.StringMsg', direction='GZ_TO_ROS'))
    out = os.path.join(runtime_dir(), 'ros_gz_bridge.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(entries, f, sort_keys=False)
    return out


def moveit_params(use_sim_time: bool):
    """Parameter dictionaries for move_group / RViz MotionPlanning (no moveit_configs_utils
    package-name assumptions, so the config can live inside failure_aware_bringup)."""
    def y(name):
        with open(share('config', name)) as f:
            return yaml.safe_load(f)
    # Humble move_group reads pipeline parameters from the namespace '<pipeline name>' ('ompl'),
    # NOT 'move_group' (that silently disabled the request adapters -> untimed trajectories).
    ompl = {'ompl': {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': ('default_planner_request_adapters/AddTimeOptimalParameterization '
                             'default_planner_request_adapters/FixWorkspaceBounds '
                             'default_planner_request_adapters/FixStartStateBounds '
                             'default_planner_request_adapters/FixStartStateCollision '
                             'default_planner_request_adapters/FixStartStatePathConstraints'),
        'start_state_max_bounds_error': 0.1,
    }}
    ompl['ompl'].update(y('ompl_planning.yaml'))
    return {
        'robot_description_semantic': semantic_description_xml(),
        'robot_description_kinematics': y('kinematics.yaml'),
        'robot_description_planning': y('joint_limits.yaml'),
        'ompl': ompl,
        'controllers': y('moveit_controllers.yaml'),
        'use_sim_time': use_sim_time,
    }
