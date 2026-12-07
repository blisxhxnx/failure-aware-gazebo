"""Hardware-neutral upper layers: MoveIt, perception, graph planning, failure monitors, recovery, supervisor.

Identical for simulation and the real robot; it only talks to
  /joint_states, /arm_group_controller/follow_joint_trajectory, /gripper/suction, /camera/...
Each component can be switched off (e.g. perception:=false) for debugging.
Camera topics can be remapped for a real driver, e.g. RealSense:
  rgb_topic:=/camera/camera/color/image_raw depth_topic:=/camera/camera/aligned_depth_to_color/image_raw
  info_topic:=/camera/camera/color/camera_info
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from failure_aware_bringup import launch_common as lc

CAMERA_TOPICS = {'rgb_topic': '/camera/color/image_raw', 'depth_topic': '/camera/depth/image_raw',
                 'info_topic': '/camera/color/camera_info'}
COMPONENTS = ['moveit', 'perception', 'planning', 'monitors', 'recovery', 'supervisor', 'rviz']


def _setup(context, *a, **k):
    use_sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    on = {c: LaunchConfiguration(c).perform(context).lower() == 'true' for c in COMPONENTS}
    common = {'use_sim_time': use_sim, 'scene_file': lc.scene_file()}
    urdf = lc.robot_description_xml(use_sim=use_sim)
    cam = [(d, LaunchConfiguration(k).perform(context)) for k, d in CAMERA_TOPICS.items()]
    cam = [(d, t) for d, t in cam if t and t != d]
    pf = LaunchConfiguration('params_file').perform(context)
    extra = [pf] if pf else []          # node-name keyed YAML (e.g. failure_aware_hardware/config/hardware.yaml)
    out = []
    if on['moveit']:
        out.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(lc.share('launch', 'moveit.launch.py')),
                                            launch_arguments={'use_sim': str(use_sim).lower()}.items()))
    if on['perception']:
        out += [Node(package='failure_aware_perception', executable='vision_detector_node', output='log',
                     parameters=[common] + extra, remappings=cam),
                Node(package='failure_aware_perception', executable='perception_node', output='screen',
                     parameters=[common] + extra, remappings=cam)]
    if on['planning']:
        out.append(Node(package='failure_aware_planning', executable='graph_planner_node', output='screen',
                        parameters=[common] + extra))
    if on['monitors']:
        # deviation + grasp verification + dynamic obstacle monitors share one process (same node names)
        out.append(Node(package='failure_aware_monitors', executable='monitors_node', output='screen',
                        parameters=[common, {'robot_description': urdf}] + extra))
    if on['recovery']:
        out.append(Node(package='failure_aware_recovery', executable='recovery_manager_node', output='screen',
                        parameters=[common] + extra))
    if on['supervisor']:
        out.append(Node(package='failure_aware_core', executable='supervisor_node', output='screen',
                        parameters=[common, {'robot_description': urdf}] + extra))
    if on['rviz']:
        p = lc.moveit_params(use_sim_time=use_sim)
        out.append(Node(package='rviz2', executable='rviz2', output='log',
                        arguments=['-d', lc.share('rviz', 'failure_aware.rviz')],
                        parameters=[{'robot_description': urdf,
                                     'robot_description_semantic': p['robot_description_semantic'],
                                     'robot_description_kinematics': p['robot_description_kinematics'],
                                     'use_sim_time': use_sim}]))
    return out


def generate_launch_description():
    args = [DeclareLaunchArgument('use_sim_time', default_value='true')]
    args += [DeclareLaunchArgument(k, default_value=d, description='camera topic remap') for k, d in CAMERA_TOPICS.items()]
    args += [DeclareLaunchArgument('params_file', default_value='', description='optional node-name keyed parameter YAML')]
    args += [DeclareLaunchArgument(c, default_value='false' if c == 'rviz' else 'true') for c in COMPONENTS]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
