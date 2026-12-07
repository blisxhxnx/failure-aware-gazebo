"""Gazebo Fortress simulation layer ONLY: lab world, robot, ros2_control, sensors, bridge.

Everything above this layer (MoveIt, perception, planning, monitors, supervisor) is launched by
system.launch.py and talks only to hardware-neutral interfaces:
  /joint_states, /arm_group_controller/follow_joint_trajectory, /camera/..., /gripper/suction
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from failure_aware_bringup import launch_common as lc


def _setup(context, *args, **kwargs):
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    shadows = LaunchConfiguration('shadows').perform(context).lower() == 'true'
    world = lc.generate_world(shadows=shadows)
    bridge_cfg = lc.generate_bridge_config()
    w = lc.load_scene()['scene']['world_name']
    urdf = lc.robot_description_xml(use_sim=True)

    verb = LaunchConfiguration('gz_verbosity').perform(context)
    gz_cmd = ['ign', 'gazebo', '-r', '-v', verb, world]
    if headless:
        gz_cmd.insert(2, '-s')
    gazebo = ExecuteProcess(cmd=gz_cmd, output='screen', name='gazebo',
                            additional_env={'QT_X11_NO_MITSHM': '1'})

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
               parameters=[{'robot_description': urdf, 'use_sim_time': True, 'publish_frequency': 30.0}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', w, '-topic', 'robot_description', '-name', lc.ROBOT_NAME,
                            '-x', '0', '-y', '0', '-z', '0'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
                  arguments=[f'/world/{w}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                             '--ros-args', '-p', f'config_file:={bridge_cfg}'],
                  parameters=[{'use_sim_time': True}])

    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                          '--controller-manager-timeout', '120',
                          '--service-call-timeout', '60'])
    arm = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['arm_group_controller', '--controller-manager', '/controller_manager',
                          '--controller-manager-timeout', '120',
                          '--service-call-timeout', '60'])

    # simulated suction gripper (sim-only emulation of the pump; same /gripper/suction API as hw)
    suction = Node(package='failure_aware_sim_scenarios', executable='suction_gripper_sim', output='screen',
                   parameters=[{'use_sim_time': True, 'scene_file': lc.scene_file()}])

    injector = Node(package='failure_aware_sim_scenarios', executable='failure_injector', output='screen',
                    parameters=[{'use_sim_time': True, 'scene_file': lc.scene_file()}])

    clock = Node(package='failure_aware_tools', executable='clock_throttle', output='log',
                 parameters=[{'period_s': 0.02}])

    return [
        gazebo, clock, rsp, bridge,
        TimerAction(period=4.0, actions=[spawn]),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[suction, injector])),
    ]


def generate_launch_description():
    res = ':'.join(os.path.dirname(get_package_share_directory(p))
                   for p in ('mycobot_description', 'failure_aware_bringup'))
    prev = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    plug = os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
    ros_lib = os.path.join(os.environ.get('ROS_DISTRO_PREFIX', '/opt/ros/humble'), 'lib')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only (no GUI); sensors still render'),
        DeclareLaunchArgument('shadows', default_value='false',
                              description='sun shadows (prettier GUI; ~2x camera render cost on a CPU-only VM)'),
        DeclareLaunchArgument('gz_verbosity', default_value='2',
                              description='ign gazebo -v level (4 = debug, shows DetachableJoint events)'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', res + (':' + prev if prev else '')),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ros_lib + (':' + plug if plug else '')),
        OpaqueFunction(function=_setup),
    ])
