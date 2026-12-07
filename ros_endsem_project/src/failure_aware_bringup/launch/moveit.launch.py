"""MoveIt 2 move_group for the myCobot 280 Pi (identical for simulation and hardware)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from failure_aware_bringup import launch_common as lc


def _setup(context, *a, **k):
    use_sim = LaunchConfiguration('use_sim').perform(context).lower() == 'true'
    p = lc.moveit_params(use_sim_time=use_sim)
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='log',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[
            {'robot_description': lc.robot_description_xml(use_sim=use_sim)},
            {'robot_description_semantic': p['robot_description_semantic']},
            {'robot_description_kinematics': p['robot_description_kinematics']},
            {'robot_description_planning': p['robot_description_planning']},
            p['ompl'],
            p['controllers'],
            {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
             'publish_robot_description_semantic': True,
             'publish_planning_scene': True, 'publish_geometry_updates': True,
             'publish_state_updates': True, 'publish_transforms_updates': True,
             'monitor_dynamics': False,
             'planning_scene_monitor_options': {'joint_state_topic': '/joint_states'},
             'use_sim_time': use_sim},
        ])
    return [move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
