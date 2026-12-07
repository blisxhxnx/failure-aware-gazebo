"""Complete simulated system: Gazebo layer (sim.launch.py) + hardware-neutral layers (system.launch.py).

    ros2 launch failure_aware_bringup simulation.launch.py [headless:=true] [rviz:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from failure_aware_bringup import launch_common as lc

PASS = ['moveit', 'perception', 'planning', 'monitors', 'recovery', 'supervisor', 'rviz']


def generate_launch_description():
    args = [DeclareLaunchArgument('headless', default_value='false'),
            DeclareLaunchArgument('shadows', default_value='false'),
            DeclareLaunchArgument('gz_verbosity', default_value='2')]
    args += [DeclareLaunchArgument(c, default_value='false' if c == 'rviz' else 'true') for c in PASS]
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(lc.share('launch', 'sim.launch.py')),
                                   launch_arguments={'headless': LaunchConfiguration('headless'),
                                                     'shadows': LaunchConfiguration('shadows'),
                                                     'gz_verbosity': LaunchConfiguration('gz_verbosity')}.items())
    system = IncludeLaunchDescription(PythonLaunchDescriptionSource(lc.share('launch', 'system.launch.py')),
                                      launch_arguments=[('use_sim_time', 'true')] +
                                      [(c, LaunchConfiguration(c)) for c in PASS])
    # upper layers after the robot has been spawned and the controllers are coming up
    return LaunchDescription(args + [sim, TimerAction(period=12.0, actions=[system])])
