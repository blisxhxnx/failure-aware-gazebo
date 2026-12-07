"""Physical myCobot 280 Pi: robot description + hardware adapter + the SAME hardware-neutral layers as simulation.

    ros2 launch failure_aware_bringup hardware.launch.py backend:=serial port:=/dev/ttyAMA0 baud:=1000000
    ros2 launch failure_aware_bringup hardware.launch.py backend:=socket ip:=192.168.1.159
    ros2 launch failure_aware_bringup hardware.launch.py                       # backend:=mock (default, no motion)

Safety: the adapter starts with motors DISABLED; arm explicitly with
    ros2 service call /hardware/enable std_srvs/srv/SetBool "{data: true}"
Emergency stop: ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"
Pump wiring: pump_mode:=atom (ATOM pins 5/2, vendor ROS 2 driver, default) or pump_mode:=gpio (Pi BCM 20/21,
Elephant 280 Pi suction docs; adapter must run ON the Pi). Test which one your pump answers to in step 5.
Tuning lives in failure_aware_hardware/config/hardware.yaml (params_file:=...): joint_signs/joint_offsets,
watchdog, and the deviation-monitor thresholds; the launch arguments above override the same keys in it.
Camera driver topics are remapped with rgb_topic:= depth_topic:= info_topic:= (see system.launch.py).
IMPORTANT: the URDF already publishes camera_link and camera_color_optical_frame (pose from scene.yaml), so start
the camera driver WITHOUT its own TF (RealSense: publish_tf:=false) and make it stamp images with
frame_id camera_color_optical_frame; otherwise the two TF trees fight.
An RGB-D camera driver must publish /camera/color/image_raw, /camera/depth/image_raw (aligned to colour,
32FC1 m or 16UC1 mm) and /camera/color/camera_info with frame camera_color_optical_frame; the camera pose is
the eye-to-hand camera in the URDF (scene.yaml `camera`) and must be measured/calibrated (README).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from failure_aware_bringup import launch_common as lc

CAM = ['rgb_topic', 'depth_topic', 'info_topic']
PASS = ['moveit', 'perception', 'planning', 'monitors', 'recovery', 'supervisor', 'rviz']


def _setup(context, *a, **k):
    get = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    urdf = lc.robot_description_xml(use_sim=False)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
               parameters=[{'robot_description': urdf, 'use_sim_time': False, 'publish_frequency': 30.0}])
    pf = get('params_file')
    extra = [pf] if pf else []      # YAML first: the explicit launch arguments below override it
    adapter = Node(package='failure_aware_hardware', executable='hardware_adapter_node', output='screen',
                   parameters=extra + [{'robot_description': urdf, 'backend': get('backend'), 'port': get('port'),
                                'baud': int(get('baud')), 'ip': get('ip'), 'tcp_port': int(get('tcp_port')),
                                'speed_percent': int(get('speed_percent')), 'pump_mode': get('pump_mode'),
                                'stream_rate_hz': float(get('stream_rate_hz')),
                                'feedback_rate_hz': float(get('feedback_rate_hz')), 'use_sim_time': False}])
    system = IncludeLaunchDescription(PythonLaunchDescriptionSource(lc.share('launch', 'system.launch.py')),
                                      launch_arguments=[('use_sim_time', 'false')] +
                                      [(c, LaunchConfiguration(c)) for c in PASS + CAM + ['params_file']])
    return [rsp, adapter, system]


def generate_launch_description():
    args = [DeclareLaunchArgument('backend', default_value='mock', description='serial | socket | mock'),
            DeclareLaunchArgument('port', default_value='/dev/ttyAMA0'),
            DeclareLaunchArgument('baud', default_value='1000000'),
            DeclareLaunchArgument('ip', default_value='192.168.1.159'),
            DeclareLaunchArgument('tcp_port', default_value='9000'),
            DeclareLaunchArgument('speed_percent', default_value='30', description='start slow; raise after commissioning'),
            DeclareLaunchArgument('pump_mode', default_value='atom', description='atom (pins 5/2) | gpio (Pi BCM 20/21)'),
            DeclareLaunchArgument('stream_rate_hz', default_value='10.0'),
            DeclareLaunchArgument('feedback_rate_hz', default_value='10.0'),
            DeclareLaunchArgument('params_file', default_value=os.path.join(get_package_share_directory('failure_aware_hardware'), 'config', 'hardware.yaml'),
                                  description='tuning YAML (adapter calibration, monitor thresholds); "" = none'),
            DeclareLaunchArgument('rgb_topic', default_value='/camera/color/image_raw'),
            DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
            DeclareLaunchArgument('info_topic', default_value='/camera/color/camera_info')]
    args += [DeclareLaunchArgument(c, default_value='false' if c == 'rviz' else 'true') for c in PASS]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
