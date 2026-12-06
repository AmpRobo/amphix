"""Display original ASR-SDM kinematics using AmphiX manual animated bodies.

xacro stays in Python (it has no C++ implementation); everything that consumes the
expanded URDF -- scene emit and the TF bridge -- is a compiled C++ node.
"""
from pathlib import Path
import subprocess
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def scene_generator():
    """Absolute path to the compiled scene emitter installed with this package."""
    prefix = Path(get_package_prefix('asr_sdm_amphix_kinematic'))
    return prefix / 'lib' / 'asr_sdm_amphix_kinematic' / 'scene_generator'


def start(context):
    model_share = Path(get_package_share_directory('asr_sdm'))
    description = xacro.process_file(str(model_share / 'urdf/asr_sdm_wrapper.urdf.xacro')).toxml()
    temporary = tempfile.TemporaryDirectory(prefix='asr-sdm-kinematic-')
    directory = Path(temporary.name)
    urdf_path = directory / 'kinematic.urdf'
    urdf_path.write_text(description)
    scene = directory / 'kinematic.scn'
    subprocess.run([str(scene_generator()), str(urdf_path), str(scene), str(directory)], check=True)
    print(f'Kinematic model: {model_share}; scene: {scene}', flush=True)
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    simulator = 'amphix_simulator_nogpu' if headless else 'amphix_simulator'
    arguments = [temporary.name, str(scene), '100.0']
    if not headless:
        arguments += [LaunchConfiguration('window_res_x').perform(context),
                      LaunchConfiguration('window_res_y').perform(context),
                      LaunchConfiguration('rendering_quality').perform(context)]
    config = Path(get_package_share_directory('asr_sdm_control_manager')) / 'config/asr_sdm_control_manager.yaml'
    return [
        RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason='A kinematic process exited'))])),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: temporary.cleanup() or [])])),
        Node(package='asr_sdm_control_manager', executable='asr_sdm_control_manager',
             name='asr_sdm_kinematic_controller', output='screen',
             parameters=[str(config), {'publish_control_cmd': False,
                 'initial_x': ParameterValue(LaunchConfiguration('initial_x'), value_type=float),
                 'initial_y': ParameterValue(LaunchConfiguration('initial_y'), value_type=float),
                 'initial_z': ParameterValue(LaunchConfiguration('initial_z'), value_type=float)}],
             remappings=[('/control/asr_sdm/odom', LaunchConfiguration('odom_topic')),
                         ('/control/joint_states', LaunchConfiguration('joint_topic'))],
             condition=IfCondition(LaunchConfiguration('start_controller'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='asr_sdm_kinematic_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'frame_prefix': 'asr_sdm_kinematic/',
                          'publish_frequency': 100.0, 'ignore_timestamp': True}],
             remappings=[('joint_states', LaunchConfiguration('joint_topic'))]),
        Node(package='asr_sdm_amphix_kinematic', executable='kinematic_bridge', output='screen',
             parameters=[{'robot_description': description}],
             remappings=[('/control/asr_sdm/odom', LaunchConfiguration('odom_topic')),
                         ('/control/joint_states', LaunchConfiguration('joint_topic'))]),
        Node(package='amphix_ros_wrapper', executable=simulator,
             namespace='amphix_kinematic', name=simulator, output='screen', arguments=arguments),
        OpaqueFunction(function=teleop_nodes),
    ]


def teleop_nodes(context):
    """Build the teleop nodes only when requested, so teleop stays a soft dependency.

    Reuses the upstream ``asr_sdm_teleop`` package from the external asr_sdm_robo
    workspace instead of carrying a local copy of the same mapping.
    """
    if LaunchConfiguration('teleop').perform(context) != 'true':
        return []
    config = Path(get_package_share_directory('asr_sdm_teleop')) / 'config' / 'asr_sdm_teleop.yaml'
    settings = yaml.safe_load(config.read_text()) or {}
    return [
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[settings.get('joy', {})]),
        Node(package='asr_sdm_teleop', executable='asr_sdm_teleop_node', name='joystick_teleop',
             output='screen', parameters=[settings.get('teleop', {})]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_controller', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('teleop', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_z', default_value='-0.5'),
        DeclareLaunchArgument('odom_topic', default_value='/control/asr_sdm/odom'),
        DeclareLaunchArgument('joint_topic', default_value='/control/joint_states'),
        DeclareLaunchArgument('window_res_x', default_value='1280'),
        DeclareLaunchArgument('window_res_y', default_value='900'),
        DeclareLaunchArgument('rendering_quality', default_value='low'),
        OpaqueFunction(function=start),
    ])
