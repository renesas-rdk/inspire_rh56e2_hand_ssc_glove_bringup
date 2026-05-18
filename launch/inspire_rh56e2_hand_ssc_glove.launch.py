# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
# *********************************************************************************************************************

"""
Combined bringup for the Inspire RH56E2 dexterous hand and the Renesas SSC
7-pad tactile glove.

Spawns:
  - one ros2_control_node managing both hardware components from a single URDF
  - one robot_state_publisher
  - joint_state_publisher with the hand's hardware joint states as source so
    that mimic joints are computed for visualization
  - controller spawners:
      * joint_state_broadcaster
      * inspire_rh56e2_hand_joint_position_controller
      * inspire_rh56e2_hand_force_threshold_controller
      * tactile_glove_state_broadcaster
  - hand_gripper_action_adapter (control_msgs gripper command/action interface)
  - foxglove_bridge (single instance on port 8765)

Usage:
  # Both mock (default)
  ros2 launch inspire_rh56e2_hand_ssc_glove_bringup
       inspire_rh56e2_hand_ssc_glove.launch.py use_mock_hardware:=true

  # Both real
  ros2 launch inspire_rh56e2_hand_ssc_glove_bringup
       inspire_rh56e2_hand_ssc_glove.launch.py
       use_mock_hardware:=false
       hand_serial_port:=/dev/ttyUSB0
       glove_transport:=spi
       glove_spi_device:=/dev/spidev1.0

  # Real hand + mock glove
  ros2 launch inspire_rh56e2_hand_ssc_glove_bringup
       inspire_rh56e2_hand_ssc_glove.launch.py
       hand_use_mock_hardware:=false
       glove_use_mock_hardware:=true
       hand_serial_port:=/dev/ttyUSB0

  # Mock hand + real glove
  ros2 launch inspire_rh56e2_hand_ssc_glove_bringup
       inspire_rh56e2_hand_ssc_glove.launch.py
       hand_use_mock_hardware:=true
       glove_use_mock_hardware:=false
       glove_transport:=spi
       glove_spi_device:=/dev/spidev1.0
"""

import ast
import os
from typing import List

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PAD_NAMES = ['pinky', 'ring', 'middle', 'index', 'thumb', 'palm', 'aux']


def _load_amp_refs(path: str) -> dict:
    if not path or not os.path.isfile(path):
        return {}
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    return data if isinstance(data, dict) else {}


def _parse_string_list(value: str) -> List[str]:
    if not value:
        return []
    try:
        parsed = ast.literal_eval(value)
    except (SyntaxError, ValueError):
        return [value]
    if isinstance(parsed, str):
        return [parsed]
    if isinstance(parsed, (list, tuple)) and all(isinstance(item, str) for item in parsed):
        return list(parsed)
    raise ValueError('Expected a string or list of strings.')


def launch_setup(context, *args, **kwargs) -> List:
    use_mock_hardware = LaunchConfiguration('use_mock_hardware').perform(context)
    hand_use_mock_hardware = LaunchConfiguration('hand_use_mock_hardware').perform(context)
    glove_use_mock_hardware = LaunchConfiguration('glove_use_mock_hardware').perform(context)
    hand_side = LaunchConfiguration('hand_side').perform(context)
    hand_speed = LaunchConfiguration('hand_speed').perform(context)
    hand_default_force_threshold_g = LaunchConfiguration(
        'hand_default_force_threshold_g'
    ).perform(context)
    hand_baudrate = LaunchConfiguration('hand_baudrate').perform(context)
    hand_serial_port = LaunchConfiguration('hand_serial_port').perform(context)
    glove_transport = LaunchConfiguration('glove_transport').perform(context)
    glove_serial_port = LaunchConfiguration('glove_serial_port').perform(context)
    glove_spi_device = LaunchConfiguration('glove_spi_device').perform(context)
    glove_spi_speed_hz = LaunchConfiguration('glove_spi_speed_hz').perform(context)
    glove_spi_mode = LaunchConfiguration('glove_spi_mode').perform(context)
    glove_calibration_file = LaunchConfiguration('glove_calibration_file').perform(context)
    init_sequence_file = LaunchConfiguration('init_sequence_file').perform(context)
    gripper_mapping = LaunchConfiguration('gripper_mapping').perform(context)
    run_foxglove_bridge_on_target = LaunchConfiguration('run_foxglove_bridge_on_target')
    foxglove_bridge_port = LaunchConfiguration('foxglove_bridge_port')
    foxglove_best_effort_qos_topic_whitelist = _parse_string_list(
        LaunchConfiguration('foxglove_best_effort_qos_topic_whitelist').perform(context)
    )

    # Resolve per-component mock flags. Empty string falls back to the shared
    # `use_mock_hardware` value, so legacy invocations keep working unchanged.
    if hand_use_mock_hardware == '':
        hand_use_mock_hardware = use_mock_hardware
    if glove_use_mock_hardware == '':
        glove_use_mock_hardware = use_mock_hardware
    hand_mock = hand_use_mock_hardware.lower() == 'true'
    glove_mock = glove_use_mock_hardware.lower() == 'true'

    pkg_share = get_package_share_directory('inspire_rh56e2_hand_ssc_glove_bringup')
    glove_ros2_control_share = get_package_share_directory('ssc_tactile_glove_ros2_control')

    # Resolve glove default calibration and init-sequence paths so the launch
    # is self-contained when no overrides are passed.
    if not glove_calibration_file:
        glove_calibration_file = os.path.join(pkg_share, 'config', 'amp_refs.default.yaml')
    if not init_sequence_file:
        init_sequence_file = os.path.join(
            glove_ros2_control_share, 'config', 'ric_box_settings.log'
        )
    amp_refs = _load_amp_refs(glove_calibration_file)

    # Pick the URDF for the requested hand side.
    if hand_side == 'left':
        robot_description_xacro = os.path.join(
            pkg_share, 'urdf', 'inspire_rh56e2_hand_ssc_glove_left.urdf.xacro'
        )
    else:
        robot_description_xacro = os.path.join(
            pkg_share, 'urdf', 'inspire_rh56e2_hand_ssc_glove_right.urdf.xacro'
        )

    xacro_mappings = {
        'hand_use_mock_hardware': 'true' if hand_mock else 'false',
        'glove_use_mock_hardware': 'true' if glove_mock else 'false',
        'hand_serial_port': hand_serial_port,
        'hand_baudrate': hand_baudrate,
        'hand_speed': hand_speed,
        'hand_default_force_threshold_g': hand_default_force_threshold_g,
        'glove_transport': glove_transport,
        'glove_serial_port': glove_serial_port,
        'glove_init_sequence_file': init_sequence_file,
        'glove_spi_device': glove_spi_device,
        'glove_spi_speed_hz': glove_spi_speed_hz,
        'glove_spi_mode': glove_spi_mode,
        'glove_amp_upper_limit': str(amp_refs.get('amp_upper_limit', 10000.0)),
    }
    for pad in PAD_NAMES:
        xacro_mappings[f'glove_pad_{pad}_amp_ref'] = str(
            amp_refs.get(f'pad_{pad}_amp_ref', 0.0)
        )

    robot_description_raw = xacro.process_file(
        robot_description_xacro, mappings=xacro_mappings
    ).toxml()
    robot_description = {'robot_description': robot_description_raw}

    if hand_mock:
        controller_manager_yaml = os.path.join(
            pkg_share, 'config', 'controller', 'controller_manager_mock.yaml'
        )
    else:
        controller_manager_yaml = os.path.join(
            pkg_share, 'config', 'controller', 'controller_manager.yaml'
        )

    position_controller_yaml = os.path.join(
        pkg_share, 'config', 'controller',
        'inspire_rh56e2_hand_joint_position_controller.yaml'
    )
    force_threshold_controller_yaml = os.path.join(
        pkg_share, 'config', 'controller',
        'inspire_rh56e2_hand_force_threshold_controller.yaml'
    )

    nodes = [
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            name='controller_manager',
            output='screen',
            parameters=[
                robot_description,
                controller_manager_yaml,
                position_controller_yaml,
                force_threshold_controller_yaml,
            ],
            # Mirror the standalone hand bringup so /joint_states is owned by the
            # joint_state_publisher (which adds mimic joints) instead of the
            # hardware-only feed.
            remappings=[
                ('/controller_manager/robot_description', '/robot_description'),
                ('/joint_states', '/joint_states_hw'),
            ],
            arguments=['--ros-args', '--log-level', 'rclcpp:=error'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{
                'source_list': ['/joint_states_hw'],
            }],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            name='joint_state_broadcaster_spawner',
            output='screen',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
            ],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            name='inspire_rh56e2_hand_joint_position_controller_spawner',
            output='screen',
            arguments=[
                'inspire_rh56e2_hand_joint_position_controller',
                '--controller-manager', '/controller_manager',
            ],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            name='inspire_rh56e2_hand_force_threshold_controller_spawner',
            output='screen',
            arguments=[
                'inspire_rh56e2_hand_force_threshold_controller',
                '--controller-manager', '/controller_manager',
            ],
        ),
    ]

    fake_tactile = glove_mock
    if fake_tactile:
        nodes.append(
            Node(
                package='inspire_rh56e2_hand_ssc_glove_bringup',
                executable='fake_tactile_glove_broadcaster.py',
                name='fake_tactile_glove_broadcaster',
                output='screen',
            )
        )
    else:
        nodes.append(
            Node(
                package='controller_manager',
                executable='spawner',
                name='tactile_glove_state_broadcaster_spawner',
                output='screen',
                arguments=[
                    'tactile_glove_state_broadcaster',
                    '--controller-manager', '/controller_manager',
                ],
            )
        )

    nodes.extend([
        # Gripper command / action adapter mapping control_msgs gripper
        # interfaces onto the hand joint position controller.
        Node(
            package='dexhand_utils',
            executable='hand_gripper_action_adapter',
            name='hand_gripper_action_adapter',
            output='screen',
            parameters=[
                {
                    'action_server_name': 'gripper_cmd',
                    'gripper_command_topic': 'gripper_command',
                    'position_controller_topic':
                        '/inspire_rh56e2_hand_joint_position_controller/commands',
                    'mapping_config_file': gripper_mapping,
                    'execution_duration': 2.0,
                }
            ],
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(run_foxglove_bridge_on_target),
            parameters=[
                {
                    'port': ParameterValue(foxglove_bridge_port, value_type=int),
                    'best_effort_qos_topic_whitelist': foxglove_best_effort_qos_topic_whitelist,
                    'min_qos_depth': 1,
                    'max_qos_depth': 1,
                }
            ],
        ),
    ])

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='true',
            description='Shared default for both hand and glove mock-hardware mode. '
                        'Override per-component with hand_use_mock_hardware / '
                        'glove_use_mock_hardware. When the glove component is mocked '
                        'the real tactile_glove_state_broadcaster is replaced by a '
                        'fake Python node that mirrors its topic shape and lets '
                        'contact bits be driven from /fake_tactile_glove_contact '
                        '(std_msgs/Float64MultiArray), since mock components only '
                        'emit zero values.',
        ),
        DeclareLaunchArgument(
            'hand_use_mock_hardware',
            default_value='',
            description='Use mock_components/GenericSystem for the hand (true/false). '
                        'Empty string falls back to use_mock_hardware.',
        ),
        DeclareLaunchArgument(
            'glove_use_mock_hardware',
            default_value='',
            description='Use mock_components/GenericSystem + fake tactile broadcaster '
                        'for the glove (true/false). Empty string falls back to '
                        'use_mock_hardware.',
        ),
        DeclareLaunchArgument(
            'hand_side',
            default_value='left',
            description='Hand side: "left" or "right".',
        ),
        DeclareLaunchArgument(
            'hand_speed',
            default_value='1000',
            description='Hand motor speed (0-1000).',
        ),
        DeclareLaunchArgument(
            'hand_default_force_threshold_g',
            default_value='1000',
            description='Initial per-joint force threshold in grams for the Inspire RH56E2 hand.',
        ),
        DeclareLaunchArgument(
            'hand_baudrate',
            default_value='115200',
            description='Baud rate for the Inspire RH56E2 hand serial link.',
        ),
        DeclareLaunchArgument(
            'hand_serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial port for the Inspire RH56E2 hand.',
        ),
        DeclareLaunchArgument(
            'glove_transport',
            default_value='spi',
            description='Glove backend: "serial" goes through the EVB MCU over USB-CDC; '
                        '"spi" talks directly to the Tenaci IC over Linux spidev.',
        ),
        DeclareLaunchArgument(
            'glove_serial_port',
            default_value='/dev/ttyACM0',
            description='Serial port for the SSC tactile glove board (glove_transport=serial).',
        ),
        DeclareLaunchArgument(
            'glove_spi_device',
            default_value='/dev/spidev1.0',
            description='Linux spidev character device for the Tenaci IC (glove_transport=spi).',
        ),
        DeclareLaunchArgument(
            'glove_spi_speed_hz',
            default_value='7500000',
            description='Maximum SPI clock frequency in Hz (glove_transport=spi).',
        ),
        DeclareLaunchArgument(
            'glove_spi_mode',
            default_value='0',
            description='SPI mode 0..3 (CPOL/CPHA combinations, glove_transport=spi).',
        ),
        DeclareLaunchArgument(
            'glove_calibration_file',
            default_value='',
            description='YAML file with amp_upper_limit and pad_<name>_amp_ref entries '
                        'for the SSC glove (defaults to the shipped amp_refs.default.yaml).',
        ),
        DeclareLaunchArgument(
            'init_sequence_file',
            default_value='',
            description='Path to the RICBox init log for the SSC glove '
                        '(defaults to the shipped ric_box_settings.log).',
        ),
        DeclareLaunchArgument(
            'gripper_mapping',
            default_value='rh56e2_gripper_joint_mapping_3finger.yaml',
            description='Gripper-to-joint mapping YAML (resolved from dexhand_utils/config). '
                        'Options: rh56e2_gripper_joint_mapping_2finger.yaml, '
                        'rh56e2_gripper_joint_mapping_3finger.yaml, '
                        'rh56e2_gripper_joint_mapping_5finger.yaml.',
        ),
        DeclareLaunchArgument(
            'run_foxglove_bridge_on_target',
            default_value='true',
            description='Start foxglove_bridge on this target. Set false when running the '
                        'bridge externally.',
        ),
        DeclareLaunchArgument(
            'foxglove_bridge_port',
            default_value='8765',
            description='WebSocket port used when run_foxglove_bridge_on_target is true.',
        ),
        DeclareLaunchArgument(
            'foxglove_best_effort_qos_topic_whitelist',
            default_value='[".*image_raw.*"]',
            description='Python/JSON list of regexes for Foxglove BEST_EFFORT topic subscriptions.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
