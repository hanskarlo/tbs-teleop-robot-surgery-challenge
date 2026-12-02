import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory('phantom_panda_teleop')

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='<ROBOT_IP>',
        description='Hostname or IP address of the physical Franka robot'
    )
    device_name_arg = DeclareLaunchArgument(
        'device_name',
        default_value='BioRob Haptic Device',
        description='Paired OpenHaptics device name'
    )
    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='true',
        description='Run without RViz'
    )
    enable_grasper_bridge_arg = DeclareLaunchArgument(
        'enable_grasper_bridge',
        default_value='false',
        description=(
            'Start the ESP32 grasper bridge. Disabled by default because it '
            'opens a physical serial device and can reset/command the tool.'
        )
    )
    grasper_serial_port_arg = DeclareLaunchArgument(
        'grasper_serial_port',
        default_value='/dev/ttyUSB0',
        description=(
            'Stable ESP32 serial path, preferably /dev/serial/by-id/...; '
            'required when enable_grasper_bridge is true.'
        )
    )
    grasper_min_center_arg = DeclareLaunchArgument(
        'grasper_min_center_degrees',
        default_value='-25.0',
        description=(
            'Physical lower grasper-yaw input limit in degrees; values below '
            'this never reach the ESP32.'
        )
    )
    grasper_max_center_arg = DeclareLaunchArgument(
        'grasper_max_center_degrees',
        default_value='80.0',
        description='Physical upper grasper-yaw input limit in degrees.'
    )
    grasper_max_opening_arg = DeclareLaunchArgument(
        'grasper_max_opening_degrees',
        default_value='45.0',
        description='Conservative total grasper jaw-opening request in degrees.'
    )
    grasper_log_encoder_telemetry_arg = DeclareLaunchArgument(
        'grasper_log_encoder_telemetry',
        default_value='false',
        description='Print the ESP32 high-rate ENCODER stream.'
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'biorob_moveit.launch.py')
        ),
        launch_arguments={
            'robot_ip': LaunchConfiguration('robot_ip'),
            'controller_manager_namespace': '',
            'use_fake_hardware': 'false',
            # 600 mm physical tool with its trocar marker 545 mm from the flange.
            'tool_length': '0.60',
            'registration_insertion_depth': '0.055',
            'headless': LaunchConfiguration('headless'),
            'rviz_config': os.path.join(package_share, 'config', 'rcm_sim.rviz'),
        }.items()
    )

    servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'servo.launch.py')
        ),
        launch_arguments={
            'use_fake_hardware': 'false',
            'controller_command_topic':
                '/fr3_arm_controller/joint_trajectory',
            'controller_state_topic':
                '/fr3_arm_controller/controller_state',
        }.items()
    )

    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_share, 'launch', 'teleop.launch.py')
        ),
        launch_arguments={
            'device_name': LaunchConfiguration('device_name'),
            'use_haptic_driver': 'true',
            'use_rcm': 'true',
            'fixed_rcm': 'true',
            # Capture p_rcm = p_flange + 0.545 * z_flange after manual alignment,
            # then lock that measured point for the remainder of the session.
            'capture_fixed_rcm_from_marker': 'true',
            'tool_length': '0.60',
            # The 54.5 cm flange marker identifies the registration insertion pose.
            'expected_rcm_flange_distance': '0.545',
            'rcm_flange_distance_tolerance': '0.003',
            # The operator hand-guides the unpowered/guide-enabled robot before
            # launch and places the 54.5 cm marker at the trocar. On launch the
            # arm controller holds that pose until Button 2 captures the RCM.
            'positioning_mode': 'fixed',
            'start_in_registration': 'true',
            'auto_register_rcm': 'false',
            'two_stage_haptic_registration': 'false',
            'startup_align_flange_down': 'false',
            'registration_insertion_depth': '0.055',
            'controller_switch_service':
                '/controller_manager/switch_controller',
            'arm_controller_name': 'fr3_arm_controller',
            'controller_state_topic':
                '/fr3_arm_controller/controller_state',
        }.items()
    )

    # The teleop node publishes this pose stream only while a fresh post-
    # registration Button 2 press is held. The registration press cannot move
    # the gripper.
    grasper_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('geomagic_esp32_grasper_bridge'),
                'launch', 'bridge.launch.py'
            )
        ),
        launch_arguments={
            'jaw_command_topic': '',
            'pose_topic': '/phantom_panda_teleop_node/gripper_haptic_pose',
            'serial_port': LaunchConfiguration('grasper_serial_port'),
            'orientation_sign': '1.0',
            'orientation_gain_degrees_per_meter': '600.0',
            'opening_sign': '-1.0',
            'opening_gain_degrees_per_meter': '900.0',
            'min_center_degrees':
                LaunchConfiguration('grasper_min_center_degrees'),
            'max_center_degrees':
                LaunchConfiguration('grasper_max_center_degrees'),
            'max_opening_degrees':
                LaunchConfiguration('grasper_max_opening_degrees'),
            'center_deadband_degrees': '0.5',
            'opening_deadband_degrees': '0.5',
            'position_deadband_m': '0.0005',
            'position_filter_cutoff_hz': '5.0',
            'max_serial_pose_rate_hz': '25.0',
            'log_encoder_telemetry':
                LaunchConfiguration('grasper_log_encoder_telemetry'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_grasper_bridge')),
    )

    return LaunchDescription([
        robot_ip_arg,
        device_name_arg,
        headless_arg,
        enable_grasper_bridge_arg,
        grasper_serial_port_arg,
        grasper_min_center_arg,
        grasper_max_center_arg,
        grasper_max_opening_arg,
        grasper_log_encoder_telemetry_arg,
        robot,
        servo,
        teleop,
        grasper_bridge,
    ])
