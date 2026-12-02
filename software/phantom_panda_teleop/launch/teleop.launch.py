import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Paths to packages
    teleop_pkg_share = get_package_share_directory('phantom_panda_teleop')
    driver_pkg_share = get_package_share_directory('geomagic_touch_x')

    # Arguments
    device_name_arg = DeclareLaunchArgument(
        'device_name',
        default_value='Default Device',
        description='Name of the 3D Systems Touch haptic device'
    )

    # Path to teleop params file
    default_params_file = os.path.join(teleop_pkg_share, 'config', 'teleop_params.yaml')
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the teleoperation parameter file'
    )

    use_rcm_arg = DeclareLaunchArgument(
        'use_rcm',
        default_value='true',
        description='Whether to enable Remote Center of Motion (RCM) trocar constraints'
    )
    fixed_rcm_arg = DeclareLaunchArgument(
        'fixed_rcm',
        default_value='true',
        description='Keep the configured RCM point fixed and disable registration'
    )
    capture_fixed_rcm_from_marker_arg = DeclareLaunchArgument(
        'capture_fixed_rcm_from_marker',
        default_value='false',
        description='Capture the stationary marker-aligned RCM once, then lock it'
    )
    rcm_x_arg = DeclareLaunchArgument(
        'rcm_x', default_value='0.57',
        description='Fixed RCM X coordinate in fr3_link0 (m)'
    )
    rcm_y_arg = DeclareLaunchArgument(
        'rcm_y', default_value='0.0',
        description='Fixed RCM Y coordinate in fr3_link0 (m)'
    )
    rcm_z_arg = DeclareLaunchArgument(
        'rcm_z', default_value='0.175',
        description='Fixed RCM Z coordinate in fr3_link0 (m)'
    )
    rcm_normal_x_arg = DeclareLaunchArgument(
        'rcm_normal_x', default_value='0.0',
        description='Fixed trocar-plane normal X component in fr3_link0'
    )
    rcm_normal_y_arg = DeclareLaunchArgument(
        'rcm_normal_y', default_value='0.0',
        description='Fixed trocar-plane normal Y component in fr3_link0'
    )
    rcm_normal_z_arg = DeclareLaunchArgument(
        'rcm_normal_z', default_value='1.0',
        description='Fixed trocar-plane normal Z component in fr3_link0'
    )
    tool_length_arg = DeclareLaunchArgument(
        'tool_length', default_value='0.25',
        description='Distance from fr3_link8 to biorob_tool_tip (m)'
    )
    expected_rcm_flange_distance_arg = DeclareLaunchArgument(
        'expected_rcm_flange_distance', default_value='-1.0',
        description='Required flange-to-RCM distance in fixed-RCM mode; -1 disables this check'
    )
    rcm_flange_distance_tolerance_arg = DeclareLaunchArgument(
        'rcm_flange_distance_tolerance', default_value='0.003',
        description='Allowed flange-to-RCM distance error for the fixed-RCM marker check (m)'
    )
    use_haptic_driver_arg = DeclareLaunchArgument(
        'use_haptic_driver',
        default_value='true',
        description='Start the physical Geomagic Touch driver'
    )
    controller_state_topic_arg = DeclareLaunchArgument(
        'controller_state_topic',
        default_value='/fr3_arm_controller/controller_state',
        description='State feedback topic of the active arm controller'
    )
    positioning_mode_arg = DeclareLaunchArgument(
        'positioning_mode',
        default_value='fixed',
        description='Registration positioning: fixed, haptic_jog, or physical_guiding'
    )
    start_in_registration_arg = DeclareLaunchArgument(
        'start_in_registration',
        default_value='false',
        description='Skip HOMING and start with the already-positioned tool in REGISTRATION'
    )
    auto_register_rcm_arg = DeclareLaunchArgument(
        'auto_register_rcm',
        default_value='false',
        description='Automatically capture the stationary inserted-tool RCM at startup'
    )
    two_stage_haptic_registration_arg = DeclareLaunchArgument(
        'two_stage_haptic_registration',
        default_value='false',
        description='Use COARSE, FINE, and axial-only INSERT before RCM capture'
    )
    startup_align_flange_down_arg = DeclareLaunchArgument(
        'startup_align_flange_down',
        default_value='false',
        description='Align flange local +Z with fr3_link0 -Z while Button 1 is held'
    )
    fine_positioning_max_linear_vel_arg = DeclareLaunchArgument(
        'fine_positioning_max_linear_vel',
        default_value='0.01',
        description='Maximum Cartesian speed during FINE registration alignment (m/s)'
    )
    registration_insertion_depth_arg = DeclareLaunchArgument(
        'registration_insertion_depth',
        default_value='0.08',
        description='Tip distance beyond the trocar marker during RCM registration (m)'
    )
    controller_switch_service_arg = DeclareLaunchArgument(
        'controller_switch_service',
        default_value='/controller_manager/switch_controller',
        description='ros2_control service used to release/restore the arm controller'
    )
    arm_controller_name_arg = DeclareLaunchArgument(
        'arm_controller_name',
        default_value='fr3_arm_controller',
        description='Arm command controller managed during physical guiding'
    )

    # 1. Include Touch Driver Launch
    touch_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(driver_pkg_share, 'launch', 'device_driver.launch.py')
        ),
        launch_arguments={
            'device_name': LaunchConfiguration('device_name'),
            'rviz': 'false'  # A shared RViz instance is launched separately.
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_haptic_driver'))
    )

    # 2. Teleoperation Mapping Node
    teleop_node = Node(
        package='phantom_panda_teleop',
        executable='phantom_panda_teleop_node',
        name='phantom_panda_teleop_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_rcm': LaunchConfiguration('use_rcm'),
                'fixed_rcm': LaunchConfiguration('fixed_rcm'),
                'capture_fixed_rcm_from_marker':
                    LaunchConfiguration('capture_fixed_rcm_from_marker'),
                'rcm_x': LaunchConfiguration('rcm_x'),
                'rcm_y': LaunchConfiguration('rcm_y'),
                'rcm_z': LaunchConfiguration('rcm_z'),
                'rcm_normal_x': LaunchConfiguration('rcm_normal_x'),
                'rcm_normal_y': LaunchConfiguration('rcm_normal_y'),
                'rcm_normal_z': LaunchConfiguration('rcm_normal_z'),
                'tool_length': LaunchConfiguration('tool_length'),
                'expected_rcm_flange_distance':
                    LaunchConfiguration('expected_rcm_flange_distance'),
                'rcm_flange_distance_tolerance':
                    LaunchConfiguration('rcm_flange_distance_tolerance'),
                'controller_state_topic': LaunchConfiguration('controller_state_topic'),
                'positioning_mode': LaunchConfiguration('positioning_mode'),
                'start_in_registration': LaunchConfiguration('start_in_registration'),
                'auto_register_rcm': LaunchConfiguration('auto_register_rcm'),
                'two_stage_haptic_registration':
                    LaunchConfiguration('two_stage_haptic_registration'),
                'startup_align_flange_down':
                    LaunchConfiguration('startup_align_flange_down'),
                'fine_positioning_max_linear_vel':
                    LaunchConfiguration('fine_positioning_max_linear_vel'),
                'registration_insertion_depth':
                    LaunchConfiguration('registration_insertion_depth'),
                'controller_switch_service':
                    LaunchConfiguration('controller_switch_service'),
                'arm_controller_name': LaunchConfiguration('arm_controller_name'),
            }
        ]
    )

    return LaunchDescription([
        device_name_arg,
        params_file_arg,
        use_rcm_arg,
        fixed_rcm_arg,
        capture_fixed_rcm_from_marker_arg,
        rcm_x_arg,
        rcm_y_arg,
        rcm_z_arg,
        rcm_normal_x_arg,
        rcm_normal_y_arg,
        rcm_normal_z_arg,
        tool_length_arg,
        expected_rcm_flange_distance_arg,
        rcm_flange_distance_tolerance_arg,
        use_haptic_driver_arg,
        controller_state_topic_arg,
        positioning_mode_arg,
        start_in_registration_arg,
        auto_register_rcm_arg,
        two_stage_haptic_registration_arg,
        startup_align_flange_down_arg,
        fine_positioning_max_linear_vel_arg,
        registration_insertion_depth_arg,
        controller_switch_service_arg,
        arm_controller_name_arg,
        touch_driver_launch,
        teleop_node
    ])
