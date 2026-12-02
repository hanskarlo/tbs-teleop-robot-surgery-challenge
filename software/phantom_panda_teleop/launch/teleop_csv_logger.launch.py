from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    output_directory = DeclareLaunchArgument(
        'output_directory',
        default_value='teleop_logs',
        description='Directory for timestamped CSV files (relative to launch working directory)'
    )
    output_file = DeclareLaunchArgument(
        'output_file',
        default_value='',
        description='Exact CSV path; when set, overrides output_directory'
    )
    log_rate = DeclareLaunchArgument(
        'log_rate',
        default_value='100.0',
        description='CSV sampling rate in Hz'
    )
    joint_state_topic = DeclareLaunchArgument(
        'joint_state_topic',
        default_value='/franka/joint_states',
        description='Seven-axis Franka joint-state topic'
    )
    robot_pose_topic = DeclareLaunchArgument(
        'robot_pose_topic',
        default_value='/franka_robot_state_broadcaster/current_pose',
        description='Measured fr3_link8 PoseStamped topic'
    )
    haptic_wrench_topic = DeclareLaunchArgument(
        'haptic_wrench_topic',
        default_value='/geomagic_touch_x/command/wrench',
        description='Commanded haptic feedback Wrench topic'
    )

    logger = Node(
        package='phantom_panda_teleop',
        executable='teleop_csv_logger_node',
        name='teleop_csv_logger',
        output='screen',
        parameters=[{
            'output_directory': LaunchConfiguration('output_directory'),
            'output_file': LaunchConfiguration('output_file'),
            'log_rate': ParameterValue(
                LaunchConfiguration('log_rate'), value_type=float),
            'joint_state_topic': LaunchConfiguration('joint_state_topic'),
            'robot_pose_topic': LaunchConfiguration('robot_pose_topic'),
            'haptic_wrench_topic': LaunchConfiguration('haptic_wrench_topic'),
        }],
    )

    return LaunchDescription([
        output_directory,
        output_file,
        log_rate,
        joint_state_topic,
        robot_pose_topic,
        haptic_wrench_topic,
        logger,
    ])
