from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def typed(name: str, value_type: type) -> ParameterValue:
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument(
            "jaw_command_topic",
            default_value="",
            description=(
                "Optional std_msgs/msg/Bool override topic (true=closed)"
            ),
        ),
        DeclareLaunchArgument(
            "pose_topic",
            default_value=(
                "/phantom_panda_teleop_node/gripper_haptic_pose"
            ),
            description=(
                "PoseStamped stream published only while Button 2 is held"
            ),
        ),
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyUSB0",
            description="ESP32 serial device; /dev/serial/by-id/... preferred",
        ),
        DeclareLaunchArgument(
            "baud_rate",
            default_value="115200",
            description="ESP32 USB serial baud rate",
        ),
        DeclareLaunchArgument(
            "esp32_boot_delay_s",
            default_value="3.0",
            description="Delay after serial open before sending a pose",
        ),
        DeclareLaunchArgument(
            "reconnect_interval_s",
            default_value="1.0",
            description="Delay between failed serial reconnection attempts",
        ),
        DeclareLaunchArgument(
            "orientation_sign",
            default_value="1.0",
            description="Use -1.0 to reverse left/right yaw direction",
        ),
        DeclareLaunchArgument(
            "orientation_gain_degrees_per_meter",
            default_value="600.0",
            description="Tool yaw degrees per metre of horizontal stylus motion",
        ),
        DeclareLaunchArgument(
            "opening_sign",
            default_value="-1.0",
            description="-1.0 maps stylus up/down to close/open",
        ),
        DeclareLaunchArgument(
            "opening_gain_degrees_per_meter",
            default_value="900.0",
            description="Jaw-opening degrees per metre of vertical stylus motion",
        ),
        DeclareLaunchArgument(
            "min_center_degrees",
            default_value="-25.0",
            description=(
                "Lower grasper-yaw input limit; firmware backstop is -80"
            ),
        ),
        DeclareLaunchArgument(
            "max_center_degrees",
            default_value="80.0",
            description=(
                "Upper grasper-yaw input limit; firmware backstop is +80"
            ),
        ),
        DeclareLaunchArgument(
            "max_opening_degrees",
            default_value="160.0",
            description=(
                "Requested total jaw opening; maximum firmware limit is 160"
            ),
        ),
        DeclareLaunchArgument(
            "center_deadband_degrees",
            default_value="0.25",
            description="Minimum yaw target change that queues a serial pose",
        ),
        DeclareLaunchArgument(
            "opening_deadband_degrees",
            default_value="0.25",
            description="Minimum opening change that queues a serial pose",
        ),
        DeclareLaunchArgument(
            "position_deadband_m",
            default_value="0.0005",
            description="Clutch-relative stylus-position deadband",
        ),
        DeclareLaunchArgument(
            "position_filter_cutoff_hz",
            default_value="5.0",
            description="Low-pass cutoff for gripper stylus motion",
        ),
        DeclareLaunchArgument(
            "clutch_gap_s",
            default_value="0.10",
            description="Pose silence gap that starts a new clutch session",
        ),
        DeclareLaunchArgument(
            "max_serial_pose_rate_hz",
            default_value="50.0",
            description="Maximum serial pose-command rate; not a heartbeat",
        ),
    ]

    bridge = Node(
        package="geomagic_esp32_grasper_bridge",
        executable="bridge",
        name="geomagic_esp32_grasper_bridge",
        output="screen",
        parameters=[
            {
                "jaw_command_topic": LaunchConfiguration("jaw_command_topic"),
                "pose_topic": LaunchConfiguration("pose_topic"),
                "serial_port": LaunchConfiguration("serial_port"),
                "baud_rate": typed("baud_rate", int),
                "esp32_boot_delay_s": typed("esp32_boot_delay_s", float),
                "reconnect_interval_s": typed(
                    "reconnect_interval_s", float
                ),
                "orientation_sign": typed("orientation_sign", float),
                "orientation_gain_degrees_per_meter": typed(
                    "orientation_gain_degrees_per_meter", float
                ),
                "opening_sign": typed("opening_sign", float),
                "opening_gain_degrees_per_meter": typed(
                    "opening_gain_degrees_per_meter", float
                ),
                "min_center_degrees": typed(
                    "min_center_degrees", float
                ),
                "max_center_degrees": typed(
                    "max_center_degrees", float
                ),
                "max_opening_degrees": typed(
                    "max_opening_degrees", float
                ),
                "center_deadband_degrees": typed(
                    "center_deadband_degrees", float
                ),
                "opening_deadband_degrees": typed(
                    "opening_deadband_degrees", float
                ),
                "position_deadband_m": typed(
                    "position_deadband_m", float
                ),
                "position_filter_cutoff_hz": typed(
                    "position_filter_cutoff_hz", float
                ),
                "clutch_gap_s": typed("clutch_gap_s", float),
                "max_serial_pose_rate_hz": typed(
                    "max_serial_pose_rate_hz", float
                ),
            }
        ],
    )

    return LaunchDescription(arguments + [bridge])
