#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "phantom_panda_teleop/haptic_mapping.hpp"
#include "phantom_panda_teleop/rcm_geometry.hpp"
#include "phantom_panda_teleop/rcm_recovery.hpp"
#include "phantom_panda_teleop/realtime_mapping.hpp"

namespace
{
static_assert(std::atomic<double>::is_always_lock_free, "Lock-free double atomics are required.");
static_assert(
  std::atomic<uint64_t>::is_always_lock_free,
  "Lock-free sequence atomics are required.");

struct PoseSample
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  int64_t stamp_nanoseconds{0};
};

// Single-writer seqlock snapshots keep ROS message parsing out of the command timer.
// Atomic<double> is lock-free on the supported amd64 Ubuntu 22.04 target.
class AtomicPoseSnapshot
{
public:
  void write(const geometry_msgs::msg::PoseStamped & message) noexcept
  {
    sequence_.fetch_add(1, std::memory_order_acq_rel);
    px_.store(message.pose.position.x, std::memory_order_relaxed);
    py_.store(message.pose.position.y, std::memory_order_relaxed);
    pz_.store(message.pose.position.z, std::memory_order_relaxed);
    qx_.store(message.pose.orientation.x, std::memory_order_relaxed);
    qy_.store(message.pose.orientation.y, std::memory_order_relaxed);
    qz_.store(message.pose.orientation.z, std::memory_order_relaxed);
    qw_.store(message.pose.orientation.w, std::memory_order_relaxed);
    const int64_t stamp = static_cast<int64_t>(message.header.stamp.sec) * 1000000000LL +
      static_cast<int64_t>(message.header.stamp.nanosec);
    stamp_nanoseconds_.store(stamp, std::memory_order_relaxed);
    sequence_.fetch_add(1, std::memory_order_release);
  }

  bool read(PoseSample & sample) const noexcept
  {
    for (int attempt = 0; attempt < 3; ++attempt) {
      const uint64_t before = sequence_.load(std::memory_order_acquire);
      if ((before & 1U) != 0U || before == 0U) {
        continue;
      }
      sample.position = Eigen::Vector3d(
        px_.load(std::memory_order_relaxed), py_.load(std::memory_order_relaxed),
        pz_.load(std::memory_order_relaxed));
      sample.orientation = Eigen::Quaterniond(
        qw_.load(std::memory_order_relaxed), qx_.load(std::memory_order_relaxed),
        qy_.load(std::memory_order_relaxed), qz_.load(std::memory_order_relaxed));
      sample.stamp_nanoseconds = stamp_nanoseconds_.load(std::memory_order_relaxed);
      const uint64_t after = sequence_.load(std::memory_order_acquire);
      if (before == after) {
        return true;
      }
    }
    return false;
  }

private:
  alignas(64) std::atomic<uint64_t> sequence_{0};
  std::atomic<double> px_{0.0}, py_{0.0}, pz_{0.0};
  std::atomic<double> qx_{0.0}, qy_{0.0}, qz_{0.0}, qw_{1.0};
  std::atomic<int64_t> stamp_nanoseconds_{0};
};

struct MotionSample
{
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
  int64_t stamp_nanoseconds{0};
};

class AtomicMotionSnapshot
{
public:
  void write(const geometry_msgs::msg::TwistStamped & message) noexcept
  {
    const int64_t stamp = static_cast<int64_t>(message.header.stamp.sec) * 1000000000LL +
      static_cast<int64_t>(message.header.stamp.nanosec);
    const Eigen::Vector3d velocity(
      message.twist.linear.x, message.twist.linear.y, message.twist.linear.z);
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    const double dt = static_cast<double>(stamp - writer_stamp_nanoseconds_) * 1e-9;
    if (writer_initialized_ && dt > 1e-6 && dt < 0.1) {
      acceleration = (velocity - writer_velocity_) / dt;
    }
    writer_velocity_ = velocity;
    writer_stamp_nanoseconds_ = stamp;
    writer_initialized_ = true;

    sequence_.fetch_add(1, std::memory_order_acq_rel);
    for (int axis = 0; axis < 3; ++axis) {
      velocity_[axis].store(velocity[axis], std::memory_order_relaxed);
      acceleration_[axis].store(acceleration[axis], std::memory_order_relaxed);
    }
    stamp_nanoseconds_.store(stamp, std::memory_order_relaxed);
    sequence_.fetch_add(1, std::memory_order_release);
  }

  bool read(MotionSample & sample) const noexcept
  {
    for (int attempt = 0; attempt < 3; ++attempt) {
      const uint64_t before = sequence_.load(std::memory_order_acquire);
      if ((before & 1U) != 0U || before == 0U) {
        continue;
      }
      for (int axis = 0; axis < 3; ++axis) {
        sample.velocity[axis] = velocity_[axis].load(std::memory_order_relaxed);
        sample.acceleration[axis] = acceleration_[axis].load(std::memory_order_relaxed);
      }
      sample.stamp_nanoseconds = stamp_nanoseconds_.load(std::memory_order_relaxed);
      const uint64_t after = sequence_.load(std::memory_order_acquire);
      if (before == after) {
        return true;
      }
    }
    return false;
  }

private:
  alignas(64) std::atomic<uint64_t> sequence_{0};
  std::array<std::atomic<double>, 3> velocity_{};
  std::array<std::atomic<double>, 3> acceleration_{};
  std::atomic<int64_t> stamp_nanoseconds_{0};
  Eigen::Vector3d writer_velocity_{Eigen::Vector3d::Zero()};
  int64_t writer_stamp_nanoseconds_{0};
  bool writer_initialized_{false};
};

}  // namespace

enum class TeleopState
{
  HOMING = 0,
  REGISTRATION = 1,
  CLUTCHED = 2,
  ACTIVE = 3,
  SAFETY_HALT = 4
};

enum class HapticRegistrationStage
{
  ORIENTING,
  COARSE_ALIGN,
  FINE_ALIGN,
  INSERT
};

class PhantomPandaTeleopNode : public rclcpp::Node
{
public:
  PhantomPandaTeleopNode()
  : Node("phantom_panda_teleop_node")
  {
    // Declare and retrieve parameters
    this->declare_parameter("update_rate", 200.0);
    this->declare_parameter("haptic_base_frame", "touch_x_base");
    this->declare_parameter("haptic_ee_frame", "touch_x_ee");
    this->declare_parameter("robot_base_frame", "fr3_link0");
    this->declare_parameter("robot_ee_frame", "fr3_link8");
    this->declare_parameter("robot_tool_tip_frame", "biorob_tool_tip");
    this->declare_parameter("haptic_pose_topic", "/geomagic_touch_x/pose");
    this->declare_parameter("haptic_twist_topic", "/geomagic_touch_x/twist");
    this->declare_parameter(
      "robot_pose_topic", "/franka_robot_state_broadcaster/current_pose");
    // tip_position_scale is retained as the startup default for older parameter
    // files. The three axis parameters are the active RCM tip sensitivity gains.
    this->declare_parameter("tip_position_scale", 0.2);
    const double legacy_tip_position_scale =
      this->get_parameter("tip_position_scale").as_double();
    this->declare_parameter("tip_position_scale_x", legacy_tip_position_scale);
    this->declare_parameter("tip_position_scale_y", legacy_tip_position_scale);
    this->declare_parameter("tip_position_scale_z", legacy_tip_position_scale);
    this->declare_parameter("enable_haptic_roll", true);
    this->declare_parameter("haptic_roll_scale", 1.0);
    this->declare_parameter("haptic_roll_deadband", 0.01);
    this->declare_parameter("haptic_roll_kp", 2.0);
    this->declare_parameter("haptic_roll_max_velocity", 0.20);
    this->declare_parameter("flange_roll_velocity_topic", "~/flange_roll_velocity");
    // The command cone is an interior operating workspace. The hard limit is the
    // empirically validated physical boundary for the 8 mm shaft/trocar setup.
    this->declare_parameter("command_max_tilt_angle", M_PI / 3.0);       // 60 deg
    this->declare_parameter("hard_max_tilt_angle", 7.0 * M_PI / 18.0);  // 70 deg
    this->declare_parameter("enable_tilt_haptic_cue", true);
    this->declare_parameter("haptic_wrench_topic", "/geomagic_touch_x/command/wrench");
    this->declare_parameter("tilt_cue_force", 0.3);
    this->declare_parameter("tilt_cue_pulse_duration", 0.10);
    this->declare_parameter("tilt_cue_gap_duration", 0.08);
    this->declare_parameter("enable_haptic_velocity_cue", true);
    this->declare_parameter("haptic_velocity_cue_force", 0.25);
    this->declare_parameter("haptic_velocity_cue_pulse_duration", 0.08);
    this->declare_parameter("haptic_velocity_cue_gap_duration", 0.06);
    this->declare_parameter("tip_direction_transition_depth", 0.02);
    this->declare_parameter("deadband_position", 0.0005); // 0.5 mm deadband
    this->declare_parameter("cutoff_freq", 12.0); // low-delay tremor low-pass cutoff
    this->declare_parameter("master_max_velocity", 0.25); // haptic Cartesian speed [m/s]
    this->declare_parameter("master_max_acceleration", 3.0); // haptic acceleration [m/s^2]
    this->declare_parameter("adaptive_min_scale", 0.0);
    this->declare_parameter("debug_mode", false);
    this->declare_parameter("latency_log_period_cycles", 1000);
    this->declare_parameter("latency_target_us", 100.0);
    this->declare_parameter("rcm_x", 0.57);
    this->declare_parameter("rcm_y", 0.0);
    this->declare_parameter("rcm_z", 0.175);
    this->declare_parameter("rcm_normal_x", 0.0);
    this->declare_parameter("rcm_normal_y", 0.0);
    this->declare_parameter("rcm_normal_z", 1.0);
    this->declare_parameter("fixed_rcm", true);
    this->declare_parameter("capture_fixed_rcm_from_marker", false);
    this->declare_parameter("expected_rcm_flange_distance", -1.0);
    this->declare_parameter("rcm_flange_distance_tolerance", 0.003);
    this->declare_parameter("tool_length", 0.25); // 25 cm tool length
    this->declare_parameter("min_insertion_depth", 0.0);
    this->declare_parameter("max_insertion_depth", 0.23);
    this->declare_parameter("registration_insertion_depth", 0.08);
    this->declare_parameter("rcm_hole_diameter", 0.03);
    this->declare_parameter("shaft_diameter", 0.008);
    this->declare_parameter("shaft_marker_extension", 0.15);
    this->declare_parameter("rcm_warning_error", 0.002);
    this->declare_parameter("rcm_activation_max_error", 0.0015);
    this->declare_parameter("rcm_recovery_exit_error", 0.00075);
    this->declare_parameter("rcm_recovery_settle_time", 0.05);
    this->declare_parameter("rcm_halt_error", 0.004);
    this->declare_parameter("rcm_correction_gain", 3.0);
    this->declare_parameter("rcm_recovery_max_linear_vel", 0.003);
    this->declare_parameter("custom_tool_state_topic", "~/custom_tool_closed");
    this->declare_parameter("use_rcm", true);
    this->declare_parameter("k_linear", 0.2);
    this->declare_parameter("haptic_timeout", 0.05); // 50 ms timeout
    this->declare_parameter("filtered_haptic_pose_topic", "~/filtered_haptic_pose");
    this->declare_parameter("gripper_haptic_pose_topic", "~/gripper_haptic_pose");
    this->declare_parameter("robot_state_timeout", 0.10);
    this->declare_parameter("command_chain_timeout", 0.25);
    this->declare_parameter("joy_topic", "/geomagic_touch_x/joy");
    this->declare_parameter("joint_state_topic", "/franka/joint_states");
    this->declare_parameter("servo_twist_topic", "/servo_node/delta_twist_cmds");
    this->declare_parameter("servo_status_topic", "/servo_node/status");
    this->declare_parameter("servo_start_service", "/servo_node/start_servo");
    this->declare_parameter(
      "servo_joint_command_topic", "/servo_node/joint_trajectory_raw");
    this->declare_parameter(
      "controller_state_topic", "/fr3_arm_controller/controller_state");
    this->declare_parameter("positioning_mode", "fixed");
    this->declare_parameter("start_in_registration", false);
    this->declare_parameter("auto_register_rcm", false);
    this->declare_parameter(
      "controller_switch_service", "/controller_manager/switch_controller");
    this->declare_parameter("arm_controller_name", "fr3_arm_controller");
    this->declare_parameter("positioning_max_linear_vel", 0.03);
    this->declare_parameter("fine_positioning_max_linear_vel", 0.01);
    this->declare_parameter("positioning_max_angular_vel", 0.05);
    this->declare_parameter("two_stage_haptic_registration", false);
    this->declare_parameter("startup_align_flange_down", false);
    this->declare_parameter("startup_alignment_tolerance", 1.0 * M_PI / 180.0);
    this->declare_parameter("startup_alignment_settle_time", 0.5);
    this->declare_parameter("registration_joint_velocity_tolerance", 0.01);
    this->declare_parameter("registration_settle_time", 0.5);
    this->declare_parameter<std::vector<double>>(
      "joint_velocity_halt_limits", {0.4, 0.4, 0.4, 0.4, 0.8, 0.8, 0.8});

    // Closed-loop proportional tracking gains
    this->declare_parameter("kp_pos", 12.0);
    this->declare_parameter("kp_rot", 8.0);
    this->declare_parameter("max_linear_vel", 0.15); // max Cartesian linear speed 15 cm/s
    this->declare_parameter("max_angular_vel", 0.5); // max Cartesian angular speed 0.5 rad/s
    this->declare_parameter("max_linear_accel", 0.15); // Cartesian acceleration limit [m/s^2]
    this->declare_parameter("max_angular_accel", 0.6); // Cartesian acceleration limit [rad/s^2]
    this->declare_parameter("max_linear_jerk", 1.0); // Cartesian jerk limit [m/s^3]
    this->declare_parameter("max_angular_jerk", 4.0); // Cartesian jerk limit [rad/s^3]

    this->get_parameter("update_rate", update_rate_);
    this->get_parameter("haptic_base_frame", haptic_base_frame_);
    this->get_parameter("haptic_ee_frame", haptic_ee_frame_);
    this->get_parameter("robot_base_frame", robot_base_frame_);
    this->get_parameter("robot_ee_frame", robot_ee_frame_);
    this->get_parameter("robot_tool_tip_frame", robot_tool_tip_frame_);
    this->get_parameter("haptic_pose_topic", haptic_pose_topic_);
    this->get_parameter("haptic_twist_topic", haptic_twist_topic_);
    this->get_parameter("robot_pose_topic", robot_pose_topic_);
    tip_position_scale_xyz_ = Eigen::Vector3d(
      this->get_parameter("tip_position_scale_x").as_double(),
      this->get_parameter("tip_position_scale_y").as_double(),
      this->get_parameter("tip_position_scale_z").as_double());
    this->get_parameter("enable_haptic_roll", enable_haptic_roll_);
    this->get_parameter("haptic_roll_scale", haptic_roll_scale_);
    this->get_parameter("haptic_roll_deadband", haptic_roll_deadband_);
    this->get_parameter("haptic_roll_kp", haptic_roll_kp_);
    this->get_parameter("haptic_roll_max_velocity", haptic_roll_max_velocity_);
    this->get_parameter("flange_roll_velocity_topic", flange_roll_velocity_topic_);
    this->get_parameter("command_max_tilt_angle", command_max_tilt_angle_);
    this->get_parameter("hard_max_tilt_angle", hard_max_tilt_angle_);
    this->get_parameter("enable_tilt_haptic_cue", enable_tilt_haptic_cue_);
    this->get_parameter("haptic_wrench_topic", haptic_wrench_topic_);
    this->get_parameter("tilt_cue_force", tilt_cue_force_);
    this->get_parameter("tilt_cue_pulse_duration", tilt_cue_pulse_duration_);
    this->get_parameter("tilt_cue_gap_duration", tilt_cue_gap_duration_);
    this->get_parameter("enable_haptic_velocity_cue", enable_haptic_velocity_cue_);
    this->get_parameter("haptic_velocity_cue_force", haptic_velocity_cue_force_);
    this->get_parameter(
      "haptic_velocity_cue_pulse_duration", haptic_velocity_cue_pulse_duration_);
    this->get_parameter("haptic_velocity_cue_gap_duration", haptic_velocity_cue_gap_duration_);
    this->get_parameter("tip_direction_transition_depth", tip_direction_transition_depth_);
    this->get_parameter("deadband_position", deadband_position_);
    this->get_parameter("cutoff_freq", cutoff_freq_);
    this->get_parameter("master_max_velocity", master_max_velocity_);
    this->get_parameter("master_max_acceleration", master_max_acceleration_);
    this->get_parameter("adaptive_min_scale", adaptive_min_scale_);
    this->get_parameter("debug_mode", debug_mode_);
    this->get_parameter("latency_log_period_cycles", latency_log_period_cycles_);
    this->get_parameter("latency_target_us", latency_target_us_);
    this->get_parameter("tool_length", tool_length_);
    this->get_parameter("min_insertion_depth", min_insertion_depth_);
    this->get_parameter("max_insertion_depth", max_insertion_depth_);
    this->get_parameter("registration_insertion_depth", registration_insertion_depth_);
    this->get_parameter("rcm_hole_diameter", rcm_hole_diameter_);
    this->get_parameter("shaft_diameter", shaft_diameter_);
    this->get_parameter("shaft_marker_extension", shaft_marker_extension_);
    this->get_parameter("rcm_warning_error", rcm_warning_error_);
    this->get_parameter("rcm_activation_max_error", rcm_activation_max_error_);
    this->get_parameter("rcm_recovery_exit_error", rcm_recovery_exit_error_);
    this->get_parameter("rcm_recovery_settle_time", rcm_recovery_settle_time_);
    this->get_parameter("rcm_halt_error", rcm_halt_error_);
    this->get_parameter("rcm_correction_gain", rcm_correction_gain_);
    this->get_parameter("rcm_recovery_max_linear_vel", rcm_recovery_max_linear_vel_);
    this->get_parameter("expected_rcm_flange_distance", expected_rcm_flange_distance_);
    this->get_parameter("rcm_flange_distance_tolerance", rcm_flange_distance_tolerance_);
    this->get_parameter("custom_tool_state_topic", custom_tool_state_topic_);
    this->get_parameter("use_rcm", use_rcm_);
    this->get_parameter("k_linear", k_linear_);
    this->get_parameter("haptic_timeout", haptic_timeout_);
    this->get_parameter("filtered_haptic_pose_topic", filtered_haptic_pose_topic_);
    this->get_parameter("gripper_haptic_pose_topic", gripper_haptic_pose_topic_);
    this->get_parameter("robot_state_timeout", robot_state_timeout_);
    this->get_parameter("command_chain_timeout", command_chain_timeout_);
    this->get_parameter("joy_topic", joy_topic_);
    this->get_parameter("joint_state_topic", joint_state_topic_);
    this->get_parameter("servo_twist_topic", servo_twist_topic_);
    this->get_parameter("servo_status_topic", servo_status_topic_);
    this->get_parameter("servo_start_service", servo_start_service_);
    this->get_parameter("servo_joint_command_topic", servo_joint_command_topic_);
    this->get_parameter("controller_state_topic", controller_state_topic_);
    this->get_parameter("positioning_mode", positioning_mode_);
    this->get_parameter("start_in_registration", start_in_registration_);
    this->get_parameter("auto_register_rcm", auto_register_rcm_);
    this->get_parameter("fixed_rcm", fixed_rcm_);
    this->get_parameter("capture_fixed_rcm_from_marker", capture_fixed_rcm_from_marker_);
    this->get_parameter("controller_switch_service", controller_switch_service_);
    this->get_parameter("arm_controller_name", arm_controller_name_);
    this->get_parameter("positioning_max_linear_vel", positioning_max_linear_vel_);
    this->get_parameter(
      "fine_positioning_max_linear_vel", fine_positioning_max_linear_vel_);
    this->get_parameter("positioning_max_angular_vel", positioning_max_angular_vel_);
    this->get_parameter("two_stage_haptic_registration", two_stage_haptic_registration_);
    this->get_parameter("startup_align_flange_down", startup_align_flange_down_);
    this->get_parameter("startup_alignment_tolerance", startup_alignment_tolerance_);
    this->get_parameter("startup_alignment_settle_time", startup_alignment_settle_time_);
    this->get_parameter(
      "registration_joint_velocity_tolerance", registration_joint_velocity_tolerance_);
    this->get_parameter("registration_settle_time", registration_settle_time_);
    this->get_parameter("joint_velocity_halt_limits", joint_velocity_halt_limits_);
    this->get_parameter("kp_pos", kp_pos_);
    this->get_parameter("kp_rot", kp_rot_);
    this->get_parameter("max_linear_vel", max_linear_vel_);
    this->get_parameter("max_angular_vel", max_angular_vel_);
    this->get_parameter("max_linear_accel", max_linear_accel_);
    this->get_parameter("max_angular_accel", max_angular_accel_);
    this->get_parameter("max_linear_jerk", max_linear_jerk_);
    this->get_parameter("max_angular_jerk", max_angular_jerk_);

    if (update_rate_ <= 0.0 || max_linear_vel_ <= 0.0 || max_angular_vel_ <= 0.0 ||
      max_linear_accel_ <= 0.0 || max_angular_accel_ <= 0.0 ||
      max_linear_jerk_ <= 0.0 || max_angular_jerk_ <= 0.0)
    {
      throw std::invalid_argument("Update rate and Cartesian motion limits must all be positive.");
    }
    if (!tip_position_scale_xyz_.allFinite() ||
      (tip_position_scale_xyz_.array() < 0.0).any() ||
      !std::isfinite(haptic_roll_scale_) ||
      haptic_roll_deadband_ < 0.0 || haptic_roll_kp_ <= 0.0 ||
      haptic_roll_max_velocity_ <= 0.0 || k_linear_ < 0.0 ||
      command_max_tilt_angle_ < 0.0 || hard_max_tilt_angle_ <= command_max_tilt_angle_ ||
      hard_max_tilt_angle_ >= M_PI_2 ||
      tilt_cue_force_ < 0.0 || tilt_cue_force_ > 1.0 ||
      tilt_cue_pulse_duration_ <= 0.0 || tilt_cue_gap_duration_ < 0.0 ||
      haptic_velocity_cue_force_ < 0.0 || haptic_velocity_cue_force_ > 1.0 ||
      haptic_velocity_cue_pulse_duration_ <= 0.0 || haptic_velocity_cue_gap_duration_ < 0.0 ||
      tip_direction_transition_depth_ <= 0.0 ||
      master_max_velocity_ <= 0.0 || master_max_acceleration_ <= 0.0 ||
      adaptive_min_scale_ < 0.0 || adaptive_min_scale_ > 1.0 ||
      latency_log_period_cycles_ <= 0 || latency_target_us_ <= 0.0 ||
      haptic_timeout_ <= 0.0 || robot_state_timeout_ <= 0.0 || command_chain_timeout_ <= 0.0)
    {
      throw std::invalid_argument(
              "Per-axis tip position scales must be finite and nonnegative; "
              "roll gains/limits must be positive, "
              "command_max_tilt_angle must be below "
              "hard_max_tilt_angle in [0, pi/2), "
              "haptic cue forces/scales must be bounded, and motion, latency, transition, "
              "and timeout limits must be positive.");
    }
    if (joint_velocity_halt_limits_.size() != 7 ||
      std::any_of(
        joint_velocity_halt_limits_.begin(), joint_velocity_halt_limits_.end(),
        [](double limit) {return !std::isfinite(limit) || limit <= 0.0;}))
    {
      throw std::invalid_argument("joint_velocity_halt_limits must contain seven positive values.");
    }
    if (tool_length_ <= 0.0 || min_insertion_depth_ < 0.0 ||
      max_insertion_depth_ <= min_insertion_depth_ || max_insertion_depth_ >= tool_length_)
    {
      throw std::invalid_argument(
              "Insertion limits must satisfy 0 <= min_insertion_depth < max_insertion_depth < tool_length.");
    }
    if (!std::isfinite(expected_rcm_flange_distance_) ||
      expected_rcm_flange_distance_ == 0.0 ||
      (expected_rcm_flange_distance_ < 0.0 && expected_rcm_flange_distance_ != -1.0) ||
      !std::isfinite(rcm_flange_distance_tolerance_) ||
      rcm_flange_distance_tolerance_ < 0.0)
    {
      throw std::invalid_argument(
              "expected_rcm_flange_distance must be -1 (disabled) or positive; "
              "rcm_flange_distance_tolerance must be nonnegative.");
    }
    if (registration_insertion_depth_ < min_insertion_depth_ ||
      registration_insertion_depth_ > max_insertion_depth_)
    {
      throw std::invalid_argument(
              "registration_insertion_depth must lie within the configured insertion limits.");
    }
    if (rcm_hole_diameter_ <= 0.0 || shaft_diameter_ <= 0.0 ||
      shaft_diameter_ >= rcm_hole_diameter_ || shaft_marker_extension_ < 0.0 ||
      rcm_warning_error_ < 0.0 || rcm_activation_max_error_ <= 0.0 ||
      rcm_recovery_exit_error_ < 0.0 ||
      rcm_recovery_exit_error_ >= rcm_activation_max_error_ ||
      !std::isfinite(rcm_recovery_settle_time_) || rcm_recovery_settle_time_ <= 0.0 ||
      rcm_halt_error_ <= 0.0 || rcm_halt_error_ < rcm_activation_max_error_ ||
      rcm_correction_gain_ < 0.0 || rcm_recovery_max_linear_vel_ <= 0.0 ||
      rcm_recovery_max_linear_vel_ > max_linear_vel_)
    {
      throw std::invalid_argument(
              "The shaft diameter must fit the RCM hole; the RCM recovery exit threshold "
              "must be below its positive activation threshold, settle time must be positive, "
              "the large-error threshold must exceed activation error, correction gain must be "
              "nonnegative, and recovery velocity must be positive and no greater than "
              "max_linear_vel.");
    }
    if (positioning_mode_ != "fixed" && positioning_mode_ != "haptic_jog" &&
      positioning_mode_ != "physical_guiding")
    {
      throw std::invalid_argument(
              "positioning_mode must be fixed, haptic_jog, or physical_guiding.");
    }
    if (positioning_max_linear_vel_ <= 0.0 || fine_positioning_max_linear_vel_ <= 0.0 ||
      fine_positioning_max_linear_vel_ > positioning_max_linear_vel_ ||
      positioning_max_angular_vel_ <= 0.0 ||
      startup_alignment_tolerance_ <= 0.0 || startup_alignment_tolerance_ >= M_PI_2 ||
      startup_alignment_settle_time_ < 0.0 ||
      registration_joint_velocity_tolerance_ < 0.0 || registration_settle_time_ < 0.0)
    {
      throw std::invalid_argument(
              "Positioning limits and startup alignment tolerance must be positive, "
              "and the fine positioning limit must not exceed the coarse limit; "
              "registration settle times and velocity guards must be nonnegative.");
    }
    if (two_stage_haptic_registration_ && positioning_mode_ != "haptic_jog") {
      throw std::invalid_argument(
              "two_stage_haptic_registration requires positioning_mode=haptic_jog.");
    }

    this->declare_parameter("maximize_collision_thresholds", false);
    this->get_parameter("maximize_collision_thresholds", maximize_collision_thresholds_);

    set_collision_behavior_client_ =
      this->create_client<franka_msgs::srv::SetFullCollisionBehavior>(
      "/service_server/set_full_collision_behavior");

    // Minimum-phase one-pole filters: the RCM path filters the master displacement
    // once and relies on rate limiting afterward, avoiding stacked filter delay.
    twist_linear_filter_.setup(cutoff_freq_, update_rate_);
    twist_angular_filter_.setup(cutoff_freq_, update_rate_);

    // Set initial RCM coordinates
    rcm_position_ = Eigen::Vector3d(
      this->get_parameter("rcm_x").as_double(),
      this->get_parameter("rcm_y").as_double(),
      this->get_parameter("rcm_z").as_double()
    );
    rcm_plane_normal_ = Eigen::Vector3d(
      this->get_parameter("rcm_normal_x").as_double(),
      this->get_parameter("rcm_normal_y").as_double(),
      this->get_parameter("rcm_normal_z").as_double());
    if (!rcm_position_.allFinite() || !rcm_plane_normal_.allFinite() ||
      rcm_plane_normal_.norm() < 1e-9)
    {
      throw std::invalid_argument("The RCM position and plane normal must be finite and valid.");
    }
    rcm_plane_normal_.normalize();

    // Setup filtering
    butterworth_filter_.setup(cutoff_freq_, update_rate_);
    rcm_recovery_hysteresis_.setup(
      rcm_activation_max_error_, rcm_recovery_exit_error_,
      std::max<std::size_t>(
        1U, static_cast<std::size_t>(std::ceil(rcm_recovery_settle_time_ * update_rate_))));

    // Setup TF buffer and listener
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Setup Subscribers & Publishers
    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
      joy_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PhantomPandaTeleopNode::joy_callback, this, std::placeholders::_1));

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PhantomPandaTeleopNode::joint_state_callback, this, std::placeholders::_1));

    haptic_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      haptic_pose_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PhantomPandaTeleopNode::haptic_pose_callback, this, std::placeholders::_1));
    haptic_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      haptic_twist_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PhantomPandaTeleopNode::haptic_twist_callback, this, std::placeholders::_1));
    robot_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      robot_pose_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PhantomPandaTeleopNode::robot_pose_callback, this, std::placeholders::_1));

    // MoveIt Servo Cartesian command input publisher
    twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      servo_twist_topic_, 10);
    haptic_wrench_pub_ = this->create_publisher<geometry_msgs::msg::Wrench>(
      haptic_wrench_topic_, 10);
    filtered_haptic_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      filtered_haptic_pose_topic_, 10);
    gripper_haptic_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      gripper_haptic_pose_topic_, rclcpp::SensorDataQoS());

    // Servo reports singularity, collision, and joint-bound conditions on this topic.
    servo_status_sub_ = this->create_subscription<std_msgs::msg::Int8>(
      servo_status_topic_, 10,
      std::bind(&PhantomPandaTeleopNode::servo_status_callback, this, std::placeholders::_1));

    // Observe both sides of the Servo/controller boundary. These subscriptions do not alter
    // commands; they make a disconnected or non-executing real-hardware pipeline explicit.
    servo_joint_command_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      servo_joint_command_topic_, 10,
      std::bind(
        &PhantomPandaTeleopNode::servo_joint_command_callback, this,
        std::placeholders::_1));
    controller_state_sub_ =
      this->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      controller_state_topic_, 10,
      std::bind(&PhantomPandaTeleopNode::controller_state_callback, this, std::placeholders::_1));

    auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    teleop_state_pub_ = this->create_publisher<std_msgs::msg::Int8>("~/state", state_qos);
    custom_tool_state_pub_ =
      this->create_publisher<std_msgs::msg::Bool>(custom_tool_state_topic_, state_qos);
    rcm_marker_pub_ =
      this->create_publisher<visualization_msgs::msg::MarkerArray>("~/rcm_markers", 10);
    rcm_error_pub_ = this->create_publisher<std_msgs::msg::Float64>("~/rcm_error", 10);
    rcm_desired_pub_ =
      this->create_publisher<geometry_msgs::msg::PointStamped>("~/rcm_desired", 10);
    rcm_actual_pub_ =
      this->create_publisher<geometry_msgs::msg::PointStamped>("~/rcm_actual", 10);
    flange_roll_velocity_pub_ = this->create_publisher<std_msgs::msg::Float64>(
      flange_roll_velocity_topic_, 10);

    // Setup calibration services
    register_rcm_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "~/register_rcm",
      std::bind(
        &PhantomPandaTeleopNode::register_rcm_callback, this, std::placeholders::_1,
        std::placeholders::_2));
    proceed_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "~/proceed",
      std::bind(
        &PhantomPandaTeleopNode::proceed_callback, this, std::placeholders::_1,
        std::placeholders::_2));

    // Initialize state
    if (use_rcm_ && (capture_fixed_rcm_from_marker_ || !fixed_rcm_)) {
      state_ = start_in_registration_ ? TeleopState::REGISTRATION : TeleopState::HOMING;
    } else {
      state_ = use_rcm_ && fixed_rcm_ ? TeleopState::CLUTCHED : TeleopState::HOMING;
    }
    homing_timer_ = 0.0;
    custom_tool_closed_ = false;
    prev_joy_button1_ = 0;
    prev_joy_button2_ = 0;
    servo_started_ = false;
    servo_start_request_pending_ = false;
    command_limiter_initialized_ = false;
    have_recent_joint_state_ = false;
    have_servo_joint_command_ = false;
    have_controller_state_ = false;
    rcm_registered_ = use_rcm_ && fixed_rcm_ && !capture_fixed_rcm_from_marker_;
    initial_marker_alignment_verified_ = false;
    rcm_recovery_active_ = false;
    active_mapping_uses_direct_haptic_pose_ = false;
    active_mapping_uses_direct_robot_pose_ = false;
    haptic_positioning_active_ = false;
    button1_pressed_ = false;
    button2_gripper_active_ = false;
    tilt_outside_command_cone_ = false;
    tilt_cue_active_ = false;
    haptic_velocity_cue_active_ = false;
    controller_switch_pending_ = false;
    guiding_controller_released_ = positioning_mode_ != "physical_guiding";
    haptic_registration_stage_ = HapticRegistrationStage::COARSE_ALIGN;
    flange_down_orientation_verified_ =
      !startup_align_flange_down_ || positioning_mode_ != "haptic_jog";
    startup_alignment_in_tolerance_ = false;
    latest_joint_velocities_.fill(0.0);
    last_joint_motion_time_ = this->get_clock()->now();
    last_controller_switch_attempt_ = this->get_clock()->now();
    last_auto_registration_attempt_ = this->get_clock()->now();
    max_controller_position_error_ = 0.0;
    max_controller_velocity_error_ = 0.0;
    latency_accumulated_us_ = 0.0;
    latency_maximum_us_ = 0.0;
    latency_cycle_count_ = 0;
    orientation_filter_alpha_ =
      1.0 - std::exp(-2.0 * M_PI * cutoff_freq_ / update_rate_);
    haptic_to_robot_rotation_ = phantom_panda_teleop::hapticToRobotRotation();

    twist_msg_.header.frame_id = robot_base_frame_;
    filtered_haptic_pose_msg_.header.frame_id = haptic_base_frame_;
    parameter_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(
        &PhantomPandaTeleopNode::on_parameters_set, this,
        std::placeholders::_1));
    publish_custom_tool_state();
    start_servo_client_ = this->create_client<std_srvs::srv::Trigger>(servo_start_service_);
    controller_switch_client_ =
      this->create_client<controller_manager_msgs::srv::SwitchController>(
      controller_switch_service_);

    // Run core control loop
    double loop_period_ms = 1000.0 / update_rate_;
    timer_ = this->create_wall_timer(
      std::chrono::duration<double, std::milli>(loop_period_ms),
      std::bind(&PhantomPandaTeleopNode::control_loop, this));
    marker_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&PhantomPandaTeleopNode::publish_rcm_visualization, this));

    RCLCPP_INFO(
      this->get_logger(), "BioRob teleop node initialized in %s mode. RCM Point: [%.3f, %.3f, %.3f]",
      state_ == TeleopState::REGISTRATION ? "REGISTRATION" :
      (state_ == TeleopState::CLUTCHED ? "CLUTCHED (fixed RCM)" : "HOMING"),
      rcm_position_.x(), rcm_position_.y(), rcm_position_.z());
    RCLCPP_INFO(
      this->get_logger(),
      "Command chain: %s -> %s -> %s",
      servo_twist_topic_.c_str(), servo_joint_command_topic_.c_str(),
      controller_state_topic_.c_str());
    RCLCPP_INFO(
      this->get_logger(),
      "Registration: positioning=%s, insertion marker=%.1f mm, automatic=%s, fixed RCM=%s, "
      "capture fixed RCM=%s",
      positioning_mode_.c_str(), registration_insertion_depth_ * 1000.0,
      auto_register_rcm_ ? "true" : "false", fixed_rcm_ ? "true" : "false",
      capture_fixed_rcm_from_marker_ ? "true" : "false");
    RCLCPP_INFO(
      this->get_logger(),
      "Low-latency state inputs: haptic pose=%s, haptic twist=%s, robot pose=%s",
      haptic_pose_topic_.c_str(), haptic_twist_topic_.c_str(), robot_pose_topic_.c_str());
  }

private:
  bool robot_is_stationary(std::string & reason)
  {
    if (!have_recent_joint_state_) {
      reason = "No complete arm joint-state feedback has been received.";
      return false;
    }

    const rclcpp::Time now = this->get_clock()->now();
    const double feedback_age = (now - last_joint_state_receipt_time_).seconds();
    if (feedback_age < 0.0 || feedback_age > robot_state_timeout_) {
      reason = "Arm joint-state feedback is stale.";
      return false;
    }

    double max_velocity = 0.0;
    for (const double velocity : latest_joint_velocities_) {
      if (!std::isfinite(velocity)) {
        reason = "Arm joint-state feedback contains a non-finite velocity.";
        return false;
      }
      max_velocity = std::max(max_velocity, std::abs(velocity));
    }
    if (max_velocity > registration_joint_velocity_tolerance_) {
      std::ostringstream stream;
      stream << "Robot is still moving (maximum joint speed " << std::fixed <<
        std::setprecision(4) << max_velocity << " rad/s).";
      reason = stream.str();
      return false;
    }

    const double stationary_time = (now - last_joint_motion_time_).seconds();
    if (stationary_time < registration_settle_time_) {
      std::ostringstream stream;
      stream << "Robot must remain stationary for " << std::fixed << std::setprecision(2) <<
        registration_settle_time_ << " s before registration.";
      reason = stream.str();
      return false;
    }
    return true;
  }

  bool request_arm_controller_switch(bool activate)
  {
    if (controller_switch_pending_) {
      return false;
    }
    if (!controller_switch_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting for controller switch service %s.", controller_switch_service_.c_str());
      return false;
    }

    auto request =
      std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    if (activate) {
      request->activate_controllers = {arm_controller_name_};
    } else {
      request->deactivate_controllers = {arm_controller_name_};
    }
    request->strictness =
      controller_manager_msgs::srv::SwitchController::Request::STRICT;
    request->activate_asap = true;
    request->timeout.sec = 5;
    request->timeout.nanosec = 0;

    controller_switch_pending_ = true;
    last_controller_switch_attempt_ = this->get_clock()->now();
    controller_switch_client_->async_send_request(
      request,
      [this, activate](
        rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture future) {
        controller_switch_pending_ = false;
        try {
          const auto response = future.get();
          if (!response->ok) {
            RCLCPP_ERROR(
              this->get_logger(), "Failed to %s arm controller %s.",
              activate ? "activate" : "deactivate", arm_controller_name_.c_str());
            return;
          }

          if (activate) {
            guiding_controller_released_ = false;
            have_controller_state_ = false;
            RCLCPP_INFO(
              this->get_logger(), "Arm controller %s reactivated; robot is held.",
              arm_controller_name_.c_str());
            if (state_ == TeleopState::REGISTRATION && (rcm_registered_ || !use_rcm_)) {
              state_ = TeleopState::CLUTCHED;
              RCLCPP_INFO(
                this->get_logger(),
                "Transitioned from REGISTRATION to CLUTCHED state.");
            }
          } else {
            guiding_controller_released_ = true;
            have_controller_state_ = false;
            RCLCPP_WARN(
              this->get_logger(),
              "Arm command controller is inactive. Use the Franka guiding buttons to "
              "position the tool; do not proceed until the arm is stationary.");
          }
        } catch (const std::exception & exception) {
          RCLCPP_ERROR(
            this->get_logger(), "Controller switch request failed: %s", exception.what());
        }
      });
    return true;
  }

  // Service to dynamically register Trocar RCM point
  void register_rcm_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    (void)request;

    if (!use_rcm_) {
      response->success = false;
      response->message = "RCM constraint is currently disabled.";
      return;
    }
    if (fixed_rcm_ && (!capture_fixed_rcm_from_marker_ || rcm_registered_)) {
      response->success = false;
      response->message = "RCM is fixed and already locked; registration is disabled.";
      return;
    }
    if (state_ != TeleopState::REGISTRATION) {
      response->success = false;
      response->message = "RCM registration is only allowed in REGISTRATION state.";
      return;
    }
    if (button1_pressed_) {
      response->success = false;
      response->message = "Release the haptic clutch before registering the RCM.";
      return;
    }
    std::string stationary_reason;
    if (!robot_is_stationary(stationary_reason)) {
      response->success = false;
      response->message = stationary_reason;
      return;
    }
    if (positioning_mode_ == "physical_guiding" && !guiding_controller_released_) {
      response->success = false;
      response->message =
        "The arm controller must remain inactive until the physical guiding pose is captured.";
      return;
    }
    if (positioning_mode_ == "physical_guiding" &&
      !controller_switch_client_->service_is_ready())
    {
      response->success = false;
      response->message = "Controller switch service is unavailable; refusing to capture.";
      return;
    }

    // Capture the explicit tool-tip frame after the known shaft marker has been placed
    // at the trocar. The tip is already registration_insertion_depth_ beyond the port.
    geometry_msgs::msg::TransformStamped robot_tf;
    geometry_msgs::msg::TransformStamped tool_tip_tf;
    try {
      robot_tf =
        tf_buffer_->lookupTransform(robot_base_frame_, robot_ee_frame_, tf2::TimePointZero);
      tool_tip_tf =
        tf_buffer_->lookupTransform(robot_base_frame_, robot_tool_tip_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      response->success = false;
      response->message = "Failed to lookup flange/tool-tip transform: " + std::string(ex.what());
      return;
    }

    Eigen::Vector3d p_ee(
      robot_tf.transform.translation.x,
      robot_tf.transform.translation.y,
      robot_tf.transform.translation.z
    );

    Eigen::Quaterniond q_ee(
      robot_tf.transform.rotation.w,
      robot_tf.transform.rotation.x,
      robot_tf.transform.rotation.y,
      robot_tf.transform.rotation.z
    );
    if (!q_ee.coeffs().allFinite() || q_ee.norm() < 1e-9) {
      response->success = false;
      response->message = "Flange orientation is invalid.";
      return;
    }
    q_ee.normalize();

    const Eigen::Vector3d p_tip(
      tool_tip_tf.transform.translation.x,
      tool_tip_tf.transform.translation.y,
      tool_tip_tf.transform.translation.z);
    const Eigen::Vector3d flange_to_tip = p_tip - p_ee;
    const double measured_tool_length = flange_to_tip.norm();
    const Eigen::Vector3d z_ee = q_ee.toRotationMatrix().col(2).normalized();
    if (!std::isfinite(measured_tool_length) || measured_tool_length <= max_insertion_depth_) {
      response->success = false;
      response->message = "Tool-tip frame produces an invalid tool length.";
      return;
    }

    const double axis_alignment = flange_to_tip.normalized().dot(z_ee);
    if (axis_alignment < std::cos(1.0 * M_PI / 180.0)) {
      response->success = false;
      response->message = "Tool-tip frame is not aligned with the flange local +Z axis.";
      return;
    }
    if (two_stage_haptic_registration_) {
      const double downward_alignment =
        std::clamp(z_ee.dot(-Eigen::Vector3d::UnitZ()), -1.0, 1.0);
      const double downward_error = std::acos(downward_alignment);
      if (downward_error > startup_alignment_tolerance_) {
        response->success = false;
        response->message =
          "Flange local +Z is no longer aligned with -Z of the robot base frame.";
        return;
      }
    }

    if (std::abs(measured_tool_length - tool_length_) > 0.001) {
      RCLCPP_WARN(
        this->get_logger(),
        "Configured tool length %.4f m differs from TF length %.4f m; using the TF length.",
        tool_length_, measured_tool_length);
      tool_length_ = measured_tool_length;
      this->set_parameter(rclcpp::Parameter("tool_length", tool_length_));
    }

    rcm_position_ = phantom_panda_teleop::rcmFromInsertedToolTip(
      p_tip, z_ee, registration_insertion_depth_);
    // Capture the physical trocar plane once. It must not subsequently follow the
    // moving instrument shaft; the instrument pivots through this fixed frame.
    rcm_plane_normal_ = z_ee;
    rcm_registered_ = true;
    this->set_parameters(
    {
      rclcpp::Parameter("rcm_x", rcm_position_.x()),
      rclcpp::Parameter("rcm_y", rcm_position_.y()),
      rclcpp::Parameter("rcm_z", rcm_position_.z())});

    RCLCPP_INFO(
      this->get_logger(),
      "Registered%s RCM trocar center at [%.3f, %.3f, %.3f] from %.1f mm insertion marker.",
      fixed_rcm_ ? " and locked fixed" : "",
      rcm_position_.x(), rcm_position_.y(), rcm_position_.z(),
      registration_insertion_depth_ * 1000.0);

    if (positioning_mode_ == "physical_guiding") {
      if (!request_arm_controller_switch(true)) {
        response->success = false;
        response->message =
          "RCM captured, but the arm-controller reactivation request could not be sent.";
        return;
      }
      response->success = true;
      response->message =
        "RCM captured. Reactivating the arm controller; wait for CLUTCHED state.";
    } else {
      state_ = TeleopState::CLUTCHED;
      response->success = true;
      response->message = "Trocar / RCM point registered successfully.";
      RCLCPP_INFO(this->get_logger(), "Transitioned from REGISTRATION to CLUTCHED state.");
    }
  }

  void register_rcm_from_haptic_button()
  {
    const bool entered_from_homing = state_ == TeleopState::HOMING;
    if (!entered_from_homing && state_ != TeleopState::REGISTRATION) {
      RCLCPP_WARN(
        this->get_logger(),
        "Button 2 RCM registration is only available during HOMING or REGISTRATION.");
      return;
    }

    if (entered_from_homing && two_stage_haptic_registration_ &&
      haptic_registration_stage_ != HapticRegistrationStage::INSERT)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "RCM capture is locked until the axial-only INSERT stage.");
      return;
    }

    // Use the same guarded capture path as the service. A failed direct capture returns
    // to HOMING so the operator can resume jogging and correct the alignment.
    if (entered_from_homing) {
      state_ = TeleopState::REGISTRATION;
    }
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    register_rcm_callback(request, response);
    if (!response->success && entered_from_homing) {
      state_ = TeleopState::HOMING;
    }

    if (response->success) {
      RCLCPP_INFO(
        this->get_logger(), "Button 2 registration: %s", response->message.c_str());
    } else {
      RCLCPP_WARN(
        this->get_logger(), "Button 2 registration rejected: %s", response->message.c_str());
    }
  }

  void try_auto_register_rcm()
  {
    const rclcpp::Time now = this->get_clock()->now();
    if ((now - last_auto_registration_attempt_).seconds() < 0.5) {
      return;
    }
    last_auto_registration_attempt_ = now;

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    register_rcm_callback(request, response);
    if (response->success) {
      RCLCPP_INFO(
        this->get_logger(), "Automatic inserted-tool registration: %s",
        response->message.c_str());
    } else {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting to auto-register the inserted tool: %s", response->message.c_str());
    }
  }

  void proceed_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    (void)request;

    if (state_ == TeleopState::HOMING) {
      if (button1_pressed_ || haptic_positioning_active_) {
        response->success = false;
        response->message =
          "Release the haptic positioning clutch before leaving HOMING.";
        return;
      }
      std::string stationary_reason;
      if (!robot_is_stationary(stationary_reason)) {
        response->success = false;
        response->message = stationary_reason;
        return;
      }
      if (positioning_mode_ == "physical_guiding" && !guiding_controller_released_) {
        response->success = false;
        response->message =
          "Waiting for the arm controller to deactivate before physical guiding.";
        return;
      }
      if (two_stage_haptic_registration_) {
        if (startup_align_flange_down_ && !flange_down_orientation_verified_) {
          response->success = false;
          response->message =
            "Press and hold Button 1 to align the flange with base -Z first.";
          return;
        }
        if (haptic_registration_stage_ == HapticRegistrationStage::ORIENTING) {
          response->success = false;
          response->message =
            "Hold Button 1 until flange alignment finishes before proceeding.";
          return;
        }
        if (haptic_registration_stage_ == HapticRegistrationStage::COARSE_ALIGN) {
          haptic_registration_stage_ = HapticRegistrationStage::FINE_ALIGN;
          response->success = true;
          response->message =
            "Coarse alignment locked. Fine Cartesian adjustment is now enabled.";
          RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
          return;
        }
        if (haptic_registration_stage_ == HapticRegistrationStage::FINE_ALIGN) {
          haptic_registration_stage_ = HapticRegistrationStage::INSERT;
          response->success = true;
          response->message =
            "Fine alignment locked. Haptic positioning is now axial-only for insertion.";
          RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
          return;
        }
      }
      if (use_rcm_) {
        state_ = TeleopState::REGISTRATION;
        response->success = true;
        response->message =
          "Transitioned from HOMING to REGISTRATION. The pose is locked for RCM capture.";
      } else if (positioning_mode_ == "physical_guiding") {
        state_ = TeleopState::REGISTRATION;
        if (!request_arm_controller_switch(true)) {
          state_ = TeleopState::HOMING;
          response->success = false;
          response->message = "Could not request arm-controller reactivation.";
          return;
        }
        response->success = true;
        response->message = "Reactivating the arm controller; wait for CLUTCHED state.";
      } else {
        state_ = TeleopState::CLUTCHED;
        response->success = true;
        response->message = "Transitioned from HOMING to CLUTCHED.";
      }
      RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
    } else if (state_ == TeleopState::SAFETY_HALT) {
      state_ = TeleopState::HOMING;
      haptic_positioning_active_ = false;
      haptic_registration_stage_ = HapticRegistrationStage::COARSE_ALIGN;
      flange_down_orientation_verified_ =
        !startup_align_flange_down_ || positioning_mode_ != "haptic_jog";
      startup_alignment_in_tolerance_ = false;
      if (positioning_mode_ == "physical_guiding") {
        guiding_controller_released_ = false;
      }
      response->success = true;
      response->message =
        "Reset from SAFETY_HALT to HOMING. Please ensure haptic device is connected and healthy.";
      RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
    } else {
      response->success = false;
      response->message = "Proceed command is only valid in HOMING or SAFETY_HALT state.";
    }
  }

  void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    if (msg->buttons.size() < 2) {return;}

    int button1 = msg->buttons[0]; // Front button (Clutch deadman switch)
    int button2 = msg->buttons[1]; // Rear button (registration/custom-tool toggle)
    button1_pressed_ = button1 == 1;

    // Check for haptic device warnings (e.g. max velocity exceeded)
    if (msg->buttons.size() >= 3 && msg->buttons[2] == 1) {
      start_haptic_velocity_cue();
      if (state_ == TeleopState::ACTIVE) {
        RCLCPP_WARN(
          this->get_logger(),
          "Haptic device exceeded max velocity! Disengaging active control and transitioning to CLUTCHED.");
        state_ = TeleopState::CLUTCHED;
      }
      if (haptic_positioning_active_) {
        haptic_positioning_active_ = false;
        publish_zero_velocity();
        RCLCPP_WARN(
          this->get_logger(),
          "Haptic velocity warning stopped HOMING positioning motion.");
      }
      prev_joy_button1_ = button1;
      prev_joy_button2_ = button2;
      button2_gripper_active_ = false;
      return;
    }

    // Button 1 is a positioning deadman before RCM registration.
    if (state_ == TeleopState::HOMING && positioning_mode_ == "haptic_jog") {
      if (button1 == 1 && prev_joy_button1_ == 0) {
        if (startup_align_flange_down_ && !flange_down_orientation_verified_) {
          haptic_registration_stage_ = HapticRegistrationStage::ORIENTING;
          startup_alignment_in_tolerance_ = false;
          RCLCPP_INFO(
            this->get_logger(),
            "Button 1 requested flange alignment with base -Z. Translation remains locked.");
        } else if (initialize_active_mapping(false)) {
          haptic_positioning_active_ = true;
          RCLCPP_INFO(
            this->get_logger(),
            "HOMING %s positioning clutch engaged; RCM constraint is not yet active.",
            haptic_registration_stage_ == HapticRegistrationStage::INSERT ?
            "axial-only INSERT" :
            (haptic_registration_stage_ == HapticRegistrationStage::FINE_ALIGN ?
            "FINE Cartesian" : "COARSE Cartesian"));
        }
      } else if (button1 == 0 && haptic_positioning_active_) {
        haptic_positioning_active_ = false;
        publish_zero_velocity();
        RCLCPP_INFO(
          this->get_logger(),
          "HOMING positioning clutch released; robot held for registration.");
      } else if (
        button1 == 0 && prev_joy_button1_ == 1 &&
        haptic_registration_stage_ == HapticRegistrationStage::ORIENTING)
      {
        publish_zero_velocity();
        RCLCPP_INFO(
          this->get_logger(),
          "Button 1 released; flange alignment paused. Press and hold to resume.");
      }
    }

    // Handle deadman clutch logic
    if (state_ == TeleopState::CLUTCHED && button1 == 1 && prev_joy_button1_ == 0) {
      // Transition to ACTIVE on rising edge of button1
      if (initialize_active_mapping()) {
        state_ = TeleopState::ACTIVE;
        RCLCPP_INFO(this->get_logger(), "Clutch engaged -> ACTIVE state.");
      }
    } else if (state_ == TeleopState::ACTIVE && button1 == 0) {
      // Transition back to CLUTCHED
      state_ = TeleopState::CLUTCHED;
      RCLCPP_INFO(this->get_logger(), "Clutch disengaged -> CLUTCHED state. Freezing robot.");
    }

    // Button 2 registers the RCM during positioning. After registration, a fresh
    // press starts the independent gripper-position clutch. A registration press
    // cannot leak through into gripper motion: Button 2 must first be released and
    // pressed again after registration.
    if (button2 == 1 && prev_joy_button2_ == 0) {
      if (state_ == TeleopState::HOMING || state_ == TeleopState::REGISTRATION) {
        if (state_ == TeleopState::HOMING && two_stage_haptic_registration_ &&
          haptic_registration_stage_ == HapticRegistrationStage::ORIENTING)
        {
          RCLCPP_WARN(
            this->get_logger(),
            "Button 2 ignored until automatic flange alignment finishes.");
        } else if (state_ == TeleopState::HOMING && two_stage_haptic_registration_ &&
          (haptic_registration_stage_ == HapticRegistrationStage::COARSE_ALIGN ||
          haptic_registration_stage_ == HapticRegistrationStage::FINE_ALIGN))
        {
          if (startup_align_flange_down_ && !flange_down_orientation_verified_) {
            RCLCPP_WARN(
              this->get_logger(),
              "Press and hold Button 1 to align the flange with base -Z before advancing.");
          } else if (button1_pressed_ || haptic_positioning_active_) {
            RCLCPP_WARN(
              this->get_logger(),
              "Release Button 1 before advancing the registration phase.");
          } else {
            std::string stationary_reason;
            if (!robot_is_stationary(stationary_reason)) {
              RCLCPP_WARN(
                this->get_logger(), "Cannot advance registration: %s", stationary_reason.c_str());
            } else {
              if (haptic_registration_stage_ == HapticRegistrationStage::COARSE_ALIGN) {
                haptic_registration_stage_ = HapticRegistrationStage::FINE_ALIGN;
                RCLCPP_INFO(
                  this->get_logger(),
                  "Button 2 locked COARSE alignment -> FINE. Button 1 now commands "
                  "lower-speed Cartesian adjustment; release and press Button 2 when centered.");
              } else {
                haptic_registration_stage_ = HapticRegistrationStage::INSERT;
                RCLCPP_INFO(
                  this->get_logger(),
                  "Button 2 locked FINE alignment -> INSERT. Button 1 now commands "
                  "axial motion only; release at the marker and press Button 2 to capture RCM.");
              }
            }
          }
        } else {
          register_rcm_from_haptic_button();
        }
      } else if (state_ == TeleopState::CLUTCHED || state_ == TeleopState::ACTIVE) {
        button2_gripper_active_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "Button 2 gripper clutch engaged. Stylus left/right controls tool yaw; "
          "up/down controls jaw closing/opening.");
      } else {
        RCLCPP_WARN(
          this->get_logger(), "Button 2 ignored while the teleoperation system is halted.");
      }
    }
    if (button2 == 0 && prev_joy_button2_ == 1 && button2_gripper_active_) {
      button2_gripper_active_ = false;
      RCLCPP_INFO(
        this->get_logger(),
        "Button 2 gripper clutch released. Holding the current gripper pose.");
    }
    prev_joy_button1_ = button1;
    prev_joy_button2_ = button2;
  }

  void haptic_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    haptic_pose_snapshot_.write(*message);
  }

  void haptic_twist_callback(const geometry_msgs::msg::TwistStamped::SharedPtr message)
  {
    haptic_motion_snapshot_.write(*message);
  }

  void robot_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    robot_pose_snapshot_.write(*message);
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (msg->name.size() != msg->velocity.size() || msg->name.size() != msg->position.size()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Ignoring arm joint state with missing position or velocity data.");
      return;
    }

    std::array<double, 7> measured_velocities{};
    std::array<double, 7> measured_positions{};
    for (size_t joint_index = 0; joint_index < joint_velocity_halt_limits_.size(); ++joint_index) {
      const std::string joint_name = "fr3_joint" + std::to_string(joint_index + 1);
      const auto name_it = std::find(msg->name.begin(), msg->name.end(), joint_name);
      if (name_it == msg->name.end()) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Ignoring incomplete /franka/joint_states feedback.");
        return;
      }

      const size_t state_index = static_cast<size_t>(std::distance(msg->name.begin(), name_it));
      measured_velocities[joint_index] = msg->velocity[state_index];
      measured_positions[joint_index] = msg->position[state_index];
    }

    const rclcpp::Time joint_state_time = this->get_clock()->now();
    latest_joint_velocities_ = measured_velocities;
    latest_joint_positions_ = measured_positions;
    const double maximum_measured_velocity = *std::max_element(
      measured_velocities.begin(), measured_velocities.end(),
      [](double left, double right) {return std::abs(left) < std::abs(right);});
    if (!std::isfinite(maximum_measured_velocity) ||
      std::abs(maximum_measured_velocity) > registration_joint_velocity_tolerance_)
    {
      last_joint_motion_time_ = joint_state_time;
    }
    last_joint_state_receipt_time_ = joint_state_time;
    have_recent_joint_state_ = true;
    const bool startup_alignment_active =
      state_ == TeleopState::HOMING &&
      haptic_registration_stage_ == HapticRegistrationStage::ORIENTING &&
      button1_pressed_;
    if (state_ != TeleopState::ACTIVE && !haptic_positioning_active_ &&
      !startup_alignment_active)
    {
      return;
    }

    for (size_t joint_index = 0; joint_index < measured_velocities.size(); ++joint_index) {
      const std::string joint_name = "fr3_joint" + std::to_string(joint_index + 1);
      const double velocity = measured_velocities[joint_index];
      if (!std::isfinite(velocity) ||
        std::abs(velocity) > joint_velocity_halt_limits_[joint_index])
      {
        state_ = TeleopState::SAFETY_HALT;
        haptic_positioning_active_ = false;
        publish_zero_velocity();
        RCLCPP_ERROR(
          this->get_logger(),
          "SAFETY HALT: %s measured velocity %.3f rad/s exceeded teleop guard %.3f rad/s.",
          joint_name.c_str(), velocity, joint_velocity_halt_limits_[joint_index]);
        return;
      }
    }
  }

  void servo_status_callback(const std_msgs::msg::Int8::SharedPtr msg)
  {
    // moveit_servo::StatusCode values in ROS 2 Humble:
    // 2 = HALT_FOR_SINGULARITY, 4 = HALT_FOR_COLLISION, 5 = JOINT_BOUND.
    const int8_t status = msg->data;
    if (status == 1 || status == 3 || status == 6) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "MoveIt Servo is decelerating for a kinematic/collision warning (status=%d).",
        static_cast<int>(status));
      return;
    }

    const bool startup_alignment_active =
      state_ == TeleopState::HOMING &&
      haptic_registration_stage_ == HapticRegistrationStage::ORIENTING &&
      button1_pressed_;
    if ((status == 2 || status == 4 || status == 5) &&
      (state_ == TeleopState::ACTIVE || haptic_positioning_active_ ||
      startup_alignment_active))
    {
      state_ = TeleopState::SAFETY_HALT;
      haptic_positioning_active_ = false;
      reset_command_limiter();
      publish_zero_velocity();
      RCLCPP_ERROR(
        this->get_logger(),
        "SAFETY HALT: MoveIt Servo reported a hard stop (status=%d). "
        "Move the robot away from singularities, collisions, and joint bounds before resetting.",
        static_cast<int>(status));
    }
  }

  void servo_joint_command_callback(
    const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
  {
    if (msg->joint_names.empty() || msg->points.empty()) {
      return;
    }
    last_servo_joint_command_time_ = this->get_clock()->now();
    have_servo_joint_command_ = true;
  }

  void controller_state_callback(
    const control_msgs::msg::JointTrajectoryControllerState::SharedPtr msg)
  {
    last_controller_state_time_ = this->get_clock()->now();
    have_controller_state_ = true;
    max_controller_position_error_ = 0.0;
    max_controller_velocity_error_ = 0.0;

    for (const double error : msg->error.positions) {
      if (std::isfinite(error)) {
        max_controller_position_error_ =
          std::max(max_controller_position_error_, std::abs(error));
      }
    }
    for (const double error : msg->error.velocities) {
      if (std::isfinite(error)) {
        max_controller_velocity_error_ =
          std::max(max_controller_velocity_error_, std::abs(error));
      }
    }
  }

  bool initialize_active_mapping(bool enforce_rcm = true)
  {
    if (!servo_started_) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: MoveIt Servo start has not been confirmed.");
      return false;
    }
    if (twist_pub_->get_subscription_count() == 0) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: no subscriber on Servo input %s.",
        servo_twist_topic_.c_str());
      return false;
    }
    // One subscriber is this diagnostic observer; a second must be the bounded
    // trajectory accumulator that feeds the arm controller.
    if (this->count_subscribers(servo_joint_command_topic_) <= 1) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: arm controller is not subscribed to %s. "
        "Check that fr3_arm_controller is active and topic namespaces match.",
        servo_joint_command_topic_.c_str());
      return false;
    }

    const rclcpp::Time preflight_now = this->get_clock()->now();
    if (!have_controller_state_ ||
      (preflight_now - last_controller_state_time_).seconds() > command_chain_timeout_)
    {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: no recent controller state on %s. "
        "The fr3_arm_controller may be inactive or misconfigured.",
        controller_state_topic_.c_str());
      return false;
    }

    // Use the same lock-free pose streams as the ACTIVE loop. Falling back to TF
    // only when a stream has never arrived prevents clutch initialization and
    // recovery from evaluating two different flange poses.
    PoseSample haptic_sample;
    PoseSample robot_sample;
    const bool have_direct_haptic_pose = haptic_pose_snapshot_.read(haptic_sample);
    const bool have_direct_robot_pose = robot_pose_snapshot_.read(robot_sample);
    active_mapping_uses_direct_haptic_pose_ = have_direct_haptic_pose;
    active_mapping_uses_direct_robot_pose_ = have_direct_robot_pose;
    try {
      if (!have_direct_haptic_pose) {
        const auto transform = tf_buffer_->lookupTransform(
          haptic_base_frame_, haptic_ee_frame_, tf2::TimePointZero);
        haptic_sample.position = Eigen::Vector3d(
          transform.transform.translation.x, transform.transform.translation.y,
          transform.transform.translation.z);
        haptic_sample.orientation = Eigen::Quaterniond(
          transform.transform.rotation.w, transform.transform.rotation.x,
          transform.transform.rotation.y, transform.transform.rotation.z);
        haptic_sample.stamp_nanoseconds = rclcpp::Time(transform.header.stamp).nanoseconds();
      }
      if (!have_direct_robot_pose) {
        const auto transform = tf_buffer_->lookupTransform(
          robot_base_frame_, robot_ee_frame_, tf2::TimePointZero);
        robot_sample.position = Eigen::Vector3d(
          transform.transform.translation.x, transform.transform.translation.y,
          transform.transform.translation.z);
        robot_sample.orientation = Eigen::Quaterniond(
          transform.transform.rotation.w, transform.transform.rotation.x,
          transform.transform.rotation.y, transform.transform.rotation.z);
        robot_sample.stamp_nanoseconds = rclcpp::Time(transform.header.stamp).nanoseconds();
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "Could not initialize ACTIVE mapping: %s", ex.what());
      return false;
    }

    const rclcpp::Time now = this->get_clock()->now();
    const double haptic_age = static_cast<double>(
      now.nanoseconds() - haptic_sample.stamp_nanoseconds) * 1e-9;
    if (haptic_age < -0.01 || haptic_age > haptic_timeout_) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: Haptic pose is stale/time-invalid "
        "(age: %.3f s, timeout: %.3f s).", haptic_age,
        haptic_timeout_);
      return false;
    }

    const double robot_age = static_cast<double>(
      now.nanoseconds() - robot_sample.stamp_nanoseconds) * 1e-9;
    if (robot_age > robot_state_timeout_ || robot_age < -0.01) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: Robot pose is stale or time-invalid "
        "(age: %.3f s, timeout: %.3f s).",
        robot_age, robot_state_timeout_);
      return false;
    }
    if (!have_recent_joint_state_ ||
      (now - last_joint_state_receipt_time_).seconds() > robot_state_timeout_)
    {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: No recent /franka/joint_states velocity feedback.");
      return false;
    }

    // Register initial haptic coordinates
    haptic_start_pos_ = haptic_sample.position;
    haptic_last_rot_ = haptic_sample.orientation;
    if (!haptic_last_rot_.coeffs().allFinite() || haptic_last_rot_.norm() < 1e-9) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Cannot initialize ACTIVE mapping: invalid haptic rotation.");
      return false;
    }
    haptic_last_rot_.normalize();
    haptic_filtered_rot_ = haptic_last_rot_;
    haptic_roll_angle_ = 0.0;
    haptic_roll_joint_start_ = latest_joint_positions_[6];

    // Register initial robot state
    robot_start_pos_ = robot_sample.position;
    robot_start_rot_ = robot_sample.orientation;
    if (!robot_start_pos_.allFinite() || !robot_start_rot_.coeffs().allFinite() ||
      robot_start_rot_.norm() < 1e-9)
    {
      RCLCPP_ERROR(this->get_logger(), "Cannot initialize ACTIVE mapping: invalid robot pose.");
      return false;
    }
    robot_start_rot_.normalize();

    if (enforce_rcm && use_rcm_) {
      if (!rcm_registered_) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Cannot initialize ACTIVE mapping before the tool-tip RCM registration succeeds.");
        return false;
      }
      rcm_recovery_active_ = false;

      const auto start_state = phantom_panda_teleop::sphericalStateFromFlange(
        robot_start_pos_, rcm_position_, tool_length_);
      const double flange_to_rcm_distance = (robot_start_pos_ - rcm_position_).norm();
      double start_insertion = start_state.insertion;
      if (std::abs(start_insertion) < 1e-6) {
        start_insertion = 0.0; // remove registration/TF roundoff at the tool-tip boundary
      }
      const Eigen::Vector3d u_start = (robot_start_pos_ - rcm_position_).normalized();

      if (start_insertion < min_insertion_depth_ || start_insertion > max_insertion_depth_) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Initial insertion %.3f m is outside configured limits [%.3f, %.3f] m.",
          start_insertion, min_insertion_depth_, max_insertion_depth_);
        return false;
      }
      if (!initial_marker_alignment_verified_ && expected_rcm_flange_distance_ > 0.0 &&
        std::abs(flange_to_rcm_distance - expected_rcm_flange_distance_) >
        rcm_flange_distance_tolerance_)
      {
        RCLCPP_ERROR(
          this->get_logger(),
          "Flange-to-RCM distance %.3f m differs from the marked-shaft expectation %.3f m "
          "by more than %.1f mm. Reposition the shaft marker at the trocar before enabling teleop.",
          flange_to_rcm_distance, expected_rcm_flange_distance_,
          rcm_flange_distance_tolerance_ * 1000.0);
        return false;
      }
      if (!initial_marker_alignment_verified_ && expected_rcm_flange_distance_ > 0.0) {
        initial_marker_alignment_verified_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "Initial shaft-marker alignment verified (flange-to-RCM %.3f m). "
          "Subsequent clutch cycles retain the current insertion depth.",
          flange_to_rcm_distance);
      }
      if (start_state.phi >= hard_max_tilt_angle_) {
        state_ = TeleopState::SAFETY_HALT;
        publish_zero_velocity();
        RCLCPP_ERROR(
          this->get_logger(),
          "SAFETY HALT: Shaft tilt %.1f deg reached the %.1f deg hard physical limit. "
          "Reposition the instrument below the limit before resetting.",
          start_state.phi * 180.0 / M_PI, hard_max_tilt_angle_ * 180.0 / M_PI);
        return false;
      }
      if (start_state.phi > command_max_tilt_angle_) {
        RCLCPP_WARN(
          this->get_logger(),
          "Shaft tilt %.1f deg exceeds the %.1f deg interior command cone but is below the "
          "%.1f deg hard limit. RCM recovery is active: hold the clutch and the projected "
          "target will bring the shaft back inside the 60 deg cone.",
          start_state.phi * 180.0 / M_PI, command_max_tilt_angle_ * 180.0 / M_PI,
          hard_max_tilt_angle_ * 180.0 / M_PI);
        tilt_outside_command_cone_ = true;
        start_tilt_haptic_cue();
      } else {
        tilt_outside_command_cone_ = false;
      }

      // The haptic controls only the Cartesian tool-tip position. Preserve the current
      // ideal tip as the clutch-relative origin and retain the shaft direction for the
      // zero-insertion case, where a point at the RCM cannot define an orientation.
      rcm_start_shaft_axis_ = u_start;
      robot_start_tip_pos_ = rcm_position_ - start_insertion * u_start;

      // Preserve the measured starting orientation and transport its tool axis continuously.
      // This avoids the cross-product pole singularity that occurs when the tool is vertical.
      rcm_start_z_axis_ = robot_start_rot_.toRotationMatrix().col(2).normalized();
      const Eigen::Vector3d expected_start_z = -u_start;
      const double axis_alignment = std::clamp(rcm_start_z_axis_.dot(expected_start_z), -1.0, 1.0);
      const double axis_error = std::acos(axis_alignment);
      if (axis_error > 0.0873) { // 5 degrees
        rcm_recovery_active_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "Robot tool axis misses the registered RCM direction by %.2f deg. "
          "Entering bounded RCM recovery; hold Button 1 and keep the stylus still.",
          axis_error * 180.0 / M_PI);
      }

      const double start_rcm_error = phantom_panda_teleop::pointToShaftLineDistance(
        rcm_position_, robot_start_pos_, rcm_start_z_axis_);
      if (start_rcm_error > rcm_activation_max_error_) {
        rcm_recovery_active_ = true;
        RCLCPP_WARN(
          this->get_logger(),
          "Robot shaft misses the registered RCM by %.2f mm (activation limit %.2f mm). "
          "ACTIVE recovery is enabled: hold Button 1 with the stylus still. "
          "A short haptic cue will signal recovery completion.",
          start_rcm_error * 1000.0, rcm_activation_max_error_ * 1000.0);
      }
      rcm_recovery_hysteresis_.reset(rcm_recovery_active_);

      // Log tracking target info
      RCLCPP_INFO(
        this->get_logger(),
        "Cartesian tip mapping locked (RCM active): tip0=[%.3f, %.3f, %.3f], "
        "insertion0=%.3f m, robot-axis scales=[%.3f, %.3f, %.3f]",
        robot_start_tip_pos_.x(), robot_start_tip_pos_.y(), robot_start_tip_pos_.z(),
        start_insertion, tip_position_scale_xyz_.x(), tip_position_scale_xyz_.y(),
        tip_position_scale_xyz_.z());
    } else {
      rcm_recovery_active_ = false;
      rcm_recovery_hysteresis_.reset(false);
      RCLCPP_INFO(
        this->get_logger(),
        "Teleop values locked (direct positioning): robot_start_pos=[%.3f, %.3f, %.3f]",
        robot_start_pos_.x(), robot_start_pos_.y(), robot_start_pos_.z());
    }

    // Filter reset
    butterworth_filter_.reset();
    twist_linear_filter_.reset();
    twist_angular_filter_.reset();
    reset_command_limiter();
    // Call service to maximize collision thresholds if configured
    if (maximize_collision_thresholds_) {
      maximize_collision_thresholds();
    }
    active_mapping_start_time_ = this->get_clock()->now();
    return true;
  }

  bool relock_active_mapping_origin(
    const Eigen::Vector3d & haptic_position,
    const Eigen::Quaterniond & haptic_orientation,
    const Eigen::Vector3d & robot_position,
    const Eigen::Quaterniond & robot_orientation)
  {
    if (!haptic_position.allFinite() || !haptic_orientation.coeffs().allFinite() ||
      haptic_orientation.norm() < 1e-9 || !robot_position.allFinite() ||
      !robot_orientation.coeffs().allFinite() || robot_orientation.norm() < 1e-9)
    {
      return false;
    }

    if ((robot_position - rcm_position_).norm() < 1e-9) {
      return false;
    }
    const auto state = phantom_panda_teleop::sphericalStateFromFlange(
      robot_position, rcm_position_, tool_length_);
    double insertion = state.insertion;
    if (std::abs(insertion) < 1e-6) {
      insertion = 0.0;
    }
    if (insertion < min_insertion_depth_ || insertion > max_insertion_depth_) {
      return false;
    }

    haptic_start_pos_ = haptic_position;
    haptic_last_rot_ = haptic_orientation.normalized();
    haptic_filtered_rot_ = haptic_last_rot_;
    haptic_roll_angle_ = 0.0;
    haptic_roll_joint_start_ = latest_joint_positions_[6];

    robot_start_pos_ = robot_position;
    robot_start_rot_ = robot_orientation.normalized();
    rcm_start_shaft_axis_ = (robot_start_pos_ - rcm_position_).normalized();
    robot_start_tip_pos_ =
      rcm_position_ - insertion * rcm_start_shaft_axis_;
    rcm_start_z_axis_ = robot_start_rot_.toRotationMatrix().col(2).normalized();

    butterworth_filter_.reset();
    twist_linear_filter_.reset();
    twist_angular_filter_.reset();
    reset_command_limiter();
    active_mapping_start_time_ = this->get_clock()->now();
    return true;
  }

  void publish_custom_tool_state()
  {
    std_msgs::msg::Bool state_message;
    state_message.data = custom_tool_closed_;
    custom_tool_state_pub_->publish(state_message);
  }

  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    Eigen::Vector3d requested_scales = tip_position_scale_xyz_;
    bool scale_change_requested = false;
    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "tip_position_scale_x") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = "tip_position_scale_x must be a double.";
          return result;
        }
        requested_scales.x() = parameter.as_double();
        scale_change_requested = true;
      } else if (parameter.get_name() == "tip_position_scale_y") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = "tip_position_scale_y must be a double.";
          return result;
        }
        requested_scales.y() = parameter.as_double();
        scale_change_requested = true;
      } else if (parameter.get_name() == "tip_position_scale_z") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = "tip_position_scale_z must be a double.";
          return result;
        }
        requested_scales.z() = parameter.as_double();
        scale_change_requested = true;
      } else if (parameter.get_name() == "tip_position_scale") {
        result.successful = false;
        result.reason =
          "tip_position_scale is a startup compatibility default; set "
          "tip_position_scale_x, tip_position_scale_y, or tip_position_scale_z instead.";
        return result;
      }
    }

    if (!scale_change_requested) {
      return result;
    }
    if (state_ != TeleopState::CLUTCHED) {
      result.successful = false;
      result.reason =
        "Release Button 1 and enter CLUTCHED before changing teleoperation scales.";
      return result;
    }
    if (!requested_scales.allFinite() || (requested_scales.array() < 0.0).any()) {
      result.successful = false;
      result.reason = "Tip position scales must be finite and nonnegative.";
      return result;
    }

    tip_position_scale_xyz_ = requested_scales;
    RCLCPP_INFO(
      this->get_logger(),
      "Updated robot-axis tip position scales while CLUTCHED: x=%.3f, y=%.3f, z=%.3f",
      tip_position_scale_xyz_.x(), tip_position_scale_xyz_.y(),
      tip_position_scale_xyz_.z());
    return result;
  }

  void publish_gripper_haptic_pose()
  {
    geometry_msgs::msg::TransformStamped haptic_tf;
    try {
      haptic_tf = tf_buffer_->lookupTransform(
        haptic_base_frame_, haptic_ee_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Cannot publish Button 2 gripper-clutch pose: %s", ex.what());
      return;
    }

    const rclcpp::Time now = this->get_clock()->now();
    const double age = (now - rclcpp::Time(haptic_tf.header.stamp)).seconds();
    if (age < -0.01 || age > haptic_timeout_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Ignoring stale Button 2 gripper-clutch pose (age %.3f s).", age);
      return;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header = haptic_tf.header;
    pose.pose.position.x = haptic_tf.transform.translation.x;
    pose.pose.position.y = haptic_tf.transform.translation.y;
    pose.pose.position.z = haptic_tf.transform.translation.z;
    pose.pose.orientation = haptic_tf.transform.rotation;
    gripper_haptic_pose_pub_->publish(pose);
  }

  void maximize_collision_thresholds()
  {
    if (!set_collision_behavior_client_->service_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Collision behavior service '/service_server/set_full_collision_behavior' not ready.");
      return;
    }

    auto request = std::make_shared<franka_msgs::srv::SetFullCollisionBehavior::Request>();
    // Maximize nominal and acceleration thresholds for both torque and forces
    std::fill(
      request->lower_torque_thresholds_acceleration.begin(),
      request->lower_torque_thresholds_acceleration.end(), 100.0);
    std::fill(
      request->upper_torque_thresholds_acceleration.begin(),
      request->upper_torque_thresholds_acceleration.end(), 100.0);
    std::fill(
      request->lower_torque_thresholds_nominal.begin(),
      request->lower_torque_thresholds_nominal.end(), 100.0);
    std::fill(
      request->upper_torque_thresholds_nominal.begin(),
      request->upper_torque_thresholds_nominal.end(), 100.0);
    std::fill(
      request->lower_force_thresholds_acceleration.begin(),
      request->lower_force_thresholds_acceleration.end(), 100.0);
    std::fill(
      request->upper_force_thresholds_acceleration.begin(),
      request->upper_force_thresholds_acceleration.end(), 100.0);
    std::fill(
      request->lower_force_thresholds_nominal.begin(),
      request->lower_force_thresholds_nominal.end(), 100.0);
    std::fill(
      request->upper_force_thresholds_nominal.begin(),
      request->upper_force_thresholds_nominal.end(), 100.0);

    set_collision_behavior_client_->async_send_request(
      request,
      [this](rclcpp::Client<franka_msgs::srv::SetFullCollisionBehavior>::SharedFuture future) {
        try {
          auto response = future.get();
          if (response->success) {
            RCLCPP_INFO(
              this->get_logger(),
              "Successfully maximized Franka force/torque collision thresholds to 100.0.");
          } else {
            RCLCPP_ERROR(
              this->get_logger(),
              "Franka controller failed to set collision thresholds: %s", response->error.c_str());
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR(
            this->get_logger(),
            "Service call to set collision behavior threw an exception: %s", e.what());
        }
      });
  }

  void publish_rcm_visualization()
  {
    geometry_msgs::msg::TransformStamped robot_tf;
    try {
      robot_tf =
        tf_buffer_->lookupTransform(robot_base_frame_, robot_ee_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }

    const Eigen::Vector3d p_ee(
      robot_tf.transform.translation.x,
      robot_tf.transform.translation.y,
      robot_tf.transform.translation.z);
    Eigen::Quaterniond q_ee(
      robot_tf.transform.rotation.w,
      robot_tf.transform.rotation.x,
      robot_tf.transform.rotation.y,
      robot_tf.transform.rotation.z);
    if (!q_ee.coeffs().allFinite() || q_ee.norm() < 1e-9) {
      return;
    }
    q_ee.normalize();
    const Eigen::Vector3d shaft_axis = q_ee.toRotationMatrix().col(2).normalized();
    const double rcm_error = phantom_panda_teleop::pointToShaftLineDistance(
      rcm_position_, p_ee, shaft_axis);
    const Eigen::Vector3d closest_point = phantom_panda_teleop::closestPointOnShaftLine(
      rcm_position_, p_ee, shaft_axis);

    std_msgs::msg::Float64 error_msg;
    error_msg.data = rcm_error;
    rcm_error_pub_->publish(error_msg);

    if (rcm_registered_ && state_ == TeleopState::ACTIVE && rcm_error > rcm_warning_error_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Measured shaft misses the registered RCM center by %.2f mm.", rcm_error * 1000.0);
    }

    const auto to_point = [](const Eigen::Vector3d & vector) {
        geometry_msgs::msg::Point point;
        point.x = vector.x();
        point.y = vector.y();
        point.z = vector.z();
        return point;
      };
    std_msgs::msg::Header header;
    header.stamp = this->get_clock()->now();
    header.frame_id = robot_base_frame_;

    geometry_msgs::msg::PointStamped desired_rcm_msg;
    desired_rcm_msg.header = header;
    desired_rcm_msg.point.x = rcm_position_.x();
    desired_rcm_msg.point.y = rcm_position_.y();
    desired_rcm_msg.point.z = rcm_position_.z();
    rcm_desired_pub_->publish(desired_rcm_msg);

    geometry_msgs::msg::PointStamped actual_rcm_msg;
    actual_rcm_msg.header = header;
    actual_rcm_msg.point.x = closest_point.x();
    actual_rcm_msg.point.y = closest_point.y();
    actual_rcm_msg.point.z = closest_point.z();
    rcm_actual_pub_->publish(actual_rcm_msg);

    visualization_msgs::msg::MarkerArray markers;

    visualization_msgs::msg::Marker ring;
    ring.header = header;
    ring.ns = "rcm_hole";
    ring.id = 0;
    ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
    ring.action = visualization_msgs::msg::Marker::ADD;
    ring.pose.position = to_point(rcm_position_);
    // The trocar is a fixed world-frame object. The shaft pivots through it; the
    // ring must never be reoriented from the current shaft measurement.
    Eigen::Quaterniond ring_orientation =
      Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), rcm_plane_normal_);
    ring_orientation.normalize();
    ring.pose.orientation.x = ring_orientation.x();
    ring.pose.orientation.y = ring_orientation.y();
    ring.pose.orientation.z = ring_orientation.z();
    ring.pose.orientation.w = ring_orientation.w();
    ring.scale.x = 0.002;
    constexpr int ring_segments = 64;
    const double radius = rcm_hole_diameter_ / 2.0;
    for (int index = 0; index <= ring_segments; ++index) {
      const double angle = 2.0 * M_PI * static_cast<double>(index) / ring_segments;
      geometry_msgs::msg::Point point;
      point.x = radius * std::cos(angle);
      point.y = radius * std::sin(angle);
      point.z = 0.0;
      ring.points.push_back(point);
    }
    if (!rcm_registered_) {
      ring.color.r = 1.0;
      ring.color.g = 0.65;
    } else if (rcm_error <= rcm_warning_error_) {
      ring.color.g = 1.0;
      ring.color.b = 0.15;
    } else {
      ring.color.r = 1.0;
      ring.color.g = 0.1;
    }
    ring.color.a = 0.95;
    markers.markers.push_back(ring);

    visualization_msgs::msg::Marker center;
    center.header = header;
    center.ns = "rcm_center";
    center.id = 1;
    center.type = visualization_msgs::msg::Marker::SPHERE;
    center.action = visualization_msgs::msg::Marker::ADD;
    center.pose.position = to_point(rcm_position_);
    center.pose.orientation.w = 1.0;
    center.scale.x = center.scale.y = center.scale.z = 0.005;
    center.color = ring.color;
    markers.markers.push_back(center);

    visualization_msgs::msg::Marker shaft;
    shaft.header = header;
    shaft.ns = "shaft_centerline";
    shaft.id = 2;
    shaft.type = visualization_msgs::msg::Marker::LINE_STRIP;
    shaft.action = visualization_msgs::msg::Marker::ADD;
    shaft.pose.orientation.w = 1.0;
    // RViz line width represents the physical 8 mm instrument shaft.
    shaft.scale.x = shaft_diameter_;
    shaft.color.r = 0.05;
    shaft.color.g = 0.75;
    shaft.color.b = 1.0;
    shaft.color.a = 0.95;
    shaft.points.push_back(to_point(p_ee - 0.03 * shaft_axis));
    shaft.points.push_back(
      to_point(p_ee + (tool_length_ + shaft_marker_extension_) * shaft_axis));
    markers.markers.push_back(shaft);

    visualization_msgs::msg::Marker residual;
    residual.header = header;
    residual.ns = "rcm_error";
    residual.id = 3;
    residual.type = visualization_msgs::msg::Marker::LINE_LIST;
    residual.action = visualization_msgs::msg::Marker::ADD;
    residual.pose.orientation.w = 1.0;
    residual.scale.x = 0.003;
    residual.color.r = 1.0;
    residual.color.g = 0.05;
    residual.color.a = 1.0;
    residual.points.push_back(to_point(rcm_position_));
    residual.points.push_back(to_point(closest_point));
    markers.markers.push_back(residual);

    visualization_msgs::msg::Marker label;
    label.header = header;
    label.ns = "rcm_label";
    label.id = 4;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position = to_point(rcm_position_ + Eigen::Vector3d(0.0, 0.0, 0.025));
    label.pose.orientation.w = 1.0;
    label.scale.z = 0.014;
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0;
    std::ostringstream label_stream;
    label_stream << (rcm_registered_ ? "RCM" : "RCM candidate") << " | shaft miss "
                 << std::fixed << std::setprecision(2) << rcm_error * 1000.0 << " mm";
    label.text = label_stream.str();
    markers.markers.push_back(label);

    rcm_marker_pub_->publish(markers);
  }

  void start_moveit_servo()
  {
    if (servo_started_ || servo_start_request_pending_) {return;}

    if (!start_servo_client_->service_is_ready()) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting for /servo_node/start_servo service...");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    servo_start_request_pending_ = true;

    start_servo_client_->async_send_request(
      request,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        servo_start_request_pending_ = false;
        try {
          auto response = future.get();
          if (response->success) {
            servo_started_ = true;
            RCLCPP_INFO(this->get_logger(), "Successfully started MoveIt Servo.");
          } else {
            RCLCPP_ERROR(
              this->get_logger(), "Failed to start MoveIt Servo: %s",
              response->message.c_str());
          }
        } catch (const std::exception & e) {
          RCLCPP_ERROR(this->get_logger(), "MoveIt Servo start service failed: %s", e.what());
        }
      });
  }

  void control_loop()
  {
    start_moveit_servo();
    update_haptic_velocity_cue();

    state_msg_.data = static_cast<int8_t>(state_.load(std::memory_order_relaxed));
    teleop_state_pub_->publish(state_msg_);

    if (button2_gripper_active_ &&
      (state_ == TeleopState::CLUTCHED || state_ == TeleopState::ACTIVE))
    {
      publish_gripper_haptic_pose();
    }

    if (state_ == TeleopState::SAFETY_HALT) {
      button2_gripper_active_ = false;
      cancel_haptic_velocity_cue();
      publish_zero_velocity();
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(), 1000,
        "SAFETY HALT: Teleoperation halted due to haptic device failure/timeout. Call ~/proceed to reset.");
      return;
    }

    if (state_ == TeleopState::HOMING) {
      run_homing_logic();
      return;
    }

    if (state_ == TeleopState::REGISTRATION) {
      publish_zero_velocity();
      if (auto_register_rcm_ && !rcm_registered_) {
        try_auto_register_rcm();
      }
      return;
    }

    if (state_ == TeleopState::CLUTCHED) {
      publish_zero_velocity();
      return;
    }

    if (state_ == TeleopState::ACTIVE) {
      run_active_mapping();
    }
  }

  void reset_command_limiter()
  {
    previous_linear_velocity_.setZero();
    previous_angular_velocity_.setZero();
    previous_linear_acceleration_.setZero();
    previous_angular_acceleration_.setZero();
    command_limiter_initialized_ = false;
  }

  void update_haptic_roll(const Eigen::Quaterniond & haptic_rotation)
  {
    // Integrate only the incremental twist about the stylus's current +Z axis.
    // Pitch and yaw remain position-only inputs and cannot change the tool shaft axis.
    Eigen::Quaterniond increment = haptic_rotation * haptic_last_rot_.conjugate();
    increment.normalize();
    if (increment.w() < 0.0) {
      increment.coeffs() *= -1.0;
    }
    const Eigen::Vector3d roll_axis =
      haptic_last_rot_.toRotationMatrix().col(2).normalized();
    const double incremental_roll = 2.0 * std::atan2(
      Eigen::Vector3d(increment.x(), increment.y(), increment.z()).dot(roll_axis),
      increment.w());
    haptic_roll_angle_ += haptic_roll_scale_ * incremental_roll;
    haptic_last_rot_ = haptic_rotation;
  }

  Eigen::Vector3d limit_vector_rate(
    const Eigen::Vector3d & desired_velocity,
    Eigen::Vector3d & previous_velocity,
    Eigen::Vector3d & previous_acceleration,
    double max_acceleration,
    double max_jerk)
  {
    const double dt = 1.0 / update_rate_;
    if (!command_limiter_initialized_) {
      // A newly engaged clutch always ramps from rest.
      previous_linear_velocity_.setZero();
      previous_angular_velocity_.setZero();
      previous_linear_acceleration_.setZero();
      previous_angular_acceleration_.setZero();
      command_limiter_initialized_ = true;
    }

    Eigen::Vector3d desired_acceleration = (desired_velocity - previous_velocity) / dt;
    if (desired_acceleration.norm() > max_acceleration) {
      desired_acceleration = desired_acceleration.normalized() * max_acceleration;
    }

    Eigen::Vector3d acceleration_delta = desired_acceleration - previous_acceleration;
    const double max_acceleration_delta = max_jerk * dt;
    if (acceleration_delta.norm() > max_acceleration_delta) {
      acceleration_delta = acceleration_delta.normalized() * max_acceleration_delta;
    }

    Eigen::Vector3d limited_acceleration = previous_acceleration + acceleration_delta;
    if (limited_acceleration.norm() > max_acceleration) {
      limited_acceleration = limited_acceleration.normalized() * max_acceleration;
    }

    Eigen::Vector3d limited_velocity = previous_velocity + limited_acceleration * dt;
    const Eigen::Vector3d old_error = desired_velocity - previous_velocity;
    const Eigen::Vector3d new_error = desired_velocity - limited_velocity;
    if (old_error.dot(new_error) <= 0.0) {
      // Do not oscillate around a settled command because of stored acceleration.
      limited_velocity = desired_velocity;
      limited_acceleration = (limited_velocity - previous_velocity) / dt;
    }

    previous_velocity = limited_velocity;
    previous_acceleration = limited_acceleration;
    return limited_velocity;
  }

  void publish_zero_velocity()
  {
    reset_command_limiter();
    cancel_tilt_haptic_cue();
    twist_msg_.header.stamp = this->get_clock()->now();
    twist_msg_.twist.linear.x = 0.0;
    twist_msg_.twist.linear.y = 0.0;
    twist_msg_.twist.linear.z = 0.0;
    twist_msg_.twist.angular.x = 0.0;
    twist_msg_.twist.angular.y = 0.0;
    twist_msg_.twist.angular.z = 0.0;
    twist_pub_->publish(twist_msg_);
    publish_flange_roll_velocity(0.0);
  }

  void publish_flange_roll_velocity(double velocity)
  {
    roll_msg_.data = std::clamp(
      std::isfinite(velocity) ? velocity : 0.0,
      -haptic_roll_max_velocity_, haptic_roll_max_velocity_);
    flange_roll_velocity_pub_->publish(roll_msg_);
  }

  void publish_haptic_force(double force_x)
  {
    // OpenHaptics consumes this in the Touch device's local base frame. A bounded
    // lateral force makes the two short, opposite-polarity pulses perceptible.
    wrench_msg_.force.x = std::clamp(force_x, -1.0, 1.0);
    haptic_wrench_pub_->publish(wrench_msg_);
  }

  void start_tilt_haptic_cue()
  {
    if (!enable_tilt_haptic_cue_ || tilt_cue_active_) {
      return;
    }
    tilt_cue_active_ = true;
    tilt_cue_start_time_ = this->get_clock()->now();
    RCLCPP_WARN(
      this->get_logger(),
      "Tilt haptic cue: two %.0f ms pulses at %.2f N.",
      tilt_cue_pulse_duration_ * 1000.0, tilt_cue_force_);
  }

  void start_rcm_recovery_complete_cue()
  {
    if (!enable_tilt_haptic_cue_ || tilt_cue_active_ || haptic_velocity_cue_active_) {
      return;
    }
    tilt_cue_active_ = true;
    tilt_cue_start_time_ = this->get_clock()->now();
    RCLCPP_INFO(
      this->get_logger(),
      "RCM recovery complete: sending two short haptic pulses; normal mapping is active.");
  }

  void update_tilt_haptic_cue()
  {
    if (!tilt_cue_active_) {
      return;
    }
    const double elapsed = (this->get_clock()->now() - tilt_cue_start_time_).seconds();
    if (elapsed < tilt_cue_pulse_duration_) {
      publish_haptic_force(tilt_cue_force_);
    } else if (elapsed < tilt_cue_pulse_duration_ + tilt_cue_gap_duration_) {
      publish_haptic_force(0.0);
    } else if (elapsed < 2.0 * tilt_cue_pulse_duration_ + tilt_cue_gap_duration_) {
      publish_haptic_force(-tilt_cue_force_);
    } else {
      tilt_cue_active_ = false;
      publish_haptic_force(0.0);
    }
  }

  void cancel_tilt_haptic_cue()
  {
    if (tilt_cue_active_) {
      tilt_cue_active_ = false;
    }
    if (!haptic_velocity_cue_active_) {
      publish_haptic_force(0.0);
    }
  }

  void start_haptic_velocity_cue()
  {
    if (!enable_haptic_velocity_cue_ || haptic_velocity_cue_active_) {
      return;
    }
    haptic_velocity_cue_active_ = true;
    haptic_velocity_cue_start_time_ = this->get_clock()->now();
    RCLCPP_WARN(
      this->get_logger(),
      "Haptic velocity warning cue: two %.0f ms pulses at %.2f N; robot motion is held.",
      haptic_velocity_cue_pulse_duration_ * 1000.0, haptic_velocity_cue_force_);
  }

  void update_haptic_velocity_cue()
  {
    if (!haptic_velocity_cue_active_) {
      return;
    }
    const double elapsed =
      (this->get_clock()->now() - haptic_velocity_cue_start_time_).seconds();
    if (elapsed < haptic_velocity_cue_pulse_duration_) {
      publish_haptic_force(haptic_velocity_cue_force_);
    } else if (
      elapsed < haptic_velocity_cue_pulse_duration_ + haptic_velocity_cue_gap_duration_)
    {
      publish_haptic_force(0.0);
    } else if (
      elapsed < 2.0 * haptic_velocity_cue_pulse_duration_ + haptic_velocity_cue_gap_duration_)
    {
      publish_haptic_force(-haptic_velocity_cue_force_);
    } else {
      haptic_velocity_cue_active_ = false;
      publish_haptic_force(0.0);
    }
  }

  void cancel_haptic_velocity_cue()
  {
    if (haptic_velocity_cue_active_) {
      haptic_velocity_cue_active_ = false;
    }
    publish_haptic_force(0.0);
  }

  void run_startup_flange_alignment()
  {
    if (!servo_started_ || twist_pub_->get_subscription_count() == 0 ||
      !have_recent_joint_state_ || !have_controller_state_)
    {
      publish_zero_velocity();
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "FLANGE ALIGN: Waiting for Servo, controller, and joint feedback before motion.");
      return;
    }

    const rclcpp::Time now = this->get_clock()->now();
    if ((now - last_joint_state_receipt_time_).seconds() > robot_state_timeout_ ||
      (now - last_controller_state_time_).seconds() > command_chain_timeout_)
    {
      publish_zero_velocity();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "FLANGE ALIGN: Robot feedback is stale; holding position.");
      return;
    }

    geometry_msgs::msg::TransformStamped robot_tf;
    try {
      robot_tf =
        tf_buffer_->lookupTransform(robot_base_frame_, robot_ee_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      publish_zero_velocity();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "FLANGE ALIGN: Waiting for flange transform: %s", ex.what());
      return;
    }

    const double robot_age = (now - rclcpp::Time(robot_tf.header.stamp)).seconds();
    if (robot_age > robot_state_timeout_ || robot_age < -0.01) {
      publish_zero_velocity();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "FLANGE ALIGN: Flange transform is stale or time-invalid (age %.3f s).", robot_age);
      return;
    }

    Eigen::Quaterniond q_current(
      robot_tf.transform.rotation.w,
      robot_tf.transform.rotation.x,
      robot_tf.transform.rotation.y,
      robot_tf.transform.rotation.z);
    if (!q_current.coeffs().allFinite() || q_current.norm() < 1e-9) {
      state_ = TeleopState::SAFETY_HALT;
      publish_zero_velocity();
      RCLCPP_ERROR(this->get_logger(), "SAFETY HALT: Invalid flange orientation.");
      return;
    }
    q_current.normalize();

    const Eigen::Vector3d current_axis =
      q_current.toRotationMatrix().col(2).normalized();
    const Eigen::Vector3d desired_axis = -Eigen::Vector3d::UnitZ();
    Eigen::Quaterniond axis_error =
      Eigen::Quaterniond::FromTwoVectors(current_axis, desired_axis);
    axis_error.normalize();
    if (axis_error.w() < 0.0) {
      axis_error.coeffs() *= -1.0;
    }
    Eigen::AngleAxisd angle_axis(axis_error);
    const double alignment_error = std::abs(angle_axis.angle());

    if (alignment_error <= startup_alignment_tolerance_) {
      publish_zero_velocity();
      if (!startup_alignment_in_tolerance_) {
        startup_alignment_in_tolerance_ = true;
        startup_alignment_tolerance_time_ = now;
        RCLCPP_INFO(
          this->get_logger(),
          "FLANGE ALIGN: Flange axis reached base -Z; holding for verification.");
        return;
      }

      std::string stationary_reason;
      if ((now - startup_alignment_tolerance_time_).seconds() >=
        startup_alignment_settle_time_ && robot_is_stationary(stationary_reason))
      {
        haptic_registration_stage_ = HapticRegistrationStage::COARSE_ALIGN;
        flange_down_orientation_verified_ = true;
        startup_alignment_in_tolerance_ = false;
        RCLCPP_INFO(
          this->get_logger(),
          "Button-triggered flange alignment complete. Release Button 1, then press "
          "and hold it again to begin COARSE Cartesian alignment.");
      }
      return;
    }

    startup_alignment_in_tolerance_ = false;
    Eigen::Vector3d desired_w = kp_rot_ * angle_axis.angle() * angle_axis.axis();
    if (!desired_w.allFinite()) {
      state_ = TeleopState::SAFETY_HALT;
      publish_zero_velocity();
      RCLCPP_ERROR(this->get_logger(), "SAFETY HALT: Non-finite startup rotation command.");
      return;
    }
    if (desired_w.norm() > positioning_max_angular_vel_) {
      desired_w = desired_w.normalized() * positioning_max_angular_vel_;
    }
    const Eigen::Vector3d w_command = limit_vector_rate(
      desired_w, previous_angular_velocity_, previous_angular_acceleration_,
      max_angular_accel_, max_angular_jerk_);

    geometry_msgs::msg::TwistStamped twist_msg;
    twist_msg.header.stamp = now;
    twist_msg.header.frame_id = robot_base_frame_;
    twist_msg.twist.angular.x = w_command.x();
    twist_msg.twist.angular.y = w_command.y();
    twist_msg.twist.angular.z = w_command.z();
    twist_pub_->publish(twist_msg);
    publish_flange_roll_velocity(0.0);
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "FLANGE ALIGN: Button 1 held; rotating flange axis toward base -Z "
      "(remaining error %.2f deg).",
      alignment_error * 180.0 / M_PI);
  }

  void run_homing_logic()
  {
    if (positioning_mode_ == "haptic_jog") {
      if (haptic_registration_stage_ == HapticRegistrationStage::ORIENTING) {
        if (button1_pressed_) {
          run_startup_flange_alignment();
        } else {
          publish_zero_velocity();
          RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "FLANGE ALIGN paused: hold Button 1 to align the flange with base -Z.");
        }
        return;
      }
      if (haptic_positioning_active_) {
        const double registration_linear_limit =
          haptic_registration_stage_ == HapticRegistrationStage::FINE_ALIGN ?
          fine_positioning_max_linear_vel_ : positioning_max_linear_vel_;
        run_active_mapping(
          false, registration_linear_limit, positioning_max_angular_vel_,
          haptic_registration_stage_ == HapticRegistrationStage::INSERT);
        return;
      }
      if (haptic_registration_stage_ == HapticRegistrationStage::INSERT) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "INSERT: Hold Button 1 for axial-only motion. At the 54.5 cm shaft marker, "
          "release, wait for the arm to settle, then press Button 2 to capture the RCM.");
      } else if (haptic_registration_stage_ == HapticRegistrationStage::FINE_ALIGN) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "FINE: Hold Button 1 for %.1f mm/s Cartesian adjustment near the trocar. "
          "Release, settle, and press Button 2 when centered.",
          fine_positioning_max_linear_vel_ * 1000.0);
      } else {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "COARSE: Press and hold Button 1. The first press aligns the flange with base "
          "-Z; after it settles, release and press again for Cartesian positioning. "
          "Release, settle, and press Button 2 to enter FINE.");
      }
    } else if (positioning_mode_ == "physical_guiding") {
      const rclcpp::Time now = this->get_clock()->now();
      if (!guiding_controller_released_ && !controller_switch_pending_ &&
        (now - last_controller_switch_attempt_).seconds() >= 1.0)
      {
        request_arm_controller_switch(false);
      }
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "HOMING: Wait for the arm controller to become inactive, then use the Franka "
        "guiding buttons. Release the arm and call ~/proceed when stationary.");
    } else {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "HOMING: Robot positioning is fixed. Call ~/proceed to capture the current pose.");
    }
    publish_zero_velocity();
  }

  void record_processing_latency(
    const std::chrono::steady_clock::time_point & start_time) noexcept
  {
    if (!debug_mode_) {
      return;
    }
    const double elapsed_microseconds = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - start_time).count();
    latency_accumulated_us_ += elapsed_microseconds;
    latency_maximum_us_ = std::max(latency_maximum_us_, elapsed_microseconds);
    ++latency_cycle_count_;
    if (latency_cycle_count_ < static_cast<uint64_t>(latency_log_period_cycles_)) {
      return;
    }

    const double average = latency_accumulated_us_ / static_cast<double>(latency_cycle_count_);
    if (latency_maximum_us_ > latency_target_us_) {
      RCLCPP_WARN(
        this->get_logger(),
        "ACTIVE processing latency avg=%.2f us max=%.2f us (target < %.2f us, %llu cycles)",
        average, latency_maximum_us_, latency_target_us_,
        static_cast<unsigned long long>(latency_cycle_count_));
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "ACTIVE processing latency avg=%.2f us max=%.2f us (target < %.2f us, %llu cycles)",
        average, latency_maximum_us_, latency_target_us_,
        static_cast<unsigned long long>(latency_cycle_count_));
    }
    latency_accumulated_us_ = 0.0;
    latency_maximum_us_ = 0.0;
    latency_cycle_count_ = 0;
  }

  void run_active_mapping(
    bool enforce_rcm = true, double linear_velocity_limit = -1.0,
    double angular_velocity_limit = -1.0, bool axial_only = false)
  {
    const auto processing_start = debug_mode_ ? std::chrono::steady_clock::now() :
      std::chrono::steady_clock::time_point{};
    if (linear_velocity_limit <= 0.0) {
      linear_velocity_limit = max_linear_vel_;
    }
    if (angular_velocity_limit <= 0.0) {
      angular_velocity_limit = max_angular_vel_;
    }
    // Keep the pose-source choice made at clutch engagement for the entire ACTIVE
    // interval. Switching from TF to a direct pose after initialization can create
    // a fictitious RCM threshold crossing even when the robot has not moved.
    const rclcpp::Time now = this->get_clock()->now();
    PoseSample haptic_sample;
    PoseSample robot_sample;
    const bool read_direct_haptic_pose = haptic_pose_snapshot_.read(haptic_sample);
    const bool read_direct_robot_pose = robot_pose_snapshot_.read(robot_sample);
    if ((active_mapping_uses_direct_haptic_pose_ && !read_direct_haptic_pose) ||
      (active_mapping_uses_direct_robot_pose_ && !read_direct_robot_pose))
    {
      publish_zero_velocity();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "An ACTIVE direct-pose snapshot could not be read consistently; holding this cycle.");
      return;
    }

    if (!active_mapping_uses_direct_haptic_pose_ || !active_mapping_uses_direct_robot_pose_) {
      try {
        if (!active_mapping_uses_direct_haptic_pose_) {
          const auto transform = tf_buffer_->lookupTransform(
            haptic_base_frame_, haptic_ee_frame_, tf2::TimePointZero);
          haptic_sample.position = Eigen::Vector3d(
            transform.transform.translation.x, transform.transform.translation.y,
            transform.transform.translation.z);
          haptic_sample.orientation = Eigen::Quaterniond(
            transform.transform.rotation.w, transform.transform.rotation.x,
            transform.transform.rotation.y, transform.transform.rotation.z);
          haptic_sample.stamp_nanoseconds = rclcpp::Time(transform.header.stamp).nanoseconds();
        }
        if (!active_mapping_uses_direct_robot_pose_) {
          const auto transform = tf_buffer_->lookupTransform(
            robot_base_frame_, robot_ee_frame_, tf2::TimePointZero);
          robot_sample.position = Eigen::Vector3d(
            transform.transform.translation.x, transform.transform.translation.y,
            transform.transform.translation.z);
          robot_sample.orientation = Eigen::Quaterniond(
            transform.transform.rotation.w, transform.transform.rotation.x,
            transform.transform.rotation.y, transform.transform.rotation.z);
          robot_sample.stamp_nanoseconds = rclcpp::Time(transform.header.stamp).nanoseconds();
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_ERROR(
          this->get_logger(),
          "SAFETY HALT: Direct pose is unavailable and TF fallback failed: %s.", ex.what());
        state_ = TeleopState::SAFETY_HALT;
        publish_zero_velocity();
        return;
      }
    }

    const double haptic_age = static_cast<double>(
      now.nanoseconds() - haptic_sample.stamp_nanoseconds) * 1e-9;
    if (haptic_age < -0.01 || haptic_age > haptic_timeout_) {
      RCLCPP_ERROR(
        this->get_logger(),
        "SAFETY HALT: Haptic pose is stale/time-invalid (age: %.3f s, timeout: %.3f s).",
        haptic_age,
        haptic_timeout_);
      state_ = TeleopState::SAFETY_HALT;
      publish_zero_velocity();
      return;
    }

    const double robot_age = static_cast<double>(
      now.nanoseconds() - robot_sample.stamp_nanoseconds) * 1e-9;
    const double joint_state_age = have_recent_joint_state_ ?
      (now - last_joint_state_receipt_time_).seconds() : std::numeric_limits<double>::infinity();
    if (robot_age > robot_state_timeout_ || robot_age < -0.01 ||
      joint_state_age > robot_state_timeout_)
    {
      RCLCPP_ERROR(
        this->get_logger(),
        "SAFETY HALT: Robot feedback is stale/time-invalid "
        "(TF age: %.3f s, joint-state age: %.3f s).",
        robot_age, joint_state_age);
      state_ = TeleopState::SAFETY_HALT;
      publish_zero_velocity();
      return;
    }

    const Eigen::Vector3d haptic_pos = haptic_sample.position;
    Eigen::Quaterniond haptic_rot = haptic_sample.orientation;
    if (!haptic_rot.coeffs().allFinite() || haptic_rot.norm() < 1e-9) {
      RCLCPP_ERROR(this->get_logger(), "SAFETY HALT: Invalid haptic rotation.");
      state_ = TeleopState::SAFETY_HALT;
      publish_zero_velocity();
      return;
    }
    haptic_rot.normalize();
    if (enable_haptic_roll_ && enforce_rcm) {
      update_haptic_roll(haptic_rot);
    } else {
      haptic_last_rot_ = haptic_rot;
      haptic_roll_angle_ = 0.0;
    }

    const Eigen::Vector3d p_curr = robot_sample.position;
    Eigen::Quaterniond q_curr = robot_sample.orientation;

    // 1. Calculate displacement from start of active cycle
    const Eigen::Vector3d raw_disp = haptic_pos - haptic_start_pos_;

    // 2. Apply a continuous radial deadband without a window or history buffer.
    const Eigen::Vector3d deadbanded_disp =
      phantom_panda_teleop::applyRadialDeadband(raw_disp, deadband_position_);

    // 3. Apply one minimum-phase pole. Output velocity is rate-limited later, so a
    // second filtering stage in the RCM path would only add phase delay.
    const Eigen::Vector3d filtered_disp = butterworth_filter_.filter(deadbanded_disp);

    // Smooth orientation independently using the equivalent first-order low-pass
    // response. Quaternion sign is selected to follow the shortest rotation.
    Eigen::Quaterniond orientation_for_filter = haptic_rot;
    if (haptic_filtered_rot_.dot(orientation_for_filter) < 0.0) {
      orientation_for_filter.coeffs() *= -1.0;
    }
    haptic_filtered_rot_ =
      haptic_filtered_rot_.slerp(orientation_filter_alpha_, orientation_for_filter);
    haptic_filtered_rot_.normalize();

    // Publish the diagnostic haptic pose in the haptic base frame. Position uses the
    // same clutch-relative deadband and Butterworth filter as the teleoperation path.
    // The orientation uses the low-pass quaternion above. This monitoring output does
    // not alter the existing robot-command path.
    filtered_haptic_pose_msg_.header.stamp = rclcpp::Time(haptic_sample.stamp_nanoseconds);
    const Eigen::Vector3d filtered_haptic_position = haptic_start_pos_ + filtered_disp;
    filtered_haptic_pose_msg_.pose.position.x = filtered_haptic_position.x();
    filtered_haptic_pose_msg_.pose.position.y = filtered_haptic_position.y();
    filtered_haptic_pose_msg_.pose.position.z = filtered_haptic_position.z();
    filtered_haptic_pose_msg_.pose.orientation.x = haptic_filtered_rot_.x();
    filtered_haptic_pose_msg_.pose.orientation.y = haptic_filtered_rot_.y();
    filtered_haptic_pose_msg_.pose.orientation.z = haptic_filtered_rot_.z();
    filtered_haptic_pose_msg_.pose.orientation.w = haptic_filtered_rot_.w();
    filtered_haptic_pose_pub_->publish(filtered_haptic_pose_msg_);

    // Transform haptic displacement into robot-base coordinates. The per-axis
    // gains are applied after this rotation, so x/y/z always name robot axes.
    const Eigen::Vector3d robot_frame_disp = haptic_to_robot_rotation_ * filtered_disp;
    const Eigen::Vector3d mapped_tip_disp =
      tip_position_scale_xyz_.cwiseProduct(robot_frame_disp);
    Eigen::Vector3d mapped_disp = robot_frame_disp;

    Eigen::Vector3d cmd_pos;
    Eigen::Quaterniond cmd_q;

    if (enforce_rcm && use_rcm_) {
      // The command workspace is intentionally smaller than the empirically
      // validated physical limit. Between the two, we retain RCM control and
      // project toward the interior cone so the operator can recover without
      // releasing the tool or disabling the constraint.
      const auto measured_rcm_state = phantom_panda_teleop::sphericalStateFromFlange(
        p_curr, rcm_position_, tool_length_);
      if (measured_rcm_state.phi >= hard_max_tilt_angle_) {
        state_ = TeleopState::SAFETY_HALT;
        reset_command_limiter();
        cancel_tilt_haptic_cue();
        publish_zero_velocity();
        RCLCPP_ERROR(
          this->get_logger(),
          "SAFETY HALT: Shaft tilt %.1f deg reached the %.1f deg hard physical limit.",
          measured_rcm_state.phi * 180.0 / M_PI,
          hard_max_tilt_angle_ * 180.0 / M_PI);
        return;
      }
      if (measured_rcm_state.phi > command_max_tilt_angle_) {
        if (!tilt_outside_command_cone_) {
          tilt_outside_command_cone_ = true;
          start_tilt_haptic_cue();
        }
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Shaft tilt %.1f deg exceeds the %.1f deg interior command cone; "
          "RCM recovery is projecting targets inward (hard limit %.1f deg).",
          measured_rcm_state.phi * 180.0 / M_PI,
          command_max_tilt_angle_ * 180.0 / M_PI,
          hard_max_tilt_angle_ * 180.0 / M_PI);
      } else {
        tilt_outside_command_cone_ = false;
      }
      update_tilt_haptic_cue();

      // 4. Command a scaled Cartesian tool-tip displacement. Haptic orientation is
      // deliberately ignored; only the clutch-relative haptic position is used.
      // While recovering a measured shaft-line miss, ignore master translation.
      // The operator only needs to hold the deadman; normal clutch-relative mapping
      // is re-zeroed after the shaft line returns within the activation tolerance.
      const Eigen::Vector3d desired_tip = rcm_recovery_active_ ?
        robot_start_tip_pos_ : robot_start_tip_pos_ + mapped_tip_disp;
      if (!desired_tip.allFinite()) {
        RCLCPP_ERROR(
          this->get_logger(), "SAFETY HALT: Non-finite Cartesian tip target detected.");
        state_ = TeleopState::SAFETY_HALT;
        reset_command_limiter();
        publish_zero_velocity();
        return;
      }

      // 5. Project the free Cartesian tip target into the permitted trocar cone and
      // insertion interval, then reconstruct the unique RCM-valid flange position.
      // 5/6. Reconstruct position and orientation from one shaft-axis value. Keeping
      // this in a single geometry primitive prevents a fast target update from pairing
      // a new position with a previous-cycle orientation.
      const auto target = phantom_panda_teleop::coupledPoseTargetWithRcm(
        desired_tip, rcm_position_, rcm_start_shaft_axis_, robot_start_rot_, tool_length_,
        min_insertion_depth_, max_insertion_depth_, command_max_tilt_angle_,
        tip_direction_transition_depth_);
      cmd_pos = target.geometry.flange_position;
      cmd_q = target.flange_orientation;
    } else {
      // Position-only direct Cartesian mapping. Haptic orientation is intentionally ignored.
      if (axial_only) {
        const Eigen::Vector3d locked_axis =
          robot_start_rot_.toRotationMatrix().col(2).normalized();
        mapped_disp = mapped_disp.dot(locked_axis) * locked_axis;
      }
      cmd_pos = robot_start_pos_ + k_linear_ * mapped_disp;
      cmd_q = robot_start_rot_;
    }

    // 7. Closed-loop Proportional Controller to generate TwistStamped velocity commands
    if (!cmd_pos.allFinite() || !cmd_q.coeffs().allFinite() ||
      !p_curr.allFinite() || !q_curr.coeffs().allFinite())
    {
      RCLCPP_ERROR(
        this->get_logger(),
        "SAFETY HALT: Non-finite Cartesian state or target detected.");
      state_ = TeleopState::SAFETY_HALT;
      reset_command_limiter();
      publish_zero_velocity();
      return;
    }

    q_curr.normalize();
    cmd_q.normalize();

    // Adapt the entire command envelope with one scalar derived from the latest
    // master velocity/acceleration sample. Both pivoting and insertion therefore
    // slow together, preserving command direction and the RCM twist constraint.
    MotionSample master_motion;
    double adaptive_scale = 1.0;
    if (haptic_motion_snapshot_.read(master_motion)) {
      const double motion_age = static_cast<double>(
        now.nanoseconds() - master_motion.stamp_nanoseconds) * 1e-9;
      if (motion_age >= -0.01 && motion_age <= haptic_timeout_) {
        adaptive_scale = phantom_panda_teleop::adaptiveMotionScale(
          master_motion.velocity, master_motion.acceleration,
          master_max_velocity_, master_max_acceleration_, adaptive_min_scale_);
      }
    }
    linear_velocity_limit *= adaptive_scale;
    angular_velocity_limit *= adaptive_scale;

    Eigen::Vector3d p_err = cmd_pos - p_curr;
    Eigen::Quaterniond q_err = cmd_q * q_curr.conjugate();
    q_err.normalize();
    if (q_err.w() < 0.0) {
      q_err.coeffs() *= -1.0; // q and -q are identical; choose the shortest rotation
    }
    const Eigen::Vector3d q_err_vec(q_err.x(), q_err.y(), q_err.z());
    const double q_err_vec_norm = q_err_vec.norm();
    Eigen::Vector3d rot_err = Eigen::Vector3d::Zero();
    if (q_err_vec_norm > 1e-9) {
      const double angle = 2.0 * std::atan2(q_err_vec_norm, q_err.w());
      rot_err = angle * q_err_vec / q_err_vec_norm;
    }

    // A stylus roll must never become a Cartesian angular command: Servo can realize
    // such a command through several joints. Remove the axial component and send roll
    // only to fr3_joint7, whose axis is the flange/tool shaft axis.
    const Eigen::Vector3d current_shaft_axis =
      q_curr.toRotationMatrix().col(2).normalized();
    rot_err -= rot_err.dot(current_shaft_axis) * current_shaft_axis;

    double flange_roll_velocity = 0.0;
    if (enable_haptic_roll_ && enforce_rcm && !rcm_recovery_active_) {
      const double roll_target = std::abs(haptic_roll_angle_) < haptic_roll_deadband_ ?
        0.0 : haptic_roll_angle_;
      const double joint7_offset = latest_joint_positions_[6] - haptic_roll_joint_start_;
      flange_roll_velocity = haptic_roll_kp_ * (roll_target - joint7_offset);
    }
    publish_flange_roll_velocity(flange_roll_velocity);

    Eigen::Vector3d v_cmd_base;
    Eigen::Vector3d w_cmd_base;
    if (enforce_rcm && use_rcm_) {
      // Enforce the RCM at the *twist* level, not only at the target-pose level.
      // For a = flange-to-tip unit axis and p_rcm = p_ee + lambda*a:
      //   d(p_rcm)/dt = v_perp + lambda*(w x a).
      // Thus v_perp must be derived from w; independently tracking position and
      // orientation lets the shaft cut across the trocar during large motions.
      const Eigen::Vector3d shaft_axis = q_curr.toRotationMatrix().col(2).normalized();
      const double flange_to_rcm = (rcm_position_ - p_curr).dot(shaft_axis);
      const Eigen::Vector3d closest_rcm_point = p_curr + flange_to_rcm * shaft_axis;
      const Eigen::Vector3d rcm_residual = closest_rcm_point - rcm_position_;
      const double rcm_error = rcm_residual.norm();

      if (flange_to_rcm <= 1e-4) {
        RCLCPP_ERROR(
          this->get_logger(),
          "SAFETY HALT: RCM lies behind or at the flange "
          "(signed flange-to-RCM distance %.3f m).",
          flange_to_rcm);
        state_ = TeleopState::SAFETY_HALT;
        publish_zero_velocity();
        return;
      }
      if (rcm_error > rcm_halt_error_) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Large RCM shaft-line miss %.2f mm exceeds %.2f mm. "
          "Continuing bounded recovery instead of entering SAFETY_HALT.",
          rcm_error * 1000.0, rcm_halt_error_ * 1000.0);
      }

      const auto recovery_transition = rcm_recovery_hysteresis_.update(rcm_error);
      rcm_recovery_active_ = rcm_recovery_hysteresis_.active();
      if (recovery_transition == phantom_panda_teleop::RcmRecoveryTransition::ENTERED) {
        publish_zero_velocity();
        if (!relock_active_mapping_origin(haptic_pos, haptic_rot, p_curr, q_curr)) {
          state_ = TeleopState::CLUTCHED;
          rcm_recovery_active_ = false;
          rcm_recovery_hysteresis_.reset(false);
          RCLCPP_ERROR(
            this->get_logger(),
            "Could not lock a valid origin for bounded RCM recovery; returning to CLUTCHED.");
          return;
        }
        RCLCPP_WARN(
          this->get_logger(),
          "RCM recovery entered at %.2f mm shaft-line error. Master displacement is frozen; "
          "hold Button 1 and keep the stylus still.",
          rcm_error * 1000.0);
        return;
      }
      if (recovery_transition == phantom_panda_teleop::RcmRecoveryTransition::COMPLETED) {
        publish_zero_velocity();
        if (!relock_active_mapping_origin(haptic_pos, haptic_rot, p_curr, q_curr)) {
          state_ = TeleopState::CLUTCHED;
          rcm_recovery_active_ = false;
          rcm_recovery_hysteresis_.reset(false);
          RCLCPP_ERROR(
            this->get_logger(),
            "RCM recovered, but the mapping origin was invalid; returning to CLUTCHED.");
          return;
        }
        start_rcm_recovery_complete_cue();
        RCLCPP_INFO(
          this->get_logger(),
          "RCM recovery complete after the shaft-line error remained below %.2f mm for "
          "%.0f ms. Cartesian tip mapping re-zeroed once.",
          rcm_recovery_exit_error_ * 1000.0, rcm_recovery_settle_time_ * 1000.0);
        return;
      }

      // Smooth and rate-limit rotation first. Its final value is then used to
      // construct the coupled translational velocity, preserving the constraint.
      Eigen::Vector3d desired_w = kp_rot_ * rot_err;
      if (desired_w.norm() > angular_velocity_limit) {
        desired_w = desired_w.normalized() * angular_velocity_limit;
      }
      w_cmd_base = limit_vector_rate(
        desired_w, previous_angular_velocity_, previous_angular_acceleration_,
        max_angular_accel_, max_angular_jerk_);
      if (w_cmd_base.norm() > angular_velocity_limit && w_cmd_base.norm() > 1e-12) {
        w_cmd_base *= angular_velocity_limit / w_cmd_base.norm();
        previous_angular_velocity_ = w_cmd_base;
        previous_angular_acceleration_.setZero();
      }

      // The axial component changes insertion only and is unconstrained by the
      // pivot. Limit it as an axial vector, then project back to a scalar so the
      // limiter cannot leak an independently generated lateral component.
      double axial_velocity =
        rcm_recovery_active_ ? 0.0 : kp_pos_ * p_err.dot(shaft_axis);
      axial_velocity = std::clamp(
        axial_velocity, -linear_velocity_limit, linear_velocity_limit);
      const Eigen::Vector3d limited_axial_velocity = limit_vector_rate(
        axial_velocity * shaft_axis, previous_linear_velocity_,
        previous_linear_acceleration_, max_linear_accel_, max_linear_jerk_);
      axial_velocity = std::clamp(
        limited_axial_velocity.dot(shaft_axis),
        -linear_velocity_limit, linear_velocity_limit);
      previous_linear_velocity_ = axial_velocity * shaft_axis;

      // A small residual feedback term brings a pre-existing calibration/tracking
      // miss back to the port. It is zero for an RCM-valid state.
      Eigen::Vector3d lateral_velocity =
        -flange_to_rcm * w_cmd_base.cross(shaft_axis) -
        rcm_correction_gain_ * rcm_residual;

      // Keep the complete coupled twist within the translational speed bound by
      // scaling only the pivoting component. Do not independently clip v afterward:
      // that would violate v_perp + lambda*(w x a) = 0 again.
      const double active_linear_limit = rcm_recovery_active_ ?
        std::min(linear_velocity_limit, rcm_recovery_max_linear_vel_) :
        linear_velocity_limit;
      const double lateral_limit = std::sqrt(
        std::max(
          0.0, active_linear_limit * active_linear_limit -
          axial_velocity * axial_velocity));
      if (lateral_velocity.norm() > lateral_limit && lateral_velocity.norm() > 1e-9) {
        const double scale = lateral_limit / lateral_velocity.norm();
        w_cmd_base *= scale;
        lateral_velocity *= scale;
      }
      v_cmd_base = axial_velocity * shaft_axis + lateral_velocity;
    } else {
      // Non-RCM positioning retains the conventional independently tracked twist.
      Eigen::Vector3d desired_v = twist_linear_filter_.filter(kp_pos_ * p_err);
      Eigen::Vector3d desired_w = twist_angular_filter_.filter(kp_rot_ * rot_err);
      if (desired_v.norm() > linear_velocity_limit) {
        desired_v = desired_v.normalized() * linear_velocity_limit;
      }
      if (desired_w.norm() > angular_velocity_limit) {
        desired_w = desired_w.normalized() * angular_velocity_limit;
      }
      v_cmd_base = limit_vector_rate(
        desired_v, previous_linear_velocity_, previous_linear_acceleration_,
        max_linear_accel_, max_linear_jerk_);
      w_cmd_base = limit_vector_rate(
        desired_w, previous_angular_velocity_, previous_angular_acceleration_,
        max_angular_accel_, max_angular_jerk_);
    }

    const double command_norm = v_cmd_base.norm() + w_cmd_base.norm();
    if (command_norm > 1e-4) {
      const rclcpp::Time command_now = this->get_clock()->now();
      const double servo_command_age = have_servo_joint_command_ ?
        (command_now - last_servo_joint_command_time_).seconds() :
        std::numeric_limits<double>::infinity();
      const double controller_state_age = have_controller_state_ ?
        (command_now - last_controller_state_time_).seconds() :
        std::numeric_limits<double>::infinity();

      const bool diagnostic_grace_elapsed =
        (command_now - active_mapping_start_time_).seconds() > command_chain_timeout_;
      if (diagnostic_grace_elapsed && servo_command_age > command_chain_timeout_) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Command-chain fault: nonzero Cartesian commands reach %s, but Servo has not "
          "published a recent joint trajectory on %s (age %.3f s). Check Servo status, "
          "collision/singularity state, and joint feedback.",
          servo_twist_topic_.c_str(), servo_joint_command_topic_.c_str(), servo_command_age);
      } else if (diagnostic_grace_elapsed && controller_state_age > command_chain_timeout_) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Command-chain fault: Servo publishes joint trajectories, but no recent controller "
          "state is present on %s (age %.3f s). Check fr3_arm_controller and the FCI connection.",
          controller_state_topic_.c_str(), controller_state_age);
      } else if (max_controller_position_error_ > 0.05) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Arm controller tracking error is large (max joint position error %.3f rad). "
          "Servo commands are reaching the controller, but hardware is not following them.",
          max_controller_position_error_);
      } else if (max_controller_velocity_error_ > 0.10) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Arm controller velocity tracking error is large (max %.3f rad/s). "
          "Short-horizon Servo targets are reaching the controller, but their requested "
          "joint motion is not being realized.",
          max_controller_velocity_error_);
      }
    }

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Tracking | P_err: [%.3f, %.3f, %.3f], R_err: [%.3f, %.3f, %.3f]",
      p_err.x(), p_err.y(), p_err.z(), rot_err.x(), rot_err.y(), rot_err.z());

    // 8. Publish TwistStamped to MoveIt Servo
    twist_msg_.header.stamp = this->get_clock()->now();
    twist_msg_.twist.linear.x = v_cmd_base.x();
    twist_msg_.twist.linear.y = v_cmd_base.y();
    twist_msg_.twist.linear.z = v_cmd_base.z();
    twist_msg_.twist.angular.x = w_cmd_base.x();
    twist_msg_.twist.angular.y = w_cmd_base.y();
    twist_msg_.twist.angular.z = w_cmd_base.z();
    twist_pub_->publish(twist_msg_);
    record_processing_latency(processing_start);
  }

  // Node Variables
  double update_rate_;
  std::string haptic_base_frame_;
  std::string haptic_ee_frame_;
  std::string robot_base_frame_;
  std::string robot_ee_frame_;
  std::string robot_tool_tip_frame_;
  std::string haptic_pose_topic_;
  std::string haptic_twist_topic_;
  std::string robot_pose_topic_;
  Eigen::Vector3d tip_position_scale_xyz_;
  bool enable_haptic_roll_;
  double haptic_roll_scale_;
  double haptic_roll_deadband_;
  double haptic_roll_kp_;
  double haptic_roll_max_velocity_;
  std::string flange_roll_velocity_topic_;
  double command_max_tilt_angle_;
  double hard_max_tilt_angle_;
  bool enable_tilt_haptic_cue_;
  std::string haptic_wrench_topic_;
  double tilt_cue_force_;
  double tilt_cue_pulse_duration_;
  double tilt_cue_gap_duration_;
  bool enable_haptic_velocity_cue_;
  double haptic_velocity_cue_force_;
  double haptic_velocity_cue_pulse_duration_;
  double haptic_velocity_cue_gap_duration_;
  double tip_direction_transition_depth_;
  double deadband_position_;
  double cutoff_freq_;
  double master_max_velocity_;
  double master_max_acceleration_;
  double adaptive_min_scale_;
  bool debug_mode_;
  int latency_log_period_cycles_;
  double latency_target_us_;
  double tool_length_;
  double min_insertion_depth_;
  double max_insertion_depth_;
  double registration_insertion_depth_;
  double rcm_hole_diameter_;
  double shaft_diameter_;
  double shaft_marker_extension_;
  double rcm_warning_error_;
  double rcm_activation_max_error_;
  double rcm_recovery_exit_error_;
  double rcm_recovery_settle_time_;
  double rcm_halt_error_;
  double rcm_correction_gain_;
  double rcm_recovery_max_linear_vel_;
  double expected_rcm_flange_distance_;
  double rcm_flange_distance_tolerance_;
  std::string custom_tool_state_topic_;

  // Closed loop parameters
  double kp_pos_;
  double kp_rot_;
  double max_linear_vel_;
  double max_angular_vel_;
  double max_linear_accel_;
  double max_angular_accel_;
  double max_linear_jerk_;
  double max_angular_jerk_;

  std::atomic<TeleopState> state_;
  Eigen::Vector3d rcm_position_;
  Eigen::Vector3d rcm_plane_normal_{Eigen::Vector3d::UnitZ()};
  phantom_panda_teleop::FirstOrderLowPassVector3 butterworth_filter_;
  Eigen::Matrix3d haptic_to_robot_rotation_{Eigen::Matrix3d::Identity()};
  double orientation_filter_alpha_{1.0};

  // Clutch start offsets
  Eigen::Vector3d haptic_start_pos_;
  Eigen::Quaterniond haptic_last_rot_;
  Eigen::Quaterniond haptic_filtered_rot_;
  double haptic_roll_angle_;
  double haptic_roll_joint_start_;

  // Direct Cartesian tracking start offsets
  Eigen::Vector3d robot_start_pos_;
  Eigen::Vector3d robot_start_tip_pos_;
  Eigen::Quaterniond robot_start_rot_;
  Eigen::Vector3d rcm_start_z_axis_;
  Eigen::Vector3d rcm_start_shaft_axis_;
  bool use_rcm_;
  bool rcm_registered_;
  bool initial_marker_alignment_verified_;
  bool rcm_recovery_active_;
  phantom_panda_teleop::RcmRecoveryHysteresis rcm_recovery_hysteresis_;
  bool active_mapping_uses_direct_haptic_pose_;
  bool active_mapping_uses_direct_robot_pose_;
  double k_linear_;
  double haptic_timeout_;
  std::string filtered_haptic_pose_topic_;
  std::string gripper_haptic_pose_topic_;
  double robot_state_timeout_;
  double command_chain_timeout_;
  std::string joy_topic_;
  std::string joint_state_topic_;
  std::string servo_twist_topic_;
  std::string servo_status_topic_;
  std::string servo_start_service_;
  std::string servo_joint_command_topic_;
  std::string controller_state_topic_;
  std::string positioning_mode_;
  bool start_in_registration_;
  bool auto_register_rcm_;
  bool fixed_rcm_;
  bool capture_fixed_rcm_from_marker_;
  std::string controller_switch_service_;
  std::string arm_controller_name_;
  double positioning_max_linear_vel_;
  double fine_positioning_max_linear_vel_;
  double positioning_max_angular_vel_;
  bool two_stage_haptic_registration_;
  bool startup_align_flange_down_;
  double startup_alignment_tolerance_;
  double startup_alignment_settle_time_;
  double registration_joint_velocity_tolerance_;
  double registration_settle_time_;
  std::vector<double> joint_velocity_halt_limits_;
  std::array<double, 7> latest_joint_velocities_;
  std::array<double, 7> latest_joint_positions_;
  rclcpp::Time last_joint_state_receipt_time_;
  rclcpp::Time last_joint_motion_time_;
  rclcpp::Time last_controller_switch_attempt_;
  rclcpp::Time last_auto_registration_attempt_;
  bool have_recent_joint_state_;
  rclcpp::Time last_servo_joint_command_time_;
  rclcpp::Time last_controller_state_time_;
  rclcpp::Time active_mapping_start_time_;
  bool have_servo_joint_command_;
  bool have_controller_state_;
  double max_controller_position_error_;
  double max_controller_velocity_error_;
  bool haptic_positioning_active_;
  bool button1_pressed_;
  bool button2_gripper_active_;
  bool tilt_outside_command_cone_;
  bool tilt_cue_active_;
  rclcpp::Time tilt_cue_start_time_;
  bool haptic_velocity_cue_active_;
  rclcpp::Time haptic_velocity_cue_start_time_;
  bool controller_switch_pending_;
  bool guiding_controller_released_;
  HapticRegistrationStage haptic_registration_stage_;
  bool flange_down_orientation_verified_;
  bool startup_alignment_in_tolerance_;
  rclcpp::Time startup_alignment_tolerance_time_;

  // Homing variables
  double homing_timer_;
  Eigen::Vector3d homing_start_pos_;
  Eigen::Quaterniond homing_start_rot_;

  // Retained as a compatibility state topic; Button 2 now controls the gripper
  // through the independent clutch pose stream instead of toggling this state.
  bool custom_tool_closed_;
  int prev_joy_button1_;
  int prev_joy_button2_;

  // TF buffers
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Publishers / Subscribers / Servers
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr haptic_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr haptic_twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr servo_status_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr
    servo_joint_command_sub_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr
    controller_state_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Wrench>::SharedPtr haptic_wrench_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr filtered_haptic_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr gripper_haptic_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr teleop_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr custom_tool_state_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr rcm_marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rcm_error_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr rcm_desired_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr rcm_actual_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr flange_roll_velocity_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr register_rcm_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr proceed_srv_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr
    controller_switch_client_;

  // MoveIt Servo start state and client
  bool servo_started_;
  bool servo_start_request_pending_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_servo_client_;

  bool maximize_collision_thresholds_;
  rclcpp::Client<franka_msgs::srv::SetFullCollisionBehavior>::SharedPtr
    set_collision_behavior_client_;

  // Fixed-size cross-callback snapshots and preallocated hot-loop messages.
  AtomicPoseSnapshot haptic_pose_snapshot_;
  AtomicPoseSnapshot robot_pose_snapshot_;
  AtomicMotionSnapshot haptic_motion_snapshot_;
  geometry_msgs::msg::TwistStamped twist_msg_;
  geometry_msgs::msg::PoseStamped filtered_haptic_pose_msg_;
  geometry_msgs::msg::Wrench wrench_msg_;
  std_msgs::msg::Float64 roll_msg_;
  std_msgs::msg::Int8 state_msg_;

  // Filters for smoothing non-RCM output commands. The RCM path has only the
  // minimum-phase master filter and rate limiter.
  phantom_panda_teleop::FirstOrderLowPassVector3 twist_linear_filter_;
  phantom_panda_teleop::FirstOrderLowPassVector3 twist_angular_filter_;
  Eigen::Vector3d previous_linear_velocity_;
  Eigen::Vector3d previous_angular_velocity_;
  Eigen::Vector3d previous_linear_acceleration_;
  Eigen::Vector3d previous_angular_acceleration_;
  bool command_limiter_initialized_;
  double latency_accumulated_us_;
  double latency_maximum_us_;
  uint64_t latency_cycle_count_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PhantomPandaTeleopNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
