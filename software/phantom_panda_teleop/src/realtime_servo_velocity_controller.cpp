#include "phantom_panda_teleop/realtime_servo_velocity_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <unordered_set>
#include <utility>

namespace phantom_panda_teleop
{

controller_interface::CallbackReturn RealtimeServoVelocityController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<double>("command_timeout", 0.05);
    auto_declare<double>("state_publish_rate", 50.0);
    auto_declare<double>("activation_velocity_tolerance", 0.01);
    auto_declare<double>("activation_hold_time", 0.10);
    auto_declare<std::vector<double>>(
      "max_joint_velocity", {0.20, 0.20, 0.20, 0.20, 0.30, 0.30, 0.30});
    auto_declare<std::vector<double>>(
      "max_joint_acceleration", {0.50, 0.50, 0.50, 0.50, 1.00, 1.00, 1.00});
    auto_declare<std::vector<double>>(
      "max_joint_jerk", {75.0, 75.0, 75.0, 75.0, 150.0, 150.0, 150.0});
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Controller initialization failed: %s",
      exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RealtimeServoVelocityController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  joints_ = get_node()->get_parameter("joints").as_string_array();
  command_timeout_ = get_node()->get_parameter("command_timeout").as_double();
  state_publish_rate_ = get_node()->get_parameter("state_publish_rate").as_double();
  activation_velocity_tolerance_ =
    get_node()->get_parameter("activation_velocity_tolerance").as_double();
  activation_hold_time_ = get_node()->get_parameter("activation_hold_time").as_double();
  const auto velocity_limits =
    get_node()->get_parameter("max_joint_velocity").as_double_array();
  const auto acceleration_limits =
    get_node()->get_parameter("max_joint_acceleration").as_double_array();
  const auto jerk_limits = get_node()->get_parameter("max_joint_jerk").as_double_array();

  if (joints_.size() != kJointCount || velocity_limits.size() != kJointCount ||
    acceleration_limits.size() != kJointCount || jerk_limits.size() != kJointCount ||
    !std::isfinite(command_timeout_) || command_timeout_ <= 0.0 ||
    !std::isfinite(state_publish_rate_) || state_publish_rate_ <= 0.0 ||
    !std::isfinite(activation_velocity_tolerance_) || activation_velocity_tolerance_ <= 0.0 ||
    !std::isfinite(activation_hold_time_) || activation_hold_time_ < 0.0)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected seven joints and seven finite velocity/acceleration/jerk limits; rates must be positive");
    return controller_interface::CallbackReturn::ERROR;
  }

  for (std::size_t index = 0; index < kJointCount; ++index) {
    if (!std::isfinite(velocity_limits[index]) || velocity_limits[index] <= 0.0 ||
      !std::isfinite(acceleration_limits[index]) || acceleration_limits[index] <= 0.0 ||
      !std::isfinite(jerk_limits[index]) || jerk_limits[index] <= 0.0)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Joint limits must be finite and positive");
      return controller_interface::CallbackReturn::ERROR;
    }
    max_velocity_[index] = velocity_limits[index];
    max_acceleration_[index] = acceleration_limits[index];
    max_jerk_[index] = jerk_limits[index];
  }
  try {
    velocity_limiter_.configure(max_velocity_, max_acceleration_, max_jerk_);
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Invalid rate-limiter configuration: %s", exception.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  const std::unordered_set<std::string> unique_joints(joints_.begin(), joints_.end());
  if (unique_joints.size() != joints_.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Joint names must be unique");
    return controller_interface::CallbackReturn::ERROR;
  }

  auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  command_subscriber_ = get_node()->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    "~/joint_trajectory", command_qos,
    std::bind(&RealtimeServoVelocityController::command_callback, this, std::placeholders::_1));

  const auto publisher = get_node()->create_publisher<StateMessage>(
    "~/controller_state", rclcpp::SystemDefaultsQoS());
  state_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<StateMessage>>(publisher);
  if (!configure_state_message()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  state_publish_period_ = rclcpp::Duration::from_seconds(1.0 / state_publish_rate_);
  command_buffer_.initRT(VelocityCommand{});

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configured 1 kHz Franka velocity rate limiter; input timeout %.3f s, "
    "activation hold %.3f s",
    command_timeout_, activation_hold_time_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
RealtimeServoVelocityController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    configuration.names.push_back(joint + "/velocity");
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
RealtimeServoVelocityController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    configuration.names.push_back(joint + "/position");
    configuration.names.push_back(joint + "/velocity");
  }
  return configuration;
}

controller_interface::CallbackReturn RealtimeServoVelocityController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (command_interfaces_.size() != kJointCount || state_interfaces_.size() != 2 * kJointCount) {
    RCLCPP_ERROR(get_node()->get_logger(), "Required joint interfaces were not assigned");
    return controller_interface::CallbackReturn::ERROR;
  }

  for (std::size_t index = 0; index < kJointCount; ++index) {
    const double measured_velocity = state_interfaces_[2 * index + 1].get_value();
    if (!std::isfinite(measured_velocity) ||
      std::abs(measured_velocity) > activation_velocity_tolerance_)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Refusing velocity-controller activation: %s is moving at %.6f rad/s "
        "(limit %.6f rad/s). Wait for the arm to settle before retrying.",
        joints_[index].c_str(), measured_velocity, activation_velocity_tolerance_);
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  command_buffer_.initRT(VelocityCommand{});
  velocity_limiter_.reset();
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
  const rclcpp::Time activation_time = get_node()->now();
  activation_time_ns_ = activation_time.nanoseconds();
  last_state_publish_time_ = activation_time;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RealtimeServoVelocityController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!velocity_limiter_.stationary(1e-4, 1e-3)) {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Velocity controller was deactivated before its rate-limited command settled to zero; "
      "request a halt and wait for zero velocity before switching controllers");
  }
  command_buffer_.initRT(VelocityCommand{});
  velocity_limiter_.reset();
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

void RealtimeServoVelocityController::command_callback(
  const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  if (msg->points.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Ignoring empty velocity trajectory");
    return;
  }

  const auto & point = msg->points.front();
  if (point.velocities.size() != msg->joint_names.size()) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Velocity trajectory has inconsistent joint and velocity array sizes");
    return;
  }

  VelocityCommand command;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto name = std::find(msg->joint_names.begin(), msg->joint_names.end(), joints_[index]);
    if (name == msg->joint_names.end()) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "Velocity trajectory is missing joint %s", joints_[index].c_str());
      return;
    }
    const auto source_index = static_cast<std::size_t>(
      std::distance(msg->joint_names.begin(), name));
    const double velocity = point.velocities[source_index];
    if (!std::isfinite(velocity)) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "Velocity trajectory contains NaN or infinity");
      return;
    }
    command.velocities[index] = std::clamp(
      velocity, -max_velocity_[index], max_velocity_[index]);
  }

  command.receipt_time_ns = get_node()->now().nanoseconds();
  command.valid = true;
  command_buffer_.writeFromNonRT(command);
}

controller_interface::return_type RealtimeServoVelocityController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // Avoid logging or allocation in this real-time callback. The controller manager
  // is configured at the FCI's fixed 1 kHz rate in both hardware YAML files.
  (void)period;

  const VelocityCommand * command = command_buffer_.readFromRT();
  std::array<double, kJointCount> target_velocity{};
  const double time_since_activation =
    static_cast<double>(time.nanoseconds() - activation_time_ns_) * 1e-9;
  const bool activation_hold_complete = time_since_activation >= activation_hold_time_;
  if (activation_hold_complete && command->valid) {
    const double age = static_cast<double>(time.nanoseconds() - command->receipt_time_ns) * 1e-9;
    if (age >= 0.0 && age <= command_timeout_) {
      target_velocity = command->velocities;
    }
  }

  const auto & applied_velocity = velocity_limiter_.update(target_velocity);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    command_interfaces_[index].set_value(applied_velocity[index]);
  }

  if ((time - last_state_publish_time_) >= state_publish_period_) {
    publish_state(time);
    last_state_publish_time_ = time;
  }
  return controller_interface::return_type::OK;
}

bool RealtimeServoVelocityController::configure_state_message()
{
  if (!state_publisher_) {
    return false;
  }

  auto & state = state_publisher_->msg_;
  state.joint_names = joints_;
  state.reference.positions.resize(kJointCount);
  state.reference.velocities.resize(kJointCount);
  state.feedback.positions.resize(kJointCount);
  state.feedback.velocities.resize(kJointCount);
  state.error.positions.resize(kJointCount);
  state.error.velocities.resize(kJointCount);
  state.output.positions.resize(kJointCount);
  state.output.velocities.resize(kJointCount);
  state.desired.positions.resize(kJointCount);
  state.desired.velocities.resize(kJointCount);
  state.actual.positions.resize(kJointCount);
  state.actual.velocities.resize(kJointCount);
  return true;
}

void RealtimeServoVelocityController::publish_state(const rclcpp::Time & time)
{
  if (!state_publisher_ || !state_publisher_->trylock()) {
    return;
  }

  auto & state = state_publisher_->msg_;
  state.header.stamp = time;
  const VelocityCommand * command = command_buffer_.readFromRT();
  const double command_age = command->valid ?
    static_cast<double>(time.nanoseconds() - command->receipt_time_ns) * 1e-9 :
    std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const double position = state_interfaces_[2 * index].get_value();
    const double velocity = state_interfaces_[2 * index + 1].get_value();
    const double target = command_age >= 0.0 && command_age <= command_timeout_ ?
      command->velocities[index] : 0.0;

    state.reference.positions[index] = position;
    state.reference.velocities[index] = target;
    state.feedback.positions[index] = position;
    state.feedback.velocities[index] = velocity;
    state.error.positions[index] = 0.0;
    state.error.velocities[index] = target - velocity;
    state.output.positions[index] = position;
    state.output.velocities[index] = velocity_limiter_.velocity()[index];

    // Populate the deprecated aliases as well: existing diagnostics and bags may
    // still inspect these fields from JointTrajectoryControllerState.
    state.desired.positions[index] = position;
    state.desired.velocities[index] = velocity_limiter_.velocity()[index];
    state.actual.positions[index] = position;
    state.actual.velocities[index] = velocity;
  }
  state_publisher_->unlockAndPublish();
}

}  // namespace phantom_panda_teleop

PLUGINLIB_EXPORT_CLASS(
  phantom_panda_teleop::RealtimeServoVelocityController,
  controller_interface::ControllerInterface)
