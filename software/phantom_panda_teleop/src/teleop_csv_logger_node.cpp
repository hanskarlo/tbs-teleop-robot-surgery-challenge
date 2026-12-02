#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
constexpr std::size_t kArmJointCount = 7;

int64_t stamp_to_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}

std::string timestamp_for_filename()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local_time{};
  localtime_r(&time, &local_time);
  std::ostringstream stream;
  stream << std::put_time(&local_time, "%Y%m%d_%H%M%S");
  return stream.str();
}

double quiet_nan()
{
  return std::numeric_limits<double>::quiet_NaN();
}
}  // namespace

class TeleopCsvLogger : public rclcpp::Node
{
public:
  TeleopCsvLogger()
  : Node("teleop_csv_logger"), steady_start_(std::chrono::steady_clock::now())
  {
    const double log_rate = declare_parameter<double>("log_rate", 100.0);
    const int64_t flush_every_rows = declare_parameter<int64_t>("flush_every_rows", 100);
    output_directory_ = declare_parameter<std::string>("output_directory", "teleop_logs");
    output_file_ = declare_parameter<std::string>("output_file", "");
    joint_state_topic_ =
      declare_parameter<std::string>("joint_state_topic", "/franka/joint_states");
    robot_pose_topic_ = declare_parameter<std::string>(
      "robot_pose_topic", "/franka_robot_state_broadcaster/current_pose");
    haptic_wrench_topic_ = declare_parameter<std::string>(
      "haptic_wrench_topic", "/geomagic_touch_x/command/wrench");
    desired_rcm_topic_ = declare_parameter<std::string>(
      "desired_rcm_topic", "/phantom_panda_teleop_node/rcm_desired");
    actual_rcm_topic_ = declare_parameter<std::string>(
      "actual_rcm_topic", "/phantom_panda_teleop_node/rcm_actual");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names",
      {"fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
        "fr3_joint5", "fr3_joint6", "fr3_joint7"});

    if (!std::isfinite(log_rate) || log_rate <= 0.0 || log_rate > 1000.0) {
      throw std::invalid_argument("log_rate must be finite and in (0, 1000] Hz.");
    }
    if (flush_every_rows <= 0) {
      throw std::invalid_argument("flush_every_rows must be positive.");
    }
    if (joint_names_.size() != kArmJointCount) {
      throw std::invalid_argument("joint_names must contain exactly seven arm joints.");
    }
    flush_every_rows_ = static_cast<std::size_t>(flush_every_rows);

    open_csv();
    write_header();

    auto sensor_qos = rclcpp::SensorDataQoS();
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, sensor_qos,
      std::bind(&TeleopCsvLogger::joint_state_callback, this, std::placeholders::_1));
    robot_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      robot_pose_topic_, sensor_qos,
      std::bind(&TeleopCsvLogger::robot_pose_callback, this, std::placeholders::_1));
    haptic_wrench_sub_ = create_subscription<geometry_msgs::msg::Wrench>(
      haptic_wrench_topic_, 10,
      std::bind(&TeleopCsvLogger::haptic_wrench_callback, this, std::placeholders::_1));
    desired_rcm_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      desired_rcm_topic_, 10,
      std::bind(&TeleopCsvLogger::desired_rcm_callback, this, std::placeholders::_1));
    actual_rcm_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      actual_rcm_topic_, 10,
      std::bind(&TeleopCsvLogger::actual_rcm_callback, this, std::placeholders::_1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / log_rate),
      std::bind(&TeleopCsvLogger::write_row, this));

    RCLCPP_INFO(
      get_logger(), "Logging teleoperation data at %.1f Hz to %s", log_rate,
      output_path_.c_str());
  }

  ~TeleopCsvLogger() override
  {
    if (csv_.is_open()) {
      csv_.flush();
      csv_.close();
    }
  }

private:
  struct JointSample
  {
    std::array<double, kArmJointCount> position{};
    std::array<double, kArmJointCount> velocity{};
    std::array<double, kArmJointCount> effort{};
    int64_t stamp_ns{0};
    bool valid{false};

    JointSample()
    {
      position.fill(quiet_nan());
      velocity.fill(quiet_nan());
      effort.fill(quiet_nan());
    }
  };

  struct PoseSample
  {
    std::array<double, 3> position{{quiet_nan(), quiet_nan(), quiet_nan()}};
    std::array<double, 4> orientation{{quiet_nan(), quiet_nan(), quiet_nan(), quiet_nan()}};
    int64_t stamp_ns{0};
    bool valid{false};
  };

  struct PointSample
  {
    std::array<double, 3> point{{quiet_nan(), quiet_nan(), quiet_nan()}};
    int64_t stamp_ns{0};
    bool valid{false};
  };

  struct WrenchSample
  {
    std::array<double, 3> force{{0.0, 0.0, 0.0}};
    bool received{false};
  };

  void open_csv()
  {
    std::filesystem::path path;
    if (output_file_.empty()) {
      const std::filesystem::path directory(output_directory_);
      std::filesystem::create_directories(directory);
      path = directory / ("teleop_" + timestamp_for_filename() + ".csv");
    } else {
      path = std::filesystem::path(output_file_);
      if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
      }
    }

    output_path_ = std::filesystem::absolute(path).string();
    csv_.open(path, std::ios::out | std::ios::trunc);
    if (!csv_.is_open()) {
      throw std::runtime_error("Could not open CSV output file: " + output_path_);
    }
    csv_ << std::setprecision(12);
  }

  void write_header()
  {
    csv_ << "ros_time_ns,elapsed_s,joint_state_stamp_ns,joint_state_valid";
    for (const auto & name : joint_names_) {
      csv_ << ',' << name << "_position_rad";
    }
    for (const auto & name : joint_names_) {
      csv_ << ',' << name << "_velocity_rad_s";
    }
    for (const auto & name : joint_names_) {
      csv_ << ',' << name << "_effort_Nm";
    }
    csv_ << ",link8_pose_stamp_ns,link8_pose_valid"
      ",link8_x_m,link8_y_m,link8_z_m"
      ",link8_qx,link8_qy,link8_qz,link8_qw"
      ",rcm_stamp_ns,rcm_valid"
      ",rcm_desired_x_m,rcm_desired_y_m,rcm_desired_z_m"
      ",rcm_actual_x_m,rcm_actual_y_m,rcm_actual_z_m,rcm_error_m"
      ",haptic_feedback_received"
      ",haptic_force_x_N,haptic_force_y_N,haptic_force_z_N,haptic_force_magnitude_N"
      ",haptic_force_direction_x_unit,haptic_force_direction_y_unit,"
      "haptic_force_direction_z_unit\n";
    csv_.flush();
  }

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    JointSample sample;
    bool complete = true;
    for (std::size_t joint = 0; joint < joint_names_.size(); ++joint) {
      const auto iterator = std::find(
        message->name.begin(),
        message->name.end(), joint_names_[joint]);
      if (iterator == message->name.end()) {
        complete = false;
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(iterator - message->name.begin());
      if (index >= message->position.size()) {
        complete = false;
        continue;
      }
      sample.position[joint] = message->position[index];
      if (index < message->velocity.size()) {
        sample.velocity[joint] = message->velocity[index];
      }
      if (index < message->effort.size()) {
        sample.effort[joint] = message->effort[index];
      }
    }
    sample.stamp_ns = stamp_to_nanoseconds(message->header.stamp);
    sample.valid = complete;
    std::lock_guard<std::mutex> lock(data_mutex_);
    joints_ = sample;
  }

  void robot_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    PoseSample sample;
    sample.position = {message->pose.position.x, message->pose.position.y,
      message->pose.position.z};
    sample.orientation = {message->pose.orientation.x, message->pose.orientation.y,
      message->pose.orientation.z, message->pose.orientation.w};
    sample.stamp_ns = stamp_to_nanoseconds(message->header.stamp);
    sample.valid = true;
    std::lock_guard<std::mutex> lock(data_mutex_);
    pose_ = sample;
  }

  void haptic_wrench_callback(const geometry_msgs::msg::Wrench::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    wrench_.force = {message->force.x, message->force.y, message->force.z};
    wrench_.received = true;
  }

  void desired_rcm_callback(const geometry_msgs::msg::PointStamped::SharedPtr message)
  {
    PointSample sample;
    sample.point = {message->point.x, message->point.y, message->point.z};
    sample.stamp_ns = stamp_to_nanoseconds(message->header.stamp);
    sample.valid = true;
    std::lock_guard<std::mutex> lock(data_mutex_);
    desired_rcm_ = sample;
  }

  void actual_rcm_callback(const geometry_msgs::msg::PointStamped::SharedPtr message)
  {
    PointSample sample;
    sample.point = {message->point.x, message->point.y, message->point.z};
    sample.stamp_ns = stamp_to_nanoseconds(message->header.stamp);
    sample.valid = true;
    std::lock_guard<std::mutex> lock(data_mutex_);
    actual_rcm_ = sample;
  }

  template<typename ContainerT>
  void write_values(const ContainerT & values)
  {
    for (const double value : values) {
      csv_ << ',' << value;
    }
  }

  void write_row()
  {
    JointSample joints;
    PoseSample pose;
    PointSample desired;
    PointSample actual;
    WrenchSample wrench;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      joints = joints_;
      pose = pose_;
      desired = desired_rcm_;
      actual = actual_rcm_;
      wrench = wrench_;
    }

    // Avoid startup rows that contain no robot data. Missing optional fields still
    // remain explicit through their validity columns and NaN values.
    if (!joints.valid || !pose.valid) {
      return;
    }

    const auto now = get_clock()->now();
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - steady_start_).count();
    const bool rcm_valid = desired.valid && actual.valid &&
      desired.stamp_ns == actual.stamp_ns;
    double rcm_error = quiet_nan();
    if (rcm_valid) {
      const double dx = actual.point[0] - desired.point[0];
      const double dy = actual.point[1] - desired.point[1];
      const double dz = actual.point[2] - desired.point[2];
      rcm_error = std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    const double force_magnitude = std::sqrt(
      wrench.force[0] * wrench.force[0] + wrench.force[1] * wrench.force[1] +
      wrench.force[2] * wrench.force[2]);
    std::array<double, 3> force_direction{{0.0, 0.0, 0.0}};
    if (force_magnitude > 1e-12) {
      for (std::size_t axis = 0; axis < force_direction.size(); ++axis) {
        force_direction[axis] = wrench.force[axis] / force_magnitude;
      }
    }

    csv_ << now.nanoseconds() << ',' << elapsed << ',' << joints.stamp_ns << ','
         << static_cast<int>(joints.valid);
    write_values(joints.position);
    write_values(joints.velocity);
    write_values(joints.effort);
    csv_ << ',' << pose.stamp_ns << ',' << static_cast<int>(pose.valid);
    write_values(pose.position);
    write_values(pose.orientation);
    csv_ << ',' << (rcm_valid ? desired.stamp_ns : 0) << ',' << static_cast<int>(rcm_valid);
    write_values(desired.point);
    write_values(actual.point);
    csv_ << ',' << rcm_error << ',' << static_cast<int>(wrench.received);
    write_values(wrench.force);
    csv_ << ',' << force_magnitude;
    write_values(force_direction);
    csv_ << '\n';

    ++rows_since_flush_;
    if (rows_since_flush_ >= flush_every_rows_) {
      csv_.flush();
      rows_since_flush_ = 0;
      if (!csv_) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000, "Failed while writing CSV file %s",
          output_path_.c_str());
      }
    }
  }

  std::mutex data_mutex_;
  JointSample joints_;
  PoseSample pose_;
  PointSample desired_rcm_;
  PointSample actual_rcm_;
  WrenchSample wrench_;

  std::string output_directory_;
  std::string output_file_;
  std::string output_path_;
  std::string joint_state_topic_;
  std::string robot_pose_topic_;
  std::string haptic_wrench_topic_;
  std::string desired_rcm_topic_;
  std::string actual_rcm_topic_;
  std::vector<std::string> joint_names_;
  std::ofstream csv_;
  std::size_t flush_every_rows_{100};
  std::size_t rows_since_flush_{0};
  std::chrono::steady_clock::time_point steady_start_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr haptic_wrench_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr desired_rcm_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr actual_rcm_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TeleopCsvLogger>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("teleop_csv_logger"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
