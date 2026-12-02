#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
constexpr double kHingeJointLimit = 0.55;
constexpr char kToolTipFrame[] = "biorob_tool_tip";

double normalize_angle(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

std::optional<double> hinge_angle_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || norm < 1.0e-9) {
    return std::nullopt;
  }
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  // The URDF hinge axis is local +Y.  A single revolute joint cannot reproduce
  // a full 3-DoF stylus rotation, so use the haptic pitch (its +Y component).
  const double sin_pitch = 2.0 * (w * y - z * x);
  return std::asin(std::clamp(sin_pitch, -1.0, 1.0));
}
}  // namespace

class SimGrasperVisualizer : public rclcpp::Node
{
public:
  SimGrasperVisualizer()
  : Node("sim_grasper_visualizer")
  {
    declare_parameter("tool_state_topic", "/phantom_panda_teleop_node/custom_tool_closed");
    declare_parameter(
      "filtered_haptic_pose_topic", "/phantom_panda_teleop_node/filtered_haptic_pose");
    declare_parameter("joint_state_topic", "/joint_states");
    declare_parameter("marker_topic", "~/markers");

    const auto state_topic = get_parameter("tool_state_topic").as_string();
    const auto pose_topic = get_parameter("filtered_haptic_pose_topic").as_string();
    const auto joint_state_topic = get_parameter("joint_state_topic").as_string();
    const auto marker_topic = get_parameter("marker_topic").as_string();

    const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
    state_subscription_ = create_subscription<std_msgs::msg::Bool>(
      state_topic, state_qos,
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        closed_ = message->data;
        publish();
      });
    pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_topic, rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr message) {
        pose_callback(*message);
      });
    joint_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
      joint_state_topic, rclcpp::QoS(10));
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      marker_topic, state_qos);

    publish_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this]() {publish();});
    publish();
    RCLCPP_INFO(
      get_logger(), "Simulated hinged grasper attached to %s; tool state topic: %s.",
      kToolTipFrame, state_topic.c_str());
    RCLCPP_INFO(
      get_logger(), "Stylus pitch input: %s (clutch-relative hinge, limit +/-31.5 deg).",
      pose_topic.c_str());
  }

private:
  void pose_callback(const geometry_msgs::msg::PoseStamped & message)
  {
    const auto stylus_hinge_angle = hinge_angle_from_quaternion(message.pose.orientation);
    if (!stylus_hinge_angle.has_value()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Ignoring grasper hinge update with invalid quaternion.");
      return;
    }

    const auto received_at = std::chrono::steady_clock::now();
    const bool new_clutch_session = !last_pose_received_at_.has_value() ||
      received_at - *last_pose_received_at_ > std::chrono::milliseconds(100);
    last_pose_received_at_ = received_at;
    if (new_clutch_session || !reference_stylus_hinge_angle_.has_value()) {
      reference_stylus_hinge_angle_ = *stylus_hinge_angle;
      reference_grasper_hinge_angle_ = grasper_hinge_angle_;
      return;
    }

    const double stylus_hinge_delta = normalize_angle(
      *stylus_hinge_angle - *reference_stylus_hinge_angle_);
    grasper_hinge_angle_ = std::clamp(
      reference_grasper_hinge_angle_ + stylus_hinge_delta,
      -kHingeJointLimit, kHingeJointLimit);
  }

  void publish()
  {
    const auto stamp = now();
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name = {"biorob_grasper_hinge_joint"};
    joints.position = {grasper_hinge_angle_};
    joint_state_publisher_->publish(joints);

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker hinge;
    hinge.header.frame_id = kToolTipFrame;
    // This is an RViz-only state indicator.  A zero timestamp asks RViz for
    // the latest available tool-tip transform instead of an exact transform at
    // this node's wall-clock instant.  The arm/controller TF stream can lag a
    // just-published joint state by one cycle, which otherwise causes transient
    // "would require extrapolation" errors and flickering markers.
    hinge.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    hinge.ns = "simulated_grasper";
    hinge.id = 0;
    hinge.type = visualization_msgs::msg::Marker::SPHERE;
    hinge.action = visualization_msgs::msg::Marker::ADD;
    hinge.scale.x = 0.012;
    hinge.scale.y = 0.012;
    hinge.scale.z = 0.012;
    hinge.color.a = 1.0F;
    hinge.color.r = closed_ ? 0.95F : 0.10F;
    hinge.color.g = closed_ ? 0.15F : 0.85F;
    hinge.color.b = 0.10F;
    markers.markers.push_back(hinge);

    visualization_msgs::msg::Marker label;
    label.header = hinge.header;
    label.ns = hinge.ns;
    label.id = 1;
    label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    label.action = visualization_msgs::msg::Marker::ADD;
    label.pose.position.z = 0.070;
    label.scale.z = 0.018;
    label.color = hinge.color;
    label.text = "GRASPER HINGE: " + std::to_string(
      static_cast<int>(std::round(grasper_hinge_angle_ * 180.0 / M_PI))) +
      (closed_ ? " deg | GRIP: CLOSED" : " deg | GRIP: OPEN");
    markers.markers.push_back(label);
    marker_publisher_->publish(markers);
  }

  bool closed_{false};
  double grasper_hinge_angle_{0.0};
  double reference_grasper_hinge_angle_{0.0};
  std::optional<double> reference_stylus_hinge_angle_;
  std::optional<std::chrono::steady_clock::time_point> last_pose_received_at_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr state_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimGrasperVisualizer>());
  rclcpp::shutdown();
  return 0;
}
