#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class PosCmdTfNode : public rclcpp::Node
{
public:
  PosCmdTfNode()
  : Node("pos_cmd_tf_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/planning/pos_cmd_raw");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/planning/pos_cmd");
    input_frame_ = this->declare_parameter<std::string>("input_frame", "camera_init");
    output_frame_ = this->declare_parameter<std::string>("output_frame", "world");
    use_incoming_frame_id_ = this->declare_parameter<bool>("use_incoming_frame_id", false);
    tf_timeout_sec_ = this->declare_parameter<double>("tf_timeout_sec", 0.1);

    sub_ = this->create_subscription<quadrotor_msgs::msg::PositionCommand>(
      input_topic_, 50,
      std::bind(&PosCmdTfNode::cmdCallback, this, std::placeholders::_1));

    pub_ = this->create_publisher<quadrotor_msgs::msg::PositionCommand>(output_topic_, 50);

    RCLCPP_WARN(this->get_logger(),
      "[pos_cmd_tf_node] ready. input_topic=%s, output_topic=%s, input_frame=%s, output_frame=%s",
      input_topic_.c_str(), output_topic_.c_str(), input_frame_.c_str(), output_frame_.c_str());
  }

private:
  static double normalizeAngle(double yaw)
  {
    while (yaw > M_PI) yaw -= 2.0 * M_PI;
    while (yaw < -M_PI) yaw += 2.0 * M_PI;
    return yaw;
  }

  void cmdCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
  {
    std::string source_frame = input_frame_;
    if (use_incoming_frame_id_ && !msg->header.frame_id.empty())
    {
      source_frame = msg->header.frame_id;
    }

    // 如果本来就是目标系，直接改 frame_id 后发出去
    if (source_frame == output_frame_)
    {
      auto out = *msg;
      out.header.frame_id = output_frame_;
      pub_->publish(out);
      return;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    try
    {
      tf_msg = tf_buffer_.lookupTransform(
        output_frame_, source_frame, tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_sec_));
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "[pos_cmd_tf_node] TF lookup failed: %s -> %s, reason: %s",
        source_frame.c_str(), output_frame_.c_str(), ex.what());
      return;
    }

    tf2::Quaternion q;
    tf2::fromMsg(tf_msg.transform.rotation, q);
    tf2::Matrix3x3 R(q);
    tf2::Vector3 t(
      tf_msg.transform.translation.x,
      tf_msg.transform.translation.y,
      tf_msg.transform.translation.z);

    tf2::Vector3 p_in(msg->position.x, msg->position.y, msg->position.z);
    tf2::Vector3 v_in(msg->velocity.x, msg->velocity.y, msg->velocity.z);
    tf2::Vector3 a_in(msg->acceleration.x, msg->acceleration.y, msg->acceleration.z);

    tf2::Vector3 p_out = R * p_in + t;
    tf2::Vector3 v_out = R * v_in;
    tf2::Vector3 a_out = R * a_in;

    // yaw 处理：把当前朝向在 source_frame 下表示为单位方向向量，转到 output_frame 后再 atan2
    tf2::Vector3 heading_in(std::cos(msg->yaw), std::sin(msg->yaw), 0.0);
    tf2::Vector3 heading_out = R * heading_in;
    double yaw_out = std::atan2(heading_out.y(), heading_out.x());
    yaw_out = normalizeAngle(yaw_out);

    auto out = *msg;
    out.header.frame_id = output_frame_;

    out.position.x = p_out.x();
    out.position.y = p_out.y();
    out.position.z = p_out.z();

    out.velocity.x = v_out.x();
    out.velocity.y = v_out.y();
    out.velocity.z = v_out.z();

    out.acceleration.x = a_out.x();
    out.acceleration.y = a_out.y();
    out.acceleration.z = a_out.z();

    out.yaw = yaw_out;

    // 对于纯静态刚体坐标变换，yaw_dot 通常可直接保留
    // 若后续发现与你的飞控语义不一致，再单独处理
    out.yaw_dot = msg->yaw_dot;

    pub_->publish(out);
  }

private:
  std::string input_topic_;
  std::string output_topic_;
  std::string input_frame_;
  std::string output_frame_;
  bool use_incoming_frame_id_;
  double tf_timeout_sec_;

  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr sub_;
  rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PosCmdTfNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}