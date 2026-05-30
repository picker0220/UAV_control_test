#include <memory>
#include <functional>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class GoalTransformNode : public rclcpp::Node
{
public:
  GoalTransformNode()
  : Node("tran_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal",
      10,
      std::bind(&GoalTransformNode::goalCallback, this, std::placeholders::_1));

    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/goal_in_camera_init",
      10);

    RCLCPP_INFO(this->get_logger(), "tran_node started.");
  }

private:
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    try
    {
      geometry_msgs::msg::PoseStamped goal_cam =
        tf_buffer_.transform(*msg, "camera_init", tf2::durationFromSec(0.2));

      goal_pub_->publish(goal_cam);

      RCLCPP_INFO(
        this->get_logger(),
        "Goal transformed from [%s] to [camera_init]: x=%.3f, y=%.3f, z=%.3f",
        msg->header.frame_id.c_str(),
        goal_cam.pose.position.x,
        goal_cam.pose.position.y,
        goal_cam.pose.position.z);
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_WARN(this->get_logger(), "Transform failed: %s", ex.what());
    }
  }

private:
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoalTransformNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}