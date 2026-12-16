#ifndef RECOGNITION_FRAME_RECOGNITION_NODE_HPP_
#define RECOGNITION_FRAME_RECOGNITION_NODE_HPP_

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace recognition_frame
{
// ChArUco 识别节点：订阅相机图像与内参，发布板位姿与调试图。
class RecognitionNode : public rclcpp::Node
{
public:
  explicit RecognitionNode(const rclcpp::NodeOptions & options);

private:
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

  bool publish_debug_image_ = true;
  std::string output_frame_id_;
  std::string dictionary_name_;
  int squares_x_ = 6;
  int squares_y_ = 6;
  double square_length_m_ = 0.15;
  double marker_length_m_ = 0.12;
  int min_charuco_corners_ = 6;
  bool legacy_pattern_ = true;
  double max_reproj_error_px_ = 2.0;
  double input_timeout_sec_ = 1.0;

  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};
}  // namespace recognition_frame

#endif  // RECOGNITION_FRAME_RECOGNITION_NODE_HPP_
