// recognition_frame：ChArUco 识别节点实现。
// 目前完成参数声明与输入/输出话题连接；检测、PnP 解算和绘制逻辑待补全（见 onImage 的 TODO）。
#include "recognition_frame/recognition_node.hpp"

#include <memory>
#include <string>

namespace recognition_frame
{
RecognitionNode::RecognitionNode(const rclcpp::NodeOptions & options)
: Node("recognition_frame", options)
{
  // 板参数（与 config/recognition.yaml、仓库根 config/board.yaml 保持一致）
  publish_debug_image_ = declare_parameter<bool>("publish_debug_image", true);
  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "camera_frame");
  dictionary_name_ = declare_parameter<std::string>("dictionary", "DICT_4X4_50");
  squares_x_ = declare_parameter<int>("squares_x", 6);
  squares_y_ = declare_parameter<int>("squares_y", 6);
  square_length_m_ = declare_parameter<double>("square_length_m", 0.15);
  marker_length_m_ = declare_parameter<double>("marker_length_m", 0.12);
  min_charuco_corners_ = declare_parameter<int>("min_charuco_corners", 6);
  legacy_pattern_ = declare_parameter<bool>("legacy_pattern", true);
  max_reproj_error_px_ = declare_parameter<double>("max_reproj_error_px", 2.0);
  input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 1.0);

  // 输出：位姿用 reliable；调试图高频，用 SensorDataQoS（best effort）
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/recognition/board_pose", 10);
  debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
    "/recognition/debug_image", rclcpp::SensorDataQoS());

  // 输入：与 camera_frame 的发布端一致，都用 SensorDataQoS
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/front/camera_info", rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { info_ = msg; });
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "/camera/front/capture", rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });

  RCLCPP_INFO(get_logger(),
    "recognition_frame 已启动：board %dx%d, square=%.3f m, marker=%.3f m, "
    "dictionary=%s, max_reproj=%.2f px, timeout=%.2f s, debug=%s",
    squares_x_, squares_y_, square_length_m_, marker_length_m_,
    dictionary_name_.c_str(), max_reproj_error_px_, input_timeout_sec_,
    publish_debug_image_ ? "true" : "false");
}

void RecognitionNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  // TODO: 检测 ChArUco 板 -> PnP 解算位姿 -> 发布 board_pose / debug_image
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    "收到图像 %ux%u encoding=%s（识别逻辑待实现）",
    msg->width, msg->height, msg->encoding.c_str());
}
}  // namespace recognition_frame
