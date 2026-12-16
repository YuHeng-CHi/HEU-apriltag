#include "recognition_frame/recognition_node.hpp"

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    // 创建识别节点并交给单线程执行器 spin
    rclcpp::spin(std::make_shared<recognition_frame::RecognitionNode>(rclcpp::NodeOptions{}));
  }
  catch (const std::exception & error)
  {
    // 初始化/运行异常：打印日志、关闭 ROS 并返回非 0
    RCLCPP_ERROR(rclcpp::get_logger("recognition_frame"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
