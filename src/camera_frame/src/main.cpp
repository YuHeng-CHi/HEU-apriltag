// camera_frame 节点入口：创建视频回放节点并交给单线程执行器 spin。
#include "source_node.hpp"

#include <exception>

int main(int argc, char **argv){
  rclcpp::init(argc, argv);
  try{
    // make_source_node() 在构造时会打开视频、加载标定；失败会抛异常
    rclcpp::spin(camera_frame::make_source_node(rclcpp::NodeOptions{}));
  }
  catch (const std::exception &error){
    // 初始化或运行中的异常：打印日志、关闭 ROS 并返回非 0 退出码
    RCLCPP_ERROR(rclcpp::get_logger("camera_frame"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
