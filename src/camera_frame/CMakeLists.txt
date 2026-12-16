cmake_minimum_required(VERSION 3.16)
project(camera_frame)

# camera_frame：按视频帧率发布 Image + CameraInfo 的 ROS 2 回放包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)

# 节点实现编译成共享库：既是 rclcpp 组件库，也被下面的可执行文件链接
add_library(camera_source SHARED src/source_node.cpp)
target_compile_features(camera_source PRIVATE cxx_std_20)
target_compile_options(camera_source PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(camera_source
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  camera_info_manager
  cv_bridge
)
target_include_directories(camera_source PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_source ${OpenCV_LIBS})
# 把 SourceNode 注册为组件，便于后续用组件容器加载
rclcpp_components_register_nodes(camera_source "camera_frame::SourceNode")

# 可执行入口：ros2 run camera_frame camera_source_node
add_executable(camera_source_node src/main.cpp)
target_compile_features(camera_source_node PRIVATE cxx_std_20)
ament_target_dependencies(camera_source_node rclcpp)
target_link_libraries(camera_source_node camera_source)

# 安装共享库、可执行文件和 launch 目录
install(TARGETS camera_source LIBRARY DESTINATION lib)
install(TARGETS camera_source_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
