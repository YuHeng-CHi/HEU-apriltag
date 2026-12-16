cmake_minimum_required(VERSION 3.16)
project(interfaces)

# interfaces：自定义消息包，定义识别状态消息 BoardObservation.msg
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 根据 .msg 文件生成 C++/Python 消息代码；DEPENDENCIES 声明消息里用到的外部类型包
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoardObservation.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)

# 导出运行时依赖，使用该消息包的下游包才能正确链接生成的消息库
ament_export_dependencies(rosidl_default_runtime)
ament_package()
