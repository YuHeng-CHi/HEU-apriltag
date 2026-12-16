cmake_minimum_required(VERSION 3.16)
project(recognition_frame)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(interfaces REQUIRED)

# Ubuntu 22.04 / OpenCV 4.5.4：aruco 在 opencv_contrib，组件名是 aruco
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
# OpenCV 4.7+（aruco 已并入主仓 objdetect）把上面一行换成：
# find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d objdetect)

add_executable(recognition_node src/main.cpp src/recognition_node.cpp)
target_compile_features(recognition_node PRIVATE cxx_std_17)

ament_target_dependencies(recognition_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  interfaces
)

# include/ 放本项目头文件（例如 recognition_frame/recognition_node.hpp）；
# OpenCV 头文件目录单独加上。源文件里统一写 #include "recognition_frame/xxx.hpp"
target_include_directories(recognition_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)

# cv_bridge 只管 Image <-> Mat；solvePnP、aruco 等 OpenCV 符号必须自己链接
target_link_libraries(recognition_node ${OpenCV_LIBS})

install(TARGETS recognition_node DESTINATION lib/${PROJECT_NAME})
# 头文件按同样层级安装到 install/<pkg>/include/recognition_frame/
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 跳过版权和 cpplint 检查（按模板说明，添加版权声明后可删掉注释）
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
