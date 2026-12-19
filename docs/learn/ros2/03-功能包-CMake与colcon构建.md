# ROS2 功能包、CMake 与 colcon：从零建一个能编译能运行的包（并逐行读懂 camera_frame）

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1.5 小时（读 50 分钟，动手建包 40 分钟） |
> | 难度 | ★★☆ |
> | 前置知识 | [ros2/02 节点、话题与执行器](./02-节点话题与执行器.md)：知道节点和话题是什么；会 C++ 类的声明与定义分离 |
> | 对应《动手学ROS2》 | 第 2 章 基础篇「使用 CMakeLists.txt 编译 ROS2 节点」；入门篇「ROS2 功能包与工作空间」「ROS2 构建工具之 Colcon」 |
> | 学完你能做到 | ① 从零写出一个 colcon build 一次通过的 C++ 功能包；② 逐行解释 camera_frame 的 package.xml 与 37 行 CMakeLists.txt；③ 会用 colcon 的参数处理「全部编译 / 只编一个包 / 清空重来」三类场景 |

## 1. 是什么

一句话定义：**功能包（package）是 ROS2 里最小的软件单元**——一个带 package.xml 的文件夹；**工作空间（workspace）是装着一堆功能包的工地**——有 src/，编译产物落到 build/、install/、log/；**colcon 是这个工地的总包工头**——按依赖顺序把每个包「配置、编译、安装」一遍。

打个比方：

- 工作空间 = 一个工地；
- 功能包 = 工地上的一间车间，package.xml 是车间的营业执照加进料清单（我是谁、我要什么料），CMakeLists.txt 是施工图纸（这间车间怎么盖）；
- CMake = 照着图纸生成施工步骤的人；
- GCC（g++）= 真正砌砖的工人；
- colcon = 总包工头：决定先盖哪间、后盖哪间，哪间出事了要不要停工。

### 1.1 工作空间里到底有什么

colcon build 之后，你的目录会长成这样：

```text
heu_vision_ws/
├── src/                                  # 唯一需要你手写的目录
│   ├── camera_frame/                     # 官方回放节点
│   └── interfaces/                       # 自定义消息包
├── build/                                # CMake 的中间产物（缓存、.o 文件）
│   └── camera_frame/                     # 每个包一个子目录，可整个删掉
├── install/                              # 编译「装好」的结果，source 的就是它
│   ├── camera_frame/
│   │   ├── lib/libcamera_source.so       # 组件共享库
│   │   ├── lib/camera_frame/camera_source_node   # 可执行文件
│   │   └── share/camera_frame/launch/source.launch.py
│   ├── interfaces/
│   ├── setup.bash
│   └── local_setup.bash
└── log/                                  # 每次构建的日志
    └── latest_build/                     # 上一次构建的完整输出
```

三个自动生成的目录，请记住它们的性格：

- build/：可以随便删，删了只是下次编译慢；
- install/：运行时真正用到的东西，source install/setup.bash 就是告诉系统「来这里找包」；
- log/：排错时最有用，cat log/latest_build/camera_frame/stderr.log 能看到完整报错。

> ⚠️ **注意**：build/、install/、log/ 都属于「生成物」，不要提交到 git。仓库根目录的 .gitignore 已经把这三个目录忽略了，写代码时只在 src/ 里动手。

### 1.2 为什么每次都要 source

新手最常见的困惑是：「编译成功了，为什么 ros2 run 说找不到包？」

因为 ros2 不是靠当前目录找包，而是靠一组**环境变量**：

```bash
source /opt/ros/humble/setup.bash   # 第 1 层：underlay（底层环境）
colcon build                        # 编译
source install/setup.bash           # 第 2 层：overlay（本工作空间）
```

- **underlay（底层）**：/opt/ros/humble 这个系统级安装。执行它的 setup.bash 后，AMENT_PREFIX_PATH、PATH、LD_LIBRARY_PATH 里会分别加上 /opt/ros/humble 及其 bin 目录和库路径。
- **overlay（覆盖层）**：你自己工作空间的 install/。执行 install/setup.bash 后，AMENT_PREFIX_PATH 最前面插入 install/，于是 ros2 run 先在你的工作空间里找包，找不到再去 underlay 找。

这就是「叠加」：后 source 的压在前面，多个工作空间可以叠成一条链。环境变量只对**当前终端**有效——新开一个终端，这些变量全没了，所以要重新 source。**忘了 source 是本章八成报错的根因。**

setup.bash 和 local_setup.bash 的区别：前者会先 source 它的父环境（也就是 underlay）再叠加自己，后者只叠加自己。新手**永远用 setup.bash**。

### 1.3 一个 C++ 功能包最少需要什么

```text
camera_frame/
├── package.xml          # 必须有：包的身份与依赖
├── CMakeLists.txt       # 必须有：怎么编译
├── src/                 # 源码
│   ├── source_node.cpp
│   ├── source_node.hpp
│   └── main.cpp
├── launch/              # launch 文件（要装进 share/）
│   └── source.launch.py
└── include/             # 公共头文件（本包没有，头文件直接放 src/ 了）
```

ROS2 有两种构建类型，选错了怎么都编不过：

| 构建类型 | 构建工具 | 适用 | 标志文件 |
| --- | --- | --- | --- |
| ament_cmake | CMake + g++ | C++ 包（本项目全部） | CMakeLists.txt + package.xml 里的 build_type |
| ament_python | setuptools | 纯 Python 包 | setup.py + package.xml 里的 build_type |

package.xml 里的 build_type 必须和实际一致，否则 colcon 会用错方式构建，报 Failed to find build type。

### 1.4 colcon 不是编译器

这句话要刻在脑子里：**colcon 自己一行 C++ 都不编译**。它做的事是：

```text
colcon build
  ├── 1. 扫描 src/，找到所有 package.xml，建一张依赖图
  ├── 2. 按依赖拓扑排序（interfaces 一定在 my_recognition 前面）
  ├── 3. 对每个包执行：cmake 配置 → make/ninja 编译 → cmake --install 安装
  │        ↑ 这一步才是 CMake 和 g++ 在工作
  └── 4. 生成 install/setup.bash，把所有包的路径拼进环境变量
```

真正的编译命令行可以在 log/latest_build/camera_frame/command.log 里看到，你会看到 cmake 和 g++ 的原始调用——这就是「colcon 只是编排者」最直接的证据。

## 2. 为什么（原理）

### 2.1 package.xml：依赖声明书

CMake 只能看见「已经在环境里的包」，它不知道你要不要 cv_bridge。package.xml 的作用就是把「构建这个包需要什么、运行这个包需要什么」写清楚，让 colcon、rosdep、ament 有据可查。

逐行读 camera_frame/package.xml（真实文件）：

```xml
<?xml version="1.0"?>
<package format="3">
  <name>camera_frame</name>
  <version>1.0.0</version>
  <description>Video replay for the AprilTag assignment.</description>
  <maintainer email="vision@example.com">Vision training</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>rclcpp_components</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>camera_info_manager</depend>
  <depend>cv_bridge</depend>
  <depend>libopencv-dev</depend>
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

| 行 | 内容 | 讲解 |
| --- | --- | --- |
| 1 | XML 声明 | 固定写法，告诉解析器这是 XML 1.0 |
| 2 | package format=3 | ROS2 用 format 3（REP 149）；漏掉 format 属性部分工具会报警告甚至报错 |
| 3 | name | **必须与 CMakeLists.txt 的 project() 完全一致**（含大小写），否则 install 目录名、ros2 run 的包名全对不上 |
| 4 | version | 语义化版本，自己写；0.0.0 也能过 |
| 5 | description | 一句话说明；空的会触发 linter 警告 |
| 6 | maintainer | 必填，带邮箱；这是包的负责人 |
| 7 | license | 必填；仓库用 Apache-2.0 |
| 8 | buildtool_depend | **构建工具**依赖，通常只有 ament_cmake 一行；一个包只能有一个 buildtool |
| 9–15 | depend | depend 等于 build_depend 加 exec_depend 加 build_export_depend，**一个顶三个**，是官方推荐写法。C++ 包几乎全用它 |
| 16–17 | exec_depend | 只在**运行**时需要：launch、launch_ros 提供 ros2 launch 背后的 Python 模块和 Node action。编译时完全用不到，但运行时缺了会 ModuleNotFoundError |
| 18–20 | export | 里的 build_type 告诉 colcon 用哪种构建方式；写错就等 colcon 报 Unknown build type |

这里有个新手一定疑惑的点：**package.xml 里的名字和 find_package() 的名字并不总一样**。

| package.xml / rosdep 里的名字 | CMakeLists.txt 里的名字 | 说明 |
| --- | --- | --- |
| rclcpp | find_package(rclcpp REQUIRED) | 同名，绝大多数 ROS2 包如此 |
| sensor_msgs | find_package(sensor_msgs REQUIRED) | 同上 |
| libopencv-dev | find_package(OpenCV REQUIRED ...) | **不同名！** libopencv-dev 是 Ubuntu 的 apt 与 rosdep 包名，OpenCV 才是 CMake 的包名 |
| camera_info_manager | find_package(camera_info_manager REQUIRED) | ament 包，同名 |

> ⚠️ **注意**：漏写 exec_depend 是「编译全绿、一运行就炸」的经典原因。launch 与 launch_ros 就是最典型的例子：colcon build 不会因为缺它们报错，但 ros2 launch camera_frame source.launch.py 会在 Python 层找不到模块。

### 2.2 CMakeLists.txt：六个固定动作

一份 ROS2 的 CMakeLists.txt 不管多复杂，骨架都是六件事：

1. **cmake_minimum_required(VERSION 3.16)**：要求 CMake 至少 3.16（Ubuntu 22.04 自带 3.22，满足）。报错 CMake 3.16 or higher is required 就是版本太老。
2. **project(包名)**：定义工程名，后面 ${PROJECT_NAME} 就是它。名字必须与 package.xml 的 name 一致。
3. **find_package(...)**：找出依赖的 CMake 配置文件（rclcppConfig.cmake 之类）。找不到等于环境没 source 或依赖没装。
4. **add_executable / add_library**：定义要编译的目标。
5. **install(...)**：规定编译产物装到 install/ 的哪个位置。**这一条决定 ros2 run 与 ros2 launch 能不能找到你。**
6. **ament_package()**：必须是最后一行。它负责生成安装空间里的 package.xml、ament 资源索引、导出给下游用的 CMake 配置。

其中 ament_target_dependencies 是 ROS2 特有的宏，它一次做三件事：

- 把依赖包导出的**头文件目录**加进 include path（不然 #include <rclcpp/rclcpp.hpp> 找不到）；
- 把依赖包导出的**库**加进链接列表（不然链接时 undefined reference）；
- 把依赖包导出的**编译定义**传给目标，并传递依赖的依赖（你只写了 sensor_msgs，它背后依赖的 builtin_interfaces 也会被带进来）。

> 🔀 **版本差异**：find_package(OpenCV) 的写法在 OpenCV 4.5.4 与 4.7+/4.10 上不一样，因为 **aruco 模块搬家了**。OpenCV 4.5.4（Ubuntu 22.04 加 libopencv-contrib-dev）的 aruco 在 contrib 里，是独立组件：

```cmake
# OpenCV 4.5.4：aruco 在 opencv_contrib，组件名 aruco
find_package(OpenCV REQUIRED COMPONENTS core imgproc objdetect aruco)
target_include_directories(my_recognition PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(my_recognition ${OpenCV_LIBS})
```

OpenCV 4.7+ / 4.10（含你机器上的 4.10.0）把 aruco 并入了主仓 objdetect，**没有 aruco 这个组件名**，写 COMPONENTS aruco 会直接找不到：

```cmake
# OpenCV 4.7+ / 4.10：aruco 已在 objdetect 模块内
find_package(OpenCV REQUIRED COMPONENTS core imgproc objdetect)
target_include_directories(my_recognition PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(my_recognition ${OpenCV_LIBS})
```

两种写法里的 ${OpenCV_INCLUDE_DIRS} 与 ${OpenCV_LIBS} 都由 OpenCVConfig.cmake 在 find_package 时设置，变量名以你本机的 OpenCVConfig.cmake 为准。

**为什么可执行文件装到 lib/${PROJECT_NAME} 而不是 bin？** 因为 ros2 run 找可执行文件的路径就是「install 前缀/lib/包名/」。装到 bin（CMake 默认的 RUNTIME 目录）虽然也能运行，但 ros2 run 找不到，只能写完整路径跑——ROS2 生态里没人这么干。

**为什么组件的共享库又装到 lib/？** 因为组件共享库要被 component_container 用 dlopen 按库名加载，ament 索引里记录的相对位置就是 lib/。装到 lib/${PROJECT_NAME} 反而会加载不到。这两条安装规则的区别，是 camera_frame 的 CMakeLists 里最值得记住的细节。

### 2.3 编译顺序与依赖图

colcon 扫描时读的是**每个包的 package.xml**，据此建依赖图：

```text
interfaces (msg 包)  ──▶  my_recognition (识别包)
                              │
camera_frame (回放节点) ──────┘（运行期依赖：话题对得上即可）
```

- interfaces 里定义 BoardObservation.msg，编译时会生成 C++ 头文件，my_recognition 必须等它编完才能 include；
- 这个顺序不用手动排，colcon 看 package.xml 的 depend 自动排；
- 回放节点与识别节点之间没有编译依赖（只通过话题通信），可以并行编译；想一条命令把识别包和它的消息依赖一起编，用 --packages-up-to。

### 2.4 环境变量是依赖查找的开关

find_package(rclcpp REQUIRED) 能找到 /opt/ros/humble 里的 rclcpp，是因为 source 过 underlay 后，CMAKE_PREFIX_PATH 与 AMENT_PREFIX_PATH 里有 /opt/ros/humble。**colcon build 继承了当前 shell 的环境变量**，所以你在哪个终端 source 了什么，就决定了这次编译能看见什么。

## 3. 怎么做（动手）

### 3.1 先确认你的环境（本机实测状态）

按计划，读完这篇你要能跑通编译。先花 30 秒检查：

```bash
echo "ROS_DISTRO=$ROS_DISTRO"          # 空 = 当前终端没 source
which colcon                           # 空 = colcon 没装
apt-cache policy libopencv-dev | head -3
```

你机器上（WSL2 + Ubuntu 26.04 + 已装 ROS2 Lyrical）的真实状态是：

```text
WSL 发行版          : Ubuntu 26.04 (resolute)
已装 ROS2           : Lyrical（/opt/ros/lyrical），默认未 source
colcon              : 未安装
camera_info_manager : 缺失 → camera_frame 直接构建会失败
OpenCV              : 4.10.0（aruco 已在主仓 objdetect 内）
```

两条路线（详见 [ros2/01 环境搭建](./01-环境搭建-WSL2与ROS2Humble.md)）：

**方案 A（推荐，与任务书一致）**：新装 Ubuntu 22.04 加 ROS2 Humble（Humble 的完整安装步骤见 [ros2/01](./01-环境搭建-WSL2与ROS2Humble.md)）：

```bash
# 这一行在 Windows 的 PowerShell 里执行，装完从开始菜单进入 Ubuntu-22.04：
wsl --install -d Ubuntu-22.04

# 回到 Ubuntu 22.04 的终端，装 ROS2 的依赖：
sudo apt update
sudo apt install -y ros-humble-cv-bridge ros-humble-camera-info-manager \
  libopencv-dev libopencv-contrib-dev python3-colcon-common-extensions
```

**方案 B（用现有环境，最快）**：Ubuntu 26.04 加 Lyrical：

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions
apt-cache search camera-info        # 先查实际包名，例如 ros-lyrical-camera-info-manager
source /opt/ros/lyrical/setup.bash  # 每个新终端都要 source
```

装不上 camera_info_manager 也没关系：回放节点暂时编不过时，先按本文的 hello_pkg 练习把「建包、编译、运行」这条链走通，标定解析可以按 [ros2/01](./01-环境搭建-WSL2与ROS2Humble.md) 的方案 B 处理。

### 3.2 从零建一个 hello_pkg

```bash
mkdir -p ~/ros2_ws/src/hello_pkg/src
cd ~/ros2_ws/src/hello_pkg
```

> 🎯 **本项目落点**：这里单独建一个「练手工作空间」，是为了不把练习包混进作业仓库。作业仓库本身就是工作空间（根目录下直接有 src/），两者构建命令完全一样。

package.xml：

```xml
<?xml version="1.0"?>
<package format="3">
  <name>hello_pkg</name>
  <version>0.0.1</version>
  <description>Minimal ROS2 C++ package for the HEU-apriltag tutorial.</description>
  <maintainer email="you@example.com">Your Name</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

CMakeLists.txt：

```cmake
cmake_minimum_required(VERSION 3.16)
project(hello_pkg)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(hello_node src/hello_node.cpp)
target_compile_features(hello_node PRIVATE cxx_std_17)
ament_target_dependencies(hello_node rclcpp)

install(TARGETS hello_node DESTINATION lib/${PROJECT_NAME})

ament_package()
```

src/hello_node.cpp：

```cpp
#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hello_node");
  RCLCPP_INFO(node->get_logger(), "Hello, HEU-apriltag! 这是我自己的第一个包。");
  rclcpp::shutdown();
  return 0;
}
```

编译、source、运行：

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select hello_pkg
source install/setup.bash
ros2 run hello_pkg hello_node
```

预期输出（大致如下）：

```text
[INFO] [1759xxxxxx.xxxxxx] [hello_node]: Hello, HEU-apriltag! 这是我自己的第一个包。
```

看到这一行，说明「包结构、CMake、colcon、install、环境变量、ros2 run」整条链已经通了。**以后写识别节点，只是把 add_executable 里的源文件换成你的 my_recognition。**

### 3.3 colcon 命令全套（背这张表就够）

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash

# 1. 编译全部包（最常用）
colcon build

# 2. 只编译一个包：它依赖的包必须已经编译并 source 过
colcon build --packages-select hello_pkg

# 3. 编译某个包以及它依赖的所有包（消息包自动带上）
colcon build --packages-up-to my_recognition

# 4. 符号链接安装：Python / launch / yaml 改动不需要重新编译
#    （C++ 源文件改了仍然要重新编译）
colcon build --symlink-install

# 5. Release 构建：跑图像处理时性能更好
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# 6. 让每个包的构建输出直接打在终端上，而不是折叠成一行
colcon build --event-handlers console_direct+

# 7. 限制并行任务数（内存小的机器防 OOM）
colcon build --parallel-workers 2

# 8. 清理重来：删掉三个生成目录，比 colcon 的任何参数都干净
rm -rf build install log
```

几个命令的「边界」要清楚：

- --packages-select 不会编依赖：interfaces 没编过时报找不到包，改用 --packages-up-to；
- --symlink-install 只对不需要编译的文件（launch、yaml、Python）有效，C++ 改一行仍要 colcon build；
- 没有官方的 colcon clean，rm -rf build install log 是标准做法，删之前确认自己在工作空间根目录。

### 3.4 逐行读 camera_frame 的 CMakeLists（37 行全讲到）

下面是仓库里 src/camera_frame/CMakeLists.txt 的原文（37 行，含空行）：

```cmake
cmake_minimum_required(VERSION 3.16)
project(camera_frame)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)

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
rclcpp_components_register_nodes(camera_source "camera_frame::SourceNode")

add_executable(camera_source_node src/main.cpp)
target_compile_features(camera_source_node PRIVATE cxx_std_20)
ament_target_dependencies(camera_source_node rclcpp)
target_link_libraries(camera_source_node camera_source)

install(TARGETS camera_source LIBRARY DESTINATION lib)
install(TARGETS camera_source_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
```

逐行对照（空行只作分段，见每组之间的说明）：

| 行号 | 原文 | 讲解 |
| --- | --- | --- |
| 1 | cmake_minimum_required(VERSION 3.16) | 最低 CMake 3.16；Ubuntu 22.04 的 CMake 3.22 满足 |
| 2 | project(camera_frame) | 工程名，${PROJECT_NAME} 从此为 camera_frame；必须与 package.xml 的 name 一致 |
| 3 | 空行 | 分段：版本与工程名之后是依赖查找 |
| 4 | find_package(ament_cmake REQUIRED) | 引入 ament 的 CMake 宏（ament_target_dependencies、ament_package 等），没有它后面全都不认识 |
| 5 | find_package(rclcpp REQUIRED) | 找 rclcpp 的 CMake 配置，拿到头文件路径与 librclcpp.so |
| 6 | find_package(rclcpp_components REQUIRED) | 找 rclcpp_components 包：它提供组件机制（节点编成共享库、由容器加载）与注册宏 rclcpp_components_register_nodes |
| 7 | find_package(sensor_msgs REQUIRED) | Image 与 CameraInfo 的消息头文件 |
| 8 | find_package(std_msgs REQUIRED) | 代码里用到 std_msgs::msg::Header |
| 9 | find_package(camera_info_manager REQUIRED) | 读标定 YAML 的第三方 ament 包；**你机器上缺的就是它** |
| 10 | find_package(cv_bridge REQUIRED) | cv_bridge::CvImage，负责 cv::Mat 到 ROS 图像消息的转换 |
| 11 | find_package(OpenCV ... core imgproc videoio) | 第三方库，CMake 包名是 OpenCV；COMPONENTS 只查用到的模块：core 管矩阵、imgproc 管 cvtColor、videoio 管 VideoCapture |
| 12 | 空行 | 分段：依赖找完，开始定义编译目标 |
| 13 | add_library(camera_source SHARED src/source_node.cpp) | 把节点类编成**共享库**（不是可执行文件）。SHARED 必须写：组件容器要 dlopen 它；主程序也会链接它 |
| 14 | target_compile_features(... cxx_std_20) | 只对这个目标生效，要求 C++20。源码用了 std::filesystem（C++17 起），显式声明避免不同 GCC 默认标准不一致 |
| 15 | target_compile_options(... -Wall -Wextra -Wpedantic) | 打开编译警告。PRIVATE 表示只影响本目标，不传染给链接它的目标 |
| 16–23 | ament_target_dependencies(camera_source ...) | 一次做三件事：头文件目录、链接库、编译定义与传递依赖。**注意没有 OpenCV**——它不是 ament 包，不能用这个宏 |
| 24 | target_include_directories(... OpenCV_INCLUDE_DIRS) | 手动补 OpenCV 头文件路径，变量由第 11 行的 find_package 设置 |
| 25 | target_link_libraries(camera_source OpenCV_LIBS) | 手动链接 OpenCV 的 .so；OpenCV_LIBS 已包含 core、imgproc、videoio 三个库 |
| 26 | rclcpp_components_register_nodes(...) | 把「库 camera_source 里有组件 camera_frame::SourceNode」登记到 ament 索引；配合源码里的注册宏，ros2 component types 才能列出来 |
| 27 | 空行 | 分段：共享库定义完，开始定义可执行文件 |
| 28 | add_executable(camera_source_node src/main.cpp) | 独立可执行入口，让 ros2 run camera_frame camera_source_node 能直接跑 |
| 29 | target_compile_features(... cxx_std_20) | 同上，C++20 |
| 30 | ament_target_dependencies(camera_source_node rclcpp) | main.cpp 只用到 rclcpp 的 init、spin、shutdown、get_logger |
| 31 | target_link_libraries(camera_source_node camera_source) | **关键一行**：可执行文件链接第 13 行的共享库，才能调用 make_source_node。共享库自己链接的 OpenCV 等依赖会随之传递过来 |
| 32 | 空行 | 分段：目标定义完，写安装规则 |
| 33 | install(TARGETS camera_source LIBRARY DESTINATION lib) | 共享库装到 install/camera_frame/lib/（Linux 下共享库属于 LIBRARY 类别）；组件按库名在 lib/ 下被加载 |
| 34 | install(TARGETS camera_source_node DESTINATION lib/${PROJECT_NAME}) | 可执行文件必须装到 lib/camera_frame/，ros2 run 只在这里找 |
| 35 | install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}) | launch 目录整体装到 share/camera_frame/launch/；ros2 launch camera_frame source.launch.py 靠它找到文件 |
| 36 | 空行 | 分段：安装规则之后收尾 |
| 37 | ament_package() | 必须最后一行：生成 share/camera_frame/package.xml、ament 索引、导出 CMake 配置给下游 |

两个容易混的细节：

- camera_source 是共享库、camera_source_node 是可执行文件，装的位置完全不同（lib/ 与 lib/camera_frame/）；
- install(TARGETS camera_source LIBRARY DESTINATION lib) 在 Linux 够用；Windows 原生编译时共享库属于 RUNTIME 类别，要改成 RUNTIME DESTINATION bin。

### 3.5 编译顺序实战：interfaces 必须在识别包之前

假设你自己写了识别包 my_recognition，它的 package.xml 里有：

```xml
<depend>rclcpp</depend>
<depend>sensor_msgs</depend>
<depend>interfaces</depend>
```

那么：

```bash
# 正确：一条命令把 my_recognition 和它依赖的 interfaces 一起按序编
colcon build --packages-up-to my_recognition

# 也可以：先编消息包，再编识别包
colcon build --packages-select interfaces
source install/setup.bash
colcon build --packages-select my_recognition
```

第二条命令中间为什么要 source？因为 interfaces 的 CMake 配置在 install/interfaces 里，不 source 的话第二次构建的 find_package(interfaces) 找不到它。**这就是「编译顺序加环境叠加」的真实坑。**

> ⚠️ **注意**：如果你在同一个终端里连续执行两条 colcon build 而不 source，第二条经常报 Could not find a package configuration file provided by "interfaces"。这不是 colcon 的 bug，是你没把新装好的包告诉当前 shell。

## 4. 本项目落点

> 🎯 **本项目落点**：作业仓库根目录就是工作空间（src/ 在根下），所以在**仓库根目录**执行 colcon build 就会同时编译 camera_frame 和 interfaces；你新增的识别包放进 src/my_recognition/ 后，同一条命令也会编它。

### 4.1 三条 colcon 命令（记住这三条就够用）

```bash
# ① 全部编译（在仓库根目录；第一次、以及改动了多个包时用）
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# ② 只编译识别包（日常改代码时用；前提是 interfaces 已经编过）
colcon build --packages-select my_recognition
source install/setup.bash

# ③ 编译彻底乱了：清空重来（比任何增量构建都可靠）
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 4.2 README 里三行 source 的顺序

仓库 README 的「编译与回放」写的是：

```bash
git switch -c develop
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

三行的意义：

1. source /opt/ros/humble/setup.bash：先摆好 **underlay**，否则 colcon build 里的 find_package(rclcpp) 直接失败，同时 ros2 命令进入 PATH；
2. colcon build：必须在 underlay 已就位的同一个 shell 里执行，因为 colcon 把当前环境变量传给每个包的 CMake；
3. source install/setup.bash：叠上 **overlay**，ros2 launch 与 ros2 run 才能找到刚编出来的包。

README 还提到依赖补齐：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

rosdep 读的就是每个 package.xml 里的 depend，把 libopencv-dev、cv_bridge 这类名字翻译成 apt install 命令——**这也是为什么 package.xml 的依赖一个都不能少**。

### 4.3 识别包的 CMakeLists 要复制哪几段

你的 my_recognition 至少要在 camera_frame 的基础上改三处：

```cmake
# 1) 找消息包与 OpenCV（4.5.4 与 4.10 的组件名不同，见上面的版本差异框）
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc objdetect)

# 2) 可执行文件 + 依赖
add_executable(my_recognition_node src/my_recognition_node.cpp)
target_compile_features(my_recognition_node PRIVATE cxx_std_17)
ament_target_dependencies(my_recognition_node
  rclcpp sensor_msgs geometry_msgs cv_bridge)
target_include_directories(my_recognition_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(my_recognition_node ${OpenCV_LIBS})

# 3) 安装可执行文件与 launch
install(TARGETS my_recognition_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
```

> ⚠️ **注意**：Ubuntu 22.04 上如果不装 libopencv-contrib-dev，include 的 aruco 头文件会直接报「没有那个文件」；4.10 上则要改成从 objdetect 里 include。这是环境问题，不是 CMake 写法问题，别在 CMakeLists.txt 里死磕。

---

## 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| Could not find a package configuration file provided by "rclcpp" with any of the following names: rclcppConfig.cmake, rclcpp-config.cmake | 当前终端没 source underlay（新开终端最常见），或 source 了错误发行版 | 先 source /opt/ros/humble/setup.bash（方案 B 是 /opt/ros/lyrical/setup.bash）再 colcon build；每个新终端都要 source 一次 |
| fatal error: rclcpp/rclcpp.hpp: No such file or directory | CMakeLists.txt 漏了 find_package 加 ament_target_dependencies，或 package.xml 漏 depend | 三处一起补：find_package 让 CMake 找到包，ament_target_dependencies 加头文件路径，package.xml 交给 rosdep 与 colcon 建依赖图 |
| Package not found: camera_frame（ros2 run 或 ros2 launch 报） | 没 source install/setup.bash；source 了另一个工作空间；包没装进 install/ | 重新 source install/setup.bash；ros2 pkg prefix camera_frame 确认能定位；ros2 pkg executables camera_frame 看可执行文件在不在 |
| [ERROR] [launch]: ... file 'source.launch.py' was not found | CMakeLists.txt 漏了 install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})，launch 文件只躺在 src/ 里 | 补安装规则并重新 colcon build；检查 install/camera_frame/share/camera_frame/launch/ 下有没有文件 |
| By not providing "FindOpenCV.cmake" ... Could NOT find OpenCV | 没装 OpenCV 开发包，或 COMPONENTS 组件名与 OpenCV 版本不匹配 | 装 libopencv-dev（4.5.4 还要 libopencv-contrib-dev）；按版本改 COMPONENTS：4.5.4 带 aruco，4.10 用 objdetect |
| colcon: command not found | 没装 colcon | sudo apt install python3-colcon-common-extensions；装完重开终端，或执行 hash -r |
| camera_info_manager/camera_info_manager.hpp: No such file or directory | Ubuntu 26.04 加 Lyrical 环境缺 camera_info_manager | apt-cache search camera-info 查实际包名后安装；装不上就走方案 A 装 Humble，别硬改回放节点 |
| colcon build 在 /mnt/d 下卡十几分钟 | WSL 跨 Windows 文件系统做大量小文件 I/O，比 Linux 原生盘慢一个数量级 | 把工作空间放到 WSL 的 Linux 盘（例如 ~/HEU-apriltag）再编译；git 照常推送 |
| 改了代码，ros2 run 行为没变 | 忘了重新 colcon build 加 source；或旧进程还开着 | 重新编译并 source，然后重启节点进程；记住 --symlink-install 对 C++ 无效 |

## 小结

1. **工作空间等于 src/ 加三个生成目录**：build/ 是中间产物（可删）、install/ 是运行时真正用的（要 source）、log/ 是排错日志。
2. **环境是叠出来的**：先 underlay（/opt/ros/humble）再 overlay（install/），后 source 的压在前面；新终端必须重新 source，这是多数「找不到包」的根因。
3. **功能包等于 package.xml 加 CMakeLists.txt 加源码**；C++ 包用 ament_cmake，Python 包用 ament_python，build_type 写错直接构建失败。
4. **package.xml 是依赖声明书**：depend 一个顶三个；exec_depend 漏了会「编译全绿、一运行就炸」，launch 与 launch_ros 是典型受害者。
5. **CMakeLists.txt 骨架六步**：cmake_minimum_required、project、find_package、add_executable 或 add_library、install、ament_package()（必须最后）。
6. **ament_target_dependencies 做三件事**：头文件路径、链接库、编译定义与传递依赖；非 ament 的 OpenCV 要手动 target_include_directories 加 target_link_libraries。
7. **安装位置决定能不能被找到**：可执行文件装 lib/${PROJECT_NAME}/（ros2 run 只认这里），组件共享库装 lib/，launch 装 share/${PROJECT_NAME}/。
8. **camera_frame 的 37 行 CMakeLists 就是标准答案**：add_library(SHARED)、组件注册、两条 install 规则、ament_package()，逐行读一遍胜过背十条语法。

## 练习

**练习 1（建包必做）**：按 3.2 节建 hello_pkg，编译并运行。
验收标准：ros2 run hello_pkg hello_node 在终端打印 Hello, HEU-apriltag! 这一行并以退出码 0 结束；ros2 pkg prefix hello_pkg 输出指向 ~/ros2_ws/install/hello_pkg；colcon list 里能看到 hello_pkg。

**练习 2（安装规则）**：给 hello_pkg 加一个 launch/hello.launch.py，内容启动 hello_node，并在 CMakeLists.txt 里加 install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})。
验收标准：ros2 launch hello_pkg hello.launch.py 能启动并打印同一句话；然后临时把 install(DIRECTORY ...) 那行注释掉、重新 colcon build，ros2 launch 变成「找不到文件」的报错——再改回来。亲手复现一次这个坑，比看十遍文章记得牢。

**练习 3（读真实工程）**：不要改动仓库，只读 src/camera_frame/CMakeLists.txt，回答三个问题：① camera_source 这个共享库被装到哪个目录？② camera_source_node 被装到哪个目录？③ 如果删掉 install(DIRECTORY launch ...)，ros2 launch camera_frame source.launch.py 会怎样？
验收标准：环境通、能编译 camera_frame 后执行 find install/camera_frame -name "camera_source*"，输出里同时有 lib/libcamera_source.so 与 lib/camera_frame/camera_source_node；find install/camera_frame -name "source.launch.py" 能找到 launch 文件；三个问题都能不看文章答出来。

---

**下一篇**：[04-rclcpp编程-发布订阅定时器参数.md](./04-rclcpp编程-发布订阅定时器参数.md) —— 包建好了，往里面写一个真正订阅图像、用定时器统计帧率的节点。
