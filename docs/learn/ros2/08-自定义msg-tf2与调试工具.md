# 自定义消息、tf2 与调试工具链：让结果可被验证（ROS2 Humble / C++）

> **导读信息卡**
>
> - **预计学习时间**：1 小时
> - **难度**：★★☆
> - **前置知识**：[05-消息类型与QoS](./05-消息类型与QoS.md)、[07-launch文件与参数编排](./07-launch文件与参数编排.md)
> - **对应《动手学ROS2》**：通信接口（自定义 msg）与常用工具（rosbag、rqt、rviz）相关章节
> - **学完你能做到什么**：
>   1. 为识别节点定义并编译一个自定义状态消息，用 `ros2 interface show` 验证生成结果；
>   2. 说清 `PoseStamped` 与 TF 的区别，能用 `static_transform_publisher` 补一条从 `base_link` 到 `camera_frame` 的坐标系链；
>   3. 用 `ros2 topic`、`rqt_graph`、RViz、rosbag、Foxglove 分层定位「识别没结果」到底卡在哪一层。

## 1. 是什么

前几篇解决「数据怎么流动」：QoS 决定能不能收，`cv_bridge` 决定图像怎么变成 `cv::Mat`，launch 决定节点怎么起。但验收时学长要问：这张图检测到了什么？位姿算出来没有？没算出来，是没图、没 marker、角点不够，还是解算失败？现有消息类型回答不了。所以这一篇讲三件事：

1. **自定义消息**：给识别节点设计一条「状态话题」，把检测数量、位姿有效性、上次有效位姿距今多久一次说清。
2. **tf2**：ROS2 的坐标变换系统，回答「任意两个坐标系在任意时刻的相对关系」；而 `PoseStamped` 只回答「一个位姿在某个坐标系下长什么样」。
3. **调试工具链**：`ros2 topic` 系列命令、`rqt_graph`、RViz、rosbag、Foxglove，每一层用一个工具，看到该看到的东西。

### 1.1 现有消息类型不够用在哪

项目约定的输出是两条话题：`/recognition/board_pose`（`geometry_msgs/msg/PoseStamped`）与 `/recognition/debug_image`（`sensor_msgs/msg/Image`）。前者是「结果」，后者是「图」，它们缺的是**过程状态**：

- 本帧检测到几个 marker？角点够不够？——`PoseStamped` 只在成功时发布。
- 板子刚丢，上一次有效位姿是什么？丢了多少秒？——`PoseStamped` 不会告诉你。
- 输入是不是已经断了（相机没发图，而不是板子不在画面）？——决定该查相机还是查算法。

仓库里 `src/interfaces/msg/BoardObservation.msg` 就是为此准备的，8 个字段如下：

```text
# header.stamp: current image stamp; on input timeout use current ROS time.
# header.frame_id: camera_frame
std_msgs/Header header
# IDs detected in the current image; empty on timeout.
int32[] tag_ids
# True only if this image produced a valid pose. False on missing input.
bool pose_valid
# Whether a successful pose has ever been obtained.
bool has_last_pose
# True when no new image arrived within the configured input timeout.
bool input_stale
# Last successful pose and ORIGINAL image timestamp; never refresh when stale.
geometry_msgs/Pose last_pose
builtin_interfaces/Time last_pose_stamp
# Seconds since last_pose_stamp in the ROS time domain; -1 before first pose.
float64 pose_age_sec
```

| 字段 | 类型 | 含义 | 怎么填 |
| --- | --- | --- | --- |
| `header` | `std_msgs/Header` | 本条状态的时间与坐标系 | 图像正常时抄图像 `header`；输入超时时 `stamp` 用 `now()`、`frame_id` 仍写 `camera_frame` |
| `tag_ids` | `int32[]` | 本帧检出的 marker ID | 直接放 `detectMarkers` 得到的 `markerIds`；超时或没检出就填空数组 |
| `pose_valid` | `bool` | 本帧是否解算成功 | **只有本帧解算成功才 `true`**；没图、角点不够、PnP 失败都是 `false` |
| `has_last_pose` | `bool` | 是否曾经成功过 | 第一次成功之后一直为 `true`；区分「还没开始」和「刚刚丢了」 |
| `input_stale` | `bool` | 输入是否超时 | 超过 `input_timeout_sec`（如 1 秒）没收到新图就置 `true` |
| `last_pose` | `geometry_msgs/Pose` | 上一次成功位姿 | 保持上次成功值；`stale` 时**绝不刷新** |
| `last_pose_stamp` | `builtin_interfaces/Time` | 上一次成功位姿对应的**原始图像时间戳** | 不要用 `now()` 刷新，否则 `pose_age_sec` 永远等于 0 |
| `pose_age_sec` | `float64` | 距上次成功过了多少秒（ROS 时间域） | `(now - last_pose_stamp).seconds()`；还没有过成功位姿时为 `-1` |

> 🎯 **本项目落点**：README 要求「每帧发布识别状态，解算失败时将 `pose_valid` 设为 `false`」，这份 msg 就是现成载体。但主线验收仍是 `/recognition/board_pose` 与 `/recognition/debug_image`——**先把主线跑通，再用状态话题加分**。不要本末倒置：状态消息再漂亮，位姿算不对也过不了。

### 1.2 tf2 是什么

一句话：**tf2 是一棵会随时间变化的坐标系树**。树上的每个节点是一个坐标系名（`base_link`、`camera_frame`、`laser_frame`……），每条边是一个带时间戳的变换（平移 + 旋转）。有了这棵树，你就能问「在 t 时刻，`camera_frame` 相对 `base_link` 在哪、朝哪」。

而 `geometry_msgs/msg/PoseStamped` 是**单个位姿**：`header.frame_id` 说明它相对哪个坐标系，`pose` 说明位置与朝向。它不构成树，也不能做「任意两个坐标系互查」。两者关系可以记成：TF 是「地图」，`PoseStamped` 是「地图上的一个图钉」。

本项目任务只要求 `PoseStamped`（`frame_id = camera_frame`），**不需要整棵 TF 树**，原因下一节解释。

### 1.3 调试工具链是什么

调试工具链就是「把节点内部看不见的状态变成看得见的数据」。按数据形态分四类：**数值/状态**用 `ros2 topic echo`；**频率/健康度**用 `ros2 topic hz`、`ros2 topic info -v`；**图结构**用 `rqt_graph`、`ros2 node info`；**可视化与复现**用 RViz、Foxglove、rosbag。

## 2. 为什么（原理）

### 2.1 自定义 msg 的语法规则与生成原理

`.msg` 文件是纯文本，语法只有几条：

1. **字段 = 类型 + 名字**，一行一个，例如 `float64 pose_age_sec`。
2. **类型可以是内置类型**（`bool`、`int32`、`float64`、`string`、`time`、`duration`），也可以是**已定义消息**（`std_msgs/Header`、`geometry_msgs/Pose`、`builtin_interfaces/Time`）。
3. **变长数组**用 `类型[]`，定长数组用 `类型[N]`。
4. **常量**写成 `int32 FOO=1`，代码里是 `消息类型::FOO`。
5. **注释**用 `#` 开头，且会保留在 `ros2 interface show` 输出里，是给队友留文档的好习惯。

为什么定制消息要改三个地方？因为 ROS2 消息不是「运行时字典」，而是**编译期生成的强类型代码**：`rosidl` 读取 `.msg` 生成结构体与序列化代码，C++ 头文件路径是 包名/`msg`/`snake_case`.hpp，即：

```cpp
#include "interfaces/msg/board_observation.hpp"
```

注意是 `board_observation.hpp`，不是 `BoardObservation.hpp`。很多新手照着类名写头文件，编译直接报 `No such file or directory`。

生成这套代码需要三处配套，缺一不可：

1. **CMakeLists.txt**：`find_package(rosidl_default_generators REQUIRED)` 找生成器，`rosidl_generate_interfaces(包名 "msg/xxx.msg" DEPENDENCIES 依赖包)` 声明接口，`ament_export_dependencies(rosidl_default_runtime)` 导出运行时依赖。
2. **package.xml**：`<build_depend>rosidl_default_generators</build_depend>`、`<exec_depend>rosidl_default_runtime</exec_depend>`，并用 `<member_of_group>rosidl_interface_packages</member_of_group>` 登记为接口包。
3. **消息引用到的其他消息包**（`std_msgs`、`geometry_msgs`、`builtin_interfaces`）必须同时出现在 `DEPENDENCIES` 和 `package.xml` 的 `<depend>` 里，否则生成阶段找不到类型。

还有一条「看不见但很重要」的规则：**编译顺序**。`interfaces` 是接口包，识别包 `depend` 它，`colcon` 才会先编译 `interfaces`。如果 `package.xml` 漏了 `<depend>interfaces</depend>`，`colcon` 不保证顺序，可能先编译识别包，然后报「找不到头文件」——这就是「上次能编译、这次失败」的典型原因。

### 2.2 为什么本项目的位姿不需要 tf2

tf2 的典型用法：机器人上有 `base_link`、`camera_frame`、`laser_frame` 等坐标系，传感器相对车体的位置由 URDF 或标定给出，目标位姿可在坐标系间变换。

本项目的约定简单得多：**位姿的参考坐标系就是相机光学坐标系 `camera_frame`**，任务书也只要求这个。所以 `PoseStamped.header.frame_id` 填 `camera_frame`，RViz 里把 Fixed Frame 也设成 `camera_frame`——消息坐标系与固定坐标系相同，变换是单位阵，**不需要任何 TF**，位姿就能显示。

什么时候才需要补 TF？当你想把相机看到的东西画到**另一个坐标系**里时。最典型的是现场验收：Fixed Frame 设成 `base_link`，RViz 会去查 `base_link → camera_frame` 的变换；查不到就报 `Frame [camera_frame] does not exist`，位姿不显示。解决办法是补一条静态变换：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.10 --y 0.0 --z 0.30 --roll 0.0 --pitch 0.0 --yaw 0.0 \
  --frame-id base_link --child-frame-id camera_frame
```

这里 `--frame-id` 是父坐标系、`--child-frame-id` 是子坐标系，前面是子坐标系在父坐标系下的平移（米）与欧拉角（弧度）。注意这组 `roll/pitch/yaw` 全 0 只适合「调试显示」，它等价于把相机光学坐标系轴向当成车体坐标系轴向（X 前、Y 左、Z 上）。相机光学坐标系是 **X 右、Y 下、Z 前**，与车体坐标系差一个旋转；要画正确朝向可用 `--roll -1.5708 --yaw -1.5708`（等价四元数 `--qx -0.5 --qy 0.5 --qz -0.5 --qw 0.5`），再用 `tf2_echo` 验证。

### 2.3 为什么要「分层验证」

识别节点是 **收图 → 解码 → 检测 marker → 插值角点 → solvePnP → 画图发布** 的多级流水线，任何一级失败都可能表现为「终端没输出」。正确做法是每级都留可观测输出，逐级确认：

| 层级 | 检查什么 | 工具 | 失败特征 |
| --- | --- | --- | --- |
| 1 输入 | 图像话题有没有、频率对不对 | `ros2 topic hz /camera/front/capture` | 没有输出 / 频率远低于视频 FPS |
| 2 解码 | `cv_bridge` 能否转成 `cv::Mat`、尺寸是否 1440×1080 | 节点日志、`debug_image` 是否正常显示 | 抛异常 / 全黑 / 尺寸不对 |
| 3 检测 | 是否检出 marker、ID 是否 0–17（以 board 实际 ids 为准） | 调试图上的边框与 ID、日志数量 | 一块都没检出 / ID 对不上 |
| 4 角点 | ChArUco 角点数是否 ≥ 6 | 日志打印角点数、调试图标记 | 角点太少 / 位置错乱 |
| 5 解算 | `solvePnP` 是否成功、`tvec.z` 是否为正 | 日志打印 `rvec/tvec`、`ros2 topic echo` | 解算抛异常 / z 为负 |
| 6 合理性 | 位姿数值与卷尺量出的距离是否一致 | `ros2 topic echo --field pose.position`、RViz/Foxglove | z 明显偏大偏小 / 抖动剧烈 |

这张表是实战中最值钱的东西：遇到「没有位姿」，从上往下走一遍，5 分钟内能定位到层。

## 3. 怎么做（动手）

### 3.1 从零生成自定义消息

假设你直接使用仓库里的 `interfaces` 包（推荐），目录结构如下：

```text
src/interfaces/
├── CMakeLists.txt
├── package.xml
└── msg/
    └── BoardObservation.msg
```

`CMakeLists.txt` 的完整内容（与仓库一致）：

```cmake
cmake_minimum_required(VERSION 3.16)
project(interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoardObservation.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
```

`package.xml` 里与消息生成有关的关键段：

```xml
<buildtool_depend>ament_cmake</buildtool_depend>
<build_depend>rosidl_default_generators</build_depend>
<depend>std_msgs</depend>
<depend>geometry_msgs</depend>
<depend>builtin_interfaces</depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

编译并验证（接口包必须先编译、先 source 才能被 `ros2 interface show` 看到）：

```bash
cd ~/heu_ws
colcon build --packages-select interfaces
source install/setup.bash
ros2 interface show interfaces/msg/BoardObservation
```

输出大致如下（字段嵌套会展开，注释会保留；缩进以实际输出为准）：

```text
# header.stamp: current image stamp; on input timeout use current ROS time.
# header.frame_id: camera_frame
std_msgs/Header header
  builtin_interfaces/Time stamp
    int32 sec
    uint32 nanosec
  string frame_id
# IDs detected in the current image; empty on timeout.
int32[] tag_ids
# True only if this image produced a valid pose. False on missing input.
bool pose_valid
# Whether a successful pose has ever been obtained.
bool has_last_pose
# True when no new image arrived within the configured input timeout.
bool input_stale
# Last successful pose and ORIGINAL image timestamp; never refresh when stale.
geometry_msgs/Pose last_pose
  Point position
    float64 x
    float64 y
    float64 z
  Quaternion orientation
    float64 x 0
    float64 y 0
    float64 z 0
    float64 w 1
builtin_interfaces/Time last_pose_stamp
  int32 sec
  uint32 nanosec
# Seconds since last_pose_stamp in the ROS time domain; -1 before first pose.
float64 pose_age_sec
```

能打印出这些内容，说明「生成器三处配套」正确。接下来在 C++ 里用它：识别包的 `package.xml` 加 `<depend>interfaces</depend>`，`CMakeLists.txt` 加 `find_package(interfaces REQUIRED)` 并在 `ament_target_dependencies` 里加上 `interfaces`，然后写发布代码：

```cpp
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "interfaces/msg/board_observation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class ObservationPublisher
{
public:
  explicit ObservationPublisher(rclcpp::Node & node)
  {
    pub_ = node.create_publisher<interfaces::msg::BoardObservation>(
      "/recognition/board_observation", rclcpp::QoS(10));
  }

  void publish(
    const sensor_msgs::msg::Image & image, const std::vector<int> & tag_ids,
    bool pose_valid, bool input_stale,
    const geometry_msgs::msg::Pose & last_pose,
    const builtin_interfaces::msg::Time & last_pose_stamp, double pose_age_sec)
  {
    interfaces::msg::BoardObservation msg;
    msg.header = image.header;
    if (input_stale)
    {
      // 输入超时时没有新图像，用当前 ROS 时间表示“这条状态是现在发的”
      msg.header.stamp = rclcpp::Clock().now();
    }
    msg.header.frame_id = "camera_frame";
    msg.tag_ids = tag_ids;
    msg.pose_valid = pose_valid;
    msg.has_last_pose = pose_age_sec >= 0.0;
    msg.input_stale = input_stale;
    msg.last_pose = last_pose;
    msg.last_pose_stamp = last_pose_stamp;
    msg.pose_age_sec = pose_age_sec;
    pub_->publish(msg);
  }

private:
  rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr pub_;
};
```

> ⚠️ **注意**：`msg.header.stamp = rclcpp::Clock().now()` 用的是系统时钟（`RCL_SYSTEM_TIME`），只适合「超时补发状态」；正常帧一定要复制图像的 `header`，保证状态消息与位姿消息时间戳一致。如果节点开了 `use_sim_time`（回放 rosbag 时），要改用 `now()` 成员函数或 `rclcpp::Clock(RCL_ROS_TIME)`。

### 3.2 tf2 的三条命令与一个 RViz 设置

**补一条静态变换**：见 2.2 节的 `static_transform_publisher` 命令。启动后用 `ros2 run tf2_tools view_frames`（老版本可执行文件名可能是 `view_frames.py`，用 Tab 补全确认）生成坐标系树图（写出 `frames.pdf`，终端同时打印每个坐标系由谁发布、频率多少），再用 `tf2_echo` 检查数值：

```bash
# 等待 5 秒收集 TF 后生成 frames.pdf
ros2 run tf2_tools view_frames --wait-time 5.0

# 查看 base_link 到 camera_frame 的变换（source_frame target_frame 顺序）
ros2 run tf2_ros tf2_echo base_link camera_frame
```

**RViz 设置**：`rviz2` 里把 `Global Options → Fixed Frame` 设为 `camera_frame`（不需要 TF），或设为 `base_link`（需要静态 TF）；再 `Add` 两个 Display：`Image` 选调试图，`Pose` 选 `/recognition/board_pose`。

> 🔀 **版本差异**：`static_transform_publisher` 的参数形式在 ROS2 各发行版间变过：较新的发行版（如本机 Ubuntu 26.04 上的 ROS2 Lyrical）只接受 `--frame-id/--child-frame-id/--x/--y/--z/--roll/--pitch/--yaw` 这种 flag 写法，且 `--frame-id` 与 `--child-frame-id` **必填**；老教程里 `static_transform_publisher 0 0 0 0 0 0 base_link camera_frame` 的位置参数写法可能直接报错。统一用 flag 写法最稳，版本差异用 `ros2 run tf2_ros static_transform_publisher --help` 一行确认。

### 3.3 调试工具链实操

**第一层：话题有没有、频率对不对。**

```bash
ros2 topic list
ros2 topic hz /camera/front/capture --window 30
ros2 topic info /camera/front/capture -v
```

`ros2 topic hz` 打印平均接收频率，视频 30 FPS 时大致是 `average rate: 29.9`。没有输出先确认话题名（从 `ros2 topic list` 复制）；频率偏低看 `ros2 topic info -v` 的 QoS 是否兼容（best effort 发布 + reliable 订阅收不到）。

**第二层：消息内容对不对。**

```bash
ros2 topic echo /recognition/board_pose --once
ros2 topic echo /recognition/board_pose --field pose.position
ros2 topic echo /camera/front/camera_info --once --field k
```

`--field` 按点号取嵌套字段，`--once` 收到第一条就退出，适合脚本化检查。本机 CLI 版本没有 `--field` 时，去掉它看完整消息即可。

**第三层：图结构对不对。**

```bash
ros2 node list
ros2 node info /recognition
rqt_graph
```

`rqt_graph` 画出节点—话题有向图：如果 `/recognition` 没有连到 `/camera/front/capture`，说明订阅没建成功（话题名或 QoS）；如果 `/recognition` 孤立存在，说明它根本没收图。

**第四层：录包复现。**

```bash
# 录 10 秒，把相机与识别输出一起存下来
ros2 bag record -o demo_bag /camera/front/capture /camera/front/camera_info \
  /recognition/board_pose /recognition/debug_image

# 查看包信息
ros2 bag info demo_bag

# 回放，并用 --clock 发布 /clock 话题
ros2 bag play demo_bag --clock
```

注意两个易混选项：部分版本的 `ros2 bag record --use-sim-time` 是让**录制节点**使用仿真时间（以本机 `--help` 为准）；而回放时要让**订阅节点**用仿真时间，做的是两件事——播放端加 `--clock`，节点端加 `--ros-args -p use_sim_time:=true`（或在 launch 里给 `use_sim_time` 参数）。

**第五层：Foxglove 可视化（现场验收工具）。**

Foxglove 是浏览器/桌面的可视化工具，适合在没有 ROS 环境的 Windows 电脑上看数据。WSL 里先起一个桥：

```bash
# 方案一（推荐）：foxglove_bridge，原生支持 ROS2，默认端口 8765
sudo apt install ros-humble-foxglove-bridge
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765

# 方案二：rosbridge，走 JSON WebSocket，默认端口 9090
sudo apt install ros-humble-rosbridge-server
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

然后在 Foxglove 里 `Open connection`：方案一选 `Foxglove WebSocket`，地址 `ws://localhost:8765`；方案二选 `Rosbridge`，地址 `ws://localhost:9090`。连接成功后添加面板：

- `Image` 订阅 `/recognition/debug_image`，现场看有没有板、ID 对不对、STALE 有没有出现；
- `3D` 面板的 Pose 类型**直接支持 `geometry_msgs/msg/PoseStamped`**，Fixed frame 设为 `camera_frame` 即可显示位姿；
- `Raw Messages` 看 `/recognition/board_pose` 完整字段，`Plot` 把 `pose.position.z` 画成曲线；
- `Topic Graph` 看话题连通性。

现场没有网络也没关系：`ros2 bag record` 录下的 `.db3` 文件可以直接拖进 Foxglove 离线回放，不用起 ROS。

> ⚠️ **注意**：Foxglove 连不上时按顺序查三件事：桥进程起没起（终端有没有 `Listening on port 8765`）、端口对不对、WSL2 与 Windows 网络是否互通。WSL2 一般会把 `localhost` 转发到 Windows，不行就在 WSL 里 `hostname -I` 查 IP，Windows 端连 `ws://<WSL_IP>:8765`。

## 4. 本项目落点：从「能跑」到「能验收」

建议按这个顺序做：

1. **最小闭环**：稳定发布 `/recognition/board_pose`（`frame_id = camera_frame`、时间戳沿用图像）和 `/recognition/debug_image`（带 marker 边框、ID、XYZ 轴、板中心坐标与 STALE 秒数）。这是验收主线。
2. **状态层加分**：发布 `/recognition/board_observation`（`interfaces/msg/BoardObservation`），把「本帧几个 marker、角点够不够、丢板多久」说清楚，字段填法照 1.1 节的表，别刷新 `last_pose_stamp`。
3. **可视化验收**：现场用 Foxglove 看 `debug_image` 与 3D 位姿；需要「在车体坐标系里看」时，再用 `static_transform_publisher` 补 `base_link → camera_frame`。
4. **可复现材料**：用 rosbag 录一段「有板—丢板—重新捕获」的完整过程，写进报告，作为调试与验收证据。

时间戳是最容易错的细节：`PoseStamped.header.stamp` **必须沿用对应图像的时间戳**，不能用 `now()`；失败时**保留上一次有效位姿**并显示 `STALE` 与经过秒数。这样上位机或录包回放才能把「位姿」与「图像」按时间戳严格对齐。

环境提醒：方案 A（Ubuntu 22.04 + Humble + OpenCV 4.5.4）用 `ros-humble-*` 包名；方案 B（现有 Ubuntu 26.04 + Lyrical）先 `source /opt/ros/lyrical/setup.bash`，包名是 `ros-lyrical-*`，装不上时 `apt-cache search` 查实际名字。另外现有环境缺 `camera_info_manager`，回放节点编译不过——按第 07 篇的依赖清单补齐。

## 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `fatal error: interfaces/msg/board_observation.hpp: No such file or directory` | `interfaces` 没编译、没 `source`，或识别包 `package.xml` 漏了 `<depend>interfaces</depend>` 导致编译顺序错 | 先 `colcon build --packages-select interfaces`，再 `source install/setup.bash`，最后整体 `colcon build`；检查依赖声明 |
| `The interface 'interfaces/msg/BoardObservation' could not be found` | 包没编译、没 source，或包名/消息名拼错 | `ros2 pkg list` 里能看到 `interfaces` 包；`ls install/interfaces/share/interfaces/msg` 确认文件生成；重新 source |
| 编译报找不到 `interfaces/msg/BoardObservation.hpp`（大写开头） | C++ 头文件是 `snake_case`，类名才是 `CamelCase` | 用 `#include "interfaces/msg/board_observation.hpp"`；类名用 `interfaces::msg::BoardObservation` |
| RViz/Foxglove 里位姿不显示，日志 `Frame [camera_frame] does not exist` | Fixed Frame 不是 `camera_frame`，又没有 `base_link → camera_frame` 的 TF | 把 Fixed Frame 设为 `camera_frame`；或补一条 `static_transform_publisher`，用 `ros2 run tf2_tools view_frames` 验证树里有这条边 |
| `ros2 bag play --clock` 后数据时间戳错乱 / 节点不处理 | 播放端发了 `/clock`，但订阅节点没开 `use_sim_time` | 节点启动参数加 `use_sim_time:=true`（launch 里 `{'use_sim_time': True}`），或播放端不加 `--clock` 用系统时间 |
| `ros2 topic hz` 一直没有输出 | 话题名错、节点没发布、或 QoS 不兼容（reliable 订阅收 best effort 发布） | 先 `ros2 topic list` 确认话题；`ros2 topic info -v` 看两边 QoS；必要时用 `--qos-reliability best_effort`（本机 CLI 支持时）或改用 RViz/Foxglove 订阅 |
| Foxglove 连接被拒绝 / 连上但话题为空 | 桥没起、端口不对、WSL 网络地址不对、或面板没选话题 | 终端确认 `Listening on port 8765`；换 `ws://<WSL_IP>:8765`；在面板里手动选话题并检查 QoS |

## 小结

1. 内置消息表达「数据」，自定义消息表达「状态」；`BoardObservation` 用 8 个字段把检测数量、位姿有效性、丢失时长说清。
2. `.msg` 语法只有字段、数组、常量、注释四类规则；类型可以是内置类型，也可以是已定义消息。
3. 自定义消息要三处配套：CMake 的生成器与 `rosidl_generate_interfaces`、`package.xml` 的 `rosidl_default_*` 与 `rosidl_interface_packages`、依赖消息包；少一处就编译失败。
4. C++ 头文件是包名/`msg`/`snake_case.hpp`；生成的类名才是 `CamelCase`。
5. tf2 是坐标系树（带时间），`PoseStamped` 是单个位姿；本项目 `frame_id = camera_frame` 且 Fixed Frame 同为 `camera_frame` 时不需要 TF。
6. 想把位姿画到 `base_link` 下，用 `static_transform_publisher` 补静态变换；相机光学坐标系与车体坐标系轴向不同，别默认单位旋转。
7. 调试要分层：输入 → 解码 → 检测 → 角点 → 解算 → 合理性，每层一个工具，失败特征各不相同。
8. Foxglove 3D 面板直接支持 `geometry_msgs/msg/PoseStamped`，配合 `debug_image` 是现场验收最省事的组合；rosbag `--clock` + `use_sim_time` 是复现问题的关键。

## 练习

**练习 1（编译接口并验证）：** 在干净终端里从零编译 `interfaces` 包并查看消息定义。

```bash
colcon build --packages-select interfaces
source install/setup.bash
ros2 interface show interfaces/msg/BoardObservation
```

**验收标准**：编译无报错；`ros2 interface show` 输出包含 `tag_ids`、`pose_valid`、`has_last_pose`、`input_stale`、`last_pose`、`last_pose_stamp`、`pose_age_sec` 全部 7 个业务字段加上 `header`，且注释保留；在你的 C++ 节点里 `#include "interfaces/msg/board_observation.hpp"` 能通过编译。

**练习 2（录包并回放验证可复现）：** 在识别节点运行状态下，录制 10 秒包含「有板—丢板」过程的数据，然后回放检查位姿可复现。

```bash
ros2 bag record -o demo_bag /camera/front/capture /camera/front/camera_info \
  /recognition/board_pose /recognition/debug_image
# Ctrl+C 停止后
ros2 bag info demo_bag
ros2 bag play demo_bag --clock
```

**验收标准**：`ros2 bag info` 显示 `Duration` 约 10 秒、`/recognition/board_pose` 的 `Count` 大于 0；回放时另开终端 `ros2 topic echo /recognition/board_pose --once` 能收到数据，且同一帧对应的 `z` 与录制时相差小于 1 厘米；回放结束后 `ros2 topic list` 里 `/clock` 消失。

**练习 3（补 TF 并在 RViz 里看位姿）：** 用 `static_transform_publisher` 补 `base_link → camera_frame`，让 RViz 的 Fixed Frame 设为 `base_link`，添加 `Pose` 显示订阅 `/recognition/board_pose`。

**验收标准**：`ros2 run tf2_tools view_frames --wait-time 5.0` 生成的 `frames.pdf` 里能看到 `base_link` 与 `camera_frame` 两个坐标系且连成一条边；RViz 里能同时看到 Image 面板的调试图与 3D 视图里的位姿箭头，箭头方向与板子实际朝向大致一致；把板子移出画面后，`ros2 topic echo` 不再收到新位姿（或收到 `pose_valid=false` 的状态消息）。

## 下一篇

到这里，ROS2 这条线就齐了。接下来进入 OpenCV 主线，从图像最底层开始：[../opencv/01-Mat内存模型与图像基础](../opencv/01-Mat内存模型与图像基础.md)。等 OpenCV 与识别算法都学完，再回到 [../practice/01-识别节点整合实战](../practice/01-识别节点整合实战.md) 把 16 篇的知识拼成完整项目。
