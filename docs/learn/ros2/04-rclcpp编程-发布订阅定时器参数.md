# rclcpp 实战：发布、订阅、定时器、参数（把 camera_frame 的写法变成你的能力）

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 2 小时（读 70 分钟，写并跑通 frame_probe 50 分钟） |
> | 难度 | ★★★ |
> | 前置知识 | [ros2/03 功能包、CMake 与 colcon](./03-功能包-CMake与colcon构建.md)：能建包并编译；[ros2/02 节点、话题与执行器](./02-节点话题与执行器.md)：知道话题是什么 |
> | 对应《动手学ROS2》 | 第 2 章 入门篇「使用 RCLCPP 编写节点」「使用面向对象方式编写 ROS2 节点」；第 3 章「话题之 RCLCPP 实现」；第 4 章「参数之 RCLCPP 实现」 |
> | 学完你能做到 | ① 独立写出继承 rclcpp::Node 的发布、订阅、定时器节点；② 会用参数与 ros2 param 在运行时改节点行为；③ 写出 frame_probe，用一帧图像的尺寸、编码、时间戳验证整条回放链路是通的 |

## 1. 是什么

一句话定义：**rclcpp 是 ROS2 的 C++ 客户端库**，它把「节点、发布者、订阅者、定时器、参数、日志」这些概念变成了 C++ 类和函数。你写的节点就是一个继承自 rclcpp::Node 的类，在构造函数里往节点上「挂」好发布者、订阅者和定时器，然后交给 rclcpp::spin() 去调度回调。

用一张表说清这五件套：

| 零件 | rclcpp 里是什么 | 一句话作用 | camera_frame 里的用法 |
| --- | --- | --- | --- |
| 节点 | rclcpp::Node 及其子类 | 进程里的通信实体，持有所有资源 | class SourceNode : public rclcpp::Node |
| 发布者 | create_publisher<消息类型>(话题, QoS) | 往话题写消息 | 发 /camera/front/capture 与 camera_info |
| 订阅者 | create_subscription<消息类型>(话题, QoS, 回调) | 从话题读消息，收到就回调 | 识别节点用来订阅图像与内参 |
| 定时器 | create_wall_timer(周期, 回调) | 按固定周期触发回调 | 按视频 FPS 定时发布一帧 |
| 参数 | declare_parameter<类型>(名字, 默认值) | 运行时可改的配置 | video_path、camera_info_url、loop |

### 1.1 两种节点写法

**写法 A：继承 rclcpp::Node**，camera_frame 用的就是这种。下面是 src/camera_frame/src/source_node.cpp 构造函数开头的原文（节选）：

```cpp
class SourceNode : public rclcpp::Node
{
public:
  explicit SourceNode(const rclcpp::NodeOptions &options) : Node("camera_frame", options)
  {
    const auto path = declare_parameter<std::string>("video_path", "");
    const auto calibration_url = declare_parameter<std::string>("camera_info_url", "");
    loop_ = declare_parameter<bool>("loop", true);
```

构造函数固定收一个 const rclcpp::NodeOptions & 参数，并透传给基类 Node("节点名", options)。这个签名不是随便定的——**rclcpp_components 就是按这个签名加载组件的**。

**写法 B：不继承，直接 make_shared 一个 rclcpp::Node**，函数式地挂东西：

```cpp
auto node = std::make_shared<rclcpp::Node>("frame_probe");
auto pub = node->create_publisher<std_msgs::msg::String>("chatter", 10);
rclcpp::spin(node);
```

两种写法功能等价，选择标准很简单：**需要复用、被组件容器加载就继承；一次性小脚本就不继承**。继承写法的对象由 std::shared_ptr 管理，rclcpp::spin 会一直持有到 Ctrl+C。

camera_frame 还多了一层：把「创建节点」包成工厂函数（source_node.cpp 原文）：

```cpp
std::shared_ptr<rclcpp::Node> make_source_node(const rclcpp::NodeOptions &options)
{
  return std::make_shared<SourceNode>(options);
}
```

main.cpp 里这样用（原文）：

```cpp
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(camera_frame::make_source_node(rclcpp::NodeOptions{}));
  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("camera_frame"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
```

注意 try/catch：构造函数里抛的异常（视频打不开、标定加载失败）会被 main 捕获，打成一行 ERROR 并以退出码 1 结束。**节点在构造期就可能失败，启动代码要兜住异常**，识别节点也一样。

### 1.2 为什么需要 rclcpp_components

rclcpp_components 让一个节点能被编译成共享库，由 component_container 在运行时加载，而不是只能作为独立可执行文件启动。好处有三个：

- 多个节点跑在同一个进程里，可走进程内通信（零拷贝），延迟更低；
- 可以运行时动态加载、卸载节点，不用重启进程，一个容器带多个节点。

对你的项目来说，**不需要自己写组件容器**，但最好让节点类「可组件化」：构造函数收 NodeOptions、源码里注册、CMake 里注册节点，三件套在 [ros2/03](./03-功能包-CMake与colcon构建.md) 的 37 行 CMakeLists 里已经见过。源码里的注册宏只有一行：

```cpp
RCLCPP_COMPONENTS_REGISTER_NODE(camera_frame::SourceNode)
```

> 🎯 **本项目落点**：你的 my_recognition 节点建议照抄这个模板：继承 rclcpp::Node，构造函数收 NodeOptions，注册宏也写上。这样既可以直接 ros2 run my_recognition my_recognition_node 跑，也保留了将来组件化的可能，风格和官方提供的 camera_frame 一致。

## 2. 为什么（原理）

### 2.1 发布与订阅

create_publisher 返回的是一个 std::shared_ptr。如果你在构造函数里写成局部变量：

```cpp
// 错误示范：局部变量，构造函数结束就析构
auto image_pub = create_publisher<sensor_msgs::msg::Image>("/camera/front/capture", 10);
```

构造函数一结束，image_pub 析构、引用计数归零，**发布者随之注销**。现象是话题还在，但 ros2 topic info 里 Publisher count 是 0，或者只偶尔发出去一两帧。订阅者和定时器同理：**所有 rclcpp 句柄都必须是节点的成员变量**，让它们的生命周期和节点一样长。

camera_frame 的成员声明就是标准答案，发布时 QoS 也照抄：

```cpp
const auto qos = rclcpp::SensorDataQoS().keep_last(1);
image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/front/capture", qos);
info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/front/camera_info", qos);
```

**QoS 是第二个参数**，别随手写个 10。10 是 rclcpp::QoS(10) 的简写（队列最多留 10 条、可靠传输）；图像这类数据 camera_frame 用 SensorDataQoS() 预设（best effort 加 keep last），再 keep_last(1) 只留最新一帧——相机每帧都是新的，积压 10 帧只会让识别结果延迟还占内存。QoS 在 [ros2/05](./05-消息类型与QoS.md) 讲透，先记结论：**订阅图像必须和发布端同档 QoS，否则一条都收不到**。

订阅回调有两种写法。老教程用 std::bind 加占位符：

```cpp
// 老写法：能跑，但看不出捕获了什么
image_sub_ = create_subscription<sensor_msgs::msg::Image>(
  "/camera/front/capture", qos,
  std::bind(&MyNode::image_callback, this, std::placeholders::_1));
```

现在推荐 lambda：

```cpp
// 新写法：一眼看出捕获了 this
image_sub_ = create_subscription<sensor_msgs::msg::Image>(
  "/camera/front/capture", qos,
  [this](const sensor_msgs::msg::Image::ConstSharedPtr &msg) { on_image(msg); });
```

回调参数写成「消息类型的 ConstSharedPtr」或者「const 消息引用」都行。lambda 更可读，但要记住：**捕获 this 的 lambda 只能在这个节点活着的时候被调用**，正常 spin 期间没问题，节点被 reset 掉还留着回调就会踩悬空指针。

### 2.2 定时器：ROS2 里没有 ros::Rate

camera_frame 的定时器是本节最好的教材（原文，source_node.cpp 第 70 到 82 行）：

```cpp
const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::duration<double>(1.0 / fps));
timer_ = create_wall_timer(period, [this]() {
  try
  {
    publish_frame();
  }
  catch (const std::exception &error)
  {
    timer_->cancel();
    RCLCPP_ERROR(get_logger(), "Playback stopped: %s", error.what());
  }
});
```

拆开看三件事：

1. **周期来自视频 FPS**：先算出每帧间隔 1/fps 秒，再转成纳秒，交给 create_wall_timer。周期类型是 std::chrono::duration，你可以直接写 std::chrono::milliseconds(33)，也可以像这里一样从 double 秒转换。
2. **回调里不阻塞**：只做「读一帧、发布一次」。回调由执行器调度，里面 sleep、等锁、读大文件都会卡住整个执行器，其它回调全部排队。
3. **异常要 catch 并取消定时器**：publish_frame() 会抛异常（视频读失败、帧和标定尺寸不一致）。异常穿出回调会一路穿到执行器，通常直接 std::terminate 把进程干掉。代码的处理是 catch、cancel 定时器、打 ERROR：回放停了，但节点还活着，你还能 ros2 param list、看日志排查。

为什么回放节点用**墙钟定时器**而不是 ROS 时间定时器？因为视频的「时间」是录制时的时间，与现在这一刻的墙钟无关，更不该跟仿真时间绑定。回放要的是「按 FPS 稳定输出」，墙钟（steady clock）单调、不受系统时间校正影响，最合适。ROS 时间定时器（create_timer(clock, ...)）则会跟着 use_sim_time 走，仿真暂停时它也跟着停。

> 🔀 **版本差异**：ROS1 的「主循环加 ros::Rate」写法在 ROS2 里已经不适用了，老教程不能直接抄：
> ```cpp
> // ROS1 写法：ROS2 里没有 ros::Rate，也没有 spinOnce
> ros::Rate rate(30.0);
> while (ros::ok()) {
>   publish_one_frame();
>   rate.sleep();
>   ros::spinOnce();
> }
> ```
> ```cpp
> // ROS2 写法：循环交给执行器，周期任务用 wall timer
> timer_ = create_wall_timer(std::chrono::milliseconds(33), [this]() { publish_one_frame(); });
> rclcpp::spin(shared_from_this());
> ```
> 在 ROS2 的 main 里自己写 while (rclcpp::ok()) 会跟 rclcpp::spin 的事件循环打架，回调可能根本不被分发。

### 2.3 参数：先声明，再取值，在构造函数里取完

参数是「运行时可改的配置」。camera_frame 在构造函数开头做了三行（原文，第 27 到 29 行）：

```cpp
const auto path = declare_parameter<std::string>("video_path", "");
const auto calibration_url = declare_parameter<std::string>("camera_info_url", "");
loop_ = declare_parameter<bool>("loop", true);
```

declare_parameter<类型>(名字, 默认值) 同时完成两件事：**声明**这个参数、拿到**当前值**。如果 launch 或命令行覆盖了它就用新值，否则用默认值。反过来说，**不声明就 get_parameter 会抛 ParameterNotDeclaredException**，节点直接崩。

launch 文件里这样传参（原文，src/camera_frame/launch/source.launch.py 节选）：

```python
return [Node(
    package='camera_frame',
    executable='camera_source_node',
    output='screen',
    parameters=[{
        'video_path': ParameterValue(video_path, value_type=str),
        'camera_info_url': ParameterValue(
            LaunchConfiguration('camera_info_url'), value_type=str),
        'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool),
    }],
)]
```

ParameterValue(..., value_type=str) 的作用是**强制类型**：launch 里的变量本质都是字符串，不指定类型的话，bool、int 参数会以字符串形式传进去，类型对不上。这一层在 [ros2/07 launch 文件与参数编排](./07-launch文件与参数编排.md) 展开，现在记住「launch 传参必须标类型」即可。

参数为什么必须在**构造函数里立刻取**？两个原因：

1. 参数是启动时的配置。camera_frame 在构造函数里就把视频打开、标定读好，publish_frame() 直接用已经打开的 VideoCapture；运行时 ros2 param set 改 video_path 只是改了存储的值，**不会重新打开视频**（除非你专门写参数回调去处理）。
2. 节点 spin 之后，回调随时可能被触发。在构造函数里一次性读进成员变量，回调里直接用，逻辑清晰、也不用反复查参数表。

运行时的参数命令：

```bash
ros2 param list /camera_frame                # 列出这个节点的所有参数
ros2 param get /camera_frame video_path      # 看当前值
ros2 param set /camera_frame loop false      # 运行时改值（必须已声明）
```

> ⚠️ **注意**：ros2 param set 只改「存储的值」，节点不主动读就不会生效。想让参数改了立即起作用，要么在回调里每次 get_parameter（简单，适合低频参数），要么注册 add_on_set_parameters_callback（复杂，适合要重建资源的场景）。本项目里 print_every 这类打印频率参数适合前者，而 video_path 属于「改了要重启节点」的类型。

### 2.4 日志与智能指针

日志五个级别对应五个宏：RCLCPP_DEBUG、RCLCPP_INFO、RCLCPP_WARN、RCLCPP_ERROR、RCLCPP_FATAL。DEBUG 默认不打印，要看它得在启动命令里加 --ros-args --log-level debug。

**高频回调里不要每帧打 INFO。** 30 FPS 的视频一秒 30 行；识别节点一帧可能打好几行，终端滚动速度会超过你阅读速度，真正的 WARN、ERROR 被淹没，而且终端 I/O 可能比你的检测算法还慢。正确做法：每帧信息用 DEBUG；第一次、每 N 帧、状态变化时用 INFO；限流用 RCLCPP_INFO_THROTTLE：

```cpp
RCLCPP_INFO_THROTTLE(
  get_logger(), *get_clock(), 2000,
  "still waiting for /camera/front/capture");   // 最多每 2000 毫秒打一次
```

第三个参数的单位是**毫秒**（整数），第二个参数是时钟对象，写 *get_clock()。想只打一次就用 RCLCPP_INFO_ONCE。

**智能指针的三条规矩**：

1. create_publisher、create_subscription、create_wall_timer 返回的 SharedPtr 一律存成员变量；回调句柄声明在数据成员**之后**，析构时先销毁句柄再销毁它们引用的数据，最稳。
2. 消息本体用 unique_ptr 或值传递。发布时 publish(std::move(image)) 把所有权交给发布者，省一次深拷贝——camera_frame 发布图像就是这么做的。
3. **不要在构造函数里调用 shared_from_this()**：此时对象还没被 shared_ptr 接管，会抛 std::bad_weak_ptr。需要把自己传出去的场景，等节点 spin 之后再做。

## 3. 怎么做（动手）

### 3.1 完整节点：frame_probe

在上一篇的 hello_pkg 里新增一个可执行文件：订阅 /camera/front/capture 并计数，墙钟定时器每 2 秒打印「累计帧数、平均帧率、最后一帧尺寸与编码」。全是本节讲过的写法。

src/frame_probe.cpp：

```cpp
#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace hello_pkg
{
class FrameProbe : public rclcpp::Node
{
public:
  explicit FrameProbe(const rclcpp::NodeOptions & options)
  : Node("frame_probe", options)
  {
    const int period_ms = declare_parameter<int>("report_period_ms", 2000);
    if (period_ms <= 0) {
      throw std::invalid_argument("report_period_ms must be greater than 0");
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/capture", qos,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) { on_image(msg); });

    report_timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms), [this]() { report(); });

    start_time_ = now();
    RCLCPP_INFO(
      get_logger(), "frame_probe is up; report period = %d ms", period_ms);
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    ++frame_count_;
    last_size_ = std::to_string(msg->width) + " x " + std::to_string(msg->height);
    last_encoding_ = msg->encoding;

    if (frame_count_ == 1) {
      RCLCPP_INFO(
        get_logger(), "first frame: %s, %s, stamp=%d.%09u, frame_id=%s, bytes=%zu",
        last_size_.c_str(), last_encoding_.c_str(),
        msg->header.stamp.sec, msg->header.stamp.nanosec,
        msg->header.frame_id.c_str(), msg->data.size());
    } else {
      RCLCPP_DEBUG(
        get_logger(), "frame %" PRIu64 ": %s", frame_count_, last_size_.c_str());
    }
  }

  void report()
  {
    const double elapsed = (now() - start_time_).seconds();
    const double fps = elapsed > 1e-6 ? static_cast<double>(frame_count_) / elapsed : 0.0;
    RCLCPP_INFO(
      get_logger(), "frames=%" PRIu64 ", elapsed=%.1f s, average=%.2f fps, last=%s %s",
      frame_count_, elapsed, fps, last_size_.c_str(), last_encoding_.c_str());
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::TimerBase::SharedPtr report_timer_;
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  std::uint64_t frame_count_ = 0;
  std::string last_size_ = "no frame yet";
  std::string last_encoding_ = "none";
};
}  // namespace hello_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hello_pkg::FrameProbe>(rclcpp::NodeOptions{});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

### 3.2 CMakeLists 与 package.xml 的改动

CMakeLists.txt 增加一个可执行文件（其余与上一篇相同）：

```cmake
find_package(sensor_msgs REQUIRED)

add_executable(frame_probe src/frame_probe.cpp)
target_compile_features(frame_probe PRIVATE cxx_std_17)
ament_target_dependencies(frame_probe rclcpp sensor_msgs)
install(TARGETS frame_probe DESTINATION lib/${PROJECT_NAME})
```

package.xml 增加一行依赖：

```xml
<depend>sensor_msgs</depend>
```

### 3.3 编译并跑在回放视频上

终端 1，启动回放（仓库路径换成你自己的）：

```bash
source /opt/ros/humble/setup.bash
source ~/HEU-apriltag/install/setup.bash
cd ~/HEU-apriltag
ros2 launch camera_frame source.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

终端 2，编译并运行 frame_probe：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select hello_pkg
source install/setup.bash
ros2 run hello_pkg frame_probe
```

预期输出（大致如下，数字随视频不同）：

```text
[INFO] [1759xxxxxx.xxxxxx] [frame_probe]: frame_probe is up; report period = 2000 ms
[INFO] [1759xxxxxx.xxxxxx] [frame_probe]: first frame: 1440 x 1080, bgr8, stamp=1759xxxxxx.123456789, frame_id=camera_frame, bytes=4665600
[INFO] [1759xxxxxx.xxxxxx] [frame_probe]: frames=60, elapsed=2.0 s, average=29.97 fps, last=1440 x 1080 bgr8
```

**为什么这个节点能验证回放链路通了？** 四个信号各管一段：

| 现象 | 说明什么 |
| --- | --- |
| 能打印 first frame | 话题名、消息类型、QoS 三样都对上了，camera_frame 的发布端与你的订阅端握手成功 |
| 尺寸是 1440 x 1080、编码 bgr8 | cv_bridge 的转换与视频解码正常，后续 cv::Mat 拿到的是三通道 BGR 图 |
| average 接近视频 FPS | 定时器周期换算正确，回放节奏稳定 |
| stamp 是图像时间戳、frame_id 是 camera_frame | 消息头信息正确，后面解算出的位姿要用同样的 stamp 与 frame_id |

### 3.4 参数实验

先用命令行覆盖参数（不用改代码）：

```bash
ros2 run hello_pkg frame_probe --ros-args -p report_period_ms:=1000
```

你会看到打印从每 2 秒一次变成每 1 秒一次。再在运行时：

```bash
ros2 param list /frame_probe
ros2 param get /frame_probe report_period_ms
ros2 param set /frame_probe report_period_ms 500
```

> ⚠️ **注意**：ros2 param set 会成功，但打印周期**不会变**——因为定时器周期在构造函数里就用了，参数只在构造时读了一次。这正好说明了 2.3 节的结论。想让它「改了立即生效」，得注册参数回调重建定时器，或者像练习 2 那样在回调里每次读取参数。

## 4. 本项目落点

> 🎯 **本项目落点**：识别节点 my_recognition 的结构，就是「3 个回调 + 2 个发布者 + 1 个缓存 + 1 个状态机」。把这几个成员变量列清楚，代码就写完一半了。

### 4.1 识别节点的成员变量清单

| 成员 | 类型 | 作用 |
| --- | --- | --- |
| image_sub_ | rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr | 订阅 /camera/front/capture，QoS 用 rclcpp::SensorDataQoS() |
| info_sub_ | rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr | 订阅 /camera/front/camera_info，同一个 QoS |
| pose_pub_ | rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr | 发布 /recognition/board_pose |
| debug_pub_ | rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr | 发布 /recognition/debug_image（bgr8） |
| state_pub_ | rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr | 可选：发布识别状态（pose_valid、input_stale 等） |
| timeout_timer_ | rclcpp::TimerBase::SharedPtr | 每 1 秒检查一次输入是否超时，维护 STALE |
| camera_info_ | sensor_msgs::msg::CameraInfo | 缓存最近的标定，CameraInfo 可能比第一帧图像晚到 |
| last_pose_ | geometry_msgs::msg::Pose | 上一次有效位姿，STALE 时继续用 |
| last_pose_stamp_ | builtin_interfaces::msg::Time | 上一次有效位姿对应的**原始图像时间戳** |
| have_pose_ | bool | 是否成功解算过（决定能不能进入 STALE） |
| last_image_stamp_ | rclcpp::Time | 最近一帧图像的时间，用来判断输入超时 |
| input_timeout_sec_ | double（参数） | 超过多少秒没图就判定 input_stale |

三个回调各管一摊：

1. **图像回调 image_callback**：cv_bridge 转 cv::Mat，检测 ChArUco，solvePnP，组装 PoseStamped（header.stamp 用**这帧图像的时间戳**，frame_id 写 camera_frame），发布位姿与调试图。
2. **标定回调 info_callback**：只做一件事，把消息缓存进 camera_info_。图像回调里检查 camera_info_ 是否有效，无效就跳过本帧（**不要**在图像回调里等标定）。
3. **超时回调 timeout_callback**：用 timeout_timer_ 每秒跑一次，算 now() 与 last_image_stamp_ 的差；超时就标记 input_stale，按 BoardObservation.msg 里约定，header.stamp 改用当前 ROS 时间，保留 last_pose_ 与 last_pose_stamp_，并显示 STALE 与经过秒数。

### 4.2 三个容易写错的细节

- **位姿只在解算成功时发布**，不要让 PoseStamped 带着旧数据反复发；旧位姿只在调试图上显示 STALE，状态通过 BoardObservation 的 pose_valid 与 input_stale 表达。
- **publisher 的 QoS 要和订阅方 Foxglove 对得上**：调试图可以沿用 SensorDataQoS，位姿用默认可靠 QoS 即可，验收端的 Foxglove 两者都收。
- **执行器与线程**：rclcpp::spin 默认是单线程执行器，回调串行执行，共享状态不用加锁；换 MultiThreadedExecutor 并给订阅指定 Reentrant 回调组后，才需要用 mutex 保护 camera_info_、last_pose_。

## 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| terminate called after throwing an instance of 'rclcpp::exceptions::ParameterNotDeclaredException'，what(): parameter 'video_path' has not been declared | get_parameter 之前没 declare_parameter；或参数名拼错 | 构造函数里先 declare_parameter<类型>(名字, 默认值) 再使用；参数名大小写敏感 |
| 订阅端一条消息都收不到，回调不执行 | QoS 不匹配（发布端 best effort，订阅端默认 reliable）；或忘记 rclcpp::spin；或话题名写错 | 订阅端用 rclcpp::SensorDataQoS()；ros2 topic info -v 对比两端 QoS；确认 main 里调用了 spin |
| terminate called after throwing an instance of 'std::bad_weak_ptr' | 在构造函数里调用了 shared_from_this() | 把需要共享指针的逻辑挪到 spin 之后，或延迟初始化（定时器等） |
| terminate called after throwing an instance of 'std::runtime_error'，what(): can't subtract times with different time sources | 相减的两个时间来自不同时钟（例如一个来自 Clock 默认的系统时间，一个来自节点的 ROS 时间），常见于 use_sim_time 混用 | 统一用节点的 now() 取 rclcpp::Time；ros2 param get /节点名 use_sim_time 检查配置 |
| Segmentation fault (core dumped) | lambda 捕获了局部变量的引用，或节点已销毁还在用裸指针 this | lambda 只捕获 this 且保证节点在 spin 期间存活；局部数据先拷贝进成员变量 |
| 定时器回调疯狂触发，CPU 跑到 100% | create_wall_timer 的周期是 0 或负值 | 构造前校验参数大于 0；本节点里 report_period_ms 小于等于 0 会直接抛异常退出 |
| RCLCPP_INFO 打出的数字乱码或崩溃 | printf 风格格式串与参数类型不匹配（size_t 用 %d、uint64_t 用 %d） | 用 %zu 打 size_t、用 PRIu64 打 uint64_t；RCLCPP_* 宏是 printf 语义，不是 C++ 流 |

## 小结

1. **rclcpp 五件套**：节点、发布者、订阅者、定时器、参数；节点就是一个继承 rclcpp::Node 的类，构造函数里把零件挂上去，rclcpp::spin 负责调度。
2. **两种节点写法**：继承加 NodeOptions（可组件化，camera_frame 的做法）与直接 make_shared（小脚本）；工厂函数让 main.cpp 与节点类解耦，统一用 shared_ptr 管理生命周期。
3. **句柄必须是成员变量**：create_publisher、create_subscription、create_wall_timer 返回 SharedPtr，存局部变量会在构造函数结束时就注销。
4. **QoS 是第二参数**：图像用 rclcpp::SensorDataQoS() 并 keep_last(1)；订阅端必须与发布端同档，否则一条都收不到。
5. **定时器取代 ros::Rate**：create_wall_timer 用墙钟，回调不能阻塞；回调里的异常必须 catch 住并取消定时器，否则整个进程 terminate。
6. **参数先声明后使用**：declare_parameter 同时声明和取值；launch 传参要用 ParameterValue 标类型；ros2 param set 不会自动重读。
7. **日志分级**：高频回调里用 DEBUG 或 RCLCPP_INFO_THROTTLE（毫秒），别每帧 INFO 刷屏。
8. **frame_probe 是最小验证器**：能打印尺寸、编码、时间戳与平均帧率，就证明话题、消息类型、QoS、cv_bridge 与回放定时器全都通了。

## 练习

**练习 1（跑通链路）**：按 3.3 节启动回放与 frame_probe，不改代码，用 `--ros-args -p report_period_ms:=1000` 让它每秒打印一次。
验收标准：终端每秒出现一行 frames=...、average=...；average 与 `ros2 topic hz /camera/front/capture` 的频率相差不超过 5%；首帧行里的尺寸与视频实际分辨率一致（验收相机视频为 1440 x 1080）、编码为 bgr8、frame_id 为 camera_frame；Ctrl+C 能正常退出。

**练习 2（加参数控制打印频率）**：给 FrameProbe 增加一个 int 参数 print_every（默认 1），在 on_image 回调里每帧用 `get_parameter("print_every").as_int()` 读取，只有 frame_count_ 能被它整除时才打 INFO。
验收标准：默认运行时每帧一条 INFO；用 `--ros-args -p print_every:=30` 启动后每 30 帧一条；节点运行中执行 `ros2 param set /frame_probe print_every 60`，打印立即变成每 60 帧一条（证明参数在回调里实时读取）；`ros2 param get /frame_probe print_every` 返回 60。

**练习 3（统计平均处理耗时）**：在 on_image 里用 std::chrono::steady_clock 记录回调开始与结束，把每次耗时累加；在 report() 里打印平均耗时（微秒）。
验收标准：report 行里出现平均耗时字段，数值大于 0 且远小于帧间隔（纯打印逻辑通常小于 100 微秒，以你机器为准）；在回调里多打一行日志再对比，能看出数值变化，说明统计确实生效。

---

**下一篇**：[05-消息类型与QoS.md](./05-消息类型与QoS.md) —— 为什么同样的代码换个 QoS 就收不到图？把 sensor_msgs/Image 与 Sensor Data QoS 彻底讲清。
