# ROS2 消息类型与 QoS 详解：为什么你的图像订阅一帧都收不到

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1.5 小时（读 50 分钟 + 命令行实验 40 分钟） |
> | 难度 | ★★☆ |
> | 前置知识 | [ros2/04 rclcpp 编程](./04-rclcpp编程-发布订阅定时器参数.md)：会写发布者与订阅者；[ros2/02 节点、话题与执行器](./02-节点话题与执行器.md)：知道话题是什么 |
> | 对应《动手学ROS2》 | 第 3 章 入门篇「ROS2 接口介绍」；第 3 章 进阶篇「通信质量 QoS 配置指南」 |
> | 学完你能做到 | ① 说清 Image / CameraInfo / PoseStamped 每个字段的含义；② 用 `ros2 topic info -v` 判断两端 QoS 兼不兼容；③ 给自己的识别节点写出正确的订阅 QoS 与 PoseStamped 头部 |

**先说结论**：本项目里「订阅收不到图像」，九成不是网络问题，而是 QoS 不兼容——发布端 BEST_EFFORT，你却用默认的 RELIABLE 订阅。ROS2 不报错，只是安静地一帧都不给你。

## 1. 是什么

一句话定义：**消息（message）是字段固定的数据结构，话题（topic）是按名字持续广播消息的管道，QoS 是收发双方对这条管道传输质量的约定。** 三样东西缺一不可：名字对上了、类型对上了，QoS 不兼容，照样一帧收不到。

用寄快递类比：

- 消息 = 包裹内物品的规格清单（里面是几件、什么形状）；
- 话题 = 收件地址（`/camera/front/capture`）；
- QoS = 快递方式（保价必达 vs 平邮尽力）。地址对、物品对，但寄件人选了平邮，你却在收件时要求「必须保价、必须签收」，这一单就永远送不到你手上，而且没人会打电话通知你。

### 1.1 消息类型的写法与查法

ROS2 的消息类型写成三段式：`包名/msg/类型名`，例如 `sensor_msgs/msg/Image`。这里的 `msg` 表示接口种类，另外两种是 `srv`（服务）与 `action`（动作），本项目只用 `msg`。

在 C++ 里，斜杠会变成双冒号、文件名全小写：

```cpp
#include "sensor_msgs/msg/image.hpp"
sensor_msgs::msg::Image msg;
```

查字段不用翻源码，一条命令就够：

```bash
ros2 interface list | grep sensor_msgs
ros2 interface show sensor_msgs/msg/Image
```

消息本质上是 rosidl 生成的一个普通 struct：字段都是值类型（标量、定长或变长数组、嵌套消息），没有指针，也没有隐藏逻辑。所以「消息内容」和「话题传输」是两件事：消息定义永远不变，而怎么传由 QoS 决定。

### 1.2 常用标准消息包

| 包 | 作用 | 本项目用到的类型 |
| --- | --- | --- |
| `std_msgs` | 最基础的消息：字符串、数字，以及所有消息共用的 Header | `std_msgs/msg/Header` |
| `builtin_interfaces` | 时间与时长（秒 + 纳秒） | `builtin_interfaces/msg/Time` |
| `sensor_msgs` | 传感器数据 | `Image`、`CameraInfo` |
| `geometry_msgs` | 几何量：点、四元数、位姿、变换 | `Pose`、`PoseStamped` |

`std_msgs/msg/Header` 只有两个字段：`builtin_interfaces/msg/Time stamp`（时间戳）和 `string frame_id`（坐标系名）。后面所有「带时间戳和坐标系」的消息，都是把 Header 塞在第一个字段里——包括 Image、CameraInfo 和 PoseStamped。**时间戳不要自己拼 `std::chrono`，用节点里的 `now()`**，原因见 2.6。

### 1.3 本项目用到的四种消息

| 方向 | 话题 | 消息类型 | 关键字段 | 谁在发 |
| --- | --- | --- | --- | --- |
| 订阅 | `/camera/front/capture` | `sensor_msgs/msg/Image` | header、height/width、encoding=`bgr8`、step、data | `camera_frame` 回放节点 |
| 订阅 | `/camera/front/camera_info` | `sensor_msgs/msg/CameraInfo` | height/width、distortion_model、D、K、R、P | `camera_frame` 回放节点 |
| 发布 | `/recognition/board_pose` | `geometry_msgs/msg/PoseStamped` | header + pose（position + orientation） | 你的识别节点 |
| 发布 | `/recognition/debug_image` | `sensor_msgs/msg/Image` | 同 Image，encoding=`bgr8` | 你的识别节点 |
| 可选 | 话题名自定 | `interfaces/msg/BoardObservation` | tag_ids、pose_valid、input_stale、last_pose、pose_age_sec | 你的识别节点 |

`BoardObservation` 是仓库 `src/interfaces/msg/BoardObservation.msg` 里的可选状态消息，把「这帧有没有解出来、上次有效位姿是什么、多久没收到图」打包在一起。注释已经写清语义：`header.stamp` 用当前图像时间戳，输入超时才改用当前 ROS 时间；`pose_age_sec` 在首次成功前是 `-1`。做加分项照着注释填，别自己发明意思。

## 2. 为什么（原理）

### 2.1 Image：一帧图像在内存里长什么样

Image 一共 7 个字段，逐个看：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | 采样时刻 + 相机光学坐标系列名 |
| `height` | `uint32` | 行数（像素） |
| `width` | `uint32` | 列数（像素） |
| `encoding` | `string` | 像素编码，如 `bgr8`、`rgb8`、`mono8` |
| `is_bigendian` | `uint8` | 数据是否大端字节序，本机一般 0 |
| `step` | `uint32` | **一行占多少字节**（不是一行多少像素） |
| `data` | `uint8[]` | 一维字节数组，总长度 = `step * height` |

最容易懵的是 `step`。内存布局是这样的：

```text
data（一维字节流）：
  第 0 行: 若干个 [B G R]，行尾可能还有 padding  → 共 step 字节
  第 1 行: 若干个 [B G R]，行尾可能还有 padding  → 共 step 字节
  （其余行结构相同；最后一行是第 height-1 行）
```

- `bgr8` 每个像素 3 字节（蓝、绿、红），一行有效数据是 `width * 3` 字节；
- 但 `step` 可以**大于** `width * 3`——有些驱动或对齐要求会在行尾补几个字节 padding；
- 所以「第 y 行第 x 个像素的地址」是 `data + y * step + x * 3`，**不能用 `width * 3` 算行偏移**。

`source_node.cpp` 发布前会把视频帧统一转成 `bgr8`，交给 `cv_bridge` 填 `step`。所以你订阅到的一帧在 1440×1080 下是 `step = 4320`、`data` 长度 `4320 * 1080 = 4,665,600` 字节，约 4.4 MiB；按 30 FPS 算，每秒要搬约 140 MB。这就是图像话题必须 best effort、只留最新帧的原因：为了「一帧都不丢」去排队重传，只会让延迟越积越大。

> ⚠️ **注意**：`encoding` 只说明字节怎么解释，**不保证内容是你想要的顺序**。`bgr8` 与 `rgb8` 的 `step`、`width`、数据长度完全一样，只是通道顺序相反。写代码时先看 `encoding`，再用 `cv_bridge` 转成统一格式，别默认它一定是 `bgr8`（回放节点保证是，现场相机驱动不一定）。

### 2.2 CameraInfo：为什么图像和标定必须成对订阅

Image 里**没有内参**。你拿到一个像素坐标 `(u, v)`，想知道它对应的三维方向，必须靠内参矩阵 K 和畸变系数 D。相机驱动（本项目由回放节点模拟）把标定单独发在 `/camera/front/camera_info`，所以识别节点要同时订阅两个话题：图像用来找角点，CameraInfo 用来解算。

CameraInfo 的核心字段：

| 字段 | 含义 |
| --- | --- |
| `height` / `width` | 标定时的图像尺寸 |
| `distortion_model` | 畸变模型，本项目是 `plumb_bob` |
| `D` | 畸变系数数组，`plumb_bob` 是 5 个：k1、k2、t1、t2、k3 |
| `K` | 3×3 内参矩阵，**行主序**展开成 9 个数 |
| `R` | 3×3 矫正矩阵，单目相机是单位阵 |
| `P` | 3×4 投影矩阵，对应**矫正后**图像的内参 |

K 的排布是固定的：

```text
K = [ fx   0   cx ]      K[0]=fx  K[1]=0   K[2]=cx
    [  0  fy   cy ]      K[3]=0   K[4]=fy  K[5]=cy
    [  0   0    1 ]      K[6]=0   K[7]=0   K[8]=1
```

对照 `config/DA3113952.yaml` 里的真实数值（`camera_matrix.data`，行主序）：

- `K[0] = fx = 2584.329166`
- `K[4] = fy = 2581.157610`
- `K[2] = cx = 713.652680`
- `K[5] = cy = 586.329953`
- `D = [-0.153922, 0.143529, 0.000294, 0.000414, 0.000000]`

> ⚠️ **注意**：这份标定的 P 矩阵里 `fx' = 2553.175049`，与 K 的 `fx = 2584.329166` 不相等。P 是「矫正（rectified）图像」的投影矩阵，而回放视频给的是原始畸变图，所以 `solvePnP` 要用 K 和 D，**不要拿 P 当 K 用**——混用会让位姿出现几厘米的系统偏差，还特别难查。

另外，`source_node.cpp` 的 `validate_frame_size()` 会在加载标定后比较宽高：如果 CameraInfo 与视频帧尺寸对不上，直接抛异常停止。把 1440×1080 的标定配到 1280×720 的视频上，K 里每个数都是错的，早停比晚错好。

### 2.3 PoseStamped：位姿为什么要带坐标系和时间

`PoseStamped` = Header + `geometry_msgs/Pose`。`Pose` 两个字段：`position`（x/y/z，单位米）和 `orientation`（四元数 x/y/z/w）。

单独一个 Pose 是没有意义的：「板中心在 (0.12, -0.03, 1.05)」——相对哪里的坐标系？哪个时刻的？所以要用 PoseStamped 包一层：

- `header.frame_id` 回答「相对谁」：本项目固定为 `camera_frame`，也就是相机光学坐标系（X 向右、Y 向下、Z 向前）。
- `header.stamp` 回答「什么时候」：必须是**那帧图像的采样时刻**，不能用解算完成时刻。

为什么不能用 `now()`：从图像进入回调到 `solvePnP` 算完有几十毫秒，位姿描述的是图像曝光那一刻的板子，不是算完那一刻的板子。用 `now()` 会让位姿和图像在时间轴上错开，下游融合或录包对不上账。任务书和 README 都写了「位姿沿用对应图像的时间戳」，这是硬要求。

> ⚠️ **注意**：`geometry_msgs` 的四元数顺序是 `(x, y, z, w)`，`w` 在最后。很多人按数学书的 `(w, x, y, z)` 顺序填，结果姿态看起来「大概对但一直歪」，检查半天查不出来。填完可以验算：`x² + y² + z² + w² ≈ 1`。

### 2.4 QoS：ROS2 里最安静的坑

QoS（Quality of Service）是 DDS 中间件层的传输质量约定，由一组策略组成。每个发布者（publisher）和订阅者（subscription）各带一份 QoS 配置，节点发现时逐条比较：**发布方提供的能力 ≥ 订阅方要求的最低标准**，才建立连接。

关键在于：**不兼容是静默失败**。不会抛异常，不会返回错误码，代码看起来一切正常，就是回调不触发。唯一的线索是中间件可能打一行 warning，或者在 `ros2 topic info -v` 里两端 QoS 对不上。

最常打交道的几项策略：

| 策略 | 取值 | 含义 |
| --- | --- | --- |
| reliability | `RELIABLE` / `BEST_EFFORT` | 必达（可重传）/ 尽力而为（允许丢） |
| durability | `VOLATILE` / `TRANSIENT_LOCAL` | 只发给在线订阅者 / 晚加入的订阅者也能拿到历史数据 |
| history | `KEEP_LAST` + depth / `KEEP_ALL` | 只留最近 N 条 / 全留 |
| deadline、lifespan | 时长 | 多久没消息算超时 / 消息多久过期 |

**可靠性兼容规则**（官方文档的兼容表）：

| 发布方 | 订阅方 | 能收到吗 |
| --- | --- | --- |
| BEST_EFFORT | BEST_EFFORT | ✅ |
| BEST_EFFORT | RELIABLE | ❌ 不兼容 |
| RELIABLE | BEST_EFFORT | ✅ |
| RELIABLE | RELIABLE | ✅ |

口诀：**订阅端只能降低要求，不能提高要求**。发布端是「最大能力」，订阅端是「最低要求」；要求比能力还高，这单就成不了。

> 🎯 **本项目落点**：回放节点 `source_node.cpp` 用 `const auto qos = rclcpp::SensorDataQoS().keep_last(1);` 创建图像和标定两个发布者，也就是 **BEST_EFFORT + KEEP_LAST(1) + VOLATILE**。你的识别节点必须用同款（至少 reliability 是 BEST_EFFORT），否则一帧都收不到。这就是本篇标题的答案。

### 2.5 SensorDataQoS 与 keep_last(1)

`rclcpp::SensorDataQoS()` 是 ROS2 给高频传感器数据准备的预设，官方文档写得很明确：

| 策略 | 值 |
| --- | --- |
| history | Keep last |
| depth | 5 |
| reliability | Best effort |
| durability | Volatile |

等价的显式写法（效果一样，想把意图写清楚时用这种）：

```cpp
rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(1))
                    .best_effort()
                    .durability_volatile();
```

`source_node.cpp` 在预设基础上又调了 `.keep_last(1)`，把队列深度从 5 改成 1。为什么？相机数据只有「最新一帧」有价值：

- depth = 5 时，回调处理慢（比如检测一帧要 60 ms）会让旧帧排队，你拿到的帧越来越旧；
- depth = 1 时，新帧直接覆盖旧帧，永远处理最新一帧，延迟稳定。

发布端和订阅端都要显式设置。QoS 是**两端约定**，只改一头没有用。

### 2.6 时间戳与时间源

`header.stamp` 的类型是 `builtin_interfaces/msg/Time`，两个字段：`int32 sec` + `uint32 nanosec`。rclcpp 里用 `rclcpp::Time` 表示时间，节点里的 `now()` 返回它，并可以隐式转换成消息里的 `Time`——`source_node.cpp` 就是这么写的：`header.stamp = now();`。

两个注意点：

1. **统一用 `this->now()`**：不要用 `std::chrono::system_clock` 自己拼时间，也不要自己拆 sec/nanosec。回放或仿真时，才有机会通过 `use_sim_time` 切到仿真时钟。
2. **时间域要一致**：图像用仿真时钟（`/clock`）、位姿用系统时钟，两个 stamp 不可比，bag 回放时位姿和图像就对不上。验证方法：echo 位姿话题的 stamp，和图像 stamp 比一比。

> 🔀 **版本差异**：消息字段在 ROS2 各发行版间长期稳定（Image、CameraInfo、PoseStamped 多年没变），会变的是**命令行工具的 QoS 默认值**。本机（Ubuntu 26.04 + ROS2 Lyrical）实测：`ros2 topic echo` 的默认 profile 已经是 `sensor_data`，直接 echo 图像能收到；而一些较早的 CLI 版本默认按 RELIABLE 订阅，看 best effort 图像时一帧都没有。**结论：命令行看图像时显式加 `--qos-reliability best_effort`，任何版本都不会错。** 不确定参数就先 `ros2 topic echo --help`。

## 3. 怎么做（动手）

### 3.1 先把消息结构看一遍

```bash
source /opt/ros/humble/setup.bash
ros2 interface show sensor_msgs/msg/Image
ros2 interface show sensor_msgs/msg/CameraInfo
ros2 interface show geometry_msgs/msg/PoseStamped
```

编译了 `interfaces` 包并 source 之后，再看自定义消息：

```bash
ros2 interface show interfaces/msg/BoardObservation
```

不要求背下来，但要能对着输出指出：Image 的 `step` 在哪、CameraInfo 的 `K` 是哪个字段、PoseStamped 的 `header` 在哪。

### 3.2 起回放，观察两端 QoS

```bash
cd ~/HEU-apriltag
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
ros2 launch camera_frame source.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

另开一个终端（新终端记得 source）：

```bash
source /opt/ros/humble/setup.bash
source ~/HEU-apriltag/install/setup.bash
ros2 topic list -t
ros2 topic info -v /camera/front/capture
```

输出大致如下（不同版本的字段可能多一两个）：

```text
Type: sensor_msgs/msg/Image

Publisher count: 1

Node name: camera_frame
Node namespace: /
Endpoint type: PUBLISHER
QoS profile:
  Reliability: BEST_EFFORT
  History (Depth): KEEP_LAST (1)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC

Subscription count: 0
```

看到 `Reliability: BEST_EFFORT` 和 `KEEP_LAST (1)`，就证明发布端是 Sensor Data QoS。再看一帧内容的头部：

```bash
ros2 topic echo --once /camera/front/capture | head -12
```

`head -12` 只会输出 header 部分：`stamp.sec`、`stamp.nanosec` 和 `frame_id: camera_frame`。这个 `frame_id` 后面要原封不动抄进 PoseStamped。

### 3.3 写一个最小订阅者，亲手复现 QoS 不兼容

在 `src/my_recognition/src/` 下新建 `qos_probe.cpp`（`my_recognition` 包按 [ros2/03](./03-功能包-CMake与colcon构建.md) 的方法建好）：

```cpp
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class QosProbe : public rclcpp::Node
{
public:
  explicit QosProbe(const std::string & mode) : Node("qos_probe")
  {
    rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
    if (mode == "reliable") {
      // 故意用 RELIABLE 订阅 BEST_EFFORT 的话题：两端不兼容
      qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    }
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/capture", qos,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
        ++count_;
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "#%ld %ux%u encoding=%s step=%u stamp=%d.%09u frame_id=%s",
          count_, msg->width, msg->height, msg->encoding.c_str(), msg->step,
          msg->header.stamp.sec, msg->header.stamp.nanosec,
          msg->header.frame_id.c_str());
      });
    RCLCPP_INFO(get_logger(), "mode=%s reliability=%s", mode.c_str(),
                mode == "reliable" ? "RELIABLE" : "BEST_EFFORT");
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  long count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::string mode = (argc > 1) ? argv[1] : "sensor";
  rclcpp::spin(std::make_shared<QosProbe>(mode));
  rclcpp::shutdown();
  return 0;
}
```

在 `my_recognition/CMakeLists.txt` 里加：

```cmake
add_executable(qos_probe src/qos_probe.cpp)
target_compile_features(qos_probe PRIVATE cxx_std_17)
ament_target_dependencies(qos_probe rclcpp sensor_msgs)
install(TARGETS qos_probe DESTINATION lib/${PROJECT_NAME})
```

编译运行：

```bash
cd ~/HEU-apriltag
source /opt/ros/humble/setup.bash
colcon build --packages-select my_recognition
source install/setup.bash
# 终端 A 保持 3.2 的回放运行；终端 B：
ros2 run my_recognition qos_probe sensor
ros2 run my_recognition qos_probe reliable
```

预期现象：

- `sensor` 模式每秒打印一行 `#N 1440x1080 encoding=bgr8 step=4320 ...`，N 持续增长；
- `reliable` 模式只打印启动那一行，之后**一行都没有**，终端可能还会出现一条类似 `New publisher discovered on topic '/camera/front/capture', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY` 的告警（具体措辞随 DDS 实现而变，也可能完全不打）。

这个实验值得亲手做一遍：亲眼看一次「不报错也没数据」，以后遇到收不到图，第一反应就会是查 QoS，而不是怀疑网络。

### 3.4 组装 PoseStamped：头必须抄，不能重造

识别节点解算出板中心位置和旋转后，装进消息的代码应该长这样：

```cpp
geometry_msgs::msg::PoseStamped make_pose_stamped(
  const std_msgs::msg::Header & image_header,
  double x, double y, double z,
  const cv::Matx33d & R)
{
  geometry_msgs::msg::PoseStamped out;
  out.header = image_header;        // stamp 与 frame_id 一次性抄齐

  out.pose.position.x = x;
  out.pose.position.y = y;
  out.pose.position.z = z;

  // R（旋转矩阵）→ 四元数 (x, y, z, w)；推导见 opencv/03
  const double trace = R(0, 0) + R(1, 1) + R(2, 2);
  double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    qw = 0.25 * s;
    qx = (R(2, 1) - R(1, 2)) / s;
    qy = (R(0, 2) - R(2, 0)) / s;
    qz = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    qw = (R(2, 1) - R(1, 2)) / s;
    qx = 0.25 * s;
    qy = (R(0, 1) + R(1, 0)) / s;
    qz = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    qw = (R(0, 2) - R(2, 0)) / s;
    qx = (R(0, 1) + R(1, 0)) / s;
    qy = 0.25 * s;
    qz = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    qw = (R(1, 0) - R(0, 1)) / s;
    qx = (R(0, 2) + R(2, 0)) / s;
    qy = (R(1, 2) + R(2, 1)) / s;
    qz = 0.25 * s;
  }
  out.pose.orientation.x = qx;
  out.pose.orientation.y = qy;
  out.pose.orientation.z = qz;
  out.pose.orientation.w = qw;
  return out;
}
```

用的时候：

```cpp
if (pose_ok) {
  pose_pub_->publish(make_pose_stamped(msg->header, center_x, center_y, center_z, R));
}
```

注意三点：`out.header = image_header` 一次抄齐；`center_*` 是**板中心**在相机系下的位置（`tvec` 是板原点、也就是板左下角，要平移，见 [opencv/05](../opencv/05-solvePnP位姿解算.md)）；只有本帧解算成功才发布，失败就保留上次值并发状态消息——这是 README 对 `pose_valid` 与 `STALE` 的要求。


## 4. 本项目落点

> 🎯 **本项目落点**：识别节点的 QoS 与时间戳，直接决定比赛能不能跑起来。

1. **两个订阅都用 Sensor Data QoS**：`/camera/front/capture` 和 `/camera/front/camera_info` 的发布端都是 `SensorDataQoS().keep_last(1)`，订阅端照抄，别用默认 QoS。README 的原话是「图像和标定用 Sensor Data QoS 订阅」。
2. **位姿头抄图像头**：`out.header = msg->header`，`stamp` 是那帧图像的采样时刻，`frame_id` 是 `camera_frame`。只在本帧解算成功时发布。
3. **自己发布的话题 QoS 反而要「高一点」**：订阅端必须和相机发布端兼容，但 `/recognition/board_pose`、`/recognition/debug_image` 是给 rviz2、Foxglove、`ros2 topic echo` 看的，很多工具默认按 RELIABLE 订阅，所以输出用默认 QoS（RELIABLE + KEEP_LAST）最省事——RELIABLE 发布端能被 RELIABLE 和 BEST_EFFORT 两种订阅端接收。
4. **状态消息按注释填**：`input_stale` 表示超过阈值没收到新图，此时 `header.stamp` 用当前 ROS 时间；`last_pose` 与 `last_pose_stamp` 在失效期间不能刷新，`pose_age_sec` 是距上次成功的秒数（首次成功前为 `-1`）。

## 5. 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `New publisher discovered on topic '/camera/front/capture', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY`（措辞随 DDS 变，也可能不打） | 订阅端 RELIABLE，发布端 BEST_EFFORT | 订阅改 `rclcpp::SensorDataQoS().keep_last(1)`；用 `ros2 topic info -v` 对比两端 Reliability |
| 回调完全不触发，终端没有任何报错，`ros2 topic hz` 也测不到频率 | QoS 不兼容，或话题名对不上（多写或少写前导斜杠、命名空间不同） | 先 `ros2 topic list -t` 确认话题名与类型完全一致，再查 QoS；把订阅改成 `SensorDataQoS` 做对照 |
| `ros2 topic echo /camera/front/capture` 一直没有输出 | 命令行默认按 RELIABLE 订阅（旧版本 CLI） | 加 `--qos-reliability best_effort` 再试；或先用 `ros2 topic info -v` 看发布端 QoS |
| `cv_bridge::Exception: Image is wrongly formed: height * step != size ...` | 手工拼 Image 消息时 `step` 填错，或 `data` 被截断 | 别手工拼 `data`，用 `cv_bridge::CvImage(header, "bgr8", mat).toImageMsg()` 生成 |
| Foxglove 或 rviz2 里位姿不显示、停在原点 | `frame_id` 为空或与图像不一致；或发布端 QoS 与工具不兼容 | `out.header = msg->header`；检查 `ros2 topic echo --once` 里 `frame_id` 是否为 `camera_frame` |
| `board_pose` 的 stamp 每次都是解算时刻 | 自己调了 `now()` 而不是抄图像头 | 改成 `out.header = msg->header`，再用 bag 回放对比两个话题的时间戳 |

## 6. 小结

1. **消息是结构、话题是管道、QoS 是传输约定**：名字和类型对上只是第一关，QoS 不兼容照样一帧收不到，而且不报错。
2. **Image 的 `step` 是一行字节数**，不是一行像素数；行地址用「步长 × 行号」算。1440×1080 的 `bgr8` 一帧约 4.4 MiB，`step = 4320`。
3. **CameraInfo 的 K 行主序**：`K[0]=fx`、`K[4]=fy`、`K[2]=cx`、`K[5]=cy`；`D` 是 plumb_bob 5 参数；解算用 K/D，**不要用 P 当 K**。
4. **PoseStamped 的 Header 是刚需**：`frame_id` 说相对谁（`camera_frame`），`stamp` 说哪个时刻（必须抄图像时间戳）；四元数顺序是 `(x, y, z, w)`。
5. **QoS 兼容口诀：订阅要求不能高于发布能力**。BEST_EFFORT 发布 + RELIABLE 订阅 = 收不到；反过来可以。
6. **SensorDataQoS = BEST_EFFORT + KEEP_LAST(5) + VOLATILE**；图像话题再 `.keep_last(1)`，永远只处理最新一帧。
7. **时间戳统一用 `this->now()`**，回放或仿真时才能切 `use_sim_time`；图像和位姿必须在同一个时间域。

## 7. 练习

**练习 1（字段默写与算数）**：运行 `ros2 interface show sensor_msgs/msg/Image`，看完关掉，写出 7 个字段并回答：1440×1080 的 `bgr8` 一帧 `step` 和 `data` 长度各是多少？
验收标准：7 个字段全部写对（header、height、width、encoding、is_bigendian、step、data）；能算出 `step = 4320`、`data = 4,665,600` 字节，并解释为什么不能假设 `step == width * 3`。

**练习 2（QoS 对照实验）**：按 3.3 节编译 `qos_probe`，在回放运行的情况下分别跑 `sensor` 和 `reliable` 两种模式各 10 秒。
验收标准：`sensor` 模式 10 秒内打印不少于 8 行 `#N 1440x1080 encoding=bgr8 step=4320`；`reliable` 模式 10 秒内 0 行数据（可以有启动那行和兼容性告警）；在 qos_probe 仍运行的情况下另开终端执行 `ros2 topic info -v /camera/front/capture`，能在 Subscription 段看到两种 QoS 的差异，并用自己的话解释哪一端「要求更高」。

**练习 3（位姿头检查）**：启动回放和你的识别节点，把 `/recognition/board_pose` 的 header 与同帧图像对比。
验收标准：`ros2 topic echo --once /recognition/board_pose` 输出里 `frame_id: camera_frame`，且 `stamp` 与 `ros2 topic echo --once /camera/front/capture | head -12` 里最近一帧的 stamp 对得上（板子可见时允许差一两帧，不允许差出解算耗时之外的一整段系统时钟偏差）；板子移出画面后 `ros2 topic hz /recognition/board_pose` 降为 0（或按你实现的 STALE 策略停止发布）。

---

**下一篇**：[06-cv_bridge图像管线.md](./06-cv_bridge图像管线.md) —— 消息看懂了，接下来把 Image 变成能交给 OpenCV 处理的 `cv::Mat`，再把画好的调试图变回 Image 发出去。