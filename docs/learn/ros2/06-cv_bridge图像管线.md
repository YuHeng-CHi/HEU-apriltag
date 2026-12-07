# cv_bridge 图像管线：ROS2 的 Image 怎么变成 cv::Mat（含编码踩坑）

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1.5 小时（读 40 分钟 + 写节点跑通 50 分钟） |
> | 难度 | ★★☆ |
> | 前置知识 | [ros2/05 消息类型与 QoS](./05-消息类型与QoS.md)：知道 Image 的字段与 Sensor Data QoS；[opencv/01 Mat 内存模型与图像基础](../opencv/01-Mat内存模型与图像基础.md)：知道 rows/cols/type 与深拷贝浅拷贝 |
> | 对应《动手学ROS2》 | 第 3 章 入门篇「话题之 RCLCPP 实现」；第 10 章 基础篇「图像常见格式及存储」 |
> | 学完你能做到 | ① 说清 toCvShare / toCvCopy / toImageMsg 各自拷不拷贝；② 写出 Image→cv::Mat→画图→Image 的完整节点并跑通；③ 定位 encoding 错、step 错、版本冲突三类最常见错误 |

**先说结论**：ROS2 话题里流动的是 `sensor_msgs/msg/Image`，OpenCV 只认 `cv::Mat`，中间必须过一次 `cv_bridge`。这一步做错，轻则红蓝互换，重则一运行就抛异常——而且报错信息往往只有一行，不看完源码根本不知道它在说什么。

## 1. 是什么

一句话定义：**cv_bridge 是 ROS2 官方提供的「图像翻译官」，负责 `sensor_msgs/msg/Image` 与 `cv::Mat` 的双向转换，并替你处理 encoding、行对齐（step）与字节序。**

本项目的完整链路（两个包各占一半）：

```text
视频文件 ──cv::VideoCapture──► cv::Mat (BGR)
    │  camera_frame 节点：cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg()
    ▼
/camera/front/capture  sensor_msgs/msg/Image
    │  识别节点：cv_bridge::toCvCopy(msg, "bgr8")
    ▼
cv::Mat (bgr8) ──ArUco/ChArUco 检测、solvePnP、画图──► cv::Mat（调试图）
    │  cv_bridge::CvImage(header, "bgr8", vis).toImageMsg()
    ▼
/recognition/debug_image  sensor_msgs/msg/Image ──► rqt_image_view / Foxglove
```

cv_bridge 的核心就三件套：

| API | 方向 | 是否拷贝 | 返回类型 | 用在哪 |
| --- | --- | --- | --- | --- |
| `toCvShare(msg, "bgr8")` | Image→Mat | 编码相同则零拷贝 | `CvImageConstPtr` | 只读操作（aruco 检测） |
| `toCvCopy(msg, "bgr8")` | Image→Mat | 一定拷贝 | `CvImagePtr` | 要改像素、要画图 |
| `CvImage(header, enc, mat).toImageMsg()` | Mat→Image | 一定拷贝 | `Image::SharedPtr` | 发布调试图 |

补充一句：如果订阅的是压缩图像话题（`sensor_msgs/msg/CompressedImage`），cv_bridge 也提供了同名的 `toCvCopy` 重载，本篇不展开，先把它当「同一个翻译官支持第二种包裹」记住即可。

注意 `CvImage` 不是消息，它只是 `header + encoding + cv::Mat` 三个东西的容器，作用是把「时间戳来自哪、像素怎么解释、数据在哪」打包起来完成转换。

## 2. 为什么（原理）

### 2.1 为什么不能 `reinterpret_cast<cv::Mat>` 硬转

两边的内存模型不一样：

- ROS 的 Image 是「width/height/step/encoding + 一维 `data`」，字节怎么解释由 `encoding` 字符串决定；
- `cv::Mat` 是「rows/cols/type + step + data 指针 + 引用计数」，它不认识 `encoding`，只认 `CV_8UC3` 这种类型码。

硬转意味着你要自己回答：这串字节是 BGR 还是 RGB？每行多少字节？字节序对不对？消息什么时候释放？任何一题答错，就是花屏、颜色错或段错误。

cv_bridge 内部做的正是这件事（`matFromImage` 的核心两行）：

```cpp
int type = getCvType(source.encoding);   // "bgr8" → CV_8UC3
cv::Mat mat(source.height, source.width, type,
            const_cast<uchar *>(&source.data[0]), source.step);
```

但它会多查两道，任何一道不过就抛 `cv_bridge::Exception`：

1. `step < width * byte_depth * num_channels`：行太短，装不下像素；
2. `height * step != data.size()`：数据长度和声明的尺寸对不上。

真实报错长这样：`Image is wrongly formed: step < width * byte_depth * num_channels  or  1440 != 1440 * 1 * 3`、`Image is wrongly formed: height * step != size  or  1080 * 4320 != 4640000`。

> ⚠️ **注意**：`step` 允许大于 `width * 每像素字节数`（行尾 padding），所以来自 ROS 的 Mat **可能不连续**，`img.isContinuous()` 可能是 `false`。别对这样的 Mat 做「假设连续」的线性指针遍历；用 `img.ptr<uchar>(y)` 取行首，或者 `clone()` 一份再用。

### 2.2 toCvShare 与 toCvCopy：拷贝的是内存，也是责任

`toCvCopy`：新申请一块内存，把字节拷进去，编码不同时顺便做颜色转换。代价是每帧一次分配加一次拷贝——1440×1080 bgr8 一帧 4.4 MiB，30 FPS 下约 140 MB/s。现代机器吃得下，但检测本来就吃 CPU 时，这笔开销能省则省。

`toCvShare`：编码相同时直接让 `cv::Mat` 的 data 指针指向消息里的数组，零拷贝；返回 `CvImageConstPtr`，内部用 `tracked_object_` 持有消息的 `shared_ptr`，保证你用完之前消息不被回收。代价是**返回的 Mat 是只读的**，源码注释写得很直白：转换结果「cannot be modified, as that could modify the source data」。

用错的表现：

- 直接对 `toCvShare` 的结果画图：编译报错，类似 `passing 'const cv::Mat' as 'this' argument discards qualifiers`；
- 用 `const_cast` 硬改：数据确实改了，但那是 DDS 的消息内存，可能被复用或释放，轻则调试图花屏，重则崩溃。

正确姿势：**只读检测用 share，要画图先 `clone()`**。

```cpp
cv_bridge::CvImageConstPtr shared = cv_bridge::toCvShare(msg, "bgr8");
const cv::Mat & src = shared->image;   // 只读：检测、解算都可以
cv::Mat canvas = src.clone();          // 要画框画圆，先克隆一份
```

还有一个容易忽略的生命周期问题：`toCvShare` 返回的 Mat 之所以安全，是因为 `CvImageConstPtr` 内部持有消息的 `shared_ptr`。如果你只把 `cv::Mat` 拆出来、存成成员变量带出回调，等消息被 DDS 回收，这个 Mat 的 data 指针就悬空了。要跨回调保存图像，老老实实 `clone()`；`toCvCopy` 的 Mat 自带内存，没有这个风险。

反过来，`toImageMsg()` **一定拷贝**：返回消息里的 `data` 是 Mat 的副本（源码注释原文：the returned sensor_msgs::msg::Image message contains a copy of the image data），没有零拷贝版本。所以「发调试图」这次拷贝省不掉；能省的是消息对象的分配——`source_node.cpp` 的写法值得照抄：

```cpp
auto image = std::make_unique<sensor_msgs::msg::Image>();
cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg(*image);  // 填进已有对象
image_pub_->publish(std::move(image));                        // 所有权移交给 rclcpp
```

### 2.3 编码映射与颜色

cv_bridge 用 `encoding` 决定 `cv::Mat` 的类型（源码 `getCvType`）：

| encoding | cv::Mat 类型 | 每像素字节 | 常见来源 |
| --- | --- | --- | --- |
| `bgr8` | `CV_8UC3` | 3 | OpenCV 默认、本项目回放节点 |
| `rgb8` | `CV_8UC3` | 3 | 部分相机驱动 |
| `mono8` | `CV_8UC1` | 1 | 灰度相机 |
| `mono16` | `CV_16UC1` | 2 | 深度/红外 |
| `bgra8`、`rgba8` | `CV_8UC4` | 4 | 带 alpha 的图像 |
| `yuv422_yuy2` | `CV_8UC2` | 2 | 部分 USB 相机 |

关键点：`bgr8` 和 `rgb8` 转出来的 Mat **类型、长度、step 完全一样，只有通道顺序相反**。而 OpenCV 的 `cv::Scalar` 按 BGR 解释，所以「收到 rgb8 却当 bgr8 用」的典型现象是：红色箭头画出来是蓝色，绿蓝互换。

另外，当消息的 `is_bigendian` 与本机字节序不一致时，cv_bridge 会复制一份并交换字节顺序——它不只替你处理「颜色顺序」，也处理「字节顺序」，这是自己硬转最容易漏掉的一点。

避免办法是**显式写目标编码**：`toCvCopy(msg, "bgr8")` 或 `toCvShare(msg, "bgr8")`。编码不同时 cv_bridge 会自动 `cvtColor`（GRAY↔BGR/RGB、RGB↔BGR、加/去 alpha 都支持）；不支持的一对会抛 `Unsupported conversion from [x] to [y]`，不认识的编码字符串抛 `Unrecognized image encoding [x]`。

> 🎯 **本项目落点**：回放节点发布时写死 `encoding = "bgr8"`（`source_node.cpp` 里 `cv_bridge::CvImage(header, "bgr8", bgr)`），所以识别节点用 `toCvCopy(msg, "bgr8")` 是零转换；但现场海康相机的驱动不保证，最好先看 `msg->encoding`，不是 `bgr8` 就交给 cv_bridge 转，别默认。

### 2.4 为什么节点里不要 `cv::imshow`

三个理由：

1. **WSL 默认没有窗口**：`cv::imshow` 直接抛 `The function is not implemented. Rebuild the library with Windows, GTK+ 2.x or Cocoa support.`，或者卡在 `cannot open display`。
2. **阻塞执行器**：`imshow` 加 `waitKey(0)` 会把回调卡住，`rclcpp::spin` 转不动，后续帧全积压；`waitKey(1)` 也最好别塞在回调里。
3. **没法远程看、没法录包、没法现场演示**：而把调试图发成话题，Foxglove、rqt_image_view、rosbag 全都能用。

所以本项目统一走 `/recognition/debug_image`。真要临时用 imshow，至少 `cv::namedWindow` + `cv::waitKey(1)`，当作一次性调试手段。

### 2.5 cv_bridge 与 OpenCV：版本必须配套

cv_bridge 是薄封装，编译时链接系统 OpenCV。如果节点用另一份 OpenCV（例如自己源码装的 4.10）去 include 和链接，而 cv_bridge 是用 4.5.4 编的，会出现两类故障：链接期 `undefined reference to 'cv::...'`，或运行期直接段错误。

三条检查命令：

```bash
dpkg -l | grep -i libopencv-dev                          # 系统 OpenCV 版本
ldd /opt/ros/humble/lib/libcv_bridge.so | grep opencv    # cv_bridge 链接的版本
pkg-config --modversion opencv4                          # 当前环境找到的版本
```

版本对不上就统一用 apt 那一套；4.5.4 时代要 aruco 就装 `libopencv-contrib-dev`，不要把第二份 OpenCV 装进 `/usr/local`。

> 🔀 **版本差异**：本篇用到的绘图函数在 4.5.4 与 4.10 中**签名完全一致**（官方文档核对：`void cv::circle(InputOutputArray, Point, int, const Scalar&, int thickness=1, int lineType=LINE_8, int shift=0)`、`void cv::putText(InputOutputArray, const String&, Point, int fontFace, double fontScale, Scalar, int thickness=1, int lineType=LINE_8, bool bottomLeftOrigin=false)`，见 [4.5.4 文档](https://docs.opencv.org/4.5.4/d6/d6e/group__imgproc__draw.html) 与 [4.x 文档](https://docs.opencv.org/4.x/d6/d6e/group__imgproc__draw.html)）。真正随版本变化的是 **cv_bridge 的头文件名与 CMake 链接方式**：
> - **OpenCV 4.5.4 时代（Ubuntu 22.04 + Humble，cv_bridge 3.x）**：`#include <cv_bridge/cv_bridge.h>`；CMake 用 `find_package(cv_bridge REQUIRED)` + `ament_target_dependencies(... cv_bridge)`；aruco 在 `libopencv-contrib-dev` 里。
> - **OpenCV 4.10 时代（Ubuntu 26.04 + Lyrical，cv_bridge 4.1.0 实测）**：头文件只有 `#include <cv_bridge/cv_bridge.hpp>`（本机 `/opt/ros/lyrical/include/cv_bridge/cv_bridge/` 下实测没有 .h）；官方 README 推荐 `target_link_libraries(target PRIVATE cv_bridge::cv_bridge)`（本机实测该 imported target 存在）；aruco 已并入主仓 `objdetect`。
>
> 两版写法各给一版，改版本时照着换：

```cpp
// ===== OpenCV 4.5.4 + cv_bridge 3.x（Humble）=====
#include <cv_bridge/cv_bridge.h>

cv::circle(img, cv::Point(640, 540), 60, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
cv::putText(img, "debug", cv::Point(40, 80), cv::FONT_HERSHEY_SIMPLEX,
            1.2, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
```

```cpp
// ===== OpenCV 4.10 + cv_bridge 4.x（Lyrical）=====
#include <cv_bridge/cv_bridge.hpp>

cv::circle(img, cv::Point(640, 540), 60, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
cv::putText(img, "debug", cv::Point(40, 80), cv::FONT_HERSHEY_SIMPLEX,
            1.2, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
```

```cmake
# ===== cv_bridge 3.x（Humble）=====
find_package(cv_bridge REQUIRED)
ament_target_dependencies(debug_draw_node rclcpp sensor_msgs cv_bridge)

# ===== cv_bridge 4.x（Lyrical 实测可用）=====
find_package(cv_bridge REQUIRED)
target_link_libraries(debug_draw_node PRIVATE cv_bridge::cv_bridge)
```

## 3. 怎么做（动手）

### 3.1 依赖确认

```bash
# 方案 A：Ubuntu 22.04 + ROS2 Humble
sudo apt install ros-humble-cv-bridge ros-humble-rqt-image-view
source /opt/ros/humble/setup.bash
ros2 pkg prefix cv_bridge
pkg-config --modversion opencv4        # 期望 4.5.4
```

看到 cv_bridge 的安装路径和 OpenCV 版本，就可以往下写代码了。

### 3.2 一个完整可编译的画图节点

包还是 [ros2/03](./03-功能包-CMake与colcon构建.md) 里建的 `my_recognition`，新建 `src/debug_draw_node.cpp`：

```cpp
#include <memory>
#include <string>
#include <utility>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace my_recognition
{
class DebugDrawNode : public rclcpp::Node
{
public:
  DebugDrawNode() : Node("debug_draw_node")
  {
    // 订阅端必须和回放节点一致：Sensor Data QoS + 只要最新一帧
    const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/capture", image_qos,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) { on_image(msg); });

    // 调试图是给人和工具看的，发布端用 RELIABLE，rqt/Foxglove 不用改 QoS
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/recognition/debug_image", rclcpp::QoS(5));
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    if (msg->encoding != "bgr8") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "期望 bgr8，实际收到 %s（用 cv::cvtColor 或换驱动编码）", msg->encoding.c_str());
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败: %s", error.what());
      return;
    }

    cv::Mat & bgr = cv_ptr->image;
    cv::circle(bgr, cv::Point(bgr.cols / 2, bgr.rows / 2), 60,
               cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::putText(bgr, "cv_bridge OK", cv::Point(40, 80),
                cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);

    auto out_msg = std::make_unique<sensor_msgs::msg::Image>();
    cv_bridge::CvImage(msg->header, "bgr8", bgr).toImageMsg(*out_msg);
    debug_pub_->publish(std::move(out_msg));

    ++frame_count_;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "已处理 %ld 帧：%ux%u step=%u", frame_count_, msg->width, msg->height, msg->step);
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  long frame_count_ = 0;
};
}  // namespace my_recognition

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<my_recognition::DebugDrawNode>());
  rclcpp::shutdown();
  return 0;
}
```

这段代码里有四个要点，和后面报错表一一对应：

1. 订阅 QoS 用 `SensorDataQoS().keep_last(1)`，否则和回放节点不兼容（[ros2/05](./05-消息类型与QoS.md)）。
2. 进来先看 `encoding`，不是 `bgr8` 就不硬处理。
3. `toCvCopy` 包在 `try/catch` 里，因为 step/长度不对时它会抛 `cv_bridge::Exception`。
4. 发布时用 `CvImage(msg->header, ...)`：`header` 原样沿用，时间戳和 `frame_id` 都不会丢。

想亲手验证 `step` 与 `data` 的关系，起回放后看一眼原始消息：

```bash
ros2 topic echo --once /camera/front/capture | head -14
```

你会看到 `height: 1080`、`width: 1440`、`encoding: bgr8`、`step: 4320`；`4320 ÷ 1440 = 3`，正好是 bgr8 的每像素字节数。如果 `step` 不是 3 的整数倍，或者 `data` 长度不等于 `step × height`，就是驱动或手工拼消息出了问题。

### 3.3 CMakeLists 与 package.xml

`package.xml` 关键几行：

```xml
<buildtool_depend>ament_cmake</buildtool_depend>
<depend>rclcpp</depend>
<depend>sensor_msgs</depend>
<depend>cv_bridge</depend>
<depend>libopencv-dev</depend>
<exec_depend>rqt_image_view</exec_depend>
```

`CMakeLists.txt` 关键片段（完整骨架见 [ros2/03](./03-功能包-CMake与colcon构建.md)）：

```cmake
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_executable(debug_draw_node src/debug_draw_node.cpp)
target_compile_features(debug_draw_node PRIVATE cxx_std_17)
target_compile_options(debug_draw_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(debug_draw_node rclcpp sensor_msgs cv_bridge)
target_include_directories(debug_draw_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(debug_draw_node ${OpenCV_LIBS})

install(TARGETS debug_draw_node DESTINATION lib/${PROJECT_NAME})
ament_package()
```

### 3.4 编译、运行、看图

```bash
cd ~/HEU-apriltag
source /opt/ros/humble/setup.bash
colcon build --packages-select my_recognition
source install/setup.bash
```

三个终端，从回放到看图：

```bash
# 终端 1：回放视频与标定
ros2 launch camera_frame source.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"

# 终端 2：画图节点
ros2 run my_recognition debug_draw_node

# 终端 3：看图
ros2 run rqt_image_view rqt_image_view
```

在 rqt_image_view 左上角选 `/recognition/debug_image`，应该看到画面中央一个绿色圆圈、左上角一行红色文字，位置随视频变化。再用命令确认频率与图像输入一致：

```bash
ros2 topic hz /camera/front/capture
ros2 topic hz /recognition/debug_image
```

两条频率都约等于视频 FPS（回放节点按视频帧率定时发布），说明管线没有丢帧、也没有积压。

### 3.5 零拷贝版本与耗时对比

如果节点只做检测不改图（比如把图喂给 aruco），把 3.2 的 `toCvCopy` 换成 `toCvShare`：

```cpp
cv_bridge::CvImageConstPtr shared;
try {
  shared = cv_bridge::toCvShare(msg, "bgr8");
} catch (const cv_bridge::Exception & error) {
  RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败: %s", error.what());
  return;
}
const cv::Mat & bgr = shared->image;   // 只读，别画图
```

想量化差距，加一段计时（需要 `#include <chrono>`）：

```cpp
const auto t0 = std::chrono::steady_clock::now();
auto cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
const auto t1 = std::chrono::steady_clock::now();
RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "toCvCopy 耗时 %.3f ms",
  std::chrono::duration<double, std::milli>(t1 - t0).count());
```

1440×1080 一帧的拷贝在本机通常在毫秒级（具体随机器，不做绝对承诺）；重点不是绝对值，而是理解「拷贝一次就是一次内存带宽」，调用频率高了就要考虑 share。

## 4. 本项目落点

> 🎯 **本项目落点**：识别节点的图像管线 = 订阅 → 转 Mat → 检测/解算 → 画图 → 转回 Image 发布。

1. **订阅端**：`/camera/front/capture` 用 `SensorDataQoS().keep_last(1)`，`/camera/front/camera_info` 同理；K 和 D 从 CameraInfo 话题取，**不在 Image 里**。
2. **转换端**：先检查 `encoding`，再用 `toCvCopy(msg, "bgr8")` 拿一份可写的 Mat；只读检测可以换 `toCvShare(msg, "bgr8")`，需要画图时先 `clone()`。
3. **处理端**：ArUco/ChArUco 检测（[opencv/04](../opencv/04-ArUco与ChArUco检测.md)）、solvePnP（[opencv/05](../opencv/05-solvePnP位姿解算.md)）、画 ID/边框/三轴/板中心 XYZ（[opencv/06](../opencv/06-板中心与坐标轴可视化.md)）。
4. **发布端**：`cv_bridge::CvImage(msg->header, "bgr8", vis).toImageMsg(*out)`，header 沿用图像头，发布到 `/recognition/debug_image`（bgr8）。调试图上要有：marker ID 与边框、红绿蓝三轴、板中心 XYZ（米），解算失败时显示 `STALE` 与经过秒数——这些是 README 明确要求的验收点。调试图的频率要和图像输入一致，不要另开一个定时器制造额外延迟。

回放节点 `source_node.cpp` 里的这几行可以当作发布端标准答案：

```cpp
std_msgs::msg::Header header;
header.stamp = now();
header.frame_id = "camera_frame";
auto image = std::make_unique<sensor_msgs::msg::Image>();
cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg(*image);
image_pub_->publish(std::move(image));
```

## 5. 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `fatal error: cv_bridge/cv_bridge.h: No such file or directory` | 没装 cv_bridge；或 package.xml/CMakeLists 漏了依赖；或在新版 cv_bridge（4.x）上照抄了旧头文件名 | 方案 A 装 `ros-humble-cv-bridge`；新版改成 `#include <cv_bridge/cv_bridge.hpp>`，先用 `ls $(ros2 pkg prefix cv_bridge)/include/cv_bridge/cv_bridge/` 看实际文件名 |
| `cv_bridge::Exception: Unrecognized image encoding [bgr888]` | 相机驱动发的 `encoding` 字符串 cv_bridge 不认识 | `ros2 topic echo --once /camera/front/capture \| head -12` 看实际 encoding，在驱动里配成标准编码，或自己按字节格式转换 |
| `cv_bridge::Exception: Image is wrongly formed: height * step != size  or  1080 * 4320 != 4640000` | 手工拼 Image 消息时 `step` 填错、`data` 截断，或 resize 后忘了同步更新 width/step | 别手拼 `data`，用 `cv_bridge::CvImage(header, "bgr8", mat).toImageMsg()` 生成 |
| `cv_bridge::Exception: Image is wrongly formed: step < width * byte_depth * num_channels` | `step` 填成了像素宽度而不是字节宽度 | 对 `bgr8`：`step = width * 3`；别忘了很多驱动还有行尾 padding |
| 调试图颜色不对（红画成蓝） | 把 `rgb8` 当 `bgr8` 用，通道顺序错 | 转换时显式写目标编码 `toCvCopy(msg, "bgr8")`，让 cv_bridge 做 RGB→BGR |
| `undefined reference to 'cv::circle(...)'` 或运行时 Segfault | 节点用的 OpenCV 与 cv_bridge 链接的 OpenCV 不是同一份 | 统一用 apt 的 OpenCV；用 `ldd ...libcv_bridge.so \| grep opencv` 与 `pkg-config --modversion opencv4` 对照 |
| `The function is not implemented. Rebuild the library with Windows, GTK+ 2.x or Cocoa support.` | WSL 里没有 GUI，`cv::imshow` 无法创建窗口 | 不要在节点里 imshow；发布 `/recognition/debug_image`，用 rqt_image_view 或 Foxglove 看 |
| rqt_image_view 里调试图黑屏、话题有数据 | 发布端 QoS 与工具订阅 QoS 不兼容（发布 BEST_EFFORT、工具按 RELIABLE 订阅） | 调试图发布端用 `rclcpp::QoS(5)`（RELIABLE）；或先把发布改成 Sensor Data QoS 对照验证 |

## 6. 小结

1. **cv_bridge 是 Image 与 cv::Mat 之间唯一的正规通道**：它替你处理 encoding、step、字节序，别自己 reinterpret_cast。
2. **三件套分工**：`toCvShare` 零拷贝只读、`toCvCopy` 拷贝可写、`CvImage(...).toImageMsg()` 一定拷贝（Mat→Image 没有零拷贝路径）。
3. **encoding 决定 Mat 类型与通道顺序**：`bgr8`/`rgb8` 都是 `CV_8UC3`，只是通道顺序相反；转换时显式写目标编码最保险。
4. **step 是行字节数、允许大于 width × 每像素字节数**：来自 ROS 的 Mat 可能不连续，不要假设 `isContinuous()` 为真。
5. **节点里不玩 imshow**：WSL 无窗口、阻塞执行器、没法远程看；统一发 `debug_image` 用 rqt_image_view / Foxglove。
6. **cv_bridge 与 OpenCV 必须同源**：混用两份 OpenCV 会链接失败或崩溃；用 `ldd` 和 `pkg-config` 核对版本。
7. **两版差异在头文件和 CMake**：4.5.4 用 `.h` + `ament_target_dependencies`；新版 cv_bridge 4.x 用 `.hpp` + `cv_bridge::cv_bridge`；绘图函数本身两版一样。
8. **发布端的 header 要沿用图像 header**：`CvImage(msg->header, "bgr8", vis).toImageMsg(*out)`，时间戳与 `frame_id` 一起带走。

## 7. 练习

**练习 1（跑通闭环）**：按 3.2～3.4 节编译并运行 `debug_draw_node`，在 rqt_image_view 里看到绿圈与红字。
验收标准：`ros2 topic hz /camera/front/capture` 与 `ros2 topic hz /recognition/debug_image` 频率都约等于视频 FPS；rqt_image_view 里选 `/recognition/debug_image` 能看到画面中央绿圈、左上角红字；终端每秒打印一行 `已处理 N 帧：1440x1080 step=4320`。

**练习 2（拷贝代价对比）**：把节点里的 `toCvCopy` 分别换成 `toCvCopy` 与 `toCvShare`，打印单帧耗时，各统计 10 帧取平均。
验收标准：能给出两个平均耗时数字（单位 ms）；能解释为什么 `toCvShare` 更快、为什么用 `toCvShare` 时不能直接画图；代码里用 `clone()` 后再画，程序不崩、调试图正常。

**练习 3（编码动手实验）**：故意把发布端的编码写成 `"rgb8"`（Mat 内容仍是 bgr8），观察调试图颜色；再改回 `"bgr8"`。
验收标准：能描述红/绿/蓝发生了怎样的互换，并说明原因（`bgr8` 与 `rgb8` 内存布局相同、通道顺序相反）；能指出正确做法是转换时显式指定 `toCvCopy(msg, "bgr8")`，而不是在发布端乱写 encoding。

---

**下一篇**：[07-launch文件与参数编排.md](./07-launch文件与参数编排.md) —— 管线跑通后，用一条 launch 命令把回放、识别节点和参数一次拉起来。