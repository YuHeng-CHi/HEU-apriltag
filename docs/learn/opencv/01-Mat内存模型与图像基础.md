# cv::Mat 彻底搞懂：内存模型、深浅拷贝、ROI 与调试图绘制（C++）

> **导读信息卡**
>
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1 小时（阅读约 40 分钟 + 动手约 20 分钟） |
> | 难度 | ★☆☆ |
> | 前置知识 | C++ 指针与引用、类的成员函数；建议先读《[01-环境搭建-WSL2与ROS2Humble](../ros2/01-环境搭建-WSL2与ROS2Humble.md)》与《[02-节点话题与执行器](../ros2/02-节点话题与执行器.md)》 |
> | 对应《动手学ROS2》章节 | 第 10 章 基础篇-图像常见格式及存储（选读，图像与内存概念同源） |
> | 学完你能做到 | ① 说清 cv::Mat 的矩阵头与数据块关系，并能解释 `Mat b = a;` 与 `a.clone()` 的区别；② 用 `at<T>` / `ptr<T>` 正确遍历像素，算出任意图像的 `step`、`elemSize`、`channels`；③ 用绘图 API 在调试图上画框、画箭头、写英文文字，并保证不污染原始帧 |

## 1. 是什么

**一句话定义**：`cv::Mat` 是 OpenCV 的图像容器，它把「描述这张图的**矩阵头**」和「真正存放像素的**数据块**」分开存放，并用**引用计数**管理数据块的生死。

把 `cv::Mat` 想成一张**图书馆的索引卡**：卡片上写着书名、页数、放在几号书架（数据指针），但卡片本身不装书。复印一张卡片（浅拷贝），两个人看到的还是同一本书；把书整本复印一份（深拷贝），才是两本互不影响的书。OpenCV 里大部分「我明明只改了副本，原图怎么变了」的 bug，都来自这个设计。

### 1.1 Mat 的四要素

一张 480×640 的彩色图，用 `cv::Mat a(480, 640, CV_8UC3);` 创建后，它的关键成员如下（右边是真实跑出来的值）：

| 成员 | 实测值 | 含义 |
| --- | --- | --- |
| `rows` / `cols` | 480 / 640 | 行数（高）、列数（宽），单位是**像素**，不是字节 |
| `type()` | 16 | 数据类型编码，16 就是 `CV_8UC3`（8 位无符号 × 3 通道） |
| `step[0]` | 1920 | 一行占多少**字节**：640 像素 × 3 字节 = 1920 |
| `step[1]` | 3 | 一个像素占多少字节，等于 `elemSize()` |
| `data` | 指针 | 指向数据块第一个字节（第 0 行第 0 列） |
| `u` | 指针 | 指向引用计数，浅拷贝们共用一个计数 |
| `total()` | 307200 | 像素总数 = rows × cols，**不含通道** |

内存示意图（左边是栈上的头，右边是堆上的像素）：

```text
        cv::Mat a（矩阵头，约 100 字节）               数据块（堆内存，480×1920 字节）
   ┌──────────────────────────────────┐        ┌──────────────────────────────┐
   │ rows=480  cols=640  type=16      │        │ 第 0 行: B G R B G R ...     │
   │ step[0]=1920  step[1]=3          │        │ 第 1 行: B G R B G R ...     │
   │ data ────────────────────────────┼───────▶│ ...                          │
   │ u ──────────────▶ 引用计数 = 1   │        │ 第 479 行                    │
   └──────────────────────────────────┘        └──────────────────────────────┘
```

记住两点：**头小数据大**；**头里存的是指针，不是像素**。所以拷贝 `Mat` 变量只拷头，代价是常数时间。

### 1.2 type 是「深度 + 通道数」打包成的一个整数

很多人以为 `CV_8UC3` 是一个枚举，其实它是一个用宏拼出来的整数：深度 `CV_8U` 占低 3 位（值为 0），通道数减一占高位，所以 `CV_8UC3 = 0 + ((3-1) << 3) = 16`。围绕它有一组访问函数，必须分清：

| 函数 | 480×640、CV_8UC3 的返回值 | 说明 |
| --- | --- | --- |
| `depth()` | 0（即 `CV_8U`） | 只看单通道的数据类型 |
| `channels()` | 3 | 通道数 |
| `elemSize()` | 3 | 一个像素多少字节 |
| `elemSize1()` | 1 | 一个通道多少字节 |
| `step[0]` | 1920 | 一行多少字节，ROI 时尤其重要 |
| `total()` | 307200 | 像素数，不是元素数 |
| `isContinuous()` | true | 数据是否一整块连续存放 |

因此一张图占的内存是 `total() * elemSize()` 字节。本项目的输入是 1440×1080、三通道，所以一帧就是 1440 × 1080 × 3 = 4 665 600 字节，约 **4.45 MiB**。这个数后面算内存预算时还要用。

### 1.3 引用计数：为什么赋值这么便宜

`Mat` 的头里有个 `u` 指针，指向与数据块同一块分配区里的引用计数。每当发生一次浅拷贝（赋值、传参、取 ROI），计数加一；每当一个 `Mat` 析构或 `release()`，计数减一；减到 0 才真正释放像素内存。

赋值很便宜，但**共享**很危险：两个变量指向同一块像素。下面用代码演示（输出为 OpenCV 4.10.0 + Ubuntu 26.04 实测）。

## 2. 为什么（原理）

### 2.1 浅拷贝与深拷贝：`b = a` 到底发生了什么

```cpp
#include <opencv2/opencv.hpp>
#include <iostream>

int main() {
  cv::Mat a(2, 3, CV_8UC3, cv::Scalar(0, 0, 0));  // 2 行 3 列，全黑

  cv::Mat b = a;                                   // 浅拷贝：b 和 a 共用数据
  b.at<cv::Vec3b>(0, 0) = cv::Vec3b(0, 0, 255);    // 只改 b 的第 0 行第 0 列

  std::cout << "a(0,0) = " << a.at<cv::Vec3b>(0, 0) << std::endl;
  std::cout << "a.u = " << a.u << "  b.u = " << b.u << std::endl;
  std::cout << "a.data == b.data ? " << (a.data == b.data) << std::endl;

  cv::Mat c = a.clone();                           // 深拷贝：c 拥有自己的数据
  c.at<cv::Vec3b>(0, 0) = cv::Vec3b(255, 0, 0);
  std::cout << "a(0,0) after c change = " << a.at<cv::Vec3b>(0, 0) << std::endl;
  return 0;
}
```

大致输出如下：

```text
a(0,0) = [0, 0, 255]
a.u = 0x55d5c2e1a2f0  b.u = 0x55d5c2e1a2f0
a.data == b.data ? 1
a(0,0) after c change = [0, 0, 255]
```

注意三件事：**改 `b` 会改到 `a`**；`a.u` 与 `b.u` 是同一个地址（共用引用计数）；`clone()` 出的 `c` 有自己的数据，怎么改都不影响 `a`。另外 `copyTo` 也是深拷贝，但它允许附带掩码或类型转换；不确定时用 `clone()` 语义最直白。

> ⚠️ **注意**：不要用 `cv::Mat b(a);` 或 `cv::Mat b = a;` 去「备份」一帧图。它只是多了一个访问同一块像素的视图，等原始缓冲被下一帧覆盖时，你的「备份」也跟着变。要备份就 `clone()`。

### 2.2 ROI 是视图，不是拷贝：经典的「改 ROI 改坏原图」

取子区域很常用，也最容易踩坑：

```cpp
#include <opencv2/opencv.hpp>
#include <iostream>

int main() {
  cv::Mat a(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::Mat roi = a(cv::Rect(10, 10, 20, 20));  // 从 (10,10) 开始，宽 20 高 20

  std::cout << "roi.step[0] = " << roi.step[0] << std::endl;      // 1920，不是 60
  std::cout << "roi.data - a.data = " << (roi.data - a.data) << std::endl;
  std::cout << "roi.isContinuous() = " << roi.isContinuous() << std::endl;

  roi.setTo(cv::Scalar(0, 255, 0));           // 把 ROI 涂绿
  std::cout << "a(10,10) = " << a.at<cv::Vec3b>(10, 10) << std::endl;

  cv::Mat safe = a(cv::Rect(10, 10, 20, 20)).clone();  // 真正独立的一份
  safe.setTo(cv::Scalar(255, 0, 0));
  std::cout << "a(10,10) after safe = " << a.at<cv::Vec3b>(10, 10) << std::endl;
  return 0;
}
```

实测输出：

```text
roi.step[0] = 1920
roi.data - a.data = 19230
roi.isContinuous() = 0
a(10,10) = [0, 255, 0]
a(10,10) after safe = [0, 255, 0]
```

三个数字解释了一切：

1. `roi.step[0]` 仍然是 1920，不是 20 × 3 = 60。因为 ROI 的第 0 行后面紧跟的是原图第 0 行的剩余像素，不是 ROI 自己的下一行。**所以判断「一行多少字节」永远看 `step[0]`，不能想当然用 `cols * elemSize()`。**
2. `roi.data` 比 `a.data` 大 19230，正好等于 10 × 1920 + 10 × 3：跳过 10 行、每行 1920 字节，再跳过本行 10 个像素、每个 3 字节。
3. `roi.isContinuous()` 为 0，说明 ROI 的数据块不是一整块连续内存。后面写高性能循环时，只有 `isContinuous()` 为真才能把二维图当成一维数组扫。

对 ROI 调 `setTo`、画线、改像素，改的都是父图。**要独立子图必须 `clone()`**；反过来，只想在原图某块区域做处理时，ROI 视图正是正确的零拷贝做法。

### 2.3 source_node.cpp 为什么用 `type()` 做三路判断

打开 `src/camera_frame/src/source_node.cpp`（167 行），发布前的类型归一化在 `publish_frame()` 里：

```cpp
    cv::Mat bgr = frame_;
    if (frame_.type() == CV_8UC1)
    {
      cv::cvtColor(frame_, bgr, cv::COLOR_GRAY2BGR);
    }
    else if (frame_.type() == CV_8UC4)
    {
      cv::cvtColor(frame_, bgr, cv::COLOR_BGRA2BGR);
    }
    else if (frame_.type() != CV_8UC3)
    {
      throw std::runtime_error("Video frame cannot be published as bgr8.");
    }
```

这段代码值得逐行读：

- **为什么不用 `frame_.channels() == 1` 判断灰度？** 因为 `CV_16UC1` 也是单通道，但它不是 8 位，转成 3 通道后仍不符合 `bgr8` 的「8 位 3 通道」契约。`type` 同时约束深度和通道数，比 `channels()` 严格。
- **为什么要单独处理 `CV_8UC4`？** 有些编码器解码出来带 alpha 通道（BGRA），而 ROS 的 `bgr8` 只要三通道，`COLOR_BGRA2BGR` 会丢掉 alpha。
- **为什么其他类型直接抛异常？** 因为 `cv_bridge::CvImage(header, "bgr8", bgr)` 要求 `bgr` 恰好是 `CV_8UC3`，类型不对时与其发布一张颜色错乱的图，不如让回放节点立刻报错。
- **`cv::Mat bgr = frame_;` 是浅拷贝**，这里故意不 `clone`：后续只读，`cv_bridge` 会序列化进消息；单通道/四通道分支的 `cvtColor` 会新建 `bgr`。但如果往 `bgr` 上画图，三通道分支就会把原帧 `frame_` 画脏——所以识别节点必须先 `clone` 再画。

### 2.4 高效遍历：`at<T>` 与 `ptr<T>`

读像素有两种主流写法，性能差在「每次取像素要做多少算术和检查」：

```cpp
#include <opencv2/opencv.hpp>
#include <iostream>

// 写法一：at<Vec3b>(y, x)，直观但每次都要算地址
double meanByAt(const cv::Mat & bgr) {
  double sum = 0.0;
  for (int y = 0; y < bgr.rows; ++y) {
    for (int x = 0; x < bgr.cols; ++x) {
      const cv::Vec3b & p = bgr.at<cv::Vec3b>(y, x);
      sum += 0.114 * p[0] + 0.587 * p[1] + 0.299 * p[2];  // BGR
    }
  }
  return sum / (bgr.rows * bgr.cols);
}

// 写法二：ptr<Vec3b>(y) 先把行首地址取出来，内层只做指针加法
double meanByPtr(const cv::Mat & bgr) {
  double sum = 0.0;
  for (int y = 0; y < bgr.rows; ++y) {
    const cv::Vec3b * row = bgr.ptr<cv::Vec3b>(y);
    for (int x = 0; x < bgr.cols; ++x) {
      sum += 0.114 * row[x][0] + 0.587 * row[x][1] + 0.299 * row[x][2];
    }
  }
  return sum / (bgr.rows * bgr.cols);
}

int main() {
  cv::Mat img(1080, 1440, CV_8UC3, cv::Scalar(30, 60, 90));
  std::cout << meanByAt(img) << " " << meanByPtr(img) << std::endl;
  return 0;
}
```

`at<Vec3b>(y, x)` 每次都要 `data + y * step[0] + x * 3`，内层循环里 `y * step[0]` 反复计算；`ptr` 版本把行首地址提到内层循环外，内层只剩指针偏移。图像越大、循环越热，差距越明显。行内还有两个知识点：

- `cv::Vec3b` 就是「3 个 `uchar`」的小结构体，可以用 `p[0]`、`p[1]`、`p[2]` 访问。灰度图用 `uchar`，16 位图用 `ushort`，不要一律 `at<Vec3b>`。
- 如果 `isContinuous()` 为真，还可以退化成一维扫描：取 `img.ptr<cv::Vec3b>(0)` 后按 `img.total()` 遍历。ROI 上不满足连续条件，别这么写。

> ⚠️ **注意**：`at<T>` 的类型检查只在 Debug 构建里通过 `CV_DbgAssert` 生效。Release 构建下用 `at<Vec3b>` 去读 `CV_8UC1` 的图不会报错，而是按 3 字节步长读越界数据，结果可能是花屏、也可能是段错误。**先用 `type()` 确认类型，再选 `T`。**

### 2.5 imread、cvtColor 与 BGR 的「颜色颠倒」问题

OpenCV 内部约定：**彩色图像通道顺序是 BGR**，不是 RGB。这是历史原因，但一直保留到今天。

| 调用 | 行为 |
| --- | --- |
| `cv::imread(path)` | 默认 `IMREAD_COLOR`：强制转成 3 通道 BGR |
| `cv::imread(path, cv::IMREAD_GRAYSCALE)` | 单通道灰度 |
| `cv::imread(path, cv::IMREAD_UNCHANGED)` | 保留原文件通道数/位深（JPG 一般仍是 3 通道） |
| `cv::imwrite(path, img)` | 按 BGR 解释 `img` 再编码；不会帮你交换通道 |
| `cv::cvtColor(src, dst, cv::COLOR_BGR2GRAY)` | BGR 转灰度 |
| `cv::cvtColor(src, dst, cv::COLOR_BGR2RGB)` | 转成 RGB，给期望 RGB 的库/显示用 |
| `cv::cvtColor(src, dst, cv::COLOR_GRAY2BGR)` | 灰度扩成三通道 |
| `cv::cvtColor(src, dst, cv::COLOR_BGRA2BGR)` | 丢掉 alpha |

ROS2 这边对应关系要背下来：`sensor_msgs/msg/Image` 的 `encoding = "bgr8"` 就是 `CV_8UC3` 的 BGR 排列，`"rgb8"` 才是 RGB 排列。`cv_bridge` 会按 `encoding` 决定要不要换通道。**如果调试图里红色箭头变成蓝色，第一反应就是某个环节把 `bgr8` 当成 `rgb8` 用（或反过来）。**

### 2.6 绘图 API 速查（调试图全靠它们）

以下签名均以 OpenCV 4.10.0 头文件核对，4.5.4 完全一致：

| 函数 | 作用 | 关键参数 |
| --- | --- | --- |
| `cv::line(img, pt1, pt2, color, thickness, lineType)` | 画线段 | `lineType` 用 `cv::LINE_AA` 抗锯齿 |
| `cv::rectangle(img, pt1, pt2, color, thickness, lineType)` | 画矩形框 | 也有 `Rect` 重载；`thickness=-1` 实心 |
| `cv::circle(img, center, radius, color, thickness, lineType)` | 画圆/实心点 | `thickness=-1` 实心 |
| `cv::arrowedLine(img, pt1, pt2, color, thickness, lineType, shift, tipLength)` | 画箭头 | `tipLength` 默认 0.1，箭头尖占线段长度的比例 |
| `cv::drawMarker(img, position, color, markerType, markerSize, thickness)` | 画十字/菱形等标记 | 默认 `cv::MARKER_CROSS`；**它画的是点标记，不是 ArUco 方框** |
| `cv::putText(img, text, org, fontFace, fontScale, color, thickness, lineType)` | 写字 | `org` 是文字**左下角基线**，y 是基线纵坐标；字体用 `cv::FONT_HERSHEY_SIMPLEX` |

三个必记细节：

1. **颜色顺序是 `cv::Scalar(B, G, R)`**：红 `(0,0,255)`、绿 `(0,255,0)`、蓝 `(255,0,0)`。项目要求「红、绿、蓝箭头表示板的 X、Y、Z 轴」，代码里填的是 BGR 三元组，别按 RGB 直觉填。
2. **坐标是整数 `cv::Point`**。如果手里是浮点角点（如 ChArUco 的亚像素角点），画图前先用 `cvRound()` 转成 `int`，否则会截断。
3. **`putText` 只支持 ASCII**。它用的是 Hershey 矢量字体，中文会显示成问号或乱码。项目调试图要显示的 marker ID、XYZ 数值和 `STALE` 全是 ASCII，够用；确实要写中文就改用英文/拼音、把中文预渲染成小图叠加，或用 opencv_contrib 的 freetype 模块（多数 ROS 环境没装 contrib，签名以本地头文件为准）。

### 2.7 视频读写：对照 source_node.cpp 的回放循环

回放节点用 `cv::VideoCapture` 打开视频，按 FPS 定时读帧发布。关键代码：

```cpp
    double fps = capture_.get(cv::CAP_PROP_FPS);
    if (!std::isfinite(fps) || fps < 0.001 || fps > 1000.0)
    {
      fps = 30.0;
      RCLCPP_WARN(get_logger(), "Video frame rate is unavailable or invalid. Replaying at 30 FPS.");
    }
```

```cpp
    else if (!capture_.read(frame_))
    {
      if (!loop_)
      {
        timer_->cancel();
        RCLCPP_INFO(get_logger(), "Playback finished.");
        return;
      }
      if (!capture_.set(cv::CAP_PROP_POS_FRAMES, 0) || !capture_.read(frame_))
      {
        throw std::runtime_error("Could not restart playback.");
      }
    }
```

读这一段要抓住四点：

- `capture_.read(frame_)` 把下一帧写进 `frame_`。**`frame_` 是复用的同一块缓冲**，每读一帧内容就被覆盖，这也是 2.1 节说「别拿 `Mat b = frame_` 当备份」的另一个原因。
- `CAP_PROP_FPS` 可能返回 0、负数或 `NaN`（容器没写帧率、后端不支持等），所以代码用 `std::isfinite` 和区间判断兜底，无效时按 30 FPS 播。
- 视频播完 `read` 返回 `false`，循环模式下用 `set(cv::CAP_PROP_POS_FRAMES, 0)` 回到第 0 帧重播；`set` 失败也返回 `false`，代码把它当异常抛出。
- `first_frame_` 标记让第一帧直接用构造函数里已经读好的 `frame_`，避免重复读掉一帧——这种「预读」写法在回放类节点里很常见。

## 3. 怎么做（动手）

### 3.1 准备编译环境

```bash
# 方案 A：Ubuntu 22.04 + ROS2 Humble（任务书环境）
sudo apt install -y libopencv-dev libopencv-contrib-dev
pkg-config --modversion opencv4   # 应输出 4.5.4

# 方案 B：现有 Ubuntu 26.04（OpenCV 4.10.0）
sudo apt install -y libopencv-dev
pkg-config --modversion opencv4   # 应输出 4.10.0
```

一个最小 `CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.16)
project(cv_mat_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui)

add_executable(mat_demo mat_demo.cpp)
target_include_directories(mat_demo PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mat_demo PRIVATE ${OpenCV_LIBS})
```

构建运行：

```bash
mkdir -p ~/cv_learn && cd ~/cv_learn
# 把下面的 mat_demo.cpp 和 CMakeLists.txt 放进来
cmake -S . -B build
cmake --build build -j4
./build/mat_demo
```

不想写 CMake 也可以用一条命令编译：

```bash
g++ -std=c++17 mat_demo.cpp -o mat_demo $(pkg-config --cflags --libs opencv4) && ./mat_demo
```

### 3.2 综合小练习：造图、验证深浅拷贝、画调试图并保存

把前面的知识点串成一个完整程序（可直接复制运行）：

```cpp
#include <opencv2/opencv.hpp>
#include <iostream>

int main() {
  // 1) 造一张 480x640 的黑色三通道图
  cv::Mat canvas(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  std::cout << "size=" << canvas.cols << "x" << canvas.rows
            << " step0=" << canvas.step[0]
            << " elemSize=" << canvas.elemSize()
            << " total=" << canvas.total() << std::endl;

  // 2) 浅拷贝共享数据，深拷贝独立
  cv::Mat shared = canvas;
  shared.at<cv::Vec3b>(0, 0) = cv::Vec3b(0, 0, 255);   // 改 shared 会改到 canvas
  cv::Mat own = canvas.clone();                         // 独立副本
  own.at<cv::Vec3b>(0, 1) = cv::Vec3b(255, 0, 0);       // 不影响 canvas

  // 3) 在副本上画调试图（项目调试图的最小雏形）
  cv::Mat debug = canvas.clone();                       // 关键：先 clone 再画
  cv::rectangle(debug, cv::Point(100, 100), cv::Point(300, 260),
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
  cv::line(debug, cv::Point(120, 300), cv::Point(220, 300),
           cv::Scalar(0, 0, 255), 2, cv::LINE_AA);      // 红：板 X 轴
  cv::line(debug, cv::Point(120, 300), cv::Point(120, 200),
           cv::Scalar(0, 255, 0), 2, cv::LINE_AA);      // 绿：板 Y 轴
  cv::arrowedLine(debug, cv::Point(120, 300), cv::Point(60, 340),
                  cv::Scalar(255, 0, 0), 2, cv::LINE_AA);  // 蓝：板 Z 轴
  cv::drawMarker(debug, cv::Point(120, 300), cv::Scalar(0, 255, 255),
                 cv::MARKER_DIAMOND, 16, 2);
  cv::putText(debug, "center: (0.12, -0.03, 1.05) m", cv::Point(20, 460),
              cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

  // 4) 保存与回读，顺便验证 imread 的三种模式
  cv::imwrite("debug.jpg", debug);
  cv::Mat as_gray = cv::imread("debug.jpg", cv::IMREAD_GRAYSCALE);
  cv::Mat as_color = cv::imread("debug.jpg", cv::IMREAD_COLOR);
  cv::Mat as_is = cv::imread("debug.jpg", cv::IMREAD_UNCHANGED);
  if (as_color.empty()) {
    std::cerr << "imread 失败，检查路径" << std::endl;
    return 1;
  }
  std::cout << "gray ch=" << as_gray.channels()
            << " color ch=" << as_color.channels()
            << " unchanged ch=" << as_is.channels() << std::endl;
  return 0;
}
```

大致输出：

```text
size=640x480 step0=1920 elemSize=3 total=307200
gray ch=1 color ch=3 unchanged ch=3
```

运行后当前目录会多出 `debug.jpg`：绿色矩形、一红一绿两条线、一个蓝色箭头、一个菱形标记和一行绿色英文坐标。代码里写 `Scalar(0,0,255)` 却显示为红色，正说明 BGR 顺序。

> 🎯 **本项目落点**：这段程序就是调试图绘制的最小可用版本。真正写识别节点时，把 `canvas` 换成订阅到的 `bgr8` 帧，画完后用 `cv_bridge::CvImage(header, "bgr8", debug).toImageMsg(*msg)` 发布到 `/recognition/debug_image` 即可（`cv_bridge` 的用法见《[06-cv_bridge图像管线](../ros2/06-cv_bridge图像管线.md)》）。

### 3.3 视频回放：循环读帧 + 画图

```cpp
#include <opencv2/opencv.hpp>
#include <cmath>
#include <iostream>
#include <string>

int main(int argc, char ** argv) {
  const std::string path = (argc > 1) ? argv[1] : "test.mp4";
  cv::VideoCapture cap(path);
  if (!cap.isOpened()) {
    std::cerr << "打不开视频: " << path << std::endl;
    return 1;
  }
  double fps = cap.get(cv::CAP_PROP_FPS);
  if (!std::isfinite(fps) || fps < 0.001 || fps > 1000.0) fps = 30.0;
  std::cout << "fps = " << fps << std::endl;

  cv::Mat frame;
  int index = 0;
  while (cap.read(frame)) {
    cv::Mat debug = frame.clone();  // 画图前必须 clone
    cv::putText(debug, "frame " + std::to_string(index), cv::Point(20, 40),
                cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
    cv::imshow("playback", debug);
    if (cv::waitKey(1) == 27) break;  // 按 ESC 退出
    ++index;
  }
  bool rewound = cap.set(cv::CAP_PROP_POS_FRAMES, 0);
  std::cout << "read " << index << " frames, rewind=" << rewound << std::endl;
  return 0;
}
```

运行（把 `test.mp4` 换成实际视频路径；仓库 `media/` 素材以实际发布为准）：

```bash
./video_demo /path/to/test.mp4
```

验收标准：终端打印出 fps，窗口能连续播放，按 ESC 退出后打印读取帧数，`rewind=1`。如果没有图形界面（纯 SSH 无 WSLg），把 `imshow`、`waitKey` 两行去掉，改成每 30 帧 `imwrite` 一张即可。

> 🔀 **版本差异**：本篇用到的 `cv::Mat`、`imread/imwrite`、`cvtColor`、`line/rectangle/circle/arrowedLine/putText/drawMarker`、`VideoCapture` 在 **OpenCV 4.5.4** 与 **4.7+/4.10** 中签名一致（已对照 4.10.0 头文件与 4.5.4 官方文档）。真正要写两版的是**构建和 aruco 模块归属**：
>
> | 项目 | OpenCV 4.5.4 | OpenCV 4.7+/4.10 |
> | --- | --- | --- |
> | 安装包 | `libopencv-dev libopencv-contrib-dev` | `libopencv-dev`（aruco 已在主仓） |
> | CMake 组件（本篇） | `core imgproc imgcodecs videoio highgui` | 同上 |
> | CMake 组件（画 marker 框） | 额外 `aruco` | 额外 `objdetect` |
> | 头文件（画检测框） | `#include <opencv2/aruco.hpp>` | `#include <opencv2/objdetect/aruco_detector.hpp>` |
>
> 两个版本画 marker 检测框的调用完全一样，只是头文件与链接库不同：
>
> ~~~cpp
> // OpenCV 4.5.4：aruco 在 contrib 里
> #include <opencv2/aruco.hpp>
> // OpenCV 4.7+/4.10：aruco 并入主仓 objdetect
> #include <opencv2/objdetect/aruco_detector.hpp>
>
> // 两版通用调用（markerCorners/markerIds 由检测函数给出）
> cv::aruco::drawDetectedMarkers(debug, markerCorners, markerIds);
> ~~~
>
> 另外，`VideoCapture` 的行为会随发行版里的 FFmpeg 版本变化（4.5.4 环境常见 FFmpeg 4.x，4.10 环境常见 FFmpeg 7.x），个别容器上 `CAP_PROP_FPS` 可能返回 0 或 `NaN`——这就是 `source_node.cpp` 要写 `std::isfinite` 兜底的原因，和 API 无关。

## 4. 本项目落点

把本篇内容对回 HEU-apriltag 项目，具体落点是下面五条：

1. **调试图必须画在 `clone` 出来的帧上。** 回调里既要发调试图又要保证输入缓存不被污染，而 `cv_bridge` 会把 `cv::Mat` 的数据序列化进消息。安全写法是 `cv::Mat debug = src.clone();` 再画。
2. **三路类型判断直接复用 `source_node.cpp` 的思路。** 回放视频、相机驱动、录制工具都可能给出单通道或四通道数据。动手前先用 `type()` 判断，不满足 `CV_8UC3` 就 `cvtColor` 或跳过，能省掉大量「颜色莫名其妙」的排查时间。
3. **调试图的每一笔都在本篇 API 里。** marker 边框用 `cv::rectangle`，ID 与 XYZ 用 `cv::putText`，板的 X/Y/Z 轴用 `cv::arrowedLine`（或 `projectPoints` 算端点后 `cv::line`），`STALE` 也可以 `putText`。具体配色与布局见《[06-板中心与坐标轴可视化](./06-板中心与坐标轴可视化.md)》。
4. **内存预算。** 1440×1080×3 一帧约 4.45 MiB。如果为了「回看最近 100 帧」而 `std::vector<cv::Mat> buffer` 里塞 `clone` 的帧，内存会直接吃到 445 MiB 左右；识别节点每帧只该保留当前帧和一对 K/D，历史帧用不上就及时清掉。
5. **`VideoCapture` 的循环重播逻辑与 `camera_frame` 保持一致。** 别忘检查 `set(cv::CAP_PROP_POS_FRAMES, 0)` 的返回值，`read` 失败不等于程序出错（可能只是播完了）。

> ⚠️ **注意**：发布调试图时，`encoding` 必须是 `"bgr8"`，并且 `debug` 必须是 `CV_8UC3`。如果为了画半透明遮罩把图转成 4 通道，记得发布前转回三通道，否则 `cv_bridge` 会抛编码不匹配的异常。

## 5. 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| 只改了一份图，原图/另一份图也跟着变；`a.data == b.data` 为真 | 用了 `Mat b = a;` 或 `a(rect)` 这类浅拷贝/视图 | 备份用 `a.clone()` 或 `a.copyTo(b)`；确认是「故意共享」才保留视图 |
| `error: (-215:Assertion failed) (i1 * DataType<_Tp>::channels) < (size.p[1] * channels())`（Debug 构建） | `at<T>` 的 `T` 与图像类型不匹配，例如对 `CV_8UC1` 用 `at<cv::Vec3b>` | 先 `type()` 判断：三通道用 `Vec3b`、灰度用 `uchar`、16 位用 `ushort` |
| `undefined reference to 'cv::imshow(cv::String const&, cv::_InputArray const&)'` | 头文件能被找到，但没有链接 OpenCV 库；或 CMake 里漏了 `target_link_libraries` | 确认 `find_package(OpenCV REQUIRED ...)` 并链接 `${OpenCV_LIBS}`；用 `pkg-config --libs opencv4` 检查手写 g++ 命令 |
| 画出来红旗变蓝、红色文字变蓝 | Scalar 按 BGR 解释，或发布时 `bgr8`/`rgb8` 混用 | 红色写 `Scalar(0,0,255)`；ROS 端确认 `encoding` 与通道顺序一致 |
| `cv::imread` 返回空 `Mat`，或读进来是纯黑 | 路径写错（相对路径取决于运行目录）、WSL 下 Windows 路径没转成 `/mnt/d/...`、文件不存在 | 用绝对路径；每次 `imread` 后检查 `img.empty()`；WSL 里用 `/mnt/d/...` 访问 D 盘 |
| 程序跑一会儿内存暴涨 / 被 OOM kill | 循环里 `clone` 出大量帧塞进 vector，或每帧重复分配大图 | 只保留当前帧；需要缓存就限长度；1440×1080×3 一帧约 4.45 MiB，100 帧就是 445 MiB |
| `putText` 写中文显示成 `???` 或方框 | Hershey 字体只支持 ASCII | 改用英文/拼音/ID；或预渲染中文小图叠加；或使用 contrib 的 freetype 模块 |
| 视频明明存在，`cap.isOpened()` 却是 false，`read` 一直返回 false | 编码格式不被当前 FFmpeg 后端支持，或路径/权限错误 | 换 `.mp4(H.264)` 再试；检查 `pkg-config --modversion opencv4` 与后端；打印 `path` 确认路径 |

## 6. 小结

- `cv::Mat` = 矩阵头（rows/cols/type/step/data/u）+ 数据块；拷贝头很便宜，共享数据很危险。
- 引用计数 `u` 决定数据块何时释放；`Mat b = a` 是浅拷贝，`a.clone()` / `copyTo` 是深拷贝。
- ROI、`row()`、`rowRange()` 都是视图：`step[0]` 仍指向父图行宽，`isContinuous()` 常为 false，写操作会改到父图。
- `type()` = 深度 + 通道数打包；`CV_8UC3` 的 `type()` 是 16。判断图像格式用 `type()` 比 `channels()` 严格。
- 遍历像素优先 `ptr<T>(y)` 做行内指针推进；只有 `isContinuous()` 为真才能拉平成一维；`at<T>` 的类型检查只在 Debug 生效。
- OpenCV 默认 BGR：`imread/imwrite` 都是 BGR，ROS 的 `bgr8` 与之一致；要交给期望 RGB 的库时用 `cvtColor(..., COLOR_BGR2RGB)`。
- 绘图颜色是 `Scalar(B,G,R)`；`putText` 的 `org` 是基线左端；`putText` 不支持中文。
- 视频回放：`VideoCapture` 循环读帧，`CAP_PROP_FPS` 要做合法性兜底，播完用 `set(CAP_PROP_POS_FRAMES, 0)` 重播；`source_node.cpp` 就是模板。

## 7. 练习

1. **读一帧、画框、写文字、另存。** 用仓库 `media/` 下的测试视频读一帧（或用 `cv::Mat` 自造一张 1440×1080 的图），在图上画一个绿色矩形、标上 `ID 0` 和一行坐标文字，另存为 `debug.jpg`。
   **验收标准**：重新 `imread` `debug.jpg` 能把绿框和文字读出来（说明保存成功）；终端打印出该图的 `channels()=3`、`step[0]=4320`（1440×3）。
2. **两种遍历的性能对比。** 用 `std::chrono` 分别用 `at<Vec3b>` 和 `ptr<Vec3b>` 遍历一张 1440×1080 三通道图，各跑 100 次，比较耗时与结果。
   **验收标准**：两次算出的亮度均值在 1e-6 内一致；优化构建（`-O2`）下 `ptr` 版本耗时通常不高于 `at` 版本；能解释差在哪里。
3. **制造并修复 ROI 污染 bug。** 写一个函数 `void drawBox(cv::Mat img)`，在函数里对 `img` 的 ROI 画绿框，然后在 `main` 里传入原图、打印原图对应像素。
   **验收标准**：第一版能观察到原图像素被改；把函数内改成 `cv::Mat roi = img(rect).clone()` 后再画，原图不变；能说清 `roi.step[0]` 的值为什么不是 `rect.width × 3`。

## 下一篇

下一篇：[02-相机模型与内参标定](./02-相机模型与内参标定.md)。从针孔模型推导到内参矩阵，逐项读懂本项目 `config/DA3113952.yaml` 里的 K、D、P，并把 `/camera/front/camera_info` 转成可以喂给 solvePnP 的 `cv::Mat`。
