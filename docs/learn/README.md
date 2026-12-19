# HEU-apriltag 24 小时学习博客 · 从零到跑通 ChArUco 板识别

> 面向「ROS2 零基础、OpenCV 只会一点、Linux 不熟」的同学，用 **24 小时纯学习时间**，把 HEU-apriltag 视觉组校内赛（ChArUco 板识别与位姿解算）所需的知识学到能独立写出来的程度。
>
> 全 18 篇，其中 ROS2 11.5 h、OpenCV 8.5 h、整合实战 3 h、开场 1 h。

---

## 这个仓库里有什么

| 目录 | 内容 |
| --- | --- |
| `docs/learn/` | 本套学习博客（你正在看的这份文档就是入口） |
| `src/camera_frame/` | 官方提供的视频回放节点（订阅它发布的两个话题） |
| `src/interfaces/` | 可选的自定义消息 `BoardObservation.msg` |
| `config/board.yaml` | ChArUco 板参数（字典、格数、格长、标记边长） |
| `config/DA3113952.yaml` | 海康 DA3113952 相机内参标定（1440×1080） |
| `media/` | 测试视频（待发布） |

---

## 怎么用这套文档

````text
第 1 步：读 00 + 01（1 小时）
        搞清「这个项目要什么」和「24 小时怎么排」
第 2 步：按顺序读 ros2/01 → ros2/08（11.5 小时）
        每篇必做练习，卡住先看「常见报错与坑」表格
第 3 步：按顺序读 opencv/01 → opencv/06（8.5 小时）
        涉及 OpenCV 函数都给了 4.5.4 与 4.10 两个版本的写法
第 4 步：读 practice/01 → practice/02（3 小时）
        把所有知识拼成能跑的项目，然后做验收演练
````

---

## 目录

### A. 开场（1 h）

| # | 篇目 | 时长 | 难度 | 学完能做到 |
| --- | --- | ---: | --- | --- |
| 00 | [项目全景与知识地图](./00-项目全景与知识地图.md) | 0.5 h | ★☆☆ | 说清交付物、画出数据流、知道「必须学什么 / 可以跳过什么」 |
| 01 | [24 小时学习计划](./01-24小时学习计划.md) | 0.5 h | ★☆☆ | 选出自己的排期，记住 6 个里程碑 |

### B. ROS2 篇（11.5 h）

| # | 篇目 | 时长 | 难度 | 学完能做到 |
| --- | --- | ---: | --- | --- |
| R1 | [环境搭建：WSL2 + Ubuntu 22.04 + ROS2 Humble](./ros2/01-环境搭建-WSL2与ROS2Humble.md) | 1.5 h | ★☆☆ | 装好环境、跑通 talker/listener、装齐 cv_bridge 与 camera_info_manager |
| R2 | [节点、话题与执行器](./ros2/02-节点话题与执行器.md) | 1.5 h | ★☆☆ | 看懂 `ros2 node/topic` 命令，写出最小节点 |
| R3 | [功能包、CMake 与 colcon](./ros2/03-功能包-CMake与colcon构建.md) | 1.5 h | ★★☆ | 从零建包并编译，逐行读懂 camera_frame 的 CMakeLists |
| R4 | [rclcpp 编程：发布/订阅/定时器/参数](./ros2/04-rclcpp编程-发布订阅定时器参数.md) | 2.0 h | ★★★ | 写出能订阅图像并统计帧率的节点 |
| R5 | [消息类型与 QoS](./ros2/05-消息类型与QoS.md) | 1.5 h | ★★☆ | 解释「为什么收不到图」，正确设置 Sensor Data QoS |
| R6 | [cv_bridge 图像管线](./ros2/06-cv_bridge图像管线.md) | 1.5 h | ★★☆ | 完成 Image ↔ cv::Mat 双向转换并发布调试图 |
| R7 | [launch 文件与参数编排](./ros2/07-launch文件与参数编排.md) | 1.0 h | ★★☆ | 写出 `source:=video/live` 两种模式的 launch |
| R8 | [自定义 msg、tf2 与调试工具](./ros2/08-自定义msg-tf2与调试工具.md) | 1.0 h | ★★☆ | 会用 rviz2 / rqt / rosbag / Foxglove 验证结果 |

### C. OpenCV C++ 篇（8.5 h）

| # | 篇目 | 时长 | 难度 | 学完能做到 |
| --- | --- | ---: | --- | --- |
| O1 | [Mat 内存模型与图像基础](./opencv/01-Mat内存模型与图像基础.md) | 1.0 h | ★☆☆ | 安全地读写像素、画框写字、不被浅拷贝坑 |
| O2 | [相机模型与内参标定](./opencv/02-相机模型与内参标定.md) | 1.5 h | ★★☆ | 读懂 K 与 D，解释每个内参的物理意义 |
| O3 | [位姿表示与坐标变换](./opencv/03-位姿表示与坐标变换.md) | 1.5 h | ★★★ | 在 rvec / R / 四元数之间自由转换，算对板中心 |
| O4 | [ArUco 与 ChArUco 检测](./opencv/04-ArUco与ChArUco检测.md) | 2.0 h | ★★★ | 稳定检出 6×6 板并拿到角点（两版 API 都会） |
| O5 | [solvePnP 位姿解算](./opencv/05-solvePnP位姿解算.md) | 1.5 h | ★★★ | 解出板位姿、做重投影校验、填 PoseStamped |
| O6 | [板中心与坐标轴可视化](./opencv/06-板中心与坐标轴可视化.md) | 1.0 h | ★★☆ | 画出红绿蓝三轴、XYZ 文字与 STALE 提示 |

### D. 整合实战（3 h）

| # | 篇目 | 时长 | 难度 | 学完能做到 |
| --- | --- | ---: | --- | --- |
| P1 | [识别节点整合实战](./practice/01-识别节点整合实战.md) | 2.0 h | ★★★ | 把 16 篇的知识拼成 300 行能跑的项目 |
| P2 | [调试验收与结题报告](./practice/02-调试验收与结题报告.md) | 1.0 h | ★★☆ | 用 Foxglove 演示、测精度、写 README 报告 |

### E. 速查（不算进学习时间）

| # | 篇目 | 用途 |
| --- | --- | --- |
| 99 | [一页速查卡](./99-一页速查卡.md) | 命令、QoS 对照、两版 API、PnP 十行、报错速查、验收清单，写代码时随手查 |

---

## 环境说明（重要）

本套文档按任务书要求 **ROS2 Humble（Ubuntu 22.04）+ OpenCV 4.5.4** 编写，同时在每个涉及 API 的地方给出 **OpenCV 4.7+/4.10** 的写法。

你机器上目前的真实状态（已实测）：

````text
WSL 发行版    : Ubuntu 26.04
已装 ROS2     : Lyrical（/opt/ros/lyrical），默认未 source
colcon        : 未安装
camera_info_manager : 缺失（camera_frame 包会因此编译失败）
OpenCV        : 4.10.0（aruco 已在 objdetect 模块内）
````

所以 [R1 环境搭建](./ros2/01-环境搭建-WSL2与ROS2Humble.md) 里给了两条路线：

- **方案 A（推荐）**：新装 Ubuntu-22.04 + ROS2 Humble，与任务书、验收环境、CSDN 资料全部对齐。
- **方案 B（最快）**：继续用 Ubuntu 26.04 + Lyrical，只补 colcon 与 camera_info_manager；代码按 OpenCV 4.10 的新 API 写。

---

## 配套资料

- 教材：《动手学 ROS2》（鱼香 ROS，开源在线版 https://fishros.com/d2lros2 ）——**当字典用，不要从头读**。只读第 1–5 章 + 第 6 章「姿态的多种表示」「齐次坐标变换」两节。章节映射见 [00](./00-项目全景与知识地图.md)。
- 官方文档：OpenCV https://docs.opencv.org/4.x/ ；ROS2 Humble https://docs.ros.org/en/humble/
- 项目仓库：https://github.com/MixinSyde/HEU-apriltag

---

## 阅读约定

| 标记 | 含义 |
| --- | --- |
| `> ⚠️ **注意**：…` | 新手最容易踩的坑 |
| `> 🔀 **版本差异**：…` | OpenCV 4.5.4 与 4.7+/4.10 的 API 差别 |
| `> 🎯 **本项目落点**：…` | 这段知识在 HEU-apriltag 里具体用在哪 |
| `> **导读**` | 每篇开头的学习目标卡（时间/难度/前置/验收） |

写作体例：每篇都是可独立阅读的 CSDN 风格技术博客，含「常见报错与坑」表格、小结、带验收标准的练习。

---

## 学习顺序一句话总结

**先能让一帧图像从话题里出来（ROS2 支线），再能让这帧图像算出位姿（OpenCV 支线），最后把两条线焊在一起（实战）。**
