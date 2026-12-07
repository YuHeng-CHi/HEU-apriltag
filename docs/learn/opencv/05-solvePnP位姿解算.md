# solvePnP 位姿解算：从角点像素反推板子在相机系下的位姿

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1.5 小时 |
> | 难度 | ★★★ |
> | 前置知识 | [opencv/03 位姿表示与坐标变换](./03-位姿表示与坐标变换.md)、[opencv/04 ArUco 与 ChArUco 检测](./04-ArUco与ChArUco检测.md)、[opencv/02 相机模型与内参](./02-相机模型与内参标定.md) |
> | 对应《动手学ROS2》 | 无直接对应章节；位姿数学回看第 6 章「空间坐标描述」「姿态的多种表示」「齐次坐标变换」 |
> | 学完你能做到 | ① 说清 PnP 在解什么、为什么至少 4 个点；② 用 4.5.4 与 4.10 两版 API 从 ChArUco 角点解出位姿并算对板中心；③ 用重投影误差判掉坏解，组装成 PoseStamped |

04 篇交给你两团数据：像素坐标 `charucoCorners` 和角点编号 `charucoIds`。这一篇把它们变成「板中心在相机前方 1.03 m、偏移 2 cm、转了 30°」。整个项目最核心的一行代码就是 `cv::solvePnP(...)`：前面的读图、检测、配对都是为它准备输入，后面的画轴、发话题、判 STALE 都是消费它的输出。

---

## 1. 是什么

**一句话定义**：`cv::solvePnP` 是 OpenCV `calib3d` 里的位姿求解函数。给它 n 组「板坐标系 3D 点」与对应的「图像 2D 像素点」，再加内参 K 与畸变 D，它返回旋转向量 `rvec` 与平移向量 `tvec`，使 3D 点按 `rvec/tvec` 投影到图像后最接近输入的像素。

**类比**：拍照是把 3D 世界压扁成 2D 像素，PnP 是反过来——已知板上每个角点的真实三维坐标，又知道它们在照片上的像素位置，求「相机看这块板时的相对位姿」。就像你知道棋盘格每格 15 cm，又在照片上量出 25 个内角点的像素位置，就能反推板离你多远、转了多少。

数学形式（s 是每个点的深度归一化因子，不用你管）：

```text
s * [u, v, 1]^T = K * ( R * X_board + t )

X_board : 板坐标系下的 3D 点，单位米
R, t    : 待求的「板坐标系 -> 相机坐标系」旋转矩阵与平移向量
K       : 3x3 内参矩阵（来自 CameraInfo）
u, v    : 检测到的角点像素坐标
```

本项目里，PnP 的输入输出可以排成一张表：

| 参数 | 类型 | 本项目从哪来 |
| --- | --- | --- |
| `objectPoints` | `std::vector<cv::Point3f>` | 板坐标系 3D 点：`board` 的棋盘角点按 `charucoIds` 取 |
| `imagePoints` | `std::vector<cv::Point2f>` | 04 篇检测到的 `charucoCorners` |
| `cameraMatrix` | `3×3` 的 `CV_64F` | `/camera/front/camera_info` 的 `k[9]` |
| `distCoeffs` | `1×N` 的 `CV_64F` | 同一消息的 `d[]`（plumb_bob，5 个） |
| `rvec` | 输出，`3×1` | 板系到相机系的旋转向量 |
| `tvec` | 输出，`3×1` | 板坐标系原点在相机系中的位置（米） |

> 🎯 **本项目落点**：任务书要求「位姿以板中心为原点，相对于相机光学坐标系 `camera_frame`（X 向右、Y 向下、Z 向前）」。solvePnP 直接给的是**板原点**的位姿，板中心还要再算一步（3.4 节），这是本项目的第一个必错点。

本项目的板是 6×6 格、格长 0.15 m 的 ChArUco 板，内角点（棋盘格内交点）共 5×5 = 25 个。它们在板坐标系中的理论坐标是（以板左下角为原点，X 向右、Y 向上）：

```text
charucoId = 0  -> (0.15, 0.15, 0)
charucoId = 1  -> (0.30, 0.15, 0)
charucoId = 4  -> (0.75, 0.15, 0)
charucoId = 5  -> (0.15, 0.30, 0)
charucoId = 24 -> (0.75, 0.75, 0)
```

这个坐标表不需要你手写。`cv::aruco::CharucoBoard` 内部已经算好了，4.5.4 里是公开成员 `chessboardCorners`，4.10 里用 `getChessboardCorners()` 取。**用同一个 board 对象的角点表配 `charucoIds`，是保证 3D 与 2D 严格对应的最稳做法。**

---

## 2. 为什么（原理）

### 2.1 为什么至少需要 4 个点

未知数 6 个（旋转 3 + 平移 3），每对 3D-2D 点提供 2 个方程，3 对点就凑满 6 个。但这正是 P3P 问题，数学上最多 4 组解——相机绕板转几个位置都能让这 3 个点投到同样像素。第 4 个点用来在候选解里挑出重投影误差最小的，位姿才唯一。

我们的板是**平面**板：所有 3D 点的 `z_board` 都是 0，投影方程退化成单应矩阵 `H = K * [r1 r2 t]`；4 个不共线的点就能解出 H，再分解出 R 和 t。所以平面板的理论下限就是 4 个点，但平面情况天然存在「两解歧义」（相机在板的正面与镜面位置），只能靠额外点或重投影误差挑。

实际建议：**低于 6 个角点宁可不发位姿**；4 个点是「能解」，6 个点才「敢用」。本项目正常能看到十几到二十几个角点，被手挡一半也有 8–12 个。

### 2.2 为什么点越多越好

角点像素坐标一定有噪声：亚像素精度通常 0.1–0.5 px，光照差、运动模糊时更大。4 个点解位姿时，每个点的误差都直接进入结果；25 个点时，solvePnP 变成最小二乘问题，噪声被平均掉，位姿稳定性高一个量级。

另外，ChArUco 用的是棋盘内角点（两个白格交点），亚像素精化后比 marker 四角更准，04 篇的 `interpolateCornersCharuco` 就是为这个。

### 2.3 输出到底表示什么（最容易错的一节）

OpenCV 官方文档对 solvePnP 的说明是：返回的旋转和平移向量，把**物体坐标系**中表达的点变换到**相机坐标系**。写成公式：

```text
X_cam = R * X_board + t
```

这条公式有三个直接推论，必须记死：

1. 把 `X_board = (0, 0, 0)` 代入，得到 `X_cam = t`。所以 **`tvec` 是板坐标系原点在相机系中的位置**。本项目的板原点在板的左下角，不是板中心。
2. 把 `X_board = (1,0,0)`、`(0,1,0)`、`(0,0,1)` 分别代入，得到 R 的第 1、2、3 列，分别是板 X、Y、Z 轴在相机系中的方向向量。
3. 板中心的板系坐标是 `c = (0.45, 0.45, 0)`（半宽、半高），所以**板中心在相机系 = R * c + t**，不是 `t`。

用「板正对相机、板中心位于光轴上、距离 1 m」这个特例验证一下方向。相机系是 X 右、Y 下、Z 前；板系是 X 右、Y 上、Z 垂直板面向外。板正面朝相机时：

- 板 X 轴（右）与相机 X 轴（右）同向；
- 板 Y 轴（上）与相机 Y 轴（下）反向；
- 板 Z 轴（朝外、朝相机）与相机 Z 轴（朝前、远离相机）反向。

所以 `R ≈ diag(1, -1, -1)`，也就是绕 X 轴转 180°，`rvec ≈ (3.14, 0, 0)`；板中心在 `(0, 0, 1)`，于是板原点 `tvec = center - R*c = (-0.45, 0.45, 1.0)`。

> 🔀 **版本差异（这一段务必读）**：上面推导的是 **OpenCV 4.5.4 的板系约定**（原点在左下角、X 右、Y 上、Z 朝观察者；板正对相机时 R ≈ diag(1,-1,-1)）。
> 从 **OpenCV 4.7 起（含 4.10）默认约定反了过来**：原点在**左上角**、X 右、**Y 向下**、**Z 指向板内**。同一块板、同一个姿势，新版给出 `R ≈ 单位阵`、`rvec ≈ (0, 0, 0)`、四元数 ≈ `(0, 0, 0, 1)`。
> **好消息**：板中心公式 `center = R * (0.45, 0.45, 0) + t` 在两种约定下都成立——因为 `(0.45, 0.45, 0)` 在两种约定下都恰好是板的几何中心。这正是本项目只用「板中心」表达位置、而把「板轴朝哪」写进报告说明的原因。
> **必须做的两件事**：① 报告里写清你实际用的是哪一版约定（看调试图上绿轴朝上还是朝下即可）；② 如果在 4.7+ 上跑，而实体板是用 4.5.x 生成的（本仓库 `config/board.yaml` 的注释即暗示这一点），必须加 `board.setLegacyPattern(true)`，否则偶数行板的 marker ID 与位置对不上，Charuco 角点直接插值不出来。官方头文件原文：*Legacy setting creates chessboard patterns starting with a white box in the upper left corner if there is an even row count of chessboard boxes … ensures compatibility to patterns created with OpenCV versions prior OpenCV 4.6.0*（见 issues/23152）。

看到这里你应该有两个反应：一是 `rvec` 不是零、`tvec.x` 是负数，都**正常**；二是如果直接把 `tvec` 当板中心，就会把中心报成「左边 45 cm、后面 1 m」，而实际中心就在光轴上。板是 0.9 m 见方，左下角到中心约 0.636 m，板一转，这个误差方向还会跟着转。

> ⚠️ **注意**：很多教程贴的代码里直接拿 `tvec` 画位姿，那是「以板原点为原点」的位姿，不是任务书要的「以板中心为原点」。验收时这是硬性要求，会被一眼看出来。

### 2.4 解出来了，怎么知道它对不对

`solvePnP` 返回 `true` 只表示「算完了」，不表示「算对了」——官方 issue 里就有 ITERATIVE 返回成功、重投影误差却高达 4.5×10¹⁸ 像素的案例。所以每帧解完必须自己校验。

**重投影误差**的定义：把解出的 `rvec/tvec` 和 `objectPoints` 用 `cv::projectPoints` 再投影回图像，与检测到的 `imagePoints` 逐点算像素距离，取均方根（RMSE）。它同时能抓住三类错误：

- 2D/3D 配对错 → 误差几十到几百 px；K/D 或板参数单位错 → 几到几十 px；角点质量差 → 零点几到几 px。

阈值经验（1440×1080、板在 0.3–3 m）：**< 1 px 优秀，1–2 px 正常，2–5 px 可疑，> 5 px 判失败**。也要看单点最大误差：平均 0.8 px 但某点 20 px，说明该角点检歪了。

> 🎯 **本项目落点**：把重投影误差当成位姿的可信度分数：< 2 px 才发布 `/recognition/board_pose`，> 5 px 走 STALE 分支保留上一次有效位姿。这比「solvePnP 返回 true 就发」稳得多。

---

## 3. 怎么做（动手）

### 3.1 先确认 K、D 和角点数量

K 来自 `CameraInfo`：`k` 是长度 9 的 `std::array<double, 9>`（行主序），`d` 是 `std::vector<double>`（plumb_bob 通常 5 个）。转 `cv::Mat` 时必须 **clone**，否则消息释放后 K 就是野指针。

```cpp
#include <opencv2/calib3d.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

void onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info)
{
  if (info->k.size() != 9) {
    RCLCPP_WARN(get_logger(), "CameraInfo K is empty, waiting for calibration");
    return;
  }
  // 行主序：k[0]=fx  k[2]=cx  k[4]=fy  k[5]=cy
  const cv::Mat K_view(3, 3, CV_64F, const_cast<double *>(info->k.data()));
  K_ = K_view.clone();   // 必须 clone：K_view 不拥有数据
  if (!info->d.empty()) {
    const cv::Mat D_view(1, static_cast<int>(info->d.size()), CV_64F,
                         const_cast<double *>(info->d.data()));
    D_ = D_view.clone();
  } else {
    D_ = cv::Mat();      // 空 Mat 表示零畸变
  }
  RCLCPP_INFO(get_logger(), "camera: fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
              K_.at<double>(0, 0), K_.at<double>(1, 1),
              K_.at<double>(0, 2), K_.at<double>(1, 2));
}
```

> ⚠️ **注意**：不要把 `CameraInfo` 的投影矩阵 `P` 当 `K` 用。`P` 的前 3×3 与 K 很像，但它是给立体校正用的投影矩阵，不能拿来解 PnP。也别把 `k` 写成列主序——ROS 与 OpenCV 都是行主序。

有了 K/D，每帧检测完先做门槛判断：

```cpp
// 检测结果：charucoCorners 与 charucoIds 一一对应
constexpr std::size_t kMinCorners = 6;   // 少于 6 个角点直接不解算
if (K_.empty()) {
  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for CameraInfo");
}
if (K_.empty() || charucoCorners.size() < kMinCorners) {
  // 失败分支：不调用 solvePnP，本帧不发位姿；缓存年龄的更新见 3.5 节
  return;
}
```

### 3.2 把 2D 角点配成 3D 点（两版 API）

这一步的要点只有一句：**`charucoIds[i]` 既是 `charucoCorners[i]` 的编号，也是板角点表的索引，必须按同一顺序成对取**。

**OpenCV 4.5.4 写法**（aruco 在 `opencv_contrib`，头文件在 `opencv2/aruco/`）：

```cpp
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>

// 板对象在构造函数里建好，成员变量：
// cv::Ptr<cv::aruco::CharucoBoard> board_ =
//     cv::aruco::CharucoBoard::create(6, 6, 0.15f, 0.12f, dict);
std::vector<cv::Point3f> objectPoints;
std::vector<cv::Point2f> imagePoints;
objectPoints.reserve(charucoIds.size());
imagePoints.reserve(charucoIds.size());
for (std::size_t i = 0; i < charucoIds.size(); ++i) {
  const int id = charucoIds[i];
  if (id < 0 || id >= static_cast<int>(board_->chessboardCorners.size())) {
    continue;   // 防御：ID 越界不参与解算
  }
  objectPoints.push_back(board_->chessboardCorners[id]);  // 3D：板坐标系
  imagePoints.push_back(charucoCorners[i]);               // 2D：像素
}
```

**OpenCV 4.7+/4.10 写法**（aruco 并入 `objdetect`，板对象改成值类型，并提供了 `matchImagePoints` 一步配对）：

```cpp
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

// 板对象是值类型成员：cv::aruco::CharucoBoard board_;
std::vector<cv::Point3f> objectPoints;
std::vector<cv::Point2f> imagePoints;
board_.matchImagePoints(charucoCorners, charucoIds, objectPoints, imagePoints);
// 等价手写：
// const std::vector<cv::Point3f> corners = board_.getChessboardCorners();
// for (std::size_t i = 0; i < charucoIds.size(); ++i) {
//   objectPoints.push_back(corners[charucoIds[i]]);
// }
```

> 🔀 **版本差异**：4.5.4 的 3D 点来自公开成员 `board->chessboardCorners`（`cv::Ptr<cv::aruco::CharucoBoard>`，用静态 `CharucoBoard::create(6, 6, 0.15f, 0.12f, dict)` 创建）；4.7+ 的板改成值类型 `cv::aruco::CharucoBoard board(cv::Size(6, 6), 0.15f, 0.12f, dict)`，3D 点通过 `board.getChessboardCorners()` 或 `board.matchImagePoints()` 取。4.5.4 还提供便捷函数 `cv::aruco::estimatePoseCharucoBoard(charucoCorners, charucoIds, board, K, D, rvec, tvec)`（内部就是查表 + solvePnP），但它在 4.7+ 已被标记 deprecated（官方推荐 `matchImagePoints + solvePnP`），所以两版都建议「自己配对 + 自己调 solvePnP」。
>
> ⚠️ **偶数行图案的额外坑（6×6 板必看）**：ChArUco 板的**图案生成**在 OpenCV 4.6.0 有过一次不兼容修改，只影响偶数行数（我们的 6 行正好中招）。如果你们手里的实体板是用旧版 OpenCV（4.5.x 或更早）生成的，而你在 4.10 里用默认参数建板，程序会认为 marker 在别的位置，结果是位姿翻转或重投影误差异常。4.7+ 可以调用 `board.setLegacyPattern(true)` 对齐旧图案；先按默认跑，若 reproj 很大、轴方向明显反了，再打开 legacy 试一次，哪个重投影误差小用哪个。

### 3.3 调用 solvePnP

4.5.4 与 4.10 的 `solvePnP` 签名完全一致（`calib3d` 模块从 4.x 到 4.10 未变）：

```cpp
bool cv::solvePnP(InputArray objectPoints, InputArray imagePoints,
                  InputArray cameraMatrix, InputArray distCoeffs,
                  OutputArray rvec, OutputArray tvec,
                  bool useExtrinsicGuess = false,
                  int flags = SOLVEPNP_ITERATIVE);
```

`useExtrinsicGuess` 一般传 `false`。想用上一帧位姿做迭代初值可以传 `true`（只有 `SOLVEPNP_ITERATIVE` 会用它），但初值错了会卡在局部最优，新手先不用。

`flags` 决定用哪种算法。下表是按官方文档整理的选择依据：

| 标志 | 适用场景 | 点数要求 | 本项目建议 |
| --- | --- | --- | --- |
| `SOLVEPNP_ITERATIVE` | 通用；平面时用单应初始化再 LM 优化 | ≥4（非平面要 ≥6 做 DLT 初值） | **默认选它** |
| `SOLVEPNP_IPPE` | 平面目标专用，速度快，遮挡时点数少也能解 | ≥4 且 3D 点共面 | 角点只有 4–8 个时优先试 |
| `SOLVEPNP_SQPNP` | 全局最优、速度快，4.5 起可用 | ≥3 | 想对比时试，一般不差 |
| `SOLVEPNP_EPNP` | 非平面点集 | ≥4 | 平面板不推荐（退化） |
| `SOLVEPNP_P3P` / `SOLVEPNP_AP3P` | 只有 4 个点的极简场景 | 恰好 4 | 不适用（我们有 6–25 个） |
| `SOLVEPNP_IPPE_SQUARE` | 单个正方形 marker 的四点，顺序有严格要求 | 恰好 4 | **不要用**（板角点顺序不满足） |
| `SOLVEPNP_DLS` / `SOLVEPNP_UPNP` | 官方文档标注实现不稳定 | — | 不用 |

> 🔀 **版本差异**：`solvePnP`、`cv::Rodrigues`、`cv::projectPoints` 的签名在 4.5.4 与 4.7+/4.10 中一致，本篇这几个函数两版通用；真正的版本差异集中在 aruco/charuco 的取点方式（3.2 节）与 CMake 组件名（`aruco` vs `objdetect`）上。如果你用 4.5.4，链接组件写 `aruco`（需要 `libopencv-contrib-dev`）；用 4.10 写 `objdetect`（主包自带）。

推荐：默认 `SOLVEPNP_ITERATIVE`；某帧角点很少（4–8 个）时改用 `SOLVEPNP_IPPE` 再解一次，取误差小的那个。下面是完整实现，把「配对 → solvePnP → Rodrigues → 板中心 → 重投影校验」一次做完：

```cpp
#include <cmath>
#include <opencv2/calib3d.hpp>

struct BoardPose {
  bool valid = false;                  // 本帧解算是否可信
  int usedPoints = 0;                  // 参与解算的角点数
  cv::Mat rvec;                        // 3x1 CV_64F，板系 -> 相机系
  cv::Mat tvec;                        // 3x1 CV_64F，板原点在相机系
  cv::Mat R;                           // 3x3 CV_64F，旋转矩阵
  cv::Vec3d centerCam{0.0, 0.0, 0.0};  // 板中心在相机系（米）
  double reprojErrorPx = -1.0;         // 平均重投影误差；-1 表示无法计算
};

// 板中心在板坐标系中的位置：6 * 0.15 / 2 = 0.45
static const cv::Vec3d kBoardCenter(0.45, 0.45, 0.0);

double meanReprojectionError(const std::vector<cv::Point3f> &objectPoints,
                             const std::vector<cv::Point2f> &imagePoints,
                             const cv::Mat &rvec, const cv::Mat &tvec,
                             const cv::Mat &K, const cv::Mat &D)
{
  std::vector<cv::Point2f> projected;
  cv::projectPoints(objectPoints, rvec, tvec, K, D, projected);
  if (projected.empty() || projected.size() != imagePoints.size()) {
    return -1.0;
  }
  double sumSq = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    const double dx = static_cast<double>(projected[i].x) - imagePoints[i].x;
    const double dy = static_cast<double>(projected[i].y) - imagePoints[i].y;
    if (!std::isfinite(dx) || !std::isfinite(dy)) {
      return -1.0;
    }
    sumSq += dx * dx + dy * dy;
  }
  return std::sqrt(sumSq / static_cast<double>(projected.size()));
}

BoardPose estimateBoardPose(const std::vector<cv::Point3f> &objectPoints,
                            const std::vector<cv::Point2f> &imagePoints,
                            const cv::Mat &K, const cv::Mat &D,
                            int flags = cv::SOLVEPNP_ITERATIVE)
{
  BoardPose pose;
  pose.usedPoints = static_cast<int>(objectPoints.size());
  if (objectPoints.size() < 6 || objectPoints.size() != imagePoints.size() ||
      K.empty() || K.rows != 3 || K.cols != 3) {
    return pose;   // valid 保持 false
  }

  if (!cv::solvePnP(objectPoints, imagePoints, K, D, pose.rvec, pose.tvec,
                    false, flags)) {
    return pose;
  }

  cv::Rodrigues(pose.rvec, pose.R);   // 旋转向量 -> 旋转矩阵

  // 板中心 = R * c_board + t，注意必须乘 R
  const cv::Mat cBoard = (cv::Mat_<double>(3, 1) <<
                          kBoardCenter[0], kBoardCenter[1], kBoardCenter[2]);
  const cv::Mat centerCam = pose.R * cBoard + pose.tvec;
  pose.centerCam = cv::Vec3d(centerCam.at<double>(0, 0),
                             centerCam.at<double>(1, 0),
                             centerCam.at<double>(2, 0));

  pose.reprojErrorPx = meanReprojectionError(objectPoints, imagePoints,
                                             pose.rvec, pose.tvec, K, D);
  const bool inFront = pose.tvec.at<double>(2, 0) > 0.05;   // 板必须在相机前方
  pose.valid = (pose.reprojErrorPx >= 0.0 && pose.reprojErrorPx < 5.0) && inFront;
  return pose;
}
```

注意 `cv::projectPoints` 的输入是 `rvec`（旋转向量）而不是 R（旋转矩阵），不要传错。输出 `imagePoints` 用 `std::vector<cv::Point2f>` 接收即可。

### 3.4 从 rvec/tvec 得到板中心

核心就一行公式：

```text
center_cam = R * (0.45, 0.45, 0)^T + tvec
```

代码上一节已经给过，这里手算一遍确认语义：`Rodrigues` 把 rvec 变成 R，板中心板系坐标 `(0.45, 0.45, 0)`，旋转到相机系再加平移。板正对相机、中心在光轴 1 m 处时，`tvec = (-0.45, 0.45, 1.0)`、`R = diag(1,-1,-1)`，`R * c = (0.45, -0.45, 0)`，相加得 `center = (0, 0, 1)`。`tvec` 三个分量全不对，算完中心却分毫不差。

> ⚠️ **注意**：换板时 `kBoardCenter` 必须跟着改；更稳妥的写法是从 board 对象推：`(squaresX * squareLength / 2, squaresY * squareLength / 2, 0)`，避免魔法数字。

### 3.5 有效性判定与 STALE 状态

解出来还要决定「这一帧算不算数」。下面几条规则任何一条不满足都走 STALE：

| 检查项 | 判据 | 不满足时 |
| --- | --- | --- |
| 点数 | `objectPoints.size() >= 6` | 不调用 solvePnP |
| 求解结果 | `solvePnP` 返回 `true` 且数值有限 | 判失败 |
| 板在相机前方 | `tvec.z > 0.05`（5 cm） | 判失败（板在背后或贴镜头） |
| 重投影误差 | `< 5 px`（建议 `< 2 px` 更严） | 判失败 |
| 帧间跳变 | 与上一位姿中心距离 < 0.5 m、旋转角 < 45° | 判失败（多半是配错或解飞） |

帧间跳变检查用两个小函数就够：

```cpp
#include <algorithm>
#include <cmath>

// 两个旋转矩阵之间的夹角（弧度）
double rotationAngleBetween(const cv::Mat &R1, const cv::Mat &R2)
{
  const cv::Mat dR = R1.t() * R2;   // 相对旋转
  const double trace = dR.at<double>(0, 0) + dR.at<double>(1, 1) +
                       dR.at<double>(2, 2);
  const double cosTheta = std::clamp((trace - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(cosTheta);
}

bool plausibleJump(const BoardPose &prev, const BoardPose &cur)
{
  const cv::Vec3d delta = cur.centerCam - prev.centerCam;
  const double distance = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] +
                                    delta[2] * delta[2]);
  const double kJumpLimitM = 0.5;          // 30 FPS 视频，33 ms 移动 0.5 m 不现实
  const double kAngleLimitRad = 45.0 * CV_PI / 180.0;
  return distance < kJumpLimitM &&
         rotationAngleBetween(prev.R, cur.R) < kAngleLimitRad;
}
```

STALE 的语义是「最近一次有效位姿 + 距它多少秒」，缓存结构如下（06 篇会复用）：

```cpp
struct PoseCache {
  bool hasLast = false;
  cv::Mat lastRvec;                            // 最近一次有效位姿
  cv::Mat lastTvec;
  cv::Mat lastR;
  cv::Vec3d lastCenter{0.0, 0.0, 0.0};
  rclcpp::Time lastStamp{0, 0, RCL_SYSTEM_TIME};  // 最近一次成功的图像时间戳
  double ageSec = -1.0;                        // 距最近一次成功的秒数；-1 = 从未成功
};

PoseCache cache;

// 成功分支
cache.hasLast = true;
cache.lastRvec = pose.rvec;         // cv::Mat 赋值是浅拷贝（共享数据）
cache.lastTvec = pose.tvec;
cache.lastR = pose.R;
cache.lastCenter = pose.centerCam;
cache.lastStamp = imageStamp;       // rclcpp::Time(image_msg->header.stamp)
cache.ageSec = 0.0;

// 失败分支：位姿不更新，只更新年龄
if (cache.hasLast) {
  cache.ageSec = (this->now() - cache.lastStamp).seconds();
}
```

> ⚠️ **注意**：`cv::Mat` 赋值是浅拷贝（引用计数），`pose.rvec` 是函数局部变量返回的，赋给 `cache.lastRvec` 后不原地修改就没问题；若后续复用同一 `cv::Mat` 缓冲区，记得 `.clone()`（01 篇 Mat 内存模型）。

> 🎯 **本项目落点**：失败时**不要发** `/recognition/board_pose`（任务书要求「仅在本帧解算成功时发布」），但要把 `pose_valid=false`、`has_last_pose`、`last_pose`、`pose_age_sec` 填进可选的 `BoardObservation` 消息；调试图才需要把「上一次有效位姿」继续画出来并标 STALE。

### 3.6 组装 PoseStamped

最后把 `centerCam` 和 R 装进 ROS2 位姿消息：坐标系用 `camera_frame`，时间戳沿用对应图像的（**不要用 `now()`**）。

```cpp
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

geometry_msgs::msg::PoseStamped toPoseStamped(const BoardPose &pose,
                                              const std_msgs::msg::Header &imageHeader)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header = imageHeader;               // stamp 沿用图像，frame_id 仍是 camera_frame
  msg.header.frame_id = "camera_frame";
  msg.pose.position.x = pose.centerCam[0];
  msg.pose.position.y = pose.centerCam[1];
  msg.pose.position.z = pose.centerCam[2];

  // 旋转矩阵 -> 四元数（tf2 版）
  tf2::Matrix3x3 m(pose.R.at<double>(0, 0), pose.R.at<double>(0, 1), pose.R.at<double>(0, 2),
                   pose.R.at<double>(1, 0), pose.R.at<double>(1, 1), pose.R.at<double>(1, 2),
                   pose.R.at<double>(2, 0), pose.R.at<double>(2, 1), pose.R.at<double>(2, 2));
  tf2::Quaternion q;
  m.getRotation(q);
  q.normalize();                          // 保证模长为 1
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
  return msg;
}
```

如果不想引入 tf2 依赖，手写一个旋转矩阵转四元数也只要二十行，用 Shepperd 方法（挑对角线上最大的分量做除数，避免除以接近零的数）：

```cpp
struct RotationQuat {
  double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

RotationQuat rotationToQuaternion(const cv::Mat &R)
{
  const double m00 = R.at<double>(0, 0), m01 = R.at<double>(0, 1), m02 = R.at<double>(0, 2);
  const double m10 = R.at<double>(1, 0), m11 = R.at<double>(1, 1), m12 = R.at<double>(1, 2);
  const double m20 = R.at<double>(2, 0), m21 = R.at<double>(2, 1), m22 = R.at<double>(2, 2);
  RotationQuat q;
  const double trace = m00 + m11 + m22;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;              // s = 4w
    q.w = 0.25 * s;
    q.x = (m21 - m12) / s;
    q.y = (m02 - m20) / s;
    q.z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;    // s = 4x
    q.w = (m21 - m12) / s;
    q.x = 0.25 * s;
    q.y = (m01 + m10) / s;
    q.z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;    // s = 4y
    q.w = (m02 - m20) / s;
    q.x = (m01 + m10) / s;
    q.y = 0.25 * s;
    q.z = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;    // s = 4z
    q.w = (m10 - m01) / s;
    q.x = (m02 + m20) / s;
    q.y = (m12 + m21) / s;
    q.z = 0.25 * s;
  }
  const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  q.w /= norm;
  q.x /= norm;
  q.y /= norm;
  q.z /= norm;
  return q;
}
```

更省事的选项：OpenCV 4.5.4 起 `core` 自带 `cv::Quatd`（`<opencv2/core/quaternion.hpp>`），两版写法相同：`cv::Quatd q = cv::Quatd::createFromRotMat(pose.R).normalize();`，直接取 `q.w/q.x/q.y/q.z` 公开成员。和 tf2 二选一，别混用两套四元数类型。

> 🔀 **版本差异**：`cv::Quatd` 在 4.5.4 与 4.10 中的用法完全一致（4.5.4 的 `opencv2/core/quaternion.hpp` 里已经提供 `Quatd::createFromRotMat` 与 `normalize()`），所以「旋转矩阵转四元数」这一段不存在版本分叉；真正需要分版本的是 3.2 节的 aruco/charuco API。如果你的 4.5.4 环境缺 contrib 头文件，先确认装的是 `libopencv-contrib-dev`。

---

## 4. 本项目落点

这一篇的内容在项目里落在识别节点：

| 环节 | 本项目约定 |
| --- | --- |
| 输入 3D 点 | 板角点表（`board->chessboardCorners` / `board.getChessboardCorners()`），单位米 |
| 输入 2D 点 | 04 篇检测 + 插值得到的 `charucoCorners`，按 `charucoIds` 配对 |
| 输入 K/D | `/camera/front/camera_info`，Sensor Data QoS 订阅，K/D 各 clone 一份 |
| 输出位姿 | `/recognition/board_pose`（`geometry_msgs/msg/PoseStamped`），仅在有效时发布 |
| 坐标系 | `camera_frame`，X 向右、Y 向下、Z 向前 |
| 原点 | 板中心 `(0.45, 0.45, 0)`，不是板左下角 |
| 时间戳 | 沿用对应图像的 `header.stamp` |
| 质量门槛 | 角点数 ≥ 6，重投影误差 < 5 px（建议 < 2 px），`tvec.z > 0.05` |
| STALE | 失败时保留最近一次有效位姿，`pose_age_sec` 累加 |

自检动作：板正对相机 1 m 处，应看到 `tvec.z ≈ center.z ≈ 1.0`、`center ≈ (0, 0, 1)`、`reproj < 1 px`、四元数模长 ≈ 1；板往右移 `center.x` 变正，往前移 `center.z` 变小。都对本篇才算过关。

性能量级：25 个点的 `solvePnP` + 一次 `projectPoints` 远小于 1 ms，相对检测（5–15 ms）可以忽略；拖慢帧率的是 1440×1080 的检测与画图。

---

## 常见报错与坑

| 报错信息 / 现象 | 原因 | 解决 |
| --- | --- | --- |
| 位姿每帧乱跳、重投影误差几十到几百 px | `objectPoints` 与 `imagePoints` 顺序不一致（比如只给 2D 点排了序） | 用同一个 `charucoIds` 顺序成对取；优先用 `matchImagePoints` |
| `tvec.z ≈ 150`，板看起来在 150 m 外 | 板参数用了厘米（`square_length` 填 15） | 板参数统一用米；`tvec` 单位跟随 `objectPoints` 单位 |
| 板正对相机时 `rvec ≈ (3.14, 0, 0)`（4.5.4）或 `≈ (0, 0, 0)`（4.7+），以为解错了 | 两版板系约定差 180°：4.5.4 是 Y 向上、Z 朝观察者；4.7+ 是 Y 向下、Z 指向板内 | 用 `tvec.z > 0`、重投影误差、调试图上绿轴朝向三重确认；换 OpenCV 版本后必须复核一次 |
| 板中心坐标总是差半米左右 | 直接把 `tvec` 当板中心 | `center = R * (0.45, 0.45, 0) + tvec` |
| 重投影误差很小，但位姿翻转了 180°、轴的方向明显反了 | 实体板图案与程序里 `CharucoBoard` 的图案不匹配（4.6.0 前后偶数行图案生成规则不同） | 用生成打印板的那一版 OpenCV 建板；4.7+ 试 `board.setLegacyPattern(true)`；比较两种设置下的重投影误差 |
| `solvePnP` 返回 false 或抛异常 | 输入点为空、K 为空、点数不足、`charucoIds` 越界 | 先查角点数 ≥ 6、K 九个数非零、ID 在 `[0, 25)` |
| 四元数模长不是 1，RViz/Foxglove 里姿态怪 | R 转四元数后没归一化，或把 `(w,x,y,z)` 顺序写成了 `(x,y,z,w)` | `q.normalize()`；ROS 字段顺序是 x、y、z、w |
| 位姿和图像对不齐 | 用了 `now()` 当时间戳 | `msg.header.stamp = image->header.stamp` |

---

## 小结

1. `solvePnP` 解的是「板坐标系 → 相机坐标系」的变换，满足 `X_cam = R * X_board + t`；`tvec` 是**板原点**在相机系中的位置，R 的三列是板三个轴在相机系中的方向。
2. 平面板至少 4 个点才能唯一确定位姿，6 个以上才敢用于发布；点越多越准，位姿越稳。
3. 输出语义必须记死：板中心 = `R * (0.45, 0.45, 0) + tvec`，绝不等于 `tvec`；板是 0.9 m 见方时这个差别约 0.64 m。
4. 两版 API 的差异在上游取点：4.5.4 用 `board->chessboardCorners`，4.10 用 `board.getChessboardCorners()` / `matchImagePoints`；`solvePnP` 本身两版一致。
5. 默认用 `SOLVEPNP_ITERATIVE`；角点少时用 `SOLVEPNP_IPPE`；`SOLVEPNP_IPPE_SQUARE` 只适合正方形四点，别乱用。
6. 每帧都要用 `cv::projectPoints` 算重投影误差：< 2 px 可信，> 5 px 判失败，同时检查 `tvec.z > 0` 与帧间跳变。
7. 失败时保留上一次有效位姿并计算年龄（STALE），成功时才发 `PoseStamped`；stamp 沿用图像、frame_id 固定 `camera_frame`。
8. 6×6 板要注意 4.6.0 的偶数行图案变更，必要时 `setLegacyPattern(true)` 对齐实体板。

---

## 练习

1. **1 m 自检测试**：回放视频，把板正对相机放在 1 m 处，打印 `tvec`、`center`、`reproj` 与四元数模长。（验收：`tvec.z` 与 `center.z` 都在 `1.00 ± 0.05` m；`center` 的 x、y 接近 0；`reproj < 2 px`；四元数模长在 `0.999–1.001`。再把板移到约 1.5 m，`center.z` 应变成 `1.5 ± 0.1`）
2. **故意配错**：把 `imagePoints` 的前两个元素交换，再跑同一帧。（验收：重投影误差从 < 2 px 跳到 > 100 px，位姿明显飞到相机后方或极端角度；恢复顺序后误差回到原值。然后确认你的校验逻辑会因此走 STALE、不发布位姿）
3. **两种求解器对比**：同一帧分别用 `SOLVEPNP_ITERATIVE` 和 `SOLVEPNP_IPPE` 解算，打印两者的 `tvec` 差、板中心差与重投影误差。（验收：两者重投影误差都 < 2 px，`tvec` 各分量差 < 0.01 m；记录两种方法各 100 帧的总耗时，理解「快但有歧义风险」和「慢一点但更稳」的取舍）

---

**下一篇**：[06-板中心与坐标轴可视化](./06-板中心与坐标轴可视化.md) —— 把这一篇算出来的位姿画成一张验收老师一眼就能看懂的调试图。
