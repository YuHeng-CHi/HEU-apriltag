# ArUco 与 ChArUco 检测全流程：6×6 板从“看不见”到“25 个角点”（OpenCV 4.5.4 / 4.10 双版本）

> **导读**
>
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 2.0 小时（读 60 分钟，动手写两版检测 50 分钟，调参 10 分钟） |
> | 难度 | ★★★ |
> | 前置知识 | [opencv/01 Mat 内存模型与图像基础](./01-Mat内存模型与图像基础.md)（会用 `cv::Mat` 和 `cv::imwrite`）；[opencv/03 位姿表示与坐标变换](./03-位姿表示与坐标变换.md)（知道 rvec/tvec 是什么） |
> | 对应《动手学ROS2》 | 本书没有 aruco 章节；对应 OpenCV 官方教程 *ArUco marker detection* 与 *ChArUco board detection*（docs.opencv.org 4.x） |
> | 学完你能做到 | ① 用 4.5.4 与 4.10 各写一份能跑的检测代码，并说清两版 API 的一一对应；② 解释 `board.yaml` 里每个参数在代码里落到哪，为什么是 18 个 marker、25 个角点；③ 遇到“检测不到 / ID 对但角点 0 个”能按固定顺序在 5 分钟内定位 |

## 1. 是什么

一句话定义：**ArUco 标记是一张黑白方块二维码，ChArUco 板是把一堆 ArUco 标记按棋盘格规律贴在棋盘白格上、并额外提供亚像素棋盘角点的标定板。**前者负责“我是谁”，后者负责“我有多准”。

### 1.1 ArUco：字典决定“长什么样”

一个 ArUco marker 由两部分组成：内部的 `markerSize × markerSize` 位码（黑=1、白=0），外面包一圈固定宽度的黑边。本项目用的是 `DICT_4X4_50`：

- **4×4**：内部码位 4×4 = 16 bit，所以一个 marker 在实测数据里 `markerSize = 4`；
- **50**：字典里一共 50 个合法码字，编号 0–49，本项目只用前 18 个（因为板子上只有 18 个白格）；
- 官方注释写明这 50 个码字两两之间的**最小汉明距离是 4**，而实测 `maxCorrectionBits = 1`——翻译成人话：这种字典“很难认错”，但也几乎“纠不了错”，一位翻转就可能判成别的 ID 或者直接丢弃。所以它抗误检强、抗污损弱，适合清晰、距离不太远的场景。

为什么挑 4×4 而不是 6×6？码位越少，marker 本身越小（同样物理尺寸下每个码位的像素更多，远处也能解出来），越适合小尺寸的板；代价是字典容量小、互相区分度低。本项目 18 个 ID 用 4×4×50 刚好。

### 1.2 ChArUco：为什么它比“一堆独立 marker”更适合位姿

单独一个 ArUco marker 也能 `solvePnP`（4 个角点），但角点就是 marker 的四个黑边角，精度一般，而且被挡住就完全没数据。ChArUco 板换了个思路：

1. **marker 只负责“定位 + 身份”**——看到 ID 就知道它在板上的理论位置；
2. **真正的测量点换成棋盘内角点**——这些角点是黑白格交界的“尖锐角”，可以用 `cornerSubPix` 精化到亚像素；
3. 一个内角点周围通常有 2–4 个 marker，坏掉一两个还能从另外几个插值出来，**抗遮挡**；
4. 25 个点一起解位姿，比 4 个点稳得多，这也是验收要求“板中心位姿”而不是“marker 位姿”的原因。

### 1.3 板上到底有多少东西

```text
6 × 6 = 36 个方格（每格 0.15 m），白格上贴 18 个 marker（ID 0–17），
棋盘内角点 = (6-1) × (6-1) = 25 个。

   +---+---+---+---+---+---+
   | M |   | M |   | M |   |    M = ArUco marker（边长 0.12 m，贴在白格里）
   +---+---+---+---+---+---+
   |   | M |   | M |   | M |    内角点 = 相邻四格的交点，横竖各 5 条 → 5 × 5 = 25
   +---+---+---+---+---+---+
   | M |   | M |   | M |   |    板边长 = 6 × 0.15 m = 0.90 m × 0.90 m
   +---+---+---+---+---+---+
   |   | M |   | M |   | M |    板中心在板坐标系下 = (0.45, 0.45, 0)
   +---+---+---+---+---+---+
   | M |   | M |   | M |   |
   +---+---+---+---+---+---+
   |   | M |   | M |   | M |
   +---+---+---+---+---+---+
```

上面这张图只表达“marker 落在白格上”这个规律；**ID 0 具体落在哪个白格，4.5.4 与 4.6+ 是不一样的**（见 4.3 节，这是本文最值钱的一条坑）。

项目里的 `config/board.yaml` 就是这些参数的唯一来源：

```yaml
%YAML:1.0
---
dictionary: "DICT_4X4_50"
squares_x: 6
squares_y: 6
square_length_m: 0.15
marker_length_m: 0.12
# 空数组采用 OpenCV 4.5.4 的默认连续 ID；自定义数组须按 board.objPoints 顺序填写。
marker_ids: []
```

| 字段 | 值 | 代码里的落点 | 说错会怎样 |
| --- | --- | --- | --- |
| `dictionary` | DICT_4X4_50 | `getPredefinedDictionary(...)` | 字典不对 → 一个 marker 都检不到 |
| `squares_x/y` | 6 / 6 | `CharucoBoard` 的第一个参数 | 角点数、板尺寸全错 |
| `square_length_m` | 0.15 | `squareLength`（米） | 位姿整体缩放，差 100 倍很常见 |
| `marker_length_m` | 0.12 | `markerLength`（米） | 必须小于格长，否则构造断言失败 |
| `marker_ids` | 空 | 空 → 用默认连续 ID 0–17 | 非空且顺序错 → 角点插值全错 |

## 2. 为什么（原理）

### 2.1 一个 marker 是怎么被“读”出来的

检测器内部大致四步，理解了这四步，你才知道每个参数在管哪一段：

1. **自适应阈值**：把灰度图按局部窗口二值化，光不均也能分出黑白。窗口从 `adaptiveThreshWinSizeMin` 扫到 `adaptiveThreshWinSizeMax`，步长 `adaptiveThreshWinSizeStep`；`adaptiveThreshConstant` 是二值化的偏移量。
2. **找轮廓 + 多边形逼近**：对每个连通域做多边形拟合，只留下“像四边形”的候选。拟合容差由 `polygonalApproxAccuracyRate` 控制（相对周长的比例）。
3. **尺寸过滤**：周长太小或太大的候选直接扔掉。`minMarkerPerimeterRate = 0.03` 的意思是“周长至少是图像最长边的 3%”——在 1440 宽的图上就是 43 像素，对应 marker 边长约 11 像素。**远处的小板检不到，九成是这一条在拦。**
4. **透视校正 + 解码**：把四边形拉成正方形，按网格采样出 bit，再和字典里的 50 个码字比汉明距离，最近的且错误位数在 `errorCorrectionRate × maxCorrectionBits` 之内才算数。解不出来的候选会进 `rejectedImgPoints`，调参时把它画出来非常有帮助。

四步走完，你得到的是 `markerIds` 和每个 marker 顺时针的 4 个角点。

### 2.2 从 marker 角点到棋盘角点：interpolate 在做什么

ChArUco 的 25 个内角点并不是直接检测出来的，而是“算 + 精化”出来的：

1. 对每个棋盘内角点，板上已经记录了它最近的是哪几个 marker 的哪几个角点（这个关系在构造 `CharucoBoard` 时就算好了）；
2. 如果这些相邻 marker 里**至少 `minMarkers` 个被检出**（默认 2），就用单应矩阵（给了相机内参时用位姿近似）把该内角点的理论 3D 位置投影到图像上，得到初值；
3. 以初值开窗，在图像上跑一次亚像素角点精化，得到最终的 `charucoCorners`。

这解释了三件事：**为什么至少 2 个相邻 marker 才给角点**（`minMarkers`）、**为什么给相机内参能提精度**、**为什么“ID 全对但角点只有几个”通常是遮挡或 `minMarkers` 设太大**。

> 🔀 **版本差异**：4.5.4 里这套逻辑是一个自由函数 `cv::aruco::interpolateCornersCharuco(markerCorners, markerIds, image, board, charucoCorners, charucoIds, K, D, minMarkers)`，`minMarkers` 是最后一个参数，默认 2。4.7+/4.10 把它并进了 `cv::aruco::CharucoDetector`，`minMarkers` 变成 `CharucoParameters::minMarkers`，同时新增 `tryRefineMarkers`（默认 false）。另外 4.10 新增了 `board.matchImagePoints(...)`，一步把 2D 角点与板系 3D 点配对好，直接喂 `solvePnP`；4.5.4 的等价物是 `cv::aruco::getBoardObjectAndImagePoints(...)`，或者直接拿 `board->chessboardCorners` 按 `charucoIds` 索引。

### 2.3 为什么“认得出”和“定位准”是两件事

新手常把“marker 数量”当成唯一指标，其实要分开看：

- **marker 数量**决定“板在不在画面里、身份对不对”——它来自解码，精度约 1 像素；
- **charuco 角点数量**决定“能不能解出稳定位姿”——它来自亚像素精化，精度可以到 0.1 像素级。

所以调试打印时应该同时打两个数：`markers: 18, charuco corners: 25` 才叫“完美一帧”；`markers: 18, charuco corners: 0` 说明解码没问题、插值这一步崩了（最常见原因是板子图案版本和代码不匹配，见 4.3 节）；`markers: 9, charuco corners: 12` 说明被遮挡或距离太远，但还能解位姿。

## 3. 怎么做（动手）

### 3.1 先读配置：board.yaml 用 OpenCV 就能读

`config/board.yaml` 的第一行是 `%YAML:1.0`，这是 **OpenCV FileStorage 的格式**，不需要额外装 yaml-cpp，`cv::FileStorage` 直接读（已实测能正确读出 6×6、0.15、0.12 和空数组）。这段代码两版通用：

```cpp
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

struct BoardConfig
{
  std::string dictionary = "DICT_4X4_50";
  int squares_x = 6;
  int squares_y = 6;
  double square_length_m = 0.15;
  double marker_length_m = 0.12;
  std::vector<int> marker_ids;
};

int dictionaryIdFromName(const std::string & name)
{
  if (name == "DICT_4X4_50") { return cv::aruco::DICT_4X4_50; }
  if (name == "DICT_5X5_50") { return cv::aruco::DICT_5X5_50; }
  if (name == "DICT_6X6_250") { return cv::aruco::DICT_6X6_250; }
  throw std::invalid_argument("Unsupported dictionary: " + name);
}

BoardConfig loadBoardConfig(const std::string & path)
{
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) { throw std::runtime_error("Cannot open board config: " + path); }
  BoardConfig cfg;
  fs["dictionary"] >> cfg.dictionary;
  fs["squares_x"] >> cfg.squares_x;
  fs["squares_y"] >> cfg.squares_y;
  fs["square_length_m"] >> cfg.square_length_m;
  fs["marker_length_m"] >> cfg.marker_length_m;
  cv::FileNode ids = fs["marker_ids"];
  if (ids.size() > 0) {
    for (auto it = ids.begin(); it != ids.end(); ++it) { cfg.marker_ids.push_back((int)*it); }
  }
  return cfg;
}
```

> ⚠️ **注意**：空数组 `marker_ids: []` 读出来是“空的序列”，判断要用 `ids.size() == 0`（`ids.empty()` 在这里返回 false，别被名字骗了）。本项目保持空数组即可，用默认连续 ID 0–17；自己改过 ID 的话，数组顺序必须和 `board.objPoints` 的顺序一致。

### 3.2 OpenCV 4.5.4（Ubuntu 22.04 + ROS2 Humble 的标准组合）

4.5.4 的 aruco 在 **opencv_contrib** 里，头文件是 `opencv2/aruco.hpp` 和 `opencv2/aruco/charuco.hpp`，对象都是 `cv::Ptr<T>`：

```cpp
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>

struct CharucoResult454
{
  std::vector<std::vector<cv::Point2f>> marker_corners;
  std::vector<int> marker_ids;
  cv::Mat charuco_corners;             // N×1 CV_32FC2
  cv::Mat charuco_ids;                 // N×1 CV_32SC1
};

cv::Ptr<cv::aruco::CharucoBoard> makeBoard454(const BoardConfig & cfg)
{
  cv::Ptr<cv::aruco::Dictionary> dict =
    cv::aruco::getPredefinedDictionary(dictionaryIdFromName(cfg.dictionary));
  return cv::aruco::CharucoBoard::create(
    cfg.squares_x, cfg.squares_y,
    static_cast<float>(cfg.square_length_m),
    static_cast<float>(cfg.marker_length_m), dict);
}

CharucoResult454 detect454(const cv::Mat & bgr, const cv::Ptr<cv::aruco::CharucoBoard> & board,
                           const cv::Mat & K, const cv::Mat & D)
{
  CharucoResult454 out;
  cv::Ptr<cv::aruco::DetectorParameters> params = cv::aruco::DetectorParameters::create();
  params->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  params->minMarkerPerimeterRate = 0.02;
  params->errorCorrectionRate = 0.6;

  // 第 1 步：找 marker（字典从 board 里取，保证和板子一致）
  cv::aruco::detectMarkers(bgr, board->dictionary, out.marker_corners, out.marker_ids, params);
  if (out.marker_ids.empty()) { return out; }

  // 第 2 步：marker 角点 -> 25 个棋盘内角点（最后一参 minMarkers = 2）
  cv::aruco::interpolateCornersCharuco(out.marker_corners, out.marker_ids, bgr, board,
                                       out.charuco_corners, out.charuco_ids, K, D, 2);
  return out;
}

void draw454(cv::Mat & debug, const CharucoResult454 & r)
{
  cv::aruco::drawDetectedMarkers(debug, r.marker_corners, r.marker_ids, cv::Scalar(0, 255, 0));
  if (!r.charuco_ids.empty()) {
    cv::aruco::drawDetectedCornersCharuco(debug, r.charuco_corners, r.charuco_ids,
                                          cv::Scalar(255, 0, 0));
  }
}

// 3D 点按 charucoIds 从 board->chessboardCorners 里取，喂给 solvePnP
std::vector<cv::Point3f> objectPoints454(const cv::Ptr<cv::aruco::CharucoBoard> & board,
                                         const cv::Mat & charuco_ids)
{
  std::vector<cv::Point3f> obj;
  obj.reserve(charuco_ids.total());
  for (int i = 0; i < charuco_ids.rows; ++i) {
    obj.push_back(board->chessboardCorners.at(charuco_ids.at<int>(i)));
  }
  return obj;
}
```

对应的 CMake 片段（注意组件里要有 `aruco`）：

```cmake
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
target_include_directories(recognition_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(recognition_node ${OpenCV_LIBS})
```

> ⚠️ **注意**：如果你的 OpenCV 是源码编译且没开 contrib，CMake 会报找不到 `aruco` 组件。临时绕法是只写 `find_package(OpenCV REQUIRED)`（不指定组件），此时 `OpenCV_LIBS` 会包含这套 OpenCV 编出来的全部模块；长期还是建议按上面的 apt 依赖装齐。

依赖装不全时，Humble 上一条命令解决：

```bash
sudo apt install ros-humble-cv-bridge ros-humble-camera-info-manager libopencv-dev libopencv-contrib-dev
```

### 3.3 OpenCV 4.7+/4.10（新环境 / 方案 B）

4.7 起 aruco 并入主仓 **objdetect** 模块，对象从 `Ptr` 变成值类型，检测入口变成 `ArucoDetector` / `CharucoDetector` 两个类：

```cpp
#include <opencv2/objdetect/aruco_board.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

cv::aruco::CharucoBoard makeBoard(const BoardConfig & cfg, bool legacy_pattern)
{
  cv::aruco::Dictionary dict =
    cv::aruco::getPredefinedDictionary(dictionaryIdFromName(cfg.dictionary));
  cv::aruco::CharucoBoard board(cv::Size(cfg.squares_x, cfg.squares_y),
                                static_cast<float>(cfg.square_length_m),
                                static_cast<float>(cfg.marker_length_m), dict);
  // 关键：4.6 起棋盘偶数行的图案生成算法变了，和 4.5.4 打印的板不兼容
  board.setLegacyPattern(legacy_pattern);
  return board;
}

struct CharucoResult
{
  std::vector<std::vector<cv::Point2f>> marker_corners;
  std::vector<int> marker_ids;
  std::vector<cv::Point2f> charuco_corners;
  std::vector<int> charuco_ids;
  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> image_points;
};

bool detectBoard(const cv::Mat & bgr, const cv::aruco::CharucoBoard & board,
                 const cv::Mat & K, const cv::Mat & D, CharucoResult & out)
{
  cv::aruco::DetectorParameters detector_params;
  detector_params.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  detector_params.minMarkerPerimeterRate = 0.02;
  detector_params.errorCorrectionRate = 0.6;

  cv::aruco::CharucoParameters charuco_params;
  charuco_params.minMarkers = 2;
  charuco_params.cameraMatrix = K;
  charuco_params.distCoeffs = D;

  // 一句话把“找 marker + 插值角点”全都做了
  cv::aruco::CharucoDetector detector(board, charuco_params, detector_params);
  detector.detectBoard(bgr, out.charuco_corners, out.charuco_ids,
                       out.marker_corners, out.marker_ids);
  if (out.charuco_ids.empty()) { return false; }

  // 3D 板坐标与 2D 角点自动配对，直接喂 solvePnP
  board.matchImagePoints(out.charuco_corners, out.charuco_ids,
                         out.object_points, out.image_points);
  return true;
}

void draw(cv::Mat & debug, const CharucoResult & r)
{
  cv::aruco::drawDetectedMarkers(debug, r.marker_corners, r.marker_ids, cv::Scalar(0, 255, 0));
  cv::aruco::drawDetectedCornersCharuco(debug, r.charuco_corners, r.charuco_ids,
                                        cv::Scalar(255, 0, 0));
}
```

CMake 里组件改成 `objdetect`（实测 4.10 的 `OpenCV_LIBS` 会解析成 `opencv_core;opencv_imgproc;opencv_calib3d;opencv_objdetect`）：

```cmake
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d objdetect)
target_include_directories(recognition_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(recognition_node ${OpenCV_LIBS})
```

### 3.4 两版 API 一一对照（背这张表就够了）

| 功能 | OpenCV 4.5.4（contrib / Ptr） | OpenCV 4.7+/4.10（objdetect / 值类型） |
| --- | --- | --- |
| 头文件 | `<opencv2/aruco.hpp>`、`<opencv2/aruco/charuco.hpp>` | `<opencv2/objdetect/aruco_*.hpp>`、`<opencv2/objdetect/charuco_detector.hpp>` |
| 取字典 | `getPredefinedDictionary(...)` → `Ptr<Dictionary>` | 同函数 → `Dictionary`（值） |
| 建板 | `CharucoBoard::create(6,6,0.15f,0.12f,dict)` | `CharucoBoard(cv::Size(6,6), 0.15f, 0.12f, dict)` |
| 找 marker | 自由函数 `detectMarkers(img, dict, corners, ids, params)` | `ArucoDetector(dict, params).detectMarkers(...)` |
| 插值角点 | `interpolateCornersCharuco(..., K, D, minMarkers)` | `CharucoDetector::detectBoard(...)` + `CharucoParameters::minMarkers` |
| 参数结构 | `DetectorParameters::create()` → `Ptr`，字段用 `->` | `DetectorParameters` 值类型，字段用 `.` |
| 精化参数 | 无 `RefineParameters` 类；`refineDetectedMarkers(..., minRepDistance, errorCorrectionRate)` 直接传数 | `RefineParameters(minRepDistance=10.f, errorCorrectionRate=3.f, checkAllOrders=true)` |
| 3D 板点 | `board->chessboardCorners`（公有成员） | `board.getChessboardCorners()`（成员函数） |
| 3D-2D 配对 | `getBoardObjectAndImagePoints(board, ...)` 或按 id 索引 | `board.matchImagePoints(corners, ids, obj, img)` |
| 生成板图 | `board->draw(Size, img, margin, borderBits)` | `board.generateImage(Size, img, margin, borderBits)` |
| 生成单个 marker | `drawMarker(dict, id, sidePixels, img, borderBits)` | `dict.generateImageMarker(id, sidePixels, img, borderBits)` |
| 画检测结果 | `drawDetectedMarkers` / `drawDetectedCornersCharuco` | 同名同签名（在 objdetect 头文件里） |

> ⚠️ **注意**：4.10 里 `<opencv2/aruco.hpp>` 这个头文件**还在**，但它只是兼容层，里面的 `detectMarkers` 等自由函数都标了 deprecated（编译会给一串 `is deprecated` 警告）。新代码请直接走 `CharucoDetector`，别为了抄旧代码把 warning 留一堆。

### 3.5 调参：先动哪几个旋钮

`DetectorParameters` 有三十多个字段，实际只需要关心下面这几个（默认值见注释）：

| 参数 | 默认 | 管什么 | 什么时候改 |
| --- | --- | --- | --- |
| `minMarkerPerimeterRate` | 0.03 | 允许检出的最小周长（相对图像最长边） | 远处小板检不到：调到 0.02 或更低 |
| `maxMarkerPerimeterRate` | 4.0 | 最大周长，基本不会触发 | 几乎不用改 |
| `adaptiveThreshConstant` | 7 | 自适应阈值的偏移 | 光照很暗/很亮：试 10–15 |
| `polygonalApproxAccuracyRate` | 0.03 | 四边形拟合容差 | 图像模糊、边缘糊：调到 0.05 |
| `cornerRefinementMethod` | NONE | 角点精化方式 | 固定场景用 `CORNER_REFINE_SUBPIX`；有运动模糊试 `CORNER_REFINE_APRILTAG` |
| `cornerRefinementWinSize` | 5 | 亚像素精化窗口 | 角点抖：试 5–9 |
| `errorCorrectionRate` | 0.6 | 允许的错误位数比例 | 4×4 字典纠错极弱，不要靠它“救”ID |

**推荐调参顺序**（从最能解决问题的开始）：先 `minMarkerPerimeterRate`，再 `cornerRefinementMethod`，然后 `adaptiveThreshConstant`，最后才动 `polygonalApproxAccuracyRate`。每次只改一个，改完打印 `markers / charuco corners` 两个数，别一次改三个然后不知道是谁起的作用。

### 3.6 解算前的三道检查

拿到角点不等于能解位姿。进 `solvePnP` 之前至少做三个检查：

```cpp
// 以下按 4.10（值类型）写，4.5.4 的等价写法注在每段后面
// 1) 角点数够不够：少于 6 个解出来的位姿基本不可用（两版一致）
if (static_cast<int>(charuco_ids.size()) < 6) { return false; }

// 2) 角点不能共线（横着一条、竖着一条都算），共线时 solvePnP 会退化
//    4.5.4 的等价写法：if (cv::aruco::testCharucoCornersCollinear(board, charuco_ids)) return false;
if (board.checkCharucoCornersCollinear(charuco_ids)) { return false; }

// 3) ID 必须落在合法范围，防止字典认错后混进野 ID
//    4.5.4 用 board->chessboardCorners.size()
const int max_id = static_cast<int>(board.getChessboardCorners().size()) - 1;
for (int id : charuco_ids) {
  if (id < 0 || id > max_id) { return false; }
}
```

> 🎯 **本项目落点**：这四行判断就是“`/recognition/board_pose` 只在解算成功时发布”的开关——三个检查全过才发位姿，否则走 STALE 分支。调试图上同时标出 `markers: N, charuco corners: M`，验收时一眼就能看出是“没看到板”还是“看到板但角点不够”。

### 3.7 生成可打印的板并验证

需要重新打印板子时，4.5.4 用 `board->draw`，4.10 用 `board.generateImage`，参数含义一样（输出尺寸像素、外边距像素、黑边宽度）：

```cpp
#include <opencv2/imgcodecs.hpp>   // cv::imwrite 在这里

// 4.5.4：board454 是 cv::Ptr<cv::aruco::CharucoBoard>
cv::Mat board_img;
board454->draw(cv::Size(2400, 2400), board_img, 40, 1);
cv::imwrite("charuco_board.png", board_img);

// 4.10：board 是值类型 cv::aruco::CharucoBoard
cv::Mat board_img10;
board.generateImage(cv::Size(2400, 2400), board_img10, 40, 1);
cv::imwrite("charuco_board.png", board_img10);

// 只需要某个 marker 单独打印时：4.5.4 用 drawMarker(dict, id, 400, img)，
// 4.10 用 dict.generateImageMarker(id, 400, img)
```

这里有个**必须动手量**的坑：`generateImage` 的 `outSize` 只决定像素多少，打印出来多大完全由打印软件的“缩放/适应页面”决定。正确做法是打印后用尺子量一个格子的实际边长，除以 6 换算成米，写回 `board.yaml` 的 `square_length_m`。量出来 14.8 cm 就写 0.148——差 1 mm 在 1 米距离上就是 0.7 cm 的位姿偏差。

## 4. 本项目落点

> 🎯 **本项目落点**：识别节点的检测段就是 3.3（4.10）或 3.2（4.5.4）那几十行：从 `/camera/front/capture` 拿到 `bgr8` 图，用 `config/board.yaml` 的 6×6 / 0.15 / 0.12 / `DICT_4X4_50` 建板，检出 `charucoCorners` 与 `charucoIds`，过三道检查后交给 `solvePnP`（[opencv/05](./05-solvePnP位姿解算.md)）。调试图上把 marker 边框与 ID、以及 charuco 角点都画出来，这样“检测不到”和“解算失败”一眼能分开。

### 4.1 与 4.5 版板图案的兼容问题（最容易让人怀疑人生的一条）

OpenCV **4.6.0** 改过 ChArUco 图案生成算法：棋盘行数是偶数时，第一格从白还是黑开始变了。本项目的板是 **6×6，偶数行**，正好踩在这条线上。4.10 提供了 `setLegacyPattern(true)` 来恢复 4.5.4 的排法。

我用 4.10 的同一套代码、只切换 `setLegacyPattern`，对同一张板图做交叉检测，结果是：

```text
4.10 默认图案板图 + 4.10 默认 board   → markers: 18, charuco corners: 25
4.10 legacy 图案板图 + 4.10 legacy board → markers: 18, charuco corners: 25
legacy 板图 + 默认 board（或反过来）   → markers: 18, charuco corners: 0
```

注意最后一行：**marker 一个不少，但 charuco 角点是 0**。因为 marker 的 ID 解码和图案版本无关，而“哪个 ID 在哪一格”变了，插值关系全对不上，于是所有内角点都被丢弃。所以：

1. 先确认实物板是用哪个版本生成的（问学长 / 看仓库历史 / 用 `setLegacyPattern(false/true)` 各跑一次）；
2. 用 4.10 写代码、实物板是 4.5.4 打印的，就把 `setLegacyPattern(true)` 写上；
3. 反过来用 4.5.4 写代码、板是 4.10 新打的，只能换板或退回 4.5.4 重生成，没有运行时开关。

> ⚠️ **注意**：这条“marker 全对、角点 0 个”的现象非常像“参数调太严”，很多人会白白调一下午 `minMarkerPerimeterRate`。记住判据：**marker 数对得上而角点恒为 0，先怀疑图案版本，再怀疑参数。**

### 4.2 与另外两篇的分工

- 本文只负责“把板看见 + 拿到 25 个角点”；
- 角点怎么变成 rvec/tvec、怎么算板中心、怎么填四元数，在 [opencv/03](./03-位姿表示与坐标变换.md) 和 [opencv/05](./05-solvePnP位姿解算.md)；
- 三根坐标轴箭头、ID 文字、STALE 提示的画法在 [opencv/06](./06-板中心与坐标轴可视化.md)。

## 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `fatal error: opencv2/aruco.hpp: No such file or directory` | 4.5.4 没装 `libopencv-contrib-dev`；或 4.10 只装了主仓却照抄 contrib 头文件路径 | 4.5.4 补装 contrib；4.10 改包含 `<opencv2/objdetect/charuco_detector.hpp>` |
| `warning: 'detectMarkers' is deprecated` 一大串 | 4.10 上用了兼容层的旧自由函数 | 改走 `ArucoDetector` / `CharucoDetector`；不要用 `-Wno-deprecated-declarations` 掩盖 |
| `markers: 18, charuco corners: 0` 且无报错 | ① 板图案版本与代码不匹配（4.5.4 vs 4.6+）② `minMarkers` 设太大 ③ 板被遮得太狠 | 先切 `setLegacyPattern` 再试；把 `minMarkers` 降回 2；打印 `rejectedImgPoints` 看被丢的候选 |
| `Could NOT find OpenCV (missing: OpenCV_ARUCO_LIBRARY)` 或 CMake 找到 5.x | 组件名写错（4.10 应为 `objdetect`）；或机器上有多个 OpenCV（比如 `/usr/local` 装过新版） | 4.5.4 的组件写 `aruco`、4.10 写 `objdetect`；多个 OpenCV 时用 `-DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4` 指定 |
| `CV_Assert(markerLength < squareLength)` 断言失败 | `marker_length_m` 比 `square_length_m` 大（单位写错成毫米最常见） | 检查 0.12 < 0.15；单位一律用米 |
| 位姿平移整体大 100 倍／小了 100 倍 | `square_length_m` 把 15 cm 写成 15，或写成 0.0015 | 统一米制：150 mm = 0.15 m；量完实际打印尺寸再填 |
| 远处的小板检不到（无任何报错） | `minMarkerPerimeterRate = 0.03` 把周长不够的候选全滤掉了 | 先降到 0.02；确实要远距离就把板打大一点 |
| 检测正常但位姿系统性偏一点 | `CharucoParameters` 里传了和当前图像尺寸不匹配的 K（用了 1440×1080 标定却喂 1280×720 图） | 保持图像与标定同尺寸；尺寸不符时按比例缩放 K 的 fx/fy/cx/cy 或重标定 |

## 小结

1. ArUco = 黑白方块码，字典 `DICT_4X4_50` 是 4×4 码位 + 50 个 ID，最小汉明距 4、纠错仅 1 bit——抗认错强、抗污损弱。
2. ChArUco = marker 定位 + 棋盘内角点测量；6×6 板固定是 18 个 marker、25 个内角点，板面 0.9 m × 0.9 m。
3. 检测四步：自适应阈值 → 找轮廓并拟合四边形 → 尺寸过滤 → 透视校正解码；`minMarkerPerimeterRate` 是“检不到”的第一嫌疑人。
4. 角点插值需要相邻至少 `minMarkers`（默认 2）个 marker 命中，所以遮挡时角点数会下降但不会给错。
5. 4.5.4 用 `Ptr` + `interpolateCornersCharuco`；4.10 用 `CharucoDetector::detectBoard` + `matchImagePoints`，CMake 组件从 `aruco` 换成 `objdetect`。
6. 6×6 是偶数行，4.6+ 的图案与 4.5.4 不兼容；不匹配的现象是“marker 18 个、charuco 角点 0 个”，靠 `setLegacyPattern` 兼容旧板。
7. 解算前必须查：角点数 ≥ 6、不共线、ID 在合法范围内。
8. 打印后必须量实际格长并写回 `board.yaml`，否则位姿整体缩放。

## 练习

1. **合成板图检测（不用相机）。** 用 4.10 写：`generateImage(Size(800,800), img, 20, 1)` 生成板图，再跑 3.3 的 `detectBoard`。验收标准：终端打印 `markers: 18, charuco corners: 25`（与 24 小时计划的里程碑 M4 一致），且 `object_points` 与 `image_points` 都是 25 对。然后做 **A/B 试验**：把板图存成 PNG，再用 `setLegacyPattern(true)` 的 board 去检测同一张图，预期变成 `markers: 18, charuco corners: 0`——亲眼见过一次，以后现场调试能省两小时。
2. **压测检出下限。** 把同一张板图依次缩到 640、480、320 像素宽（模拟板越来越远），记录每档的 `markers / charuco corners`；再把 `minMarkerPerimeterRate` 从 0.03 改到 0.02 重复一遍。验收标准：交出一张 3×2 的对比表，并说明从哪一档开始角点数不足以解位姿（< 6）。
3. **打印核对。** 用 `generateImage` 生成 2400×2400 的板图，按 A3 打印，量出一个格子的实际边长并换算成米写回 `board.yaml`；再用手机正对板子拍一张（距离 1.5–2 m），跑检测。验收标准：`charuco corners` ≥ 6，且所有 `charuco_ids` 落在 0–24 范围内（若不是，说明字典或板图版本不对）。

## 下一篇

拿到 25 个角点只是“看得见”，把角点变成相机坐标系下的位姿还要走最后一步：[opencv/05 solvePnP 位姿解算](./05-solvePnP位姿解算.md) 会给出 `solvePnP` 的完整调用、重投影误差校验和 `PoseStamped` 的落地写法。
