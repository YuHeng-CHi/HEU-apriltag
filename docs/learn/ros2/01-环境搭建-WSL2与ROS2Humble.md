# ROS2 环境搭建全流程（WSL2 + Ubuntu 22.04 + Humble）：从体检到跑通 talker

> **导读**
> | 项目 | 内容 |
> | --- | --- |
> | 预计学习时间 | 1.5 小时（不含下载等待） |
> | 难度 | ★☆☆ |
> | 前置知识 | 会用 Windows 装软件、改环境变量；Linux 命令零基础可读（3.9 节附急救包）；建议先花 20 分钟扫一眼 [00 项目全景与知识地图](../00-项目全景与知识地图.md)，知道这些环境是为哪 4 个话题服务的 |
> | 对应《动手学ROS2》 | 第 1 章 ROS2 介绍与安装 · 入门篇-动手安装 ROS2（基础篇-玩转 Ubuntu 之常用指令） |
> | 学完你能做到 | ① 用 5 条命令给 WSL 做体检，判断该装哪个 ROS2 发行版；② 独立完成 Ubuntu 22.04 + Humble 安装并跑通 talker/listener；③ 用一条 apt 命令装齐本项目识别节点依赖，并讲清 aruco 为什么在 contrib 里 |

## 1. 是什么

先给结论：我们要装的「ROS2 环境」不是某一个软件，而是四层东西叠起来的：

1. **操作系统层**：Ubuntu 22.04，跑在 WSL2 里的一台轻量虚拟机。
2. **ROS2 发行版层**：几百个 `ros-humble-*` apt 包，提供通信、消息、工具。
3. **构建工具层**：colcon、rosdep、CMake、g++。
4. **项目依赖层**：OpenCV 4.5.4（含 contrib 的 aruco）、cv_bridge、camera_info_manager 等。

一句话定义：**ROS2 环境 = 版本互相匹配的 Ubuntu + ROS2 发行版 + 构建工具 + 项目依赖。**

类比：装 ROS2 像装一台整机。Ubuntu 是机箱和主板，ROS2 发行版是 CPU（型号必须和主板对得上），colcon 和 rosdep 是螺丝刀和驱动安装器，cv_bridge、OpenCV 是你后面要用的外设。只装 CPU 不装螺丝刀写不了代码；主板型号不对，CPU 根本插不进去。

### 1.1 为什么偏偏是 Ubuntu 22.04 + Humble

ROS2 用「发行版（distro）」发布，每个发行版只支持一到两个 Ubuntu 版本。原因是官方 CI 只针对固定平台出二进制包：包里链接的是那个 Ubuntu 版本的 gcc、glibc、Python 和 OpenCV。换 Ubuntu 版本，ABI 就对不上。

而本项目是**竞赛作业**，任务书写明「使用 ROS2 Humble」验收，所以环境不是「哪个都行」，而是只有 22.04 + Humble 这一条路能保证和验收环境一致。表 1 是 2022 年至今的对应关系。

**表 1：ROS2 发行版、Ubuntu 与 OpenCV 对照**

| ROS2 发行版 | 发布 | 官方 Tier 1 Ubuntu | apt 包名前缀 | OpenCV | 状态 |
| --- | --- | --- | --- | --- | --- |
| Humble Hawksbill | 2022-05 | 22.04 jammy | `ros-humble-*` | 4.5.4 | LTS，支持到 2027-05；**本项目验收版** |
| Iron Irwini | 2023-05 | 22.04 jammy | `ros-iron-*` | 4.5.4 | 非 LTS，2024-11 已停止支持 |
| Jazzy Jalisco | 2024-05 | 24.04 noble | `ros-jazzy-*` | 4.6.0 | LTS，支持到 2029-05 |
| Kilted Kaiju | 2025-05 | 24.04 noble | `ros-kilted-*` | 4.6.0 | 非 LTS，2026-11 结束支持 |
| Lyrical Luth | 2026-05 | 26.04 resolute | `ros-lyrical-*` | 4.10.0 | 最新版，中文资料最少 |

> 说明：Humble、Jazzy 的 OpenCV 版本来自官方发行版平台表；Lyrical 一行来自本次备赛机器的实测（`pkg-config --modversion opencv4` 输出 `4.10.0`）。你机器上的实际版本用 `apt policy libopencv-dev` 确认。

> ⚠️ **注意**：不要在 22.04 上装 `ros-jazzy-*`，也不要在 24.04、26.04 上硬装 `ros-humble-*`。轻则 apt 提示「无法定位软件包」，重则你手动加了错误的源，装上一堆 ABI 不兼容的包把系统搞坏。发行版和 Ubuntu 的对应关系是硬约束，不是建议。

## 2. 为什么（原理）

### 2.1 为什么必须先体检再动手

网上 99% 的 ROS2 安装教程默认你是一台全新的 Ubuntu 22.04。但真实机器经常是：装过别的 ROS2 发行版、装过别的 OpenCV、`/opt/ros` 下躺着好几个版本、终端里还残留着旧的 `source`。这种机器上直接 `apt install ros-humble-desktop`，最常见的结局是依赖冲突。

体检只回答三个问题：

1. 我的 Ubuntu 是哪个版本？——决定能装哪个 ROS2。
2. 我是不是已经装过 ROS2？装在哪？——决定「补装」还是「新装」。
3. 我的 OpenCV 是哪个版本、带不带 aruco？——决定代码写 4.5.4 版还是 4.10 版 API。

这三个答案会直接把后面的路线定死，这就是体检的意义。

### 2.2 rosdep 是什么，不装会怎样

项目 README 里有一行命令：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

rosdep 是 ROS2 的「依赖名翻译器」。每个 ROS2 包在 `package.xml` 里用抽象名字声明依赖（例如 `<depend>camera_info_manager</depend>`），rosdep 读这些名字，按当前系统翻译成 apt 包名（`ros-humble-camera-info-manager`），再批量安装。

不装 rosdep 不会立刻报错，但会埋雷：队友或学长照 README 敲这一行时会得到 `rosdep: command not found`，然后手动一个个查包名，漏掉一个就要多折腾半小时。它属于「一次装好、长期省事」的基础设施。

### 2.3 colcon 是什么

colcon 是 ROS2 的工作空间构建工具。在工作空间根目录执行 `colcon build`，它会扫描 `src/` 下所有包，按依赖顺序调用 CMake 编译，产物分别放进 `build/`、`install/`、`log/`。没有它，你就得手动进每个包目录 `mkdir build && cmake .. && make`，还要自己处理包之间的依赖顺序。

### 2.4 为什么 4.5.4 的 aruco 在 contrib 包

这是本项目最关键的版本坑。OpenCV 的代码分两个仓库：

- 主仓库 `opencv`：core、imgproc、calib3d、videoio、objdetect 等模块；
- 扩展仓库 `opencv_contrib`：aruco、xfeatures2d、sfm 等非核心模块。

在 OpenCV 4.5.4（Ubuntu 22.04 自带）里，**aruco 还在 opencv_contrib**。Ubuntu 把它单独打包成 `libopencv-contrib-dev`，头文件是 `opencv2/aruco.hpp`。只装 `libopencv-dev`，编译到 `#include <opencv2/aruco.hpp>` 时会报「No such file or directory」。

到 OpenCV 4.7，aruco 被合并进主仓库的 `objdetect` 模块，头文件变成 `opencv2/objdetect/aruco_detector.hpp`，链接库变成 `opencv_objdetect`。所以同一份代码，在 4.5.4 和 4.10 上写法完全不同——这个差异会从第 3 节一直贯穿到识别节点。

> 🔀 **版本差异**：4.5.4 装 `libopencv-dev` + `libopencv-contrib-dev`，代码写 `#include <opencv2/aruco.hpp>`、`cv::aruco::CharucoBoard::create(6, 6, 0.15f, 0.12f, dict)`；4.7+/4.10 只需 `libopencv-dev`，代码写 `#include <opencv2/objdetect/aruco_detector.hpp>`、`cv::aruco::CharucoBoard board(cv::Size(6, 6), 0.15f, 0.12f, dict)`。两套写法的完整对照在 opencv/04 篇展开。

### 2.5 为什么推荐 desktop 而不是 ros-base

`ros-humble-desktop` = 通信库 + 消息包 + 命令行工具 + rviz2 + demo_nodes + 教程示例，下载量在 GB 级。
`ros-humble-ros-base` = 只有通信库 + 消息包 + CLI，没有 GUI 和 demo，体积小很多。

本项目验收用 Foxglove 看调试图和位姿，理论上 ros-base 够用。但学习阶段你需要 `demo_nodes_cpp` 的 talker/listener 验证环境，也难免用 rviz2 看坐标系，desktop 一次装齐最省心。等你能说清每个包的作用了，再用 ros-base 裁剪。

## 3. 怎么做（动手）

### 3.1 第一步：5 条命令体检

PowerShell（管理员）里：

```bash
wsl -l -v
```

WSL 终端里：

```bash
lsb_release -a
ls /opt/ros
which colcon
pkg-config --modversion opencv4
```

逐条说明：

- `wsl -l -v`：列出所有发行版、运行状态和 WSL 版本。版本必须是 2。
- `lsb_release -a`：打印 Ubuntu 版本与代号，是选 ROS2 发行版的唯一依据。
- `ls /opt/ros`：看已经装了哪些 ROS2，目录不存在说明没装。
- `which colcon`：有输出说明有构建工具，无输出说明没有。
- `pkg-config --modversion opencv4`：系统 OpenCV 版本。

下面是本次备赛机（Windows + WSL2）的真实体检输出：

```text
PS C:\> wsl -l -v
  NAME            STATE           VERSION
* Ubuntu-26.04    Running         2

$ lsb_release -a
Distributor ID: Ubuntu
Description:    Ubuntu 26.04 LTS
Release:        26.04
Codename:       resolute

$ ls /opt/ros
lyrical
```

再补两条专门查本项目的依赖：

```bash
echo $ROS_DISTRO
which ros2
dpkg -l | grep -E "camera-info-manager|cv-bridge"
```

真实结果：`ROS_DISTRO` 为空，`ros2` 不在 PATH；`camera-info-manager` 和 `cv-bridge` 一条都查不到；`which colcon` 无输出；`pkg-config --modversion opencv4` 输出 `4.10.0`。

一句话结论：**这台机器有 Lyrical 但没启用、没 colcon、缺 camera_info_manager、OpenCV 是 4.10**。它和任务书要求的「Humble + OpenCV 4.5.4」是两套环境，直接在上面开发会一路踩版本坑。

### 3.2 第二步：两条路线，先做决策

**表 2：方案 A 与方案 B 对比**

| 对比项 | 方案 A：新装 Ubuntu-22.04 + Humble | 方案 B：继续用 26.04 + Lyrical |
| --- | --- | --- |
| 与任务书一致性 | 完全一致 | 不一致 |
| 需要时间 | 40～60 分钟（含 GB 级下载） | 10 分钟（补 colcon 和 camera_info_manager） |
| 中文资料 | 海量，搜到就能抄 | 几乎没有 |
| OpenCV | 4.5.4，aruco 在 contrib | 4.10.0，aruco 在 objdetect |
| 代码写法 | `CharucoBoard::create(6, 6, 0.15f, 0.12f, dict)` | `cv::aruco::CharucoBoard board(cv::Size(6, 6), 0.15f, 0.12f, dict)` 构造 |
| 主要风险 | 下载慢、磁盘占用几 GB | 验收环境不一致，可能白调一天 |

**推荐结论**：先花 50 分钟走方案 A，把「与验收环境一致」一次性解决，后面每行代码的调试都有意义。方案 B 只在两种情况选：磁盘或网络实在不允许，或者你只想先看一眼话题长什么样。走 B 的人必须接受：所有在 4.10 上跑通的代码，之后都要按 4.5.4 API 再改一遍才能上交编译。

> ⚠️ **注意**：不要试图在 26.04 上装 Humble。26.04 的 glibc、Python、OpenCV 都比 22.04 新，Humble 的预编译包没有为它构建，结果不是「找不到包」就是「装出一堆依赖冲突」。想要 Humble，就老老实实开一个 22.04。

### 3.3 方案 A：安装 Ubuntu 22.04

在 **PowerShell（管理员）** 里：

```bash
wsl --list -o
wsl --set-default-version 2
wsl --install -d Ubuntu-22.04
wsl --set-default Ubuntu-22.04
```

- `wsl --list -o`：列出可安装的发行版（完整写法是 `wsl --list --online`），确认里面有 `Ubuntu-22.04`。
- `wsl --set-default-version 2`：以后新装的发行版默认用 WSL2。
- `wsl --install -d Ubuntu-22.04`：装指定发行版。`-d` 不能省，不带的话装的是「最新 Ubuntu」（现在是 26.04），白装。
- `wsl --set-default Ubuntu-22.04`：把默认发行版设成 22.04，以后敲 `wsl` 直接进它。

装完按提示创建 Linux 用户名和密码（输入密码不显示字符，正常现象）。确认：

```bash
wsl -l -v
wsl -d Ubuntu-22.04
```

> ⚠️ **注意**：如果 `wsl --install` 报「灾难性故障」或 `0x80370102`，先运行 `wsl --update` 升级内核；还报 `0x80370102` 就重启进 BIOS 打开 Intel VT-x / AMD-V（虚拟化）。这属于硬件开关，跟 ROS2 无关，但不开一定装不上。

### 3.4 换 apt 源

默认源在国外，`apt update` 几十秒甚至超时。进 WSL 后先备份再换清华源：

```bash
sudo cp /etc/apt/sources.list /etc/apt/sources.list.bak
sudo sed -i 's|http://archive.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list
sudo sed -i 's|http://security.ubuntu.com/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' /etc/apt/sources.list
sudo apt update
```

想用阿里云，把 `mirrors.tuna.tsinghua.edu.cn/ubuntu` 换成 `mirrors.aliyun.com/ubuntu` 即可。

> 🔀 **版本差异**：Ubuntu 22.04 的源文件是 `/etc/apt/sources.list`（一行一条 deb）；Ubuntu 24.04 及以后改为 DEB822 格式的 `/etc/apt/sources.list.d/ubuntu.sources`。如果你在 26.04 上照抄上面的 sed，会发现 `/etc/apt/sources.list` 里根本没有 `archive.ubuntu.com`，sed 什么也没改。26.04 上应该改 `ubuntu.sources` 里的 `URIs:` 字段。

### 3.5 装基础工具、ROS2 源、colcon、rosdep

先升级系统并装基础工具：

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install -y build-essential cmake git python3-pip python3-colcon-common-extensions curl gnupg lsb-release
```

- `build-essential`：gcc、g++、make，ROS2 包全靠它编译。
- `cmake`：CMake 构建系统。
- `python3-colcon-common-extensions`：提供 `colcon` 命令。
- `curl`、`gnupg`：下面加 ROS2 源、装签名密钥要用。

然后添加 ROS2 apt 源。2026 年官方文档的做法是装一个 `ros2-apt-source` 包，它自动写好密钥和源配置：

```bash
sudo apt update && sudo apt install -y curl
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

如果 GitHub 下载太慢，就用国内教程里更常见的手动写法，效果一样：

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
```

两种方式**任选一种**，不要都做。核心是两件事：apt 信任 ROS 仓库的签名；`/etc/apt/sources.list.d/` 里有一条 suite 为 `jammy` 的 ROS2 源。用 `ros2-apt-source` 方式时，源配置在 `/etc/apt/sources.list.d/` 下（用 `ls` 看实际文件名），想换清华镜像就把其中的 `packages.ros.org/ros2/ubuntu` 替换成 `mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu`。

> ⚠️ **注意**：`raw.githubusercontent.com` 在国内经常连不上。如果上面那条 `curl ros.key` 卡住，用浏览器打开这个 URL 保存成 `ros.key`，复制到 WSL 里（例如 `/mnt/c/Users/你的用户名/Downloads/ros.key`），再执行 `sudo mv /mnt/c/Users/你的用户名/Downloads/ros.key /usr/share/keyrings/ros-archive-keyring.gpg`。

验证源生效：

```bash
apt-cache policy ros-humble-desktop
```

`Candidate:` 一行带有版本号和 `jammy` 字样，就说明源配好了。

接着初始化 rosdep：

```bash
sudo apt install -y python3-rosdep
sudo rosdep init
rosdep update
```

`sudo rosdep init` 在 `/etc/ros/rosdep/sources.list.d/` 下创建默认源列表；`rosdep update` 把索引下载到你自己的用户目录。注意：**init 要 sudo，update 不要 sudo**，否则索引文件变成 root 所有，之后普通用户用不了。

### 3.6 安装 ROS2 Humble 并验证

```bash
sudo apt update
sudo apt install -y ros-humble-desktop
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
echo $ROS_DISTRO
```

最后一行输出 `humble` 就装好了。验证通信：开两个终端（WSL 里 `Ctrl+Shift+T` 新标签页），分别运行：

```bash
ros2 run demo_nodes_cpp talker
```

```bash
ros2 run demo_nodes_py listener
```

预期输出大致如下：

```text
[INFO] [talker]: Publishing: 'Hello World: 1'
[INFO] [talker]: Publishing: 'Hello World: 2'
[INFO] [listener]: I heard: [Hello World: 1]
[INFO] [listener]: I heard: [Hello World: 2]
```

两个终端同时刷消息，说明 C++ 客户端、Python 客户端、DDS 发现、话题通信全部正常。想纯 C++ 对照，把 listener 换成 `ros2 run demo_nodes_cpp listener` 即可。

### 3.7 一条命令装齐识别节点依赖

```bash
sudo apt install -y \
  ros-humble-cv-bridge \
  ros-humble-camera-info-manager \
  ros-humble-image-transport \
  ros-humble-tf2-ros \
  libopencv-dev \
  libopencv-contrib-dev
```

每个包为什么需要：

- `ros-humble-cv-bridge`：`sensor_msgs/msg/Image` 与 `cv::Mat` 的转换桥。回放节点里 `cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg(*image)` 就靠它。
- `ros-humble-camera-info-manager`：读取并解析 `file://` 形式的标定 YAML，回放节点用它构造 `CameraInfo`。
- `ros-humble-image-transport`：图像话题的传输插件框架，后面压缩调试图、用 rqt 看图都绕不开。
- `ros-humble-tf2-ros`：TF 坐标变换库。本项目位姿直接用 `PoseStamped` 发布、不一定建 TF 树，但调试相机坐标系关系和后续加分项会用到，先装上。
- `libopencv-dev`：OpenCV 主库（core、imgproc、calib3d、videoio、highgui）。
- `libopencv-contrib-dev`：OpenCV 4.5.4 的 contrib 扩展，aruco 在里面。

装完自检（在 22.04 里）：

```bash
pkg-config --modversion opencv4
find /usr/include -name "aruco*.hpp"
```

第一条应输出 `4.5.4`；第二条应能找到 `/usr/include/opencv4/opencv2/aruco.hpp`。如果第二条找不到，说明你还在 4.10 那套环境，或者 contrib 没装成功。

> 🎯 **本项目落点**：仓库 `src/camera_frame/CMakeLists.txt` 里有 `find_package(camera_info_manager REQUIRED)`、`find_package(cv_bridge REQUIRED)`、`find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)`。`REQUIRED` 的意思是找不到就直接让 CMake 报错退出。所以这两个 ROS 包和 OpenCV 缺任何一个，`colcon build` 都过不去——这正是体检那台机器「缺 camera_info_manager」的直接后果。

### 3.8 Windows 侧：VSCode、编译位置与关机清理

**VSCode 连 WSL**：在 WSL 终端里进入工作空间，执行 `code .`，Windows 上的 VSCode 会以「WSL 远程」模式打开，C++ 提示和终端都在 Linux 侧。需要的扩展：`WSL`、`C/C++`、`CMake Tools`。

**工作空间放哪**：WSL2 访问 Windows 盘（`/mnt/d/你的工作空间`）走 9p 文件系统，大量小文件读写明显慢于 Linux 原生磁盘；ROS2 工作空间正好小文件密集（CMake 中间产物、install 目录）。所以建议：

```bash
mkdir -p ~/heu_ws
cd ~/heu_ws
git clone https://github.com/MixinSyde/HEU-apriltag.git .
```

仓库根目录本身就有 `src/`，所以工作空间根目录直接是仓库根目录。`colcon build --symlink-install` 能省掉 install 阶段的一部分拷贝，但它救不了 C++ 编译本身的慢——想根治就把源码放在 `~/` 下，而不是 `/mnt/d`。

**清理内存**：WSL2 会缓存 Linux 文件页，跑久了 Windows 内存会被吃掉一大块。不用时在 PowerShell 里执行：

```bash
wsl --shutdown
```

所有 WSL 发行版停止、内存释放；下次 `wsl -d Ubuntu-22.04` 再启动，环境不变。

### 3.9 Linux 命令急救包

表 3 是本文用到、后面每天都会用到的命令，每条一句话加一个例子。

**表 3：Linux 命令速查**

| 命令 | 作用 | 例子 |
| --- | --- | --- |
| `pwd` | 显示当前目录 | `pwd` |
| `cd` | 切换目录 | `cd ~/heu_ws`；`cd -` 回上一个目录 |
| `ls` | 列目录 | `ls -la` 连隐藏文件一起看 |
| `mkdir` | 建目录 | `mkdir -p ~/heu_ws/src` |
| `cp` | 复制 | `cp config/board.yaml board.yaml.bak` |
| `mv` | 移动或改名 | `mv old.cpp new.cpp` |
| `rm` | 删除 | `rm -rf build install log` 清编译产物 |
| `cat` | 一次打印文件 | `cat config/board.yaml` |
| `less` | 分页看文件 | `less /etc/apt/sources.list`，按 `q` 退出 |
| `grep` | 在文本里搜 | `grep -n aruco src/recognition/src/*.cpp` |
| `find` | 按名字找文件 | `find /usr/include -name "aruco*.hpp"` |
| `chmod` | 改权限 | `chmod +x run.sh` |
| `sudo` | 管理员权限执行 | `sudo apt update` |
| `apt` | 装软件 | `sudo apt install -y cmake` |
| `source` | 在当前 shell 执行脚本 | `source /opt/ros/humble/setup.bash` |
| `export` | 设置环境变量 | `export ROS_DOMAIN_ID=42` |
| `Tab` | 补全路径和命令 | 敲 `cd ~/heu_w` 后按 Tab |
| `Ctrl-C` | 中断前台进程 | 停掉 talker |

三个组合技巧，每个一句话加一个例子：

- `2>&1`：把错误输出合并进标准输出，好让日志按顺序写进同一个文件。例子：`colcon build > build.log 2>&1`。
- `&&`：前一条命令成功（退出码 0）才执行后一条。例子：`source install/setup.bash && ros2 topic list`。
- `|`（管道）：把前一条命令的输出当成后一条命令的输入。例子：`ros2 pkg list | wc -l` 数一数装了多少个包。

> ⚠️ **注意**：`source` 必须在你**当前终端**里执行。写进脚本（比如 `./setup.sh`）只在子进程生效，终端里的环境变量不会变——这是新手最常见的「我明明 source 了怎么还找不到包」。

## 4. 本项目落点

把上面所有步骤串到仓库上，验收流程是下面这条链：

1. 在 22.04 里 clone 仓库，工作空间根目录 = 仓库根目录。
2. `source /opt/ros/humble/setup.bash`，确定自己用的是 Humble。
3. `rosdep install --from-paths src --ignore-src --rosdistro humble -r -y`，把各 `package.xml` 声明的依赖装齐。
4. `git switch -c develop`，按任务书要求在 develop 分支开发。
5. `colcon build`，CMake 去找 `camera_info_manager`、`cv_bridge` 和 OpenCV 的 core/imgproc/videoio。
6. `source install/setup.bash`，让 `ros2 run`、`ros2 launch` 找到刚编译的包。
7. 启动回放节点：

```bash
ros2 launch camera_frame source.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

8. 另开终端 `ros2 topic list`，能看到 `/camera/front/capture` 和 `/camera/front/camera_info`，就说明回放链路通了，可以开始写识别节点。

> 🎯 **本项目落点**：第 7 步的 `camera_info_url` 指向 `config/DA3113952.yaml`（1440×1080，fx=2584.329166、fy=2581.157610、cx=713.652680、cy=586.329953）。回放节点会校验视频帧尺寸和标定尺寸是否一致，不一致直接抛异常退出。所以第一次运行不报错，就说明标定文件被正确解析——这条链路是后面所有位姿解算的地基。

## 常见报错与坑

**表 4：环境搭建高频报错**

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `wsl --install` 报「灾难性故障」或 `0x80370102` | WSL 内核未更新，或 BIOS 虚拟化没开 | 先 `wsl --update`；仍报 `0x80370102` 就重启进 BIOS 打开 Intel VT-x / AMD-V |
| `E: 无法定位软件包 ros-humble-desktop` | 没加 ROS2 源、源 suite 不是 jammy，或加完源没 update | `ls /etc/apt/sources.list.d/` 确认源文件；检查 suite 是否为 jammy；`sudo apt update` 后再装 |
| `NO_PUBKEY F42ED6FBAB17C654`、`The following signatures couldn't be verified` | ROS 仓库签名密钥缺失或过期 | 删掉旧密钥 `sudo rm /usr/share/keyrings/ros-archive-keyring.gpg`，按 3.5 节重新写密钥和源 |
| `ERROR: default sources list file already exists: /etc/ros/rosdep/sources.list.d/20-default.list` | 之前执行过 `rosdep init`，又执行一次 | `sudo rm /etc/ros/rosdep/sources.list.d/20-default.list` 后重新 `sudo rosdep init` |
| `ERROR: cannot create /etc/ros/rosdep/sources.list.d/20-default.list: Permission denied` | `rosdep init` 忘了加 sudo | 改成 `sudo rosdep init`；`rosdep update` 仍然不要 sudo |
| `ERROR: error loading sources list: ('The read operation timed out',)` | `rosdep update` 访问 GitHub 超时 | 配代理后重试；或用国内第三方工具 rosdepc（`sudo pip install rosdepc` 后 `sudo rosdepc init`、`rosdepc update`，非官方，自行判断） |
| `colcon: command not found` | 没装 `python3-colcon-common-extensions`，或新终端没 source | `sudo apt install -y python3-colcon-common-extensions`；重开终端 |
| `Could not find a package configuration file provided by "camera_info_manager"` | 缺 `ros-humble-camera-info-manager` | `sudo apt install -y ros-humble-camera-info-manager`，再删掉 `build/` 重新 `colcon build` |

## 小结

1. ROS2 发行版与 Ubuntu 强绑定：Humble=22.04、Jazzy=24.04、Lyrical=26.04；装之前必须先 `lsb_release -a`。
2. 装之前先体检 5 条命令。机器上有别的 ROS2 不等于能用，缺 colcon、缺 camera_info_manager 才是常态。
3. 本项目按任务书用 Humble，别在 26.04 上硬装；开一个 `Ubuntu-22.04` 是成本最低的解法。
4. 国内装 ROS2 有三个网络瓶颈：Ubuntu 源、ROS2 apt 源、rosdep 的 GitHub 索引，分别用清华或阿里源、代理解决。
5. `rosdep init` 要 sudo、`rosdep update` 不要 sudo；rosdep 是依赖名翻译器，不是编译器。
6. OpenCV 4.5.4 的 aruco 在 `libopencv-contrib-dev`，4.7+ 并入主仓库；这条决定你后面写哪套 API。
7. 工作空间放 `~/` 不放 `/mnt/d`；`--symlink-install` 只能省 install 拷贝，救不了编译速度。
8. 记住验证顺序：`echo $ROS_DISTRO` → talker/listener → `ros2 topic list` 看到相机话题 → 回放 launch 成功。

## 练习

### 练习 1：跑通官方 demo

两个终端分别运行 talker 和 listener。

**验收标准**：listener 终端每秒出现约 2 条 `I heard: [Hello World: N]`；`ros2 node list` 输出里同时有 `/talker` 和 `/listener`；`ros2 topic hz /chatter` 的 average rate 约为 2.0（demo 的发布频率以你本机实际输出为准）。

### 练习 2：写一份环境体检报告

在 22.04 里执行 3.1 节的 5 条命令，把输出整理成一段文字。

**验收标准**：`lsb_release -a` 的 Codename 是 `jammy`；`pkg-config --modversion opencv4` 是 `4.5.4`；`ros2 pkg list | wc -l` 的数字大于 100；`ros2 topic list` 至少包含 `/rosout` 和 `/parameter_events`。

### 练习 3：换源前后耗时对比

分别用官方源和清华源执行 `sudo apt update`，记录耗时。

**验收标准**：用 `time sudo apt update` 或 `date +%s` 前后相减，给出两个秒数；换源后耗时不超过换源前的一半（网络极好时差距可能不明显，如实记录即可）。

## 下一篇

环境搭好只是开始，下一篇搞懂 ROS2 的三大件：节点、话题、执行器。请继续阅读 [02-节点话题与执行器.md](./02-节点话题与执行器.md)。