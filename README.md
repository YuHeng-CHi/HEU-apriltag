
# 视觉组校内赛 · ChArUco 板识别与位姿解算

## 0. 基本信息

- 项目地址:[Github](https://github.com/YuHeng-CHi/HEU-apriltag)
- 姓名:迟钰恒       
- 学号:2026078419
- 完成日期:2026/12/19
- 是否完成全部基础功能:是 

## 1. 项目的实现流程分析

### 项目的流程图

![流程图](./docs/learn_img/流程图.png)

>项目的流程图使用ProjectGraph进行绘制，原文档在./docs/graphs目录下，可以使用ProjectGraph打开prg文件，上方为流程图截图

### 关于两个角点的差异

![ArUco & ChArUco](./docs/learn_img/ArUco和ChArUco的区别.png)

## 如何启动

0. 检查并安装 Foxglove Bridge、OpenCV 等依赖（Ubuntu 22.04 + ROS 2 Humble）。[GPT给出]

``` bash
sudo apt update
sudo apt install -y build-essential cmake python3-colcon-common-extensions \
  libopencv-dev libopencv-contrib-dev ros-humble-cv-bridge \
  ros-humble-camera-info-manager ros-humble-visualization-msgs ros-humble-foxglove-bridge
dpkg-query -W libopencv-dev libopencv-contrib-dev ros-humble-foxglove-bridge
```

1. 加载环境并编译
   
``` bash
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```
2. 启动视频回放、识别节点和 Foxglove Bridge

``` bash
ros2 launch recognition_frame recognize.launch.py \
  source:=video \
  video_path:="$PWD/media/test.avi" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

3. 在Foxglove上填写控制台打印的端口号，默认8999。

## 关于话题、

| 话题 | 消息类型 | 功能 |
|---|---|---|
| `/camera/front/capture` | `sensor_msgs/msg/Image` | 发布相机或回放视频图像 |
| `/camera/front/camera_info` | `sensor_msgs/msg/CameraInfo` | 发布相机内参和畸变参数 |
| `/recognition/board_pose` | `geometry_msgs/msg/PoseStamped` | 发布成功解算出的标定板中心位姿 |
| `/recognition/board_observation` | `interfaces/msg/BoardObservation` | 发布每帧识别状态、标记 ID、有效位姿及断流状态 |
| `/recognition/debug_image` | `sensor_msgs/msg/Image` | 发布带有检测结果和位姿信息的调试图像 |
| `/recognition/board_marker` | `visualization_msgs/msg/Marker` | 发布标定板三维模型，供 Foxglove 3D 面板显示 |


## 关于附加项

| 附加项 | 是否完成 |
| --- | --- |
| Foxglove 三维展示 | 完成 |
| 实现组件化通信 | 未完成 |


## 关于AI工具的使用

1. 在查找opencv和ros2的相关API接口时，用到GPT帮查相关的API接口。
2. 部分设计细节(如: 字典从配置中的检索)参考了GPT的推荐设计，其余设计参考已在代码注释中标记。
3. GPT帮忙配置了source.launch.py,可以一键启动相机回访节点,识别节点，Foxglove的WebSocket。
