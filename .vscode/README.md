# .vscode 配置说明

本项目是 ROS 2 Humble（WSL/Linux）工作空间，配置假定：

- 在 **WSL: Ubuntu** 远程窗口中打开项目（当前路径为 `/mnt/d/AAA_Data/Projects/HEU-apriltag`）。
- ROS 2 Humble 位于 `/opt/ros/humble`，OpenCV 4.5.4（含 aruco）已安装，编译器为 `/usr/bin/g++`。

## recognition_frame 的构建配置

- `src/recognition_frame/CMakeLists.txt` 的可执行目标叫 `recognition_node`，会把 `src/recognition_frame/src/` 下所有 `.cpp` 自动编进去（`file(GLOB_RECURSE ... CONFIGURE_DEPENDS)`），以后新增源文件不用改 CMakeLists。
- 头文件放在 `src/recognition_frame/include/recognition_frame/`，源码里写 `#include "recognition_frame/xxx.hpp"`。
- 目前 `src/recognition_frame/src/main.cpp` 是空的，写完代码前构建会在链接阶段报缺少 `main`，这是正常的。

## 配置内容

- `c_cpp_properties.json`：使用 `compileCommands`（`build/compile_commands.json`）解析头文件，并额外包含 ROS 2、OpenCV、`install/` 目录以及各包的 `include/` 目录（如 `src/recognition_frame/include` 及其 `recognition_frame/` 子目录）；在 `src/**` 与 `install/**` 下递归搜索，放到任意包 `include/` 下的新增/改名 `.hpp` 会被自动找到。
- `settings.json`：CMake Tools 指向 `src/recognition_frame`，构建目录为 `build-cmake-tools/recognition_frame`；`cmake.environment` 已把 `install/interfaces` 加入 `CMAKE_PREFIX_PATH / AMENT_PREFIX_PATH / LD_LIBRARY_PATH`。首次使用 CMake Tools 前先跑一次 colcon 构建生成 `install/interfaces`。
- `tasks.json`：
  - **ROS2: 构建（colcon build）**（Ctrl+Shift+B）：`source /opt/ros/humble/setup.bash && colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`，同时更新 `build/compile_commands.json`。
  - **ROS2: 清理并重新构建**：先删除 build/install/log 再构建。
  - **ROS2: 启动回放（camera_frame）**：只启动回放节点。
  - **ROS2: 启动识别（回放 + 识别节点）**：运行 `ros2 launch recognition_frame recognize.launch.py source:=video`，默认用 `media/test.avi` 和 `config/DA3113952.yaml`，启动回放 + 识别节点。
  - **ROS2: 运行任意节点（ros2 run）**：默认输入已改为 `recognition_frame / recognition_node`。
- `launch.json`：
  - **ROS2: 调试回放节点（camera_frame）**。
  - **ROS2: 调试识别节点（recognition_frame）**：启动前自动 `colcon build`，加载 `src/recognition_frame/config/recognition.yaml`，环境变量已包含 `install/interfaces`、`install/camera_frame`、`install/recognition_frame`；调试时若要收图，先在另一个终端/任务里运行回放。
  - **ROS2: 调试自定义节点（gdb）**。

## 使用步骤

1. 在 WSL 窗口中按 `Ctrl+Shift+B` 构建一次，生成/更新 `build/compile_commands.json`。
2. 若 IntelliSense 仍显示旧的 include 错误，执行命令面板中的 `C/C++: Reset IntelliSense Database`，再执行 `Developer: Reload Window`。
3. 运行识别节点推荐直接用任务 **ROS2: 启动识别（回放 + 识别节点）**；调试则先运行回放任务，再启动 **ROS2: 调试识别节点（recognition_frame）**。

## 注意

- 全局设置 `C_Cpp.errorSquiggles = enabled`（Windows 用户设置与 WSL 远程机器设置）：代码错误波浪线始终保留；`enabledIfIncludesResolve` 模式下那条整段的“检测到 #include 错误。请更新 includePath。”提示不再出现。
- **不要** 在本项目中使用 C/C++ Runner 扩展的“配置/运行/调试”按钮：它会改写 `.vscode/c_cpp_properties.json`（把 `includePath`、`compilerPath`、C++ 标准重置为它的默认值）并向 `launch.json` 追加 `C/C++ Runner: Debug Session`。如果不用它，建议在扩展面板中对本工作区禁用它。
- 如果以后在 CMake Tools 里切换要配置的包，把 `.vscode/settings.json` 的 `cmake.sourceDirectory` / `cmake.buildDirectory` 改到对应包目录即可；全工作空间构建仍用 colcon 任务。
