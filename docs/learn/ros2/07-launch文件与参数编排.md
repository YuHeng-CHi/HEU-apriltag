# launch 文件编写：一条命令拉起视频回放与识别节点（ROS2 Humble / C++）

> **导读信息卡**
>
> - **预计学习时间**：1 小时
> - **难度**：★★☆
> - **前置知识**：[03-功能包-CMake与colcon构建](./03-功能包-CMake与colcon构建.md)、[04-rclcpp编程-发布订阅定时器参数](./04-rclcpp编程-发布订阅定时器参数.md)、[06-cv_bridge图像管线](./06-cv_bridge图像管线.md)
> - **对应《动手学ROS2》**：launch 与参数相关章节（不同版本章节号略有差异，认准「launch 文件 / 参数」这两个关键词）
> - **学完你能做到什么**：
>   1. 逐行读懂 `src/camera_frame/launch/source.launch.py`，说清 `OpaqueFunction` 与 `ParameterValue` 各自解决什么问题；
>   2. 写出同时支持 `source:=video` 与 `source:=live` 的 launch 文件，用一条命令拉起回放与识别节点；
>   3. 独立排查「launch 找不到」「参数类型不对」「参数没生效」这三类高频错误。

## 1. 是什么

一句话定义：**launch 文件是一份用 Python（或 XML、YAML）写的「启动剧本」**，它描述「要启动哪些节点、按什么顺序启动、每个节点带什么参数、在什么条件下才启动」，最后交给 `ros2 launch` 一次性执行。

你可以把它类比成 Docker Compose 的 `docker-compose.yml`：单个容器用 `docker run` 也能跑，但一套服务要起五六个容器、还要传环境变量、控制启动顺序时，就必须有一份编排文件。ROS2 里 `ros2 run` 相当于 `docker run`，launch 文件相当于 Compose 文件。

在本项目里，识别阶段至少要起两个进程：一个是 `camera_frame` 包里的视频回放节点（发布 `/camera/front/capture` 与 `/camera/front/camera_info`），另一个是你自己写的识别节点。手工启动要开两个终端、记两串参数：

```bash
# 终端 1：回放节点
ros2 run camera_frame camera_source_node --ros-args \
  -p video_path:="$PWD/media/test.mp4" \
  -p camera_info_url:="file://$PWD/config/DA3113952.yaml"

# 终端 2：识别节点
ros2 run my_recognition recognition_node --ros-args -p publish_debug_image:=true
```

写成 launch 文件之后，它变成一条命令：

```bash
ros2 launch my_recognition recognize.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

launch 文件通常放在功能包的 `launch/` 目录下，文件名以 `.launch.py` 结尾（XML 是 `.launch.xml`，YAML 是 `.launch.yaml`）。本项目统一用 Python 格式，因为它本质上就是一段 Python 代码，可以写 `if`、可以读参数值、可以在启动阶段提前报错——这些能力后面会反复用到。

> 🎯 **本项目落点**：任务书明确要求「在自己的 launch 中提供 `source:=video` 和 `source:=live`。视频模式启动回放和识别节点，实车模式直接订阅车端相机话题。两种模式共用一份识别代码」。也就是说，**launch 是唯一需要区分模式的层**，识别节点的代码不应该出现 `if (video)` 这种分支。

## 2. 为什么（原理）

### 2.1 手工 `ros2 run` 的四个痛点

第一，**参数难记且容易漂移**。`video_path`、`camera_info_url`、`loop` 每个都是长字符串，终端里手打一次可以，十次一定会错一个字符。第二，**启动顺序不确定**。两个终端谁先敲无所谓（DDS 会做发现），但如果识别节点启动太早、相机还没发布，它前几帧会空转，日志里一堆误导性的「没收到图像」。第三，**不可复现**。队友要复现你的实验，你得把两条命令连同参数原样发过去，漏一个就复现不了。第四，**切换场景成本高**。平时用视频调试、现场换实车，如果代码里写死了话题名或参数，切换就要改代码重新编译。

launch 文件把这四件事收敛成一份可版本管理的文本：参数有默认值、节点可以带条件、事件可以编排顺序、模式切换只是改一个 launch 参数。

### 2.2 launch 的执行模型：声明、占位符、执行三步走

理解 launch 的关键，是分清「生成」和「执行」两个阶段。

**生成阶段**：`ros2 launch` 会 import 你的文件，调用 `generate_launch_description()`，拿到一个 `LaunchDescription`。它是一个**动作（Action）列表**。注意，此时所有 `LaunchConfiguration('source')` 都还是占位符，不知道用户传了什么值。

**执行阶段**：launch 系统创建 `LaunchContext`，依次执行动作。执行到 `DeclareLaunchArgument` 时，把「用户命令行传的值」或「默认值」登记进上下文；执行到 `Node` 动作时，才真正把参数求值、拼出命令行、启动进程。

这解释了一个初学者最容易困惑的现象：`DeclareLaunchArgument` 只是**声明**参数并给默认值，不是赋值；真正取值发生在执行阶段。因此 `LaunchConfiguration` 的值永远是**延迟求值**的字符串，你不能在 `generate_launch_description()` 里直接 `if source == 'video'`——那时候 `source` 还是个对象。

### 2.3 延迟求值带来的类型问题

既然是延迟求值，`LaunchConfiguration('video_path')` 求值出来是一段**文本**。可是 ROS2 的参数是有类型的：`declare_parameter<std::string>`、`declare_parameter<bool>`、`declare_parameter<int>`。如果一个文本 `"true"` 被原样当成字符串传给 `declare_parameter<bool>`，节点启动就会抛类型不匹配异常；反过来，一个文本 `"1080"` 如果被自动推断成整数，传给 `declare_parameter<std::string>` 同样会失败。

launch_ros 的默认行为是：**不指定类型时，按 YAML 规则解释这段文本**——`true` 解释成布尔、`1080` 解释成整数、`1.5` 解释成浮点、`/a/b.mp4` 解释成字符串。这个「猜类型」的行为对 `video_path` 这种参数就是隐患：如果哪天视频文件名或路径片段恰好是纯数字，或者用户手滑把值敲成了 `1`，类型就可能被猜错。

`launch_ros.parameter_descriptions.ParameterValue(value, value_type=str)` 的作用就是**关掉猜测**：明确告诉 launch「这段文本就是字符串」。同理 `value_type=bool` 表示「这是布尔」。本项目 `source.launch.py` 里三个参数全都套了 `ParameterValue`，不是啰嗦，而是在给类型上保险。

### 2.4 什么时候需要 `OpaqueFunction`

普通 `Node` 动作的参数只能填占位符，它没法「先看看用户传了 `source` 是什么，再决定起不起某个节点」。有两种绕法：

第一种是给每个节点加 `condition=IfCondition(...)`，用 `PythonExpression` 拼表达式判断。缺点是条件写起来丑，而且「参数校验」（比如 video 模式必须给 `video_path`）做不了。

第二种就是 `OpaqueFunction`：它接受一个普通 Python 函数，在执行阶段调用，把 `LaunchContext` 传进去；函数里用 `LaunchConfiguration('x').perform(context)` 拿到真实字符串，然后自由地写 `if/else`、抛异常、返回一个动作列表（可以是空列表，表示什么都不启动）。本项目 `source.launch.py` 用的正是第二种：

- `source:=live` 时直接 `return []`，一个进程都不起（现场相机由车端驱动负责发布）；
- `source:=video` 时才构造回放节点，并且先检查 `video_path` 是否为空，为空就地 `raise RuntimeError`，让错误在启动阶段暴露。

## 3. 怎么做（动手）

### 3.1 一个能跑的最小 launch：talker 与 listener

先不碰项目代码，用 ROS2 自带的 `demo_nodes_cpp` 写一个 5 分钟能跑通的 launch，把「声明参数 + 定时启动 + 条件启动」三个要素走一遍：

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_listener', default_value='true', choices=['true', 'false'],
            description='Whether to start the listener node.'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            output='screen',
        ),
        TimerAction(period=2.0, actions=[
            Node(
                package='demo_nodes_cpp',
                executable='listener',
                name='listener',
                output='screen',
                condition=IfCondition(LaunchConfiguration('start_listener')),
            ),
        ]),
    ])
```

把它存到任意包的 `launch/` 目录（没有包的话，先按第 03 篇建一个），编译并运行：

```bash
colcon build --packages-select my_bringup
source install/setup.bash
ros2 launch my_bringup talk_listen.launch.py start_listener:=false
```

你应该只看到 talker 在打印 `Hello World: N`，2 秒后也没有 listener 出现；把 `start_listener:=false` 去掉再跑，listener 会晚 2 秒开始打印。这里的 `TimerAction(period=2.0, actions=[...])` 就是把内部动作延迟 2 秒执行，属于「事件编排」的最小用法。

> ⚠️ **注意**：`launch/` 目录必须写进 `CMakeLists.txt` 的安装规则，否则 `ros2 launch` 在 `share/` 下找不到文件：
>
> ```cmake
> install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
> ```

### 3.2 逐行读懂仓库里的真实 launch 文件

打开 `src/camera_frame/launch/source.launch.py`，全文如下（44 行，原样引用）：

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_source(context):
    if LaunchConfiguration('source').perform(context) == 'live':
        return []

    video_path = LaunchConfiguration('video_path').perform(context)
    if not video_path:
        raise RuntimeError('Set video_path to the video file when using source:=video.')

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


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='Replay a video or use an existing live camera publisher.'),
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='Path to the video file for replay.'),
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='Optional calibration URL matching the recorded video.'),
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='Restart playback from the beginning at the end of the video.'),
        OpaqueFunction(function=start_source),
    ])
```

逐段拆开看：

1. **import 五行**：`LaunchDescription` 是动作容器；`DeclareLaunchArgument` 声明参数；`OpaqueFunction` 是「执行阶段回调」；`LaunchConfiguration` 是占位符；`Node` 是启动节点的动作；`ParameterValue` 负责给参数定类型。
2. **`start_source(context)`**：这是 `OpaqueFunction` 要调用的函数，参数 `context` 是执行上下文。函数里第一句就 `perform(context)` 把 `source` 求值成字符串。
3. **`if ... == 'live': return []`**：实车模式下不启动任何节点，直接返回空列表。空列表是合法返回值的，表示「这个动作什么都不做」。
4. **`video_path = ...perform(context)`**：把路径占位符求值成真实字符串。`perform()` 必须传 `context`，这也是为什么它只能写在 `OpaqueFunction` 里，不能写在 `generate_launch_description()` 里。
5. **`if not video_path: raise RuntimeError(...)`**：提前校验。好处是用户漏传 `video_path` 时，报错信息直接告诉你「video 模式必须给视频路径」，而不是节点启动后再抛「Could not open or decode video: 」，再让你去猜路径怎么是空的。
6. **`return [Node(...)]`**：注意返回值永远是**列表**。返回单个 `Node` 对象会报类型错误，这是新手最常踩的 `OpaqueFunction` 坑。
7. **`executable='camera_source_node'`**：这是 CMake 里 `add_executable(camera_source_node src/main.cpp)` 生成的可执行文件，安装到 `lib/camera_frame/` 下。`package` 与 `executable` 必须和 CMake 完全对应，写错就是「找不到可执行文件」。
8. **`output='screen'`**：节点的标准输出与错误直接打到终端。默认是写进 `~/.ros/log`，终端只显示 `process started`，调试时很不方便，建议开发阶段都加上。
9. **`parameters=[{...}]`**：参数是一个**列表**，列表元素可以是 YAML 参数文件路径，也可以是字典。字典里每个值都能写占位符，也可以套 `ParameterValue`。
10. **三个 `ParameterValue`**：`video_path` 与 `camera_info_url` 强制 `str`，`loop` 强制 `bool`；对照 2.3 节，这就是在关掉「YAML 猜类型」。
11. **`DeclareLaunchArgument` 四个**：`source` 与 `loop` 带 `choices`，取值不在列表内会直接报错；`default_value` 一律是**字符串**（即使是布尔参数也写 `'true'`），因为命令行传进来的值本来就是文本。
12. **`OpaqueFunction(function=start_source)`**：把它放进 `LaunchDescription` 的最后，执行到这里时才调用 `start_source`。前面的四个声明此时已经生效，所以函数里能拿到真实参数值。

### 3.3 参数文件方式：YAML + `parameters=[file]`

参数多起来以后，塞在 launch 文件里会很难读。ROS2 的第二种写法是把参数写进 YAML，再由 `Node(parameters=[路径])` 加载。YAML 的结构必须是「节点名 → `ros__parameters` → 键值」：

```yaml
/recognition:
  ros__parameters:
    dictionary: "DICT_4X4_50"
    squares_x: 6
    squares_y: 6
    square_length_m: 0.15
    marker_length_m: 0.12
    min_charuco_corners: 6
    input_timeout_sec: 1.0
    publish_debug_image: true
```

launch 文件里用 `ament_index_python` 找到包安装后的 `share/` 目录，拼出 YAML 的绝对路径（不要写相对路径，否则从别的目录运行就找不到）：

```python
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('my_recognition'), 'config', 'recognize.yaml')
    return LaunchDescription([
        Node(
            package='my_recognition',
            executable='recognition_node',
            name='recognition',
            output='screen',
            parameters=[params_file],
        ),
    ])
```

关于优先级，记三条就够用：

1. **代码里的默认值最低**。`declare_parameter<int>("min_charuco_corners", 6)` 里的 6 只有在没有任何覆盖时才会被使用。
2. **YAML 文件与 launch 里的字典都会覆盖默认值**。它们本质都是「启动时覆盖（override）」，节点声明参数时命中覆盖就用覆盖值。
3. **同一个参数被多处设置时，后出现的覆盖先出现的**。launch_ros 的 `Node` 文档原话是 Multiple parameter dictionaries/files can be passed: each file path will be passed in in order to the node (where the last definition of a parameter takes effect)。所以惯用法是「YAML 文件放列表前面，需要临时改的少量参数用字典放后面」。

> ⚠️ **注意**：`ros2 launch` **不接收** `--ros-args -p`。它位置参数里的 `name:=value` 全部是 **launch 参数**（要被 `DeclareLaunchArgument` 声明过），不是节点参数。另外 `ros2 launch -p` 的意思是 `--print`（只打印 launch 描述不启动），不要误以为是传参数。想临时改节点参数，要么加一个 launch 参数再透传，要么节点跑起来后用 `ros2 param set /recognition min_charuco_corners 10` 热改。

> 🔀 **版本差异**：本文的 launch 语法以 Humble（launch_ros 0.19.x）官方文档和仓库代码为准。本机若用 Ubuntu 26.04 上更新的 ROS2 发行版（如 Lyrical），`DeclareLaunchArgument`、`OpaqueFunction`、`ParameterValue` 这几个构件是兼容的，但 `ros2 launch --help` 的选项、`Node` 新增的 `ros_arguments` 字段、以及依赖包名写法可能不同。跨发行版抄 launch 文件前，先跑 `ros2 launch --help` 和 `ros2 pkg list | grep launch_ros` 对一眼，不要假设版本一致。

### 3.4 条件、延迟与组合：三种编排手段

**条件启动 `IfCondition` / `UnlessCondition`**：给动作加 `condition` 关键字参数，条件为真才执行。例如只在 `debug:=true` 时启动 `rqt_image_view`：

```python
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

Node(
    package='rqt_image_view',
    executable='rqt_image_view',
    condition=IfCondition(LaunchConfiguration('debug')),
)
```

**延迟启动 `TimerAction`**：`TimerAction(period=2.0, actions=[...])` 表示 2 秒后再执行内部动作。典型用途是等话题发布稳定后再起可视化工具；本项目里还可以用它延迟启动识别节点，避免回放节点还没读完视频帧就空转。

**组合已有 launch `IncludeLaunchDescription`**：这是本项目 video 模式的关键——识别包的 launch 里直接复用 `camera_frame` 的 `source.launch.py`，而不是把回放节点的启动逻辑复制一遍：

```python
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

camera_launch = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('camera_frame'), 'launch', 'source.launch.py')),
    launch_arguments={
        'source': 'video',
        'video_path': '/home/heu/media/test.mp4',
    }.items(),
)
```

`launch_arguments` 接收的是「键值对序列」，所以习惯写成 `.items()`。子 launch 里 `DeclareLaunchArgument` 声明的名字，在这里按名字传入即可。

## 4. 本项目落点：一份 `recognize.launch.py` 模板

把上面所有构件拼起来，就是任务书要的那份 launch。假设你的识别包叫 `my_recognition`，可执行文件叫 `recognition_node`，以下文件保存为 `src/my_recognition/launch/recognize.launch.py`：

```python
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    source = LaunchConfiguration('source').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)

    # 参数字典放在 YAML 文件后面，优先级更高，便于现场临时改
    node_parameters = [{
        'publish_debug_image': ParameterValue(
            LaunchConfiguration('debug'), value_type=bool),
        'board_config': ParameterValue(
            LaunchConfiguration('board_config'), value_type=str),
        'input_timeout_sec': ParameterValue(
            LaunchConfiguration('input_timeout_sec'), value_type=float),
    }]
    if params_file:
        node_parameters.insert(0, params_file)

    recognition_node = Node(
        package='my_recognition',
        executable='recognition_node',
        name='recognition',
        output='screen',
        parameters=node_parameters,
    )

    if source == 'live':
        return [recognition_node]

    video_path = LaunchConfiguration('video_path').perform(context)
    if not video_path:
        raise RuntimeError('source:=video 时必须提供 video_path，例如 '
                           'video_path:=$PWD/media/test.mp4')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('camera_frame'),
            'launch', 'source.launch.py')),
        launch_arguments={
            'source': 'video',
            'video_path': video_path,
            'camera_info_url': LaunchConfiguration('camera_info_url'),
            'loop': LaunchConfiguration('loop'),
        }.items(),
    )
    return [camera, recognition_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='video: 回放测试视频；live: 直接订阅车端相机话题。'),
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='source:=video 时必填，视频文件的绝对路径。'),
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='与视频配套的标定文件 URL，形如 file:///abs/path.yaml。'),
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='视频播完后是否从头循环。'),
        DeclareLaunchArgument(
            'debug', default_value='true', choices=['true', 'false'],
            description='是否发布 /recognition/debug_image 调试图。'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='可选：识别节点 YAML 参数文件绝对路径。'),
        DeclareLaunchArgument(
            'board_config', default_value='',
            description='可选：板子参数 board.yaml 的绝对路径。'),
        DeclareLaunchArgument(
            'input_timeout_sec', default_value='1.0',
            description='多久收不到新图就判定输入超时（秒）。'),
        OpaqueFunction(function=launch_setup),
    ])
```

运行方式与 README 里的回放命令保持同一套习惯：

```bash
# 视频调试模式：一条命令拉起回放 + 识别
ros2 launch my_recognition recognize.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"

# 实车模式：只起识别节点，订阅车端相机
ros2 launch my_recognition recognize.launch.py source:=live debug:=false
```

这里的 `$PWD` 是 **shell** 展开的：命令在仓库根目录执行时，它变成仓库绝对路径。这一点非常关键——`$PWD` 只在 bash 里有意义，写进 launch 文件里（例如 `'$PWD/media/test.mp4'`）会原样传给节点，结果就是「找不到视频文件」。launch 文件里要拿当前目录，请用 Python 的 `os.getcwd()` 或显式传参。

参数传递的完整链路可以画成一条线：

1. `DeclareLaunchArgument('debug', default_value='true')`：声明并给默认值；
2. 命令行 `debug:=false`：执行时覆盖默认值；
3. `Node(parameters=[{'publish_debug_image': ParameterValue(LaunchConfiguration('debug'), value_type=bool)}])`：把 launch 参数变成节点参数；
4. C++ 侧 `declare_parameter<bool>("publish_debug_image", true)`：声明节点参数并读取；
5. 运行时 `get_parameter("publish_debug_image").as_bool()`：再次读取（可能已被 `ros2 param set` 改过）。

C++ 侧对应写法如下（完整到可以直接放进构造函数与回调）：

```cpp
// 构造函数里声明
publish_debug_ = declare_parameter<bool>("publish_debug_image", true);
input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 1.0);
board_config_ = declare_parameter<std::string>("board_config", "");

// 图像回调里读取（支持运行时 ros2 param set 热改）
const bool publish_debug = get_parameter("publish_debug_image").as_bool();
const double timeout = get_parameter("input_timeout_sec").as_double();
```

最后别忘了两条：CMake 里安装 launch 与 config 目录，`package.xml` 里声明对 `camera_frame` 的运行时依赖（否则 `ros2 launch my_recognition ...` 时子 launch 找不到包）：

```cmake
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
```

```xml
<exec_depend>camera_frame</exec_depend>
```

> ⚠️ **注意**：环境里有两条路线。方案 A（与任务书一致）：WSL 里装 Ubuntu 22.04 + ROS2 Humble，先 `source /opt/ros/humble/setup.bash`，再补 `ros-humble-camera-info-manager`、`ros-humble-cv-bridge`、`libopencv-dev`（4.5.4）。方案 B（用现有环境最快）：Ubuntu 26.04 + 已装的 ROS2 Lyrical，但默认没 source、没有 `colcon`、也缺 `camera_info_manager`——先把 `python3-colcon-common-extensions` 和相机标定依赖补齐，否则 `camera_frame` 包编译不过，launch 里 include 它自然也会失败。

## 常见报错与坑

| 报错信息 | 原因 | 解决 |
| --- | --- | --- |
| `Argument "source" provided value "camera" is not valid. Valid options are: ['video', 'live']` | launch 参数取值不在 `choices` 白名单里（通常是拼写错误） | 按提示改成 `source:=video` 或 `source:=live` |
| `Package 'my_recognition' not found` 或 `file 'recognize.launch.py' was not found in the share directory of package` | launch 文件没装进 `share/`，或包没编译、没 source | CMake 加 `install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})`；重新 `colcon build` 并 `source install/setup.bash`；用 `ros2 pkg prefix my_recognition` 确认路径 |
| `parameter 'video_path' has invalid type: expected string got integer` | 参数值被 YAML 规则猜成了整数/布尔，类型与 `declare_parameter<std::string>` 不符 | 给参数套 `ParameterValue(..., value_type=str)`；`loop` 这类布尔参数用 `value_type=bool` |
| `[ERROR] [launch]: Caught exception in launch (see debug for traceback): 'Node' object is not iterable` | `OpaqueFunction` 回调返回了单个 `Node`，而 launch 要的是动作列表 | `return [Node(...)]`；什么都不启动就 `return []` |
| `Could not open or decode video: $PWD/media/test.mp4` | 在 launch 文件里写了 `$PWD`，或者命令行里 `$PWD` 没有加引号被提前拆开 | `$PWD` 只在 shell 命令行里展开，且要写成 `video_path:="$PWD/media/test.mp4"`；launch 文件里改用 `os.getcwd()` |
| `ros2 launch ... debug:=false` 没有任何反应 / 参数没生效 | 参数名没被 `DeclareLaunchArgument` 声明（拼错会静默忽略、不报错），或节点侧 `declare_parameter` 参数名拼错，或同名参数被前面的 YAML 覆盖 | 用 `ros2 launch <pkg> <file> --show-args` 看声明；启动后 `ros2 param get /recognition publish_debug_image` 查实际值；检查 YAML 节点名是否匹配 |
| `[ERROR] [launch]: Caught multiple exceptions when trying to load file of format [py]: SyntaxError` | launch 文件本质是 Python，缩进、括号、逗号错误都会导致解析失败 | 先 `python3 -m py_compile src/my_recognition/launch/recognize.launch.py` 单独检查语法 |
| `RuntimeError: Set video_path to the video file when using source:=video.` | `source:=video` 但没传 `video_path`，被 launch 的提前校验拦下（这是预期行为） | 按提示补 `video_path:=`；实车调试时明确用 `source:=live` |

## 小结

1. launch 文件是「启动剧本」，解决手工 `ros2 run` 的参数难记、顺序混乱、不可复现、切换场景成本高四个问题。
2. `DeclareLaunchArgument` 只是声明 + 默认值，`LaunchConfiguration` 是延迟求值的占位符，真正取值发生在执行阶段。
3. 占位符求值出来是文本；不指定类型时 launch_ros 按 YAML 规则猜类型，因此字符串参数要套 `ParameterValue(value_type=str)`，布尔参数套 `value_type=bool`。
4. `OpaqueFunction` 用于「先看参数值，再决定起什么」，回调必须返回动作列表（可以是空列表），适合做模式分支和启动期校验。
5. 参数可以写在 launch 字典里，也可以放进 YAML 由 `Node(parameters=[file])` 加载；同一参数多处覆盖时，后出现的定义生效。
6. `IncludeLaunchDescription` 用来复用别的包的 launch；本项目 video 模式复用的是 `camera_frame/source.launch.py`，live 模式只起识别节点。
7. `IfCondition`、`TimerAction`、`IncludeLaunchDescription` 是三种最常用的编排手段：条件、延迟、组合。
8. 参数链路是 `DeclareLaunchArgument → Node parameters → declare_parameter → get_parameter`，任何一环名字或类型不对，现象都是「参数没生效」。

## 练习

**练习 1（改 loop 参数）：** 用仓库自带的 launch 跑一次「不循环」的回放：

```bash
ros2 launch camera_frame source.launch.py source:=video \
  video_path:="$PWD/media/test.mp4" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml" \
  loop:=false
```

**验收标准**：视频播完后终端出现 `Playback finished.`，且 `ros2 topic hz /camera/front/capture` 从约视频帧率降到一直没有输出（Ctrl+C 结束）；把 `loop:=false` 去掉再跑，则视频会自动从头开始，`ros2 topic hz` 持续有输出。

**练习 2（写 talker/listener 的 launch）：** 仿照 3.1 节，写一个 launch 同时启动 `demo_nodes_cpp` 的 `talker` 与 `listener`，并要求 listener 延迟 2 秒启动、可通过 `start_listener:=false` 关闭。

**验收标准**：`ros2 launch <包名> <文件名>.launch.py` 后，`ros2 node list` 里同时出现 `/talker` 与 `/listener` 两个节点，listener 终端出现 `I heard: [Hello World: N]` 且第一行出现在 talker 启动约 2 秒后；加 `start_listener:=false` 时 `ros2 node list` 只有 `/talker`。

**练习 3（验证两种模式）：** 用第 4 节的模板（或自己按同样思路写的 launch）分别以 `source:=video` 和 `source:=live` 启动。

**验收标准**：`source:=video` 时 `ros2 node list` 里能看到 `camera_frame` 与 `recognition` 两个节点，且 `ros2 topic hz /camera/front/capture` 有帧率输出；`source:=live` 时 `ros2 node list` 里**只有** `recognition`，没有 `camera_frame`，`ros2 topic list` 里也没有 `/camera/front/capture`（除非你在另一个终端手动起了相机）。

## 下一篇

下一篇我们离开「怎么启动」，进入「怎么让结果可被验证」：[08-自定义msg-tf2与调试工具](./08-自定义msg-tf2与调试工具.md)——自定义消息、tf2 坐标系与 Foxglove/RViz/rosbag 调试工具链。
