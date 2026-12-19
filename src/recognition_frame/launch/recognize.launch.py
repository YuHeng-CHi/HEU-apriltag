# recognition_frame 识别节点 launch。
# source:=video  启动 camera_frame 回放 + recognition_frame 识别节点；
# source:=live   使用实车相机驱动发布的 /camera/front/* 话题。
# 两种模式默认启动本机 Foxglove Bridge，已有 Bridge 时传 foxglove:=false。
# 识别参数默认从 share/recognition_frame/config/recognition.yaml 加载，
# 可以用 params_file 换一份参数文件，或用 launch 参数临时覆盖其中几项。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    source = LaunchConfiguration('source').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)

    # 识别节点：先加载 YAML 参数文件，再用 launch 参数覆盖少量常用项
    recognition = Node(
        package='recognition_frame',
        executable='recognition_node',
        name='recognition_frame',
        output='screen',
        parameters=[
            params_file,
            {
                'output_frame_id': LaunchConfiguration('output_frame_id'),
                'max_reproj_error_px': ParameterValue(
                    LaunchConfiguration('max_reproj_error_px'), value_type=float),
                'input_timeout_sec': ParameterValue(
                    LaunchConfiguration('input_timeout_sec'), value_type=float),
                'publish_debug_image': ParameterValue(
                    LaunchConfiguration('debug'), value_type=bool),
            },
        ],
    )

    if source == 'live':
        # 实车模式：相机由车端驱动发布，不启动视频回放。
        return [recognition]

    video_path = LaunchConfiguration('video_path').perform(context)
    if not video_path:
        raise RuntimeError('source:=video 时必须提供 video_path')
    if not os.path.exists(video_path):
        raise RuntimeError('视频文件不存在：' + video_path)

    # 视频模式：包含 camera_frame 的回放 launch，并传回放参数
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
    return [camera, recognition]


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory('recognition_frame'), 'config', 'recognition.yaml')
    return LaunchDescription([
        # 运行模式：video 连回放一起起，live 只起识别
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='video: replay recorded footage; live: use external camera topics'),
        # 视频模式必填：视频文件路径
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='Path to the video file for replay.'),
        # 视频模式可选：配套标定文件 URL，例如 file:///.../config/DA3113952.yaml
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='Optional calibration URL matching the recorded video.'),
        # 是否循环回放
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='Restart playback at the end of the video.'),
        # 识别节点参数文件
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='ROS 2 parameter YAML for recognition_frame.'),
        # 以下参数覆盖 YAML 中的对应值
        DeclareLaunchArgument('output_frame_id', default_value='camera_frame'),
        DeclareLaunchArgument('max_reproj_error_px', default_value='2.0'),
        DeclareLaunchArgument('input_timeout_sec', default_value='1.0'),
        DeclareLaunchArgument(
            'debug', default_value='true', choices=['true', 'false'],
            description='Publish /recognition/debug_image.'),
        DeclareLaunchArgument(
            'foxglove', default_value='true', choices=['true', 'false'],
            description='Start the local Foxglove WebSocket bridge.'),
        DeclareLaunchArgument(
            'foxglove_port', default_value='8999',
            description='Local port for the Foxglove bridge.'),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            condition=IfCondition(LaunchConfiguration('foxglove')),
            output='screen',
            parameters=[{
                'address': '127.0.0.1',
                'port': ParameterValue(LaunchConfiguration('foxglove_port'), value_type=int),
            }],
        ),
        # source 的值要在执行阶段才能读取，所以用 OpaqueFunction 决定是否启动回放
        OpaqueFunction(function=launch_setup),
    ])
