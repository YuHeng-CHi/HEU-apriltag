# camera_frame 视频回放 launch。
# source:=video 启动回放节点（需要提供 video_path）；
# source:=live  不启动回放节点，直接使用实车相机已发布的话题。
# camera_info_url 可选，指向与视频配套的标定 YAML（file:// 形式）。
# loop 控制视频播到结尾后是否从头循环。
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_source(context):
    # 实车模式：回放节点不启动，实车相机驱动节点负责发布话题
    if LaunchConfiguration('source').perform(context) == 'live':
        return []

    # 视频模式：必须给出视频文件路径
    video_path = LaunchConfiguration('video_path').perform(context)
    if not video_path:
        raise RuntimeError('Set video_path to the video file when using source:=video.')

    # 启动回放节点 camera_source_node，并把参数传给它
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
        # 运行模式：video=回放视频，live=使用实车相机
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='Replay a video or use an existing live camera publisher.'),
        # 视频文件路径（source:=video 时必填）
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='Path to the video file for replay.'),
        # 标定文件 URL（例如 file:///.../config/DA3113952.yaml），可留空
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='Optional calibration URL matching the recorded video.'),
        # 是否循环播放
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='Restart playback from the beginning at the end of the video.'),
        # 用 OpaqueFunction 根据 source 参数动态决定是否启动回放节点
        OpaqueFunction(function=start_source),
    ])
