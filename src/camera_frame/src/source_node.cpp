// camera_frame 视频回放/相机源节点实现。
// 功能：按原视频帧率把视频帧发布为 /camera/front/capture（Image，bgr8），
// 同时把配套标定发布为 /camera/front/camera_info（CameraInfo），供识别节点订阅。
// 参数：video_path（视频路径，必填）、camera_info_url（标定 YAML URL，可空）、
//       loop（播完后是否从头循环，默认 true）。
#include "source_node.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

namespace camera_frame{
class SourceNode : public rclcpp::Node{
public:
  explicit SourceNode(const rclcpp::NodeOptions &options) : Node("camera_frame", options){
    // 1) 读取参数：视频路径、标定文件 URL、是否循环播放
    const auto path = declare_parameter<std::string>("video_path", "");
    const auto calibration_url = declare_parameter<std::string>("camera_info_url", "");
    loop_ = declare_parameter<bool>("loop", true);

    // 2) 检查视频文件并打开；构造时先读入第一帧，后续每帧由定时器推进
    if (path.empty()){
      throw std::runtime_error("Set video_path to the video file.");
    }
    if (!std::filesystem::is_regular_file(path) || !capture_.open(path) ||
        !capture_.read(frame_)){
      throw std::runtime_error("Could not open or decode video: " + path);
    }

    // 3) 可选加载标定：camera_info_url 支持 file:// 等格式
    if (!calibration_url.empty()){
      // 相机名用 video_camera；标定 YAML 里的 camera_name 不一致时 CameraInfoManager 会警告，
      // 但仍然会加载内参
      camera_info_manager::CameraInfoManager info_manager(this, "video_camera");
      if (!info_manager.loadCameraInfo(calibration_url) || !info_manager.isCalibrated()){
        throw std::runtime_error("Could not load camera calibration: " + calibration_url);
      }
      camera_info_ = info_manager.getCameraInfo();
      calibrated_ = true;
      // 标定分辨率必须与视频帧一致，否则内参与图像不配套
      validate_frame_size(frame_);
    }
    else{
      // 没给标定时仍会发布 CameraInfo，但 K 全为 0（下游识别节点应检查并拒绝）
      RCLCPP_INFO(get_logger(), "Video has no calibration. CameraInfo K is zero.");
    }

    // 4) 读取视频帧率；读不到或数值离谱时退回 30 FPS
    double fps = capture_.get(cv::CAP_PROP_FPS);
    if (!std::isfinite(fps) || fps < 0.001 || fps > 1000.0){
      fps = 30.0;
      RCLCPP_WARN(get_logger(), "Video frame rate is unavailable or invalid. Replaying at 30 FPS.");
    }
    RCLCPP_INFO(
      get_logger(), "Replaying %s (%d x %d at %.2f FPS)", path.c_str(), frame_.cols,
      frame_.rows, fps);

    // 5) 图像和内参都用 SensorDataQoS（best effort，keep_last(1)）：
    //    图像频率高、只关心最新帧；两个话题同一 QoS，方便识别节点成对订阅
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/front/capture", qos);
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/front/camera_info", qos);
    // 6) 按 FPS 计算周期，定时器每次触发调用 publish_frame() 推进一帧
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / fps));
    timer_ = create_wall_timer(period, [this](){
      try{
        publish_frame();
      }
      catch (const std::exception &error){
        // 播放/解码失败：停掉定时器并记录错误（节点仍存活，方便从日志定位）
        timer_->cancel();
        RCLCPP_ERROR(get_logger(), "Playback stopped: %s", error.what());
      }
    });
  }

private:
  // 检查标定宽高与视频帧是否一致；不一致直接抛异常终止
  void validate_frame_size(const cv::Mat &frame) const{
    if (calibrated_ &&
        (camera_info_.width != static_cast<unsigned int>(frame.cols) ||
         camera_info_.height != static_cast<unsigned int>(frame.rows))){
      throw std::runtime_error(
        "Calibration dimensions " + std::to_string(camera_info_.width) + "x" +
        std::to_string(camera_info_.height) + " do not match video frame " +
        std::to_string(frame.cols) + "x" + std::to_string(frame.rows) + ".");
    }
  }

  // 发布当前 frame_：每调用一次推进一帧（第 1 帧已在构造函数里读好）
  void publish_frame(){
    if (first_frame_){
      // 第一次触发时 frame_ 就是第 1 帧，不用再 read
      first_frame_ = false;
    }
    else if (!capture_.read(frame_)){
      // 读到文件末尾
      if (!loop_){
        timer_->cancel();
        RCLCPP_INFO(get_logger(), "Playback finished.");
        return;
      }
      // 循环播放：把读指针退回开头再读第一帧
      if (!capture_.set(cv::CAP_PROP_POS_FRAMES, 0) || !capture_.read(frame_)){
        throw std::runtime_error("Could not restart playback.");
      }
    }

    validate_frame_size(frame_);
    // 视频帧可能是灰度图或带 alpha 通道；统一转成 bgr8 再发布
    cv::Mat bgr = frame_;
    if (frame_.type() == CV_8UC1){
      cv::cvtColor(frame_, bgr, cv::COLOR_GRAY2BGR);
    }
    else if (frame_.type() == CV_8UC4){
      cv::cvtColor(frame_, bgr, cv::COLOR_BGRA2BGR);
    }
    else if (frame_.type() != CV_8UC3){
      throw std::runtime_error("Video frame cannot be published as bgr8.");
    }

    // 图像和内参共用同一个时间戳和坐标系，下游才能把两者配对
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = "camera_frame";

    // 不修改成员 camera_info_，每帧拷贝一份再更新 header 和宽高
    auto info = camera_info_;
    info.header = header;
    info.width = static_cast<unsigned int>(frame_.cols);
    info.height = static_cast<unsigned int>(frame_.rows);

    // 把 BGR Mat 转成 ROS Image 消息（bgr8 编码）
    auto image = std::make_unique<sensor_msgs::msg::Image>();
    cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg(*image);

    // 先发内参再发图像，两者 header 完全相同
    info_pub_->publish(info);
    image_pub_->publish(std::move(image));
  }

  cv::VideoCapture capture_;  // 视频解码器，构造时 open
  cv::Mat frame_;             // 当前帧
  bool first_frame_ = true;   // 第一帧已在构造函数中读出
  bool loop_ = true;          // 播完后是否循环
  bool calibrated_ = false;   // 是否成功加载了标定
  sensor_msgs::msg::CameraInfo camera_info_{};  // 标定基准值（header 每帧单独填）
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// 工厂函数：供 main 使用，隐藏 SourceNode 的具体类型
std::shared_ptr<rclcpp::Node> make_source_node(const rclcpp::NodeOptions &options){
  return std::make_shared<SourceNode>(options);
}
}  // namespace camera_frame

// 注册成 ROS 2 组件：既能被组件容器加载，也与可执行文件共用同一份实现
RCLCPP_COMPONENTS_REGISTER_NODE(camera_frame::SourceNode)
