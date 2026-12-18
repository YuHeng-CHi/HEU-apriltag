#pragma once
//std
#include<iostream>
#include<memory>
#include<string>
#include<mutex>
//ros2
#include<rclcpp/rclcpp.hpp>
#include<std_msgs/msg/string.hpp>
#include<sensor_msgs/msg/image.hpp>
#include<sensor_msgs/msg/camera_info.hpp>
#include<geometry_msgs/msg/pose_stamped.hpp>
#include "interfaces/msg/board_observation.hpp"
#include<cv_bridge/cv_bridge.h>
//opencv
#include<opencv2/core/quaternion.hpp>
//data type
#include"data_type.hpp"
//algorithm
#include"cv_algorithm.hpp"
#include "foxglove_board.hpp"

class RecognitionFrameNode : public rclcpp::Node{
public:
    RecognitionFrameNode() : Node("recognition_frame_node"){
        last_image_time_ = now();
        // 挂载创建回调组
        image_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        camera_info_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        //挂载发布器
        pub_board_pos_ = this -> create_publisher<geometry_msgs::msg::PoseStamped>("/recognition/board_pose",10);
        pub_debug_image_ = this -> create_publisher<sensor_msgs::msg::Image>("/recognition/debug_image",rclcpp::SensorDataQoS());
        pub_board_observation_ = this -> create_publisher<interfaces::msg::BoardObservation>("/recognition/board_observation",10);
        //挂载订阅器,并使用多线程回调组
        //image_callback_group回调组线程上执行
        rclcpp::SubscriptionOptions image_opts;
        image_opts.callback_group = image_callback_group_;
        sub_camera_image_ = create_subscription<sensor_msgs::msg::Image>(
            "/camera/front/capture",
            rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(std::move(msg)); },
            image_opts);

        //camera_info_callback_group回调组线程上执行
        rclcpp::SubscriptionOptions info_opts;
        info_opts.callback_group = camera_info_callback_group_;
        sub_camera_info_ = this -> create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/front/camera_info",
            rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onCameraInfo(std::move(msg)); },
            info_opts);
        
        //timer_callback_group回调组线程上执行
        watchdog_timer_ = this -> create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(watchdog_period_sec_)),
            [this]() { onTimer(); },
             timer_callback_group_);
        

    }

//回调函数
    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg);
    void onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
    void onTimer();

private:
    //多线程的处理回调函数
    rclcpp::CallbackGroup::SharedPtr image_callback_group_;
    rclcpp::CallbackGroup::SharedPtr camera_info_callback_group_;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_;

    //功能函数
    void makeBoardObservationMsg(const interfaces::msg::BoardObservation::SharedPtr& board_observation_msg, const Data_Type::FrameResult& frame_result);
    void makePoseMsg(const geometry_msgs::msg::PoseStamped::SharedPtr& pose_msg, const cv::Mat& rvec, const cv::Mat& tvec);
    cv::Mat tranferMsgtoMat(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
    void writeMsgMeta(const sensor_msgs::msg::Image::ConstSharedPtr& msg);
    
    //初始化配置参数
    const double watchdog_period_sec_ = this ->declare_parameter<double>("watchdog_period_sec",0.1);
    const double input_timeout_sec_ = this -> declare_parameter<double>("input_timeout_sec", 1.0);
    const int min_charuco_corners_ = this -> declare_parameter<int>("min_charuco_corners", 6);
    const double max_reproj_error_px_ = this -> declare_parameter<double>("max_reproj_error_px", 2.0);
    const std::string dictionary_ = this -> declare_parameter<std::string>("dictionary", "DICT_4X4_50");
    const int squares_x_ = this -> declare_parameter<int>("squares_x", 6);
    const int squares_y_ = this -> declare_parameter<int>("squares_y", 6);
    const double square_length_m_ = this -> declare_parameter<double>("square_length_m", 0.15);
    const double marker_length_m_ = this -> declare_parameter<double>("marker_length_m", 0.12);
    const bool legacy_pattern_ = this -> declare_parameter<bool>("legacy_pattern", true);
    const CV_Algorithm::Board board_{squares_x_, squares_y_, static_cast<float>(square_length_m_),static_cast<float>(marker_length_m_), dictionary_, legacy_pattern_};
    const std::string output_frame_id_ = this -> declare_parameter<std::string>("output_frame_id", "camera_frame");
    const bool publish_debug_image_ = this -> declare_parameter<bool>("publish_debug_image", true);
    bool input_stale_ = false;

    //初始化成员变量
    Data_Type::Msg_Meta msg_meta;
    rclcpp::Time last_image_time_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_info_;
    std::mutex info_mutex_;
    std::mutex state_mutex_;//多线程状态机
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // 历史有效位姿
    geometry_msgs::msg::Pose last_pose_;
    rclcpp::Time last_pose_stamp_{0, 0, RCL_ROS_TIME};
    bool has_last_pose_ = false;

    //挂载发布器
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_board_pos_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
    rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr pub_board_observation_;
    FoxgloveBoardPublisher foxglove_board_{
        *this, squares_x_ * square_length_m_, squares_y_ * square_length_m_};

    //挂载订阅器
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_camera_image_;
};
