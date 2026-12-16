#pragma once
//std
#include<iostream>
#include<memory>
#include<string>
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
#include"algorithm.hpp"

class RecognitionNode : public rclcpp::Node{
public:



private:
    //初始化内参
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
    //多线程的处理回调函数
    rclcpp::CallbackGroup::SharedPtr image_callback_group_;
    rclcpp::CallbackGroup::SharedPtr camera_info_callback_group_;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_;
    //挂载发布器
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_board_pos_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
    rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr pub_board_observation_;
    //挂载订阅器
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_camera_image_;
};
