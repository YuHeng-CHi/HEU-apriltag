#include<iostream>
#include<memory>
#include<string>

#include<rclcpp/rclcpp.hpp>
#include<std_msgs/msg/string.hpp>
#include<sensor_msgs/msg/image.hpp>

class RecognitionNode : rclcpp::Node{
public:



private:
    //多线程的处理回调函数
    rclcpp::CallbackGroup::SharedPtr image_callback_group_;
    rclcpp::CallbackGroup::SharedPtr camera_info_callback_group_;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_;
    //挂载发布器和订阅器
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_
};
