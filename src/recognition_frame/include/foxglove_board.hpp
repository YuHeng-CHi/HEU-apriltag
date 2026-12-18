#pragma once

#include <interfaces/msg/board_observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

class FoxgloveBoardPublisher {
public:
    FoxgloveBoardPublisher(rclcpp::Node& node, double width_m, double height_m);
    void publish(const interfaces::msg::BoardObservation& observation) const;

private:
    const double width_m_;
    const double height_m_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr publisher_;
};
