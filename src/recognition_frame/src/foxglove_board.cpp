#include "foxglove_board.hpp"

using Marker = visualization_msgs::msg::Marker;

FoxgloveBoardPublisher::FoxgloveBoardPublisher(
    rclcpp::Node& node, double width_m, double height_m)
    : width_m_(width_m),
      height_m_(height_m),
      publisher_(node.create_publisher<Marker>("/recognition/board_marker", 10)) {}

void FoxgloveBoardPublisher::publish(
    const interfaces::msg::BoardObservation& observation) const
{
    Marker marker;
    marker.header = observation.header;
    marker.ns = "charuco_board";
    marker.id = 0;
    marker.type = Marker::CUBE;
    if (!observation.has_last_pose) {
        marker.action = Marker::DELETE;
        publisher_->publish(marker);
        return;
    }

    // The observed pose is already at the board center, in the camera frame.
    marker.action = Marker::ADD;
    marker.pose = observation.last_pose;
    marker.scale.x = width_m_;
    marker.scale.y = height_m_;
    marker.scale.z = 0.01;
    marker.lifetime = rclcpp::Duration::from_seconds(1.5);

    // Green: tracking. Yellow: lost board. Red: camera timeout.
    if (observation.input_stale) {
        marker.color.r = 1.0f;
    } else if (!observation.pose_valid) {
        marker.color.r = 1.0f;
        marker.color.g = 1.0f;
    } else {
        marker.color.g = 1.0f;
    }
    marker.color.a = 0.75f;
    publisher_->publish(marker);
}
