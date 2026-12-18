#pragma once

#include<vector>
#include <optional>
#include <string>
#include <cstdint>
#include <cstddef>

#include<opencv2/aruco/charuco.hpp>
#include<opencv2/core/version.hpp>
#include<opencv2/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>   // 或者把 Msg_Meta 移出这个通用数据类型头


namespace Data_Type{
    //检测一帧的数据
    struct Detection{
        std::vector<std::vector<cv::Point2f>> ArUco_Marker_Pixels; //Aruco_maker的四个角点位置
        std::vector<int> ArUco_Marker_Ids; //存储marker的id
        std::vector<int> ChArUco_Ids;//存储ChArUco角点的id
        std::vector<cv::Point2f> ChArUco_Pixels;//存储ChArUco角点的坐标
    };

    //Meta Metrics of msg
    struct Msg_Meta{
        rclcpp::Time stamp;//时间戳
        std::string frame_id;//坐标系名称
        std::string encoding;//像素编码格式
        uint32_t height;//图像高度/row
        uint32_t width;//图像宽度/col
        uint32_t step;//行步进
        uint8_t is_bigendian;//字节序标志
    };

    //状态码
    enum class FrameStatus
    {
        SUCCESS,
        INVALID_IMAGE,
        NO_CAMERA_INFO,
        INVALID_CALIBRATION,
        NO_MARKER,
        TOO_FEW_CORNERS,
        INVALID_CORNER_DATA,
        PNP_FAILED,
        HIGH_REPROJECTION_ERROR,
        INPUT_TIMEOUT
    };

    // 单帧结果：失败时保留已检测的角点，只有通过全部检查才填入位姿。
    struct FrameResult{
        FrameStatus status = FrameStatus::INVALID_IMAGE;
        Detection detection;
        std::optional<double> rmse_px;
        cv::Mat rvec;
        cv::Mat tvec;
    };

    struct DebugState {
        //cv::Vec3d center;
        std::optional<cv::Vec3d> center;//GPT建议改进使用新的API-std::optional：因为中心不一定被解算出来。
        double pose_age_sec = -1.0;
    };

}
