#pragma once

#include<vector>

#include<opencv2/aruco/charuco.hpp>
#include<opencv2/core/version.hpp>
#include<opencv2/imgproc.hpp>

namespace Data_Type{
    //检测一帧的数据
    struct Detection{
        std::vector<std::vector<cv::Point2f>> ArUco_Marker_Pixels; //Aruco_maker的四个角点位置
        std::vector<size_t> ArUco_Marker_Ids; //存储marker的id
        std::vector<size_t> ChArUco_Ids;//存储ChArUco角点的id
        std::vector<cv::Point2f> ChArUco_Pixels;//存储ChArUco角点的坐标
    };
}