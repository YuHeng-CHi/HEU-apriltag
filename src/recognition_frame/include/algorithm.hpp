#pragma once
//opencv
#include<opencv2/aruco/charuco.hpp>
#include<opencv2/core/version.hpp>
#include<opencv2/imgproc.hpp>
//data type
#include"data_type.hpp"


namespace Algorithm{
    //对ChArUco标定板操作
    class Board{
    public: 
        Board(){params_ -> minMarkerDistanceRate = 0.035;};//经视频测试，默认的0.05会不准，所以下调，经测试可以过但非最佳参数，最佳参数待测试
        
        //进行帧的ChArUco内角点检测
        Data_Type::Detection detect_charuco (const cv::Mat& image) const;

        //三维极坐标
        std::vector<cv::Point3f> three_dim_coordinate_corner() const;        
    private:
        const cv::Ptr<cv::aruco::Dictionary> dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);//字典编码表
        const cv::Ptr<cv::aruco::CharucoBoard> board_ = cv::aruco::CharucoBoard::create(6,6,0.15f,0.12f,dictionary_);//标定板参数
        const cv::Ptr<cv::aruco::DetectorParameters> params_ = cv::aruco::DetectorParameters::create();//maker检测参数
    };

};//namespace end