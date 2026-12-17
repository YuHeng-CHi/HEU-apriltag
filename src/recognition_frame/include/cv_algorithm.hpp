#pragma once
// OpenCV / ChArUco 算法实现
//opencv
#include<opencv2/aruco/charuco.hpp>
#include<opencv2/core/version.hpp>
#include<opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <string>
//data type
#include"data_type.hpp"


namespace CV_Algorithm{
    //对ChArUco标定板操作
    class Board{
    public:
        Board(int squares_x, int squares_y,
              float square_length_m, float marker_length_m,
              const std::string& dictionary_name,
              bool legacy_pattern = true);
        //进行帧的ChArUco内角点检测
        Data_Type::Detection detect_charuco (const cv::Mat& image) const;
        //三维角点 -> solvePnP
        std::vector<cv::Point3f> three_dim_coordinate_corner() const;
        //solvePnP
        bool solvePnP(Data_Type::Detection& dete , cv::Mat& K , cv::Mat& D){
            return cv::aruco::estimatePoseCharucoBoard(
                dete.ChArUco_Pixels,
                dete.ChArUco_Ids,
                this -> board_,
                K,
                D,
                this -> rvec_,
                this -> tvec_);
        };
        //重投影校验，返回 RMSE（像素）
        double reprojectionRMSE(
            const std::vector<cv::Point3f>& objectPoints,  // 与 imagePoints 对应的 3D 物点
            const std::vector<cv::Point2f>& imagePoints,   // 检测到的 2D ChArUco 角点
            const cv::Mat& K,                              // 相机内参
            const cv::Mat& dist,                           // 畸变系数
            const cv::Mat& rvec,                           // 旋转向量
            const cv::Mat& tvec                            // 平移向量
        );


        //只读访问器
        cv::Mat readRvec() { return rvec_; };
        cv::Mat readTvec() { return tvec_; };
    private:
        cv::Mat rvec_;
        cv::Mat tvec_;

        cv::Ptr<cv::aruco::Dictionary> dictionary_;
        cv::Ptr<cv::aruco::CharucoBoard> board_;
        cv::Ptr<cv::aruco::DetectorParameters> params_;
    };


};//namespace end
