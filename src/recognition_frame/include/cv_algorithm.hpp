#pragma once
// OpenCV / ChArUco 算法实现

#include <string>
//opencv
#include<opencv2/aruco/charuco.hpp>
#include<opencv2/core/version.hpp>
#include<opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/quaternion.hpp>

//data type
#include"data_type.hpp"


namespace CV_Algorithm{
    //对ChArUco标定板操作
    class Board{
    public:
        Board(int squares_x_, int squares_y_,
              float square_length_m, float marker_length_m,
              const std::string& dictionary_name,
              bool legacy_pattern = true);
        Data_Type::FrameResult evaluateFrame(
            const cv::Mat& img, const cv::Mat& K, const cv::Mat& dist,
            int min_corners, double max_rmse) const;
        // 中心坐标位姿转换
        cv::Point3f getCenterPoints(
            const cv::Mat& rvec, 
            const cv::Mat& tvec
        ) const;
        //四元数计算
        cv::Quatd getQuaternion(const cv::Mat &rvec) const;
        //调试图绘制
        cv::Mat drawDebugImage(
            const cv::Mat& img, 
            const cv::Mat& K, 
            const cv::Mat& dist,
            const Data_Type::FrameResult& frame,
            const Data_Type::DebugState& state
        ) const;

    private:
        Data_Type::Detection detect_charuco (const cv::Mat& image) const;
        Data_Type::FrameStatus estimatePose(
            Data_Type::FrameResult& frame, const cv::Mat& K, const cv::Mat& dist,
            int min_corners, double max_rmse) const;

        //重投影校验，返回 RMSE（像素）
        static double reprojectionRMSE(
            const std::vector<cv::Point3f>& objectPoints,  // 与 imagePoints 对应的 3D 物点
            const std::vector<cv::Point2f>& imagePoints,   // 检测到的 2D ChArUco 角点
            const cv::Mat& K,                              // 相机内参
            const cv::Mat& dist,                           // 畸变系数
            const cv::Mat& rvec,                           // 旋转向量
            const cv::Mat& tvec                            // 平移向量
        );

    
        cv::Ptr<cv::aruco::Dictionary> dictionary_;
        cv::Ptr<cv::aruco::CharucoBoard> board_;
        cv::Ptr<cv::aruco::DetectorParameters> params_;
    };


};//namespace end
