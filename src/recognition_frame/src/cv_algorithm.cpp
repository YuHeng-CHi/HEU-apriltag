#include"cv_algorithm.hpp"
#include"data_type.hpp"
#include<exception>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace CV_Algorithm{
    namespace{
        cv::Ptr<cv::aruco::Dictionary> getDictionaryByName(const std::string& dictionary_name){
            static const std::unordered_map<std::string, cv::aruco::PREDEFINED_DICTIONARY_NAME> dictionaries = {
                {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
                {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
                {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
                {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
                {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
                {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
                {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
                {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
                {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
                {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
                {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
                {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
                {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
                {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
                {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
                {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
                {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
                {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
                {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
                {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
                {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11}
            };

            const auto it = dictionaries.find(dictionary_name);
            if (it == dictionaries.end()) {
                throw std::invalid_argument("不支持的 ArUco 字典: " + dictionary_name);
            }
            return cv::aruco::getPredefinedDictionary(it->second);
        }
    }

    Board::Board(
        int squares_x, int squares_y,
        float square_length_m, float marker_length_m,
        const std::string& dictionary_name,
        bool legacy_pattern)
        : dictionary_(getDictionaryByName(dictionary_name)),
          board_(cv::aruco::CharucoBoard::create(
              squares_x, squares_y, square_length_m, marker_length_m, dictionary_)),
          params_(cv::aruco::DetectorParameters::create()){
        params_ -> minMarkerDistanceRate = 0.035;
#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
        board_ -> setLegacyPattern(legacy_pattern);
#else
        (void)legacy_pattern;
#endif
    }

    //Board
    Data_Type::Detection Board::detect_charuco (const cv::Mat& image) const {
        Data_Type::Detection dete;
        //遍历ArUco marker的角点，获取角点的id
        cv::aruco::detectMarkers(image, dictionary_, dete.ArUco_Marker_Pixels, dete.ArUco_Marker_Ids, params_);
        //判断是否检测到目标,推导出ChArUco的内角点
        if (!dete.ArUco_Marker_Ids.empty()) {
            cv::aruco::interpolateCornersCharuco(
                dete.ArUco_Marker_Pixels,
                dete.ArUco_Marker_Ids,
                image,
                board_,
                dete.ChArUco_Pixels,
                dete.ChArUco_Ids);
        }
        return dete;
    };

    std::vector<cv::Point3f> Board::three_dim_coordinate_corner() const{
        return board_ -> chessboardCorners;
    }

    double Board::reprojectionRMSE(
        const std::vector<cv::Point3f>& objectPoints,  //3D物象
        const std::vector<cv::Point2f>& imagePoints,   //2D角点
        const cv::Mat& K,                              //相机内参
        const cv::Mat& dist,                           //畸变系数
        const cv::Mat& rvec,                           //旋转向量
        const cv::Mat& tvec                            //平移向量
    ){
        //存储投影坐标
        std::vector<cv::Point2f> projected;
        cv::projectPoints(objectPoints, rvec, tvec, K, dist, projected);

        const cv::Mat projectedMat(projected);
        const cv::Mat observedMat(imagePoints);

        const double sumSq = cv::norm(projectedMat, observedMat, cv::NORM_L2SQR);
        // RMSE = sqrt( sum((dx²+dy²)) / N )
        return std::sqrt(sumSq / static_cast<double>(projected.size()));
    };


}//namespace
