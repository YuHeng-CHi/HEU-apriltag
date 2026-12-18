#include"cv_algorithm.hpp"
#include"data_type.hpp"
#include<exception>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace CV_Algorithm{
    namespace{
        //GPT补充设计的检验词典功能，学到了！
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
        int squares_x_, int squares_y_,
        float square_length_m, float marker_length_m,
        const std::string& dictionary_name,
        bool legacy_pattern)
        : dictionary_(getDictionaryByName(dictionary_name)),
          board_(cv::aruco::CharucoBoard::create(squares_x_, squares_y_, square_length_m, marker_length_m, dictionary_)),
          params_(cv::aruco::DetectorParameters::create()){
        params_ -> minMarkerDistanceRate = 0.035;
    }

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

    Data_Type::FrameResult Board::evaluateFrame(
        const cv::Mat& img, const cv::Mat& K, const cv::Mat& dist,
        int min_corners, double max_rmse
    ) const {
        Data_Type::FrameResult frame;
        if (img.empty())
            return frame;
        // 检测 ArUco 和 ChArUco 角点，并尝试估计位姿
        frame.detection = detect_charuco(img);
        frame.status = estimatePose(frame, K, dist, min_corners, max_rmse);
        return frame;
    }

    cv::Point3f Board::getCenterPoints(
        const cv::Mat& rvec,
        const cv::Mat& tvec
    ) const {
        const auto size = board_->getChessboardSize();
        const float length = board_->getSquareLength();
        auto center = cv::Point3f(size.width * length / 2.0f,size.height * length / 2.0f,0.0f);
        cv::Mat R;
        cv::Rodrigues(rvec, R);

        return cv::Point3f(
            R.at<double>(0, 0) * center.x + R.at<double>(0, 1) * center.y + R.at<double>(0, 2) * center.z + tvec.at<double>(0),
            R.at<double>(1, 0) * center.x + R.at<double>(1, 1) * center.y + R.at<double>(1, 2) * center.z + tvec.at<double>(1),
            R.at<double>(2, 0) * center.x + R.at<double>(2, 1) * center.y + R.at<double>(2, 2) * center.z + tvec.at<double>(2)
        );
    }

    cv::Quatd Board::getQuaternion(const cv::Mat &rvec) const{
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        cv::Quatd q = cv::Quatd::createFromRotMat(R).normalize();
        return q;
    }

    cv::Mat Board::drawDebugImage(
        const cv::Mat& img,
        const cv::Mat& K,
        const cv::Mat& dist,
        const Data_Type::FrameResult& frame,
        const Data_Type::DebugState& state
    ) const {
            //创建img的副本用于绘制
            cv::Mat debugImg = img.clone();
            const auto& dete = frame.detection;

            //绘制检测到的ArUco marker
            if (!dete.ArUco_Marker_Ids.empty()) {
                cv::aruco::drawDetectedMarkers(debugImg, dete.ArUco_Marker_Pixels, dete.ArUco_Marker_Ids);
            }
            
            //绘制检测到的ChArUco内角点
            if (!dete.ChArUco_Ids.empty()) {
                cv::aruco::drawDetectedCornersCharuco(debugImg, dete.ChArUco_Pixels, dete.ChArUco_Ids);
            }

            //失败检测
            if(frame.status != Data_Type::FrameStatus::SUCCESS) {
                return debugImg;//如果失败，直接返回绘制的图像,项目要求
            }

            // 找到板子中心
            cv::Point3f center = getCenterPoints(frame.rvec, frame.tvec);
            const cv::Vec3d centerVec(center.x, center.y, center.z);

            //绘制坐标轴
            if (frame.status == Data_Type::FrameStatus::SUCCESS) {
                cv::aruco::drawAxis(debugImg, K, dist, frame.rvec, centerVec, 0.23f);//测试坐标轴实际23合适
            }

            //绘制显示状态
            std::string str;
            cv::Scalar color;

            if(frame.status == Data_Type::FrameStatus::SUCCESS && state.center){
                str = "Tracking";
                color = cv::Scalar(0,255,0);

                cv::drawFrameAxes(debugImg, K , dist , frame.rvec,*state.center,0.23f);
            }else if (state.center) {
                str= cv::format("STALE: %.2f s", state.pose_age_sec);
                color = cv::Scalar(0, 255, 255);
            }else{
                str = "cannot find pose";
                color = cv::Scalar(0,0,255);
            }
            //绘制文字
            const auto text = cv::format("x: %.4f m, y: %.4f m, z: %.4f m", center.x, center.y, center.z);
            cv::putText(debugImg, str, {20, 40},cv::FONT_HERSHEY_SIMPLEX,1.0, color, 2, cv::LINE_AA);
            cv::putText(debugImg, text, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, 2);
            

        return debugImg;
    }

    Data_Type::FrameStatus Board::estimatePose(
        Data_Type::FrameResult &frame, const cv::Mat &K, const cv::Mat &dist,
        int min_corners, double max_rmse) const
    {
        using Data_Type::FrameStatus;
        const auto& dete = frame.detection;
        if (dete.ArUco_Marker_Ids.empty())
            return FrameStatus::NO_MARKER;

        if (K.empty())
            return FrameStatus::NO_CAMERA_INFO;

        if (K.rows != 3 || K.cols != 3 || (!dist.empty()) && !cv::checkRange(dist))
            return FrameStatus::INVALID_CALIBRATION;

        if (dete.ChArUco_Ids.size() != dete.ChArUco_Pixels.size())
            return FrameStatus::INVALID_CORNER_DATA;

        if (dete.ChArUco_Ids.size() < 4 ||
            dete.ChArUco_Ids.size() < static_cast<size_t>(min_corners))
            return FrameStatus::TOO_FEW_CORNERS;

        //帧角点ID排列三维点,保证与像素点一一对应。
        const auto& corners = board_-> chessboardCorners;//获取棋盘格角点的三维坐标
        std::vector<cv::Point3f> objectPoints;

        objectPoints.reserve(dete.ChArUco_Ids.size());
        for (const int id : dete.ChArUco_Ids) {
            if (id < 0)
                return FrameStatus::INVALID_CORNER_DATA;
            objectPoints.push_back(corners[id]);
        }

        //SolvePnP求解位姿，返回旋转向量和平移向量
        cv::Mat rvec, tvec;
        if (!cv::aruco::estimatePoseCharucoBoard(
                dete.ChArUco_Pixels, dete.ChArUco_Ids, board_, K, dist, rvec, tvec))
            return FrameStatus::PNP_FAILED;

        if (!cv::checkRange(tvec) || !cv::checkRange(rvec))//检查旋转向量和平移向量是否有效，这个api是opencv提供的，检查矩阵中的元素是否在有效范围内
            return FrameStatus::PNP_FAILED;
        
        //计算重投影误差，返回 RMSE（像素）
        const double rmse = reprojectionRMSE(
            objectPoints, dete.ChArUco_Pixels, K, dist, rvec, tvec);
        frame.rmse_px = rmse;
        if (!std::isfinite(rmse) || rmse > max_rmse)
            return FrameStatus::HIGH_REPROJECTION_ERROR;

        frame.rvec = rvec;
        frame.tvec = tvec;
        return FrameStatus::SUCCESS;
    }

}//namespace
