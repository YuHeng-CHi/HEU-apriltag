#include"algorithm.hpp"
#include"data_type.hpp"
#include<exception>
namespace Algorithm{
    //Board
     Data_Type::Detection Board::detect_charuco (const cv::Mat& image) const {
        Data_Type::Detection dete;
        //遍历ArUco marker的角点，获取角点的id
        cv::aruco::detectMarkers(image,dictionary_,dete.ArUco_Marker_Pixels,dete.ArUco_Marker_Ids,params_);
        //判断是否检测到目标,推导出ChArUco的内角点
        if(!dete.ArUco_Marker_Ids.empty()){
            cv::aruco::interpolateCornersCharuco(
                dete.ArUco_Marker_Pixels,
                dete.ArUco_Marker_Ids,
                image,
                board_,dete.ChArUco_Pixels,
                dete.ChArUco_Ids);
        }
        return dete;
     };

     std::vector<cv::Point3f> Board::three_dim_coordinate_corner() const{
        return board_ -> chessboardCorners;
     }
    //Board end


}//namespace