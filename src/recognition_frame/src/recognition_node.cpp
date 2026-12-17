#include"recognition_node.hpp"
#include "interfaces/msg/board_observation.hpp"
#include"cv_algorithm.hpp"
#include <algorithm>
#include <cmath>

void RecognitionFrameNode::onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg){
    if (msg->k[0] == 0.0) return;  // 无效内参直接丢弃
    std::lock_guard<std::mutex> lock(info_mutex_);
    latest_info_ = msg;
}

void RecognitionFrameNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg){
    //互斥锁定,并且记录最新收到图片的时间戳,局部作用域不能删,会死锁
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        last_image_time_ = now();
    }
    //互斥锁定，更新Camera_Info
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    {
        std::lock_guard<std::mutex> info_lock(info_mutex_);
        info = latest_info_;
    }
    if (!info) { /* 本帧无效，更新状态并发布 */ return; }


    // cv_bridge -> 检测 -> PnP -> 重投影 -> 生成 BoardObservation / Pose / debug
    cv::Mat img;
    //cv_bridge
    img = this -> tranferMsgtoMat(msg);
    if (img.empty()) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge 转换失败，本帧跳过");
        return;
    }

    //检测标定点,把检测的值放在dete里,获取charucoCorners
    CV_Algorithm::Board board(
        squares_x_,
        squares_y_,
        static_cast<float>(square_length_m_),
        static_cast<float>(marker_length_m_),
        dictionary_,
        legacy_pattern_);
    Data_Type::Detection dete;

    dete = board.detect_charuco(img);
    if (dete.ChArUco_Ids.size() < static_cast<size_t>(min_charuco_corners_) ||
        dete.ChArUco_Ids.size() != dete.ChArUco_Pixels.size()) {
        //TODO 失败判定
        RCLCPP_WARN(
            this->get_logger(),
            "ChArUco内角点个数小于%d,实际识别到%zu个",
            min_charuco_corners_,
            dete.ChArUco_Ids.size());
    };


    //solvePnP
    // msg传过来的参数是double类型需要利用构造函数初始化；浅拷贝直接引用 info 当前消息的内存
    //   cv::Mat dist(info -> d, false);
    //   cv::Mat K(3,3,CV_64F,const_cast<double*>(info->k.data()));

    /*
    实际分析问题：如果变焦相机K，D会实时的变化，
    采用多线程回调组时 latest_info_ 会被替换；
    这里使用锁内复制的局部 info 快照做浅拷贝，因此在本次回调内内存有效。
    若要把 K、dist 保存到回调之外，必须改回深拷贝。
    */
    // 深拷贝版本（需要跨回调保存 K、dist 时使用，目前注释保留）：
    // cv::Mat dist(info -> d, true);
    // cv::Mat K(3, 3, CV_64F);
    // std::copy(info -> k.begin(), info -> k.end(), K.ptr<double>());

    // 浅拷贝：K、dist 直接引用 info 内部内存
    cv::Mat dist(info -> d, false);
    cv::Mat K(3, 3, CV_64F, const_cast<double*>(info -> k.data()));
    if (!board.solvePnP(dete, K, dist)) {
        RCLCPP_ERROR(this->get_logger(), "SolvePnP Error");
        return;
    }

    //重投影RMSE检测
    std::vector<cv::Point3f> charucoCorners;
    charucoCorners = board.three_dim_coordinate_corner();

    std::vector<cv::Point3f> objectPoints;
    objectPoints.reserve(dete.ChArUco_Ids.size());
    for (size_t i = 0; i < dete.ChArUco_Ids.size(); ++i) {
        const int id = dete.ChArUco_Ids[i];
        if (id < 0 || static_cast<size_t>(id) >= charucoCorners.size()) {
            return;  // id 越界，异常数据，判失败
        }
        objectPoints.push_back(charucoCorners[static_cast<size_t>(id)]);
    }

    const double rmse = board.reprojectionRMSE(
        objectPoints,
        dete.ChArUco_Pixels,
        K,
        dist,
        board.readRvec(),
        board.readTvec());
    if (!std::isfinite(rmse) || rmse > max_reproj_error_px_) {
        //TODO
        RCLCPP_WARN(
            this->get_logger(),
            "重投影误差超限，判为无效位姿,最大允许RMSE为%.3fpx,计算RMSE为%.3fpx",
            max_reproj_error_px_,
            rmse);
    }

    //


    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // 更新 last_pose、last_pose_stamp、has_last_pose、input_stale_ 等
        // 组装状态快照
    }
    //   pub_board_pos_ -> publish();
    //   pub_debug_image_ -> publish();
    // 解锁后再 publish，避免持锁做 DDS 发送
}


//看门狗定时器
void RecognitionFrameNode::onTimer(){
    interfaces::msg::BoardObservation obs;
    bool should_publish = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const rclcpp::Duration elapsed_time = now() - last_image_time_;//过去的时间
        input_stale_ = elapsed_time > rclcpp::Duration::from_seconds(input_timeout_sec_);//周期
        if (input_stale_) {
            // 用当前 ROS 时间构造超时状态：
            // pose_valid=false, tag_ids={}, last_pose 不刷新, pose_age_sec=now-last_pose_stamp
            should_publish = true;
        }
    }
    if (should_publish) {
        pub_board_observation_->publish(obs);  // 解锁后发布
    }
}

//将msg消息转化为cv::Mat
cv::Mat RecognitionFrameNode::tranferMsgtoMat(const sensor_msgs::msg::Image::ConstSharedPtr& msg){
    //存储meta
    this -> writeMsgMeta(msg);
    //转换图片格式
    try{
        return cv_bridge::toCvShare(msg, "bgr8") -> image;
    }catch(const cv_bridge::Exception& e){
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception : %s", e.what());
    }
    return cv::Mat();
}


void RecognitionFrameNode::writeMsgMeta(const sensor_msgs::msg::Image::ConstSharedPtr& msg){
    msg_meta.stamp = msg -> header.stamp;
    msg_meta.frame_id = msg -> header.frame_id;
    msg_meta.encoding = msg -> encoding;
    msg_meta.height = msg -> height;
    msg_meta.width = msg -> width;
    msg_meta.step = msg -> step;
    msg_meta.is_bigendian = msg -> is_bigendian;
    return;
}
