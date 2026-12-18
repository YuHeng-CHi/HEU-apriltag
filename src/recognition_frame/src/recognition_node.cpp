#include"recognition_node.hpp"
#include "interfaces/msg/board_observation.hpp"
#include"cv_algorithm.hpp"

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


    // 转换图片格式，创建内参和畸变矩阵，调用算法处理
    const cv::Mat img = tranferMsgtoMat(msg);
    cv::Mat K, dist;
    if (info) {
        K = cv::Mat(3, 3, CV_64F, const_cast<double*>(info->k.data()));
        dist = cv::Mat(info->d, false);
    }

    //检测与失败判定，函数内部去运行ArUCo检测，SolvePnP，重投影误差计算等
    const auto frame = board_.evaluateFrame(img, K, dist, min_charuco_corners_, max_reproj_error_px_);

    using Data_Type::FrameStatus;
    if (frame.status == FrameStatus::TOO_FEW_CORNERS) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "ChArUco 内角点不足：%zu / %d",
            frame.detection.ChArUco_Ids.size(), min_charuco_corners_);
    } else if (frame.status == FrameStatus::PNP_FAILED) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "SolvePnP Error");
    } else if (frame.status == FrameStatus::HIGH_REPROJECTION_ERROR) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "重投影误差超限，最大允许 RMSE 为 %.3f px,计算 RMSE 为 %.3f px",
            max_reproj_error_px_, *frame.rmse_px);
    }

    auto pose_msg = std::make_shared<geometry_msgs::msg::PoseStamped>();
    if (frame.status == FrameStatus::SUCCESS){
        makePoseMsg(pose_msg, frame.rvec, frame.tvec);
    }

    // auto board_observation_msg = std::make_shared<interfaces::msg::BoardObservation>();
    // if (frame.status == FrameStatus::SUCCESS || input_stale_){
    //     makeBoardObservationMsg(board_observation_msg, frame);
    // }
    

    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        if (frame.status == FrameStatus::SUCCESS)
        {
            last_pose_ = pose_msg->pose;
            last_pose_stamp_ = pose_msg->header.stamp;
            has_last_pose_ = true;
        }
        //这里需要更新，再构造消息
        auto board_observation_msg = std::make_shared<interfaces::msg::BoardObservation>();
        makeBoardObservationMsg(board_observation_msg, frame);
    }



    if (frame.status == FrameStatus::SUCCESS){
        pub_board_pos_->publish(*pose_msg);
    }

    if (publish_debug_image_ /*&& frame.status == FrameStatus::SUCCESS*/)//文档描述失败帧也发布
    {
        cv::Mat debug_img = board_.drawDebugImage(img, K, dist, frame);
        auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", debug_img).toImageMsg();
        pub_debug_image_->publish(*debug_msg);
    }

    pub_board_observation_->publish(*board_observation_msg);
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

void RecognitionFrameNode::makeBoardObservationMsg(
    const interfaces::msg::BoardObservation::SharedPtr &board_observation_msg,
    const Data_Type::FrameResult &frame_result
    ){  
        board_observation_msg -> header.stamp = msg_meta.stamp;
        board_observation_msg -> header.frame_id = msg_meta.frame_id;

        board_observation_msg->tag_ids = frame_result.detection.ArUco_Marker_Ids;
        board_observation_msg -> pose_valid = (frame_result.status == Data_Type::FrameStatus::SUCCESS);
        board_observation_msg->has_last_pose = has_last_pose_;
        board_observation_msg-> input_stale = input_stale_;

        if (has_last_pose_) {
            board_observation_msg->last_pose = last_pose_;
            board_observation_msg->last_pose_stamp = last_pose_stamp_;
            board_observation_msg->pose_age_sec = (msg_meta.stamp - last_pose_stamp_).seconds();
        }else{
            board_observation_msg->pose_age_sec = -1.0;
        }
    }

void RecognitionFrameNode::makePoseMsg(const geometry_msgs::msg::PoseStamped::SharedPtr &pose_msg, const cv::Mat &rvec, const cv::Mat &tvec){
    
    pose_msg -> header.stamp = msg_meta.stamp;
    pose_msg -> header.frame_id = msg_meta.frame_id;

    const auto center = board_.getCenterPoints(rvec, tvec);
    pose_msg->pose.position.x = center.x;
    pose_msg->pose.position.y = center.y;
    pose_msg->pose.position.z = center.z;

    cv::Quatd q = board_.getQuaternion(rvec);
    pose_msg -> pose.orientation.x = q.x;
    pose_msg -> pose.orientation.y = q.y;
    pose_msg -> pose.orientation.z = q.z;
    pose_msg -> pose.orientation.w = q.w;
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
