# header.stamp: current image stamp; on input timeout use current ROS time.
# header.stamp：当前图像时间戳；输入超时时填入当前 ROS 时间。
# header.frame_id: camera_frame
# header.frame_id：固定为 camera_frame（相机光学坐标系）
std_msgs/Header header
# IDs detected in the current image; empty on timeout.
# 当前图像中检测到的 tag ID；输入超时时为空数组。
int32[] tag_ids
# True only if this image produced a valid pose. False on missing input.
# 只有本帧图像成功解算出有效位姿时才为 true；输入缺失/解算失败时为 false。
bool pose_valid
# Whether a successful pose has ever been obtained.
# 之前是否成功得到过至少一次有效位姿。
bool has_last_pose
# True when no new image arrived within the configured input timeout.
# 在配置的输入超时时间内没有收到新图像时为 true。
bool input_stale
# Last successful pose and ORIGINAL image timestamp; never refresh when stale.
# 最近一次成功解算的位姿，时间戳是原始图像时间；进入 STALE 后不要把它刷新成当前时间。
geometry_msgs/Pose last_pose
builtin_interfaces/Time last_pose_stamp
# Seconds since last_pose_stamp in the ROS time domain; -1 before first pose.
# 距 last_pose_stamp 的秒数（ROS 时间域）；还没有成功位姿时为 -1。
float64 pose_age_sec
