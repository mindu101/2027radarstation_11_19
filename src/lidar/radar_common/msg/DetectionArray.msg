# 来源：本工程按双频观测和轨迹接口定义的 ROS 1 自定义消息。
uint8 HIGH=0
uint8 LOW=1
std_msgs/Header header
time window_start
uint32 frame_count
uint8 source
Detection[] detections
