# 来源：本工程按双频观测和轨迹接口定义的 ROS 1 自定义消息。
# cloud.header.stamp 是窗口终点（最新原始帧），不是发布时间。
sensor_msgs/PointCloud2 cloud
time window_start
uint32 frame_count
# 与 cloud 点顺序一一对应的原始采集时间；空数组表示全部为 header.stamp。
time[] point_stamps
