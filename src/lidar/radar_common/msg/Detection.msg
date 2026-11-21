# 来源：本工程按双频观测和轨迹接口定义的 ROS 1 自定义消息。
geometry_msgs/Point position
geometry_msgs/Vector3 size
uint32 point_count
# 此簇最新实际支持点的时间，防止重叠窗口重复确认同一帧噪声。
time latest_stamp
