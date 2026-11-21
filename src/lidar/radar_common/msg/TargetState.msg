# 来源：本工程按双频观测和轨迹接口定义的 ROS 1 自定义消息。
uint32 id
# 最近一次有效检测的原始聚类中心（map，米）。
geometry_msgs/Point position
# 雷达实测输出保留此字段以兼容订阅者，零值表示未提供速度。
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
# 雷达实测输出未提供协方差，保留字段全零。
float64[16] covariance
bool predicted
# 这次观测的最新支持点时间，重复发布时保持原值。
time last_seen
uint8 last_source
