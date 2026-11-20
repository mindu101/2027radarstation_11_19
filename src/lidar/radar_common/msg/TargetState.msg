uint32 id
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
# 状态顺序 [x,y,vx,vy]，行主序协方差。
float64[16] covariance
bool predicted
time last_seen
uint8 last_source
