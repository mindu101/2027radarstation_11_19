# 来源：T-DT_Radar/src/interface/vision_interface/msg/DetectResult.msg 的数组化形式。
# 一次相机帧内的全部目标观测共用同一个 header.stamp（相机帧接收时间）。
std_msgs/Header header
et3_vision_interface/CameraObservation[] observations
