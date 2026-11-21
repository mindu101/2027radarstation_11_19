# 来源：T-DT_Radar/src/fusion/kalman_filter/src/kalman_filter.cpp publish_timer_callback()。
# 12 槽融合结果一次发布；header.stamp 为本次发布时刻，观测时间在 observation_age_seconds 中。
std_msgs/Header header
et3_vision_interface/FusionTarget[] targets
