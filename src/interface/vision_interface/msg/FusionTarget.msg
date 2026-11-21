# 来源：T-DT_Radar/src/fusion/kalman_filter/src/kalman_filter.cpp 的 detect_msg 输出。
# T-DT 在 DetectResult 中直接下发 12 个槽的坐标；本工程补充融合来源、速度和观测龄，
# 让本机 RViz 与裁判小地图能区分“无线电 / 相机+激光雷达 / 仅相机”。
std_msgs/Header header
int8 target_id                 # 0~5 蓝方，6~11 红方，沿用 T-DT 的槽位约定
float32 x_m                    # map 坐标系下的 X，单位米
float32 y_m                    # map 坐标系下的 Y，单位米
float32 velocity_x_mps         # 卡尔曼状态速度，单位米/秒
float32 velocity_y_mps
float32 observation_age_seconds # 当前时刻减去最近一次有效观测时间，单位秒
uint8 source                   # 见下方常量
bool valid
uint8 SOURCE_NONE=0
uint8 SOURCE_RADIO=1
uint8 SOURCE_CAMERA_LIDAR=2
uint8 SOURCE_CAMERA=3
uint8 SOURCE_LIDAR=4
