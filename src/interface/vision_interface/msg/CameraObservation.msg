# 来源：T-DT_Radar/src/interface/vision_interface/msg/DetectResult.msg。
# 原消息用 blue_x/blue_y/red_x/red_y 数组表达 12 个目标槽；本工程改成逐目标观测，
# 并补充类别、置信度和位置是否有效，便于融合层按来源统计漏检帧数。
std_msgs/Header header
int8 side               # 0 蓝方，2 红方，-1 未知（沿用 T-DT 的 self_color 约定）
uint8 robot_id          # 0 表示类别未映射到具体机器人；否则为 1~7 的机器人编号
int16 class_id          # 装甲板模型原始类别编号；-1 表示尚未识别出装甲板
float32 x_m             # map 坐标系下的 X，单位米
float32 y_m             # map 坐标系下的 Y，单位米
float32 confidence      # 车辆检测置信度
float32 class_confidence
bool position_valid     # false 表示缺少外参，x_m/y_m 无效
