# 来源：T-DT_Radar/src/interface/radio_interface/msg/Position.msg。
# T-DT 原消息没有 header，融合层直接用收帧时刻；本工程补充 header 以便携带原始观测时间。
# 数组顺序沿用 T-DT 的敌方 6 槽；0x0A01 只提供 1、3、4、7 号，其余槽保持 0。
# 坐标单位为厘米，原点与官方赛场一致，尚未按己方颜色镜像。
std_msgs/Header header
uint16[6] x_cm
uint16[6] y_cm
