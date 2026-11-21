# 来源：T-DT_Radar/src/interface/vision_interface/msg/MatchInfo.msg 的关键字段子集。
# 裁判系统只用于确定己方颜色和比赛时间；本工程不搬运 T-DT 的全部 16 字节血量表。
int8 self_color        # 0 蓝方，2 红方，-1 未知（沿用 T-DT 约定）
int16 match_time       # 比赛剩余秒数；未开始为负倒计时，-100 结束，-200 未连接
