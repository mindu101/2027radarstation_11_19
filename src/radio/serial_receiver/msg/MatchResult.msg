# 来源：radar_station_2027/messenger.cpp 对比赛结算帧的解释；0 也可能表示比赛意外结束。
uint8 DRAW_OR_INTERRUPTED=0
uint8 RED_WINS=1
uint8 BLUE_WINS=2
std_msgs/Header header
uint8 winner
