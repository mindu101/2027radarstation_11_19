#!/usr/bin/env python3
# 来源：本工程生成静态背景和移动点簇，供 RViz 展示双频链路。
"""仅在测试 master 发布合成场景，供 RViz 人工检查；不向真实驱动话题发数据。"""
import math
import time
import argparse
import rospy
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2

parser=argparse.ArgumentParser()
parser.add_argument('--duration',type=float,default=30.)
args=parser.parse_args()
rospy.init_node('et3_visual_demo',anonymous=True)
pub=rospy.Publisher('/qa/raw',PointCloud2,queue_size=2)
while not rospy.is_shutdown() and pub.get_num_connections()==0:time.sleep(.05)
wall=[(6.,j*.15,k*.15) for j in range(-12,13) for k in range(15)]
start=time.monotonic()
rate=rospy.Rate(10)
i=0
while not rospy.is_shutdown() and time.monotonic()-start<args.duration:
    t=time.monotonic()-start
    points=list(wall)
    if t>1.:
        x=1.4+.5*math.sin(t*.7)
        points += [(x+a*.12,-.5+b*.12,.08+c*.12) for a in range(4) for b in range(4) for c in range(4)]
        # 远处每帧只有 3 点，累积后可见，但单帧点数不够产生观测框。
        offset=(i%3)*.12
        points += [(4.+offset,.6,.08),(4.+offset,.85,.08),(4.+offset,.72,.4)]
    pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=rospy.Time.now(),frame_id='ws_scan'),points))
    i+=1;rate.sleep()
