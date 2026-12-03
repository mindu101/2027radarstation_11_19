#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Print the latched /radar/extrinsics transform as one JSON line.

Runs inside the et3 container. start.sh calls it after the LiDAR pipeline is
ready, then the host-side scripts/station_config.py updates the GICP initial
guess and the camera profile automatically.
"""
import argparse
import json
import sys

import rospy
from geometry_msgs.msg import TransformStamped


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/radar/extrinsics')
    parser.add_argument('--timeout', type=float, default=8.0)
    args = parser.parse_args()
    rospy.init_node('et3_station_pose', anonymous=True, disable_signals=True)
    try:
        message = rospy.wait_for_message(args.topic, TransformStamped, timeout=args.timeout)
    except rospy.ROSException:
        print('timeout waiting for %s' % args.topic, file=sys.stderr)
        return 1
    translation = message.transform.translation
    rotation = message.transform.rotation
    print(json.dumps({
        'frame_id': message.header.frame_id,
        'child_frame_id': message.child_frame_id,
        'x': translation.x, 'y': translation.y, 'z': translation.z,
        'qx': rotation.x, 'qy': rotation.y, 'qz': rotation.z, 'qw': rotation.w,
    }), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
