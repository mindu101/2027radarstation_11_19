#!/usr/bin/python3
"""Stream XYZ frames from a ROS 2 SQLite bag to tests/lidar_background.cpp."""
import argparse
from pathlib import Path
import sqlite3
import struct
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, PointField


def xyz(message):
    fields = {field.name: field for field in message.fields}
    axes = [fields[name] for name in 'xyz']
    if not all(f.datatype == PointField.FLOAT32 and f.count == 1 for f in axes):
        raise ValueError('expected FLOAT32 coordinates')
    dtype = np.dtype(dict(names=list('xyz'), offsets=[f.offset for f in axes],
                          formats=['>f4' if message.is_bigendian else '<f4'] * 3,
                          itemsize=message.point_step))
    cloud = np.ndarray((message.height, message.width), dtype, message.data,
                       strides=(message.row_step, message.point_step))
    points = np.stack([cloud[name] for name in 'xyz'], axis=-1).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1) & (np.linalg.norm(points, axis=1) >= .1)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--frames', type=int, default=145)
    args = parser.parse_args()
    with sqlite3.connect(args.bag.resolve().as_uri() + '?mode=ro', uri=True) as db:
        rows = db.execute("""SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id
                             WHERE t.name='/livox/lidar' AND t.type='sensor_msgs/msg/PointCloud2'
                             ORDER BY m.timestamp LIMIT ?""", (args.frames,))
        for (data,) in rows:
            points = xyz(deserialize_message(data, PointCloud2))
            sys.stdout.buffer.write(struct.pack('<I', len(points)))
            sys.stdout.buffer.write(points.astype('<f4', copy=False).tobytes())


if __name__ == '__main__':
    main()
