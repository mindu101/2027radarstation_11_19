#!/usr/bin/env python3
"""Offline test only. Read recorded ET3 frames on an isolated ROS master."""
import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ['ROS_IP'] = '127.0.0.1'
with socket.socket() as probe:
    probe.bind(('127.0.0.1', 0))
    PORT = str(probe.getsockname()[1])
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:' + PORT

import rosbag
import rospy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
import camera_dashboard as dashboard


def test(args, work, services):
    os.environ['ROS_HOME'] = str(work / 'ros')
    def start(cmd, name):
        with (work / (name + '.log')).open('w') as log:
            services.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True))

    start(['roscore', '-p', PORT], 'master')
    master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
    for _ in range(100):
        try:
            if master.getPid('/offline_test')[0] == 1:
                break
        except OSError:
            time.sleep(.05)
    else:
        raise RuntimeError('isolated master did not start')
    rospy.init_node('et3_recording_test', disable_signals=True)
    cfg = yaml.safe_load(dashboard.GLOBAL_CONFIG.read_text())
    cfg['localization'].update(mode=args.mode, expected_publisher=rospy.get_name(),
                               input_topic='/offline/raw', background_source='live')
    cfg['dashboard']['minimap']['source'] = 'live_cloud'
    config = work / 'replay.yaml'
    config.write_text(yaml.safe_dump(cfg))
    # Never export replay frames to the operator's live preview.
    dashboard.PREVIEW = work / 'preview.npy'
    dashboard.STATE_FILE = work / 'no_camera'
    dashboard.MINIMAP_SOURCE = 'live_cloud'
    app = dashboard.QtWidgets.QApplication([])
    window = dashboard.DashboardWindow()
    window.timer.stop()
    window.show()
    app.processEvents()
    ready, high, low = [], [], []
    subscriptions = [rospy.Subscriber(topic, kind, callback, queue_size=1)
                     for topic, kind, callback in [
                         ('/radar/background_ready', Bool, lambda m: ready.append(m.data)),
                         ('/radar/foreground/high_cloud', PointCloud2, lambda m: high.append(m.width)),
                         ('/radar/foreground/low_cloud', PointCloud2, lambda m: low.append(m.width))]]
    raw = rospy.Publisher('/offline/raw', PointCloud2, queue_size=2)
    start(['roslaunch', '--port=' + PORT, 'et3_localization', 'radar.launch',
           'config:=' + str(config), 'camera_bridge:=false', 'radio:=false'], 'pipeline')
    for _ in range(200):
        if raw.get_num_connections():
            break
        time.sleep(.05)
    assert raw.get_num_connections(), 'localization did not subscribe'
    rendered = []
    previous = None
    with rosbag.Bag(args.bag) as bag:
        for i, (_, msg, _, header) in enumerate(bag.read_messages(
                topics=['/ws_points_raw'], return_connection_header=True)):
            assert header['callerid'] in ('/scan_frame', b'/scan_frame')
            assert msg.header.frame_id == cfg['lidar_frame']
            assert msg.width * msg.height == 54000
            if previous is not None:
                time.sleep(max(0., .1 - (time.monotonic() - previous)))
            previous = time.monotonic()
            # Only the test clock changes. XYZ, point layout and frame stay untouched.
            msg.header.stamp = rospy.Time.now()
            raw.publish(msg)
            old = window._cloud_rendered
            window._poll()
            app.processEvents()
            if window._cloud_rendered != old and window.minimap.pcd_pixmap:
                rendered.append(window._cloud_rendered)
            if len(rendered) >= 60 and any(ready) and len(high) >= 10 and len(low) >= 2:
                break
            if i >= 199:
                break
    print(f'{args.mode}: {i+1} ET3 frames, {len(rendered)} displayed, '
          f'background={any(ready)}, high={len(high)}, low={len(low)}', flush=True)
    assert len(set(rendered)) >= 20 and any(ready) and high and low
    assert dashboard.PREVIEW.exists()
    assert window.minimap.pcd_bounds and window.minimap.pcd_pixmap
    # The subscription can receive a frame while Qt is painting the previous one.
    # Stop on the last scan before exporting both representations of the same frame.
    deadline = time.monotonic() + 1.
    while window._cloud_stamp != msg.header.stamp.to_sec() and time.monotonic() < deadline:
        time.sleep(.01)
    assert window._cloud_stamp == msg.header.stamp.to_sec(), 'last scan not received'
    window._poll()
    assert window._cloud_rendered == window._cloud_stamp
    if args.pcd:
        points = dashboard.cloud_xyz(window._cloud)
        assert window.minimap.pcd_label == f"{len(points):,} points"
        with open(args.pcd, 'wb') as output:
            output.write(('# ET3 recording, frame_id=map, ' + args.mode + '\n'
                          'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                          f'WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n').encode())
            points.astype('<f4').tofile(output)
        assert np.array_equal(dashboard.read_pcd_xyz(Path(args.pcd)), points)
    if args.preview:
        cloud = window.minimap.pcd_pixmap
        preview = dashboard.QtGui.QPixmap(max(480, cloud.width()), cloud.height() + 68)
        preview.fill(dashboard.QtGui.QColor('#0e141c'))
        painter = dashboard.QtGui.QPainter(preview)
        painter.drawPixmap((preview.width() - cloud.width()) // 2, 34, cloud)
        painter.fillRect(0, 0, preview.width(), 34, dashboard.QtGui.QColor('#142b42'))
        painter.setPen(dashboard.QtGui.QColor('#e9f5ff'))
        painter.setFont(dashboard.QtGui.QFont('DejaVu Sans', 10))
        painter.drawText(14, 22, 'ET3    /    RECORDING    /    ' + args.mode.upper()
                         + '    /    ' + window.minimap.pcd_label)
        x0, x1, y0, y1 = window.minimap.pcd_bounds
        painter.drawText(14, preview.height() - 12,
                         f'XY    /    X {x0:.1f} to {x1:.1f} m    /    Y {y0:.1f} to {y1:.1f} m')
        painter.end()
        assert preview.save(args.preview)
    window._refresh_cloud(time.time() + dashboard.CLOUD_TIMEOUT + .1)
    assert window.minimap.pcd_pixmap is None and window.minimap.pcd_bounds is None
    for _ in range(20):
        msg.header.stamp = rospy.Time.now()
        raw.publish(msg)
        time.sleep(.1)
        window._poll()
        if window.minimap.pcd_pixmap:
            break
    assert window.minimap.pcd_pixmap, 'no recovery after stale frame'
    print('PASS: ET3 recording → localization → dashboard, foreground, stale and recovery')
    window.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('--mode', choices=['fixed', 'gicp'], default='fixed')
    parser.add_argument('--preview')
    parser.add_argument('--pcd')
    services = []
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        try:
            test(parser.parse_args(), work, services)
        except Exception:
            for path in work.glob('*.log'):
                print(path.read_text(errors='replace')[-1800:])
            raise
        finally:
            for process in reversed(services):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
