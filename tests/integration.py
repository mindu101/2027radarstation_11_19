#!/usr/bin/env python3
# 来源：本工程在独立 Noetic Master 上用合成点云、检测帧及伪串口验证节点。
"""容器内 ROS 集成测试。独立 master 11339，不连接实机驱动，不改正式 YAML。"""
import json
import math
import os
import signal
import select
import struct
import tempfile
import subprocess
import time
import socket
from pathlib import Path
import yaml
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT / '.logs' / 'tests'
LOGS.mkdir(parents=True, exist_ok=True)
PORT = int(os.environ.get('ET3_TEST_PORT', '11339'))
probe = socket.socket()
try:
    probe.bind(('127.0.0.1', PORT))
finally:
    probe.close()
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % PORT
os.environ['ROS_IP'] = '127.0.0.1'
processes = []
logs = []

def start(args, name):
    log = open(LOGS / (name + '.log'), 'w')
    logs.append(log)
    p = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(p)
    return p

def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()

def wait(predicate, seconds=5, what='condition'):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('Timed out: ' + what)

def check(ok, what):
    if not ok:
        raise AssertionError(what)
    print('PASS:', what, flush=True)

try:
    master = start(['roscore', '-p', str(PORT)], 'master')
    import xmlrpc.client
    def ready():
        try:
            return xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/et3_test')[0] == 1
        except Exception:
            return False
    wait(ready, what='test ROS master')
    import rospy
    from std_msgs.msg import Header, Bool
    from diagnostic_msgs.msg import DiagnosticArray
    from et3_radio_interface.msg import Position
    from et3_serial_receiver import referee_protocol as referee_proto
    from et3_serial_receiver.msg import (ArmorFortify, MatchResult, MatchStatus,
                                         RadioPassword, RadioState, RefereeState,
                                         RobotInteraction)
    from et3_vision_interface.msg import (CameraObservation, CameraObservationArray,
                                          FusionTarget, FusionTargetArray, MatchInfo)
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2 as pc
    from visualization_msgs.msg import MarkerArray
    from et3_radar_msgs.msg import (CloudWindow, Detection, DetectionArray, TargetState,
                                    TargetStateArray)
    rospy.init_node('et3_integration', anonymous=True, disable_signals=True)
    base = yaml.safe_load((ROOT / 'src/lidar/localization/config/et3.yaml').read_text())
    received = {}
    subscribers = []
    def watch(topic, cls):
        values = []
        received[topic] = values
        subscribers.append(rospy.Subscriber(topic, cls, lambda m: values.append(m), queue_size=200))
        return values

    cfg = yaml.safe_load(yaml.safe_dump(base))
    # 本测试用固定外参验证角度最远点背景，显式覆盖全局配置的 mode。
    # 独立 Master 上仅接受本测试节点发布的合成点云。
    cfg['localization'].update(mode='fixed', background_source='live',
                               background_duration=.3, background_min_frames=3,
                               translation=[1., 2., 0.], rotation_rpy_deg=[0., 0., 90.],
                               input_topic='/qa/raw', expected_publisher=rospy.get_name(), background_voxel_size=0.)
    cfg['foreground_Kdtree'].update(far_distance_threshold=3., accumulated_hz=1.,
                                   accumulation_window_sec=1.2, voxel_size=0., accumulated_voxel_size=0.)
    # 合成目标只有约 0.2m 高，近处目标的采样点间隔为 0.12m。
    # 用测试专用的尺寸和聚类门限，避免现场调参改变测试目标的可检测性。
    cfg['cluster'].update(
        high_tolerance=0.25,
        low_tolerance=0.35,
        high_min_points=6,
        low_min_points=6,
        min_size=[0.10, 0.08, 0.08],
        max_size=[2.0, 1.5, 1.8],
    )
    config = LOGS / 'pipeline.yaml'
    config.write_text(yaml.safe_dump(cfg))
    topics = {k: watch('/radar/' + k, cls) for k, cls in [
        ('cloud_map', PointCloud2), ('background', PointCloud2), ('background_ready', Bool),
        ('extrinsics', TransformStamped), ('foreground/high', CloudWindow), ('foreground/low', CloudWindow),
        ('detections/high', DetectionArray), ('detections/low', DetectionArray),
        ('tracks', TargetStateArray), ('markers/high', MarkerArray), ('markers/low', MarkerArray), ('markers/tracks', MarkerArray)]}
    pipeline = start(['roslaunch', '--port='+str(PORT), 'et3_localization', 'radar.launch', 'config:='+str(config), 'radio:=false', 'camera_bridge:=false'], 'pipeline')
    raw = rospy.Publisher('/qa/raw', PointCloud2, queue_size=2)
    wait(lambda: raw.get_num_connections() > 0, what='pipeline input subscriber')
    seq = 0
    def cloud(points):
        global seq
        seq += 1
        h = Header(seq=seq, stamp=rospy.Time.now(), frame_id='ws_scan')
        raw.publish(pc.create_cloud_xyz32(h, points))
        return h.stamp
    # 同一角度的 5m 遮挡和 6m 墙壁：最终背景只能保留更远的 6m 点。
    for i in range(8):
        cloud([(5. if i == 0 else 6., 0., 0.)])
        time.sleep(.1)
    wait(lambda: any(m.data for m in topics['background_ready']), what='background ready')
    check(len(topics['background']) == 1, 'background published once and frozen')
    xyz = list(pc.read_points(topics['background'][-1], field_names=('x','y','z')))
    check(len(xyz)==1 and np.allclose(xyz[0], [1.,8.,0.], atol=1e-5), 'angular farthest background + nonzero translation/rotation')
    stamp = cloud([(0., 0., 0.), (float('nan'), 1., 0.), (.05, 0., 0.), (6., 0., 0.)])
    wait(lambda: any(m.header.stamp == stamp for m in topics['cloud_map']), what='live scan')
    scan = next(m for m in topics['cloud_map'] if m.header.stamp == stamp)
    check(scan.width == 1 and np.allclose(list(pc.read_points(scan))[0][:3], [1., 8., 0.]),
          'no-return and blind-zone points removed before transformation')
    tf = topics['extrinsics'][-1]
    check(tf.header.frame_id=='map' and tf.child_frame_id=='ws_scan', 'TF direction map <- ws_scan')
    stamp = cloud([(6.,0.,0.), (.05,0.,0.), (1.,0.,.2), (4.,0.,.2)])
    wait(lambda: any(m.cloud.header.stamp==stamp for m in topics['foreground/high']), what='foreground frame')
    high = next(m for m in topics['foreground/high'] if m.cloud.header.stamp==stamp)
    pts = list(pc.read_points(high.cloud, field_names=('x','y','z')))
    check(len(pts)==2 and np.allclose(sorted(pts,key=lambda x:x[1]), [[1,3,.2],[1,6,.2]],atol=1e-5),
          '0.1m is sensor-origin radius; background removed; high covers near and far')
    for _ in range(13):
        cloud([(6.,0.,0.),(1.,0.,.2),(4.,0.,.2)])
        time.sleep(.1)
    wait(lambda: len(topics['foreground/low'])>=2, what='low windows')
    low = topics['foreground/low'][-1]
    pts = list(pc.read_points(low.cloud,field_names=('x','y','z')))
    check(pts and all(abs(p[1]-6)<1e-4 for p in pts), 'only far foreground is accumulated')
    check(low.frame_count>=10 and len(low.point_stamps)==len(pts), 'sliding window retains frames across publication with point provenance')
    # 每帧仅 3 个远点，低于聚类最小点数；跨帧变化形成有尺寸的稀疏机器人簇。
    sparse_start = rospy.Time.now()
    for i in range(40):
        offset = (i % 3) * .09
        points = [(4.+offset, -.1, .1),(4.+offset,.1,.1),(4.+offset,0.,.3)]
        cloud([(6.,0.,0.)]+points)
        time.sleep(.1)
    wait(lambda: any(m.targets for m in topics['tracks']), what='far sparse track confirmation')
    high_after=[m for m in topics['detections/high'] if m.header.stamp>=sparse_start]
    check(high_after and not any(m.detections for m in high_after), 'sparse target is missed by single-frame high route')
    check(any(m.detections for m in topics['detections/low']), 'accumulated sparse far points form a robot observation')
    target=next(m.targets[0] for m in reversed(topics['tracks']) if m.targets)
    check(target.last_source==1, 'end-to-end 1Hz far track confirms despite intervening 10Hz misses')
    check(len(topics['background'])==1, 'moving foreground never updates the frozen background')
    for route,color in [('high',(0.,.85,1.)),('low',(1.,.45,.05))]:
        # 高频当前没有有效目标，稍后独立注入密集近目标以检查其框。
        if route=='high':
            points=[(1.+i*.12,j*.12,.1+k*.12) for i in range(3) for j in range(3) for k in range(3)]
            for _ in range(5):cloud([(6.,0.,0.)]+points);time.sleep(.1)
        boxes=[m for a in topics['markers/'+route] for m in a.markers if m.action==0]
        check(bool(boxes) and np.allclose([boxes[-1].color.r,boxes[-1].color.g,boxes[-1].color.b],color), route+' observation Marker color')
    track_markers = [marker for message in topics['markers/tracks'] for marker in message.markers]
    check(any(marker.ns == 'tracks' for marker in track_markers), 'measured track boxes in map')
    check(all(marker.ns != 'velocity' for marker in track_markers), 'no predicted velocity arrows')
    # 空输入应清空窗口，不保留旧云；同时确认低频输出的时间戳随真实帧推进。
    for _ in range(24):cloud([(6.,0.,0.)]);time.sleep(.1)
    check(topics['foreground/low'][-1].cloud.width==0, 'sliding window evicts old points on empty foreground frames')
    stop(pipeline)
    raw.unregister()

    # 10Hz 输入配置 3Hz：应保留发布相位，不能量化为恒定每 4 帧一次（2.5Hz）。
    rospy.set_param('/qa_rate', {'map_frame':'map','foreground_Kdtree':{'accumulated_hz':3.,'accumulation_window_sec':.6,
                           'voxel_size':0.,'accumulated_voxel_size':0.,'far_distance_threshold':3.}})
    rate_values=watch('/qa_rate/foreground/low',CloudWindow)
    p=start(['rosrun','et3_foreground','foreground_node','__ns:=/qa_rate','__name:=foreground_Kdtree'],'rate')
    bp=rospy.Publisher('/qa_rate/background',PointCloud2,queue_size=1,latch=True)
    tp=rospy.Publisher('/qa_rate/extrinsics',TransformStamped,queue_size=1,latch=True)
    cp=rospy.Publisher('/qa_rate/cloud_map',PointCloud2,queue_size=40)
    wait(lambda:bp.get_num_connections() and tp.get_num_connections() and cp.get_num_connections(),what='rate subscribers')
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'ws_scan'
    transform.transform.rotation.w = 1.
    tp.publish(transform)
    bp.publish(pc.create_cloud_xyz32(Header(stamp=rospy.Time.from_sec(999),frame_id='map'),[(6,0,0)]))
    time.sleep(.15)
    for i in range(31):
        cp.publish(pc.create_cloud_xyz32(Header(stamp=rospy.Time.from_sec(1000+i*.1),frame_id='map'),[(4,0,.2)]))
        time.sleep(.025)
    wait(lambda:len(rate_values)>=10,what='3Hz phased outputs')
    stamps=[m.cloud.header.stamp.to_sec()-1000 for m in rate_values]
    check(len(stamps)==10 and np.allclose(stamps,[0,.4,.7,1.,1.4,1.7,2.,2.4,2.7,3.]),'3Hz output maintains phase with 10Hz input')
    check(rate_values[-1].frame_count==6,'sliding window uses half-open time interval without clearing at publish')
    stop(p)

    # 0.5 秒内位移 0.75m 的车体原始框长 1.05m，会被 0.8m 尺寸上限剔除。
    # 最新实测帧早于窗口末尾，不能外推到没有观测的时刻。
    rospy.set_param('/qa_motion/cluster', dict(
        low_tolerance=.35, low_min_points=6, min_size=[.2, .2, 0.],
        max_size=[.8, .65, 1.], compensate_low_motion=True))
    outputs = watch('/qa_motion/detections/low', DetectionArray)
    p = start(['rosrun', 'et3_cluster', 'cluster_node', '__ns:=/qa_motion',
               '__name:=cluster'], 'motion')
    windows = rospy.Publisher('/qa_motion/foreground/low', CloudWindow, queue_size=3)
    wait(lambda: windows.get_num_connections() and subscribers[-1].get_num_connections(),
         what='motion window and output subscribers')

    def window_detection(start_time, offsets):
        points, stamps = [], []
        for i, offset in enumerate(offsets):
            for dx in [-.15, 0., .15]:
                for dy in [-.12, .12]:
                    points.append((10. + offset + dx, 2. + dy, .2))
                    stamps.append(rospy.Time.from_sec(start_time + i * .1))
        header = Header(stamp=rospy.Time.from_sec(start_time + .6), frame_id='map')
        msg = CloudWindow(cloud=pc.create_cloud_xyz32(header, points),
                          window_start=stamps[0], frame_count=len(offsets),
                          point_stamps=stamps)
        windows.publish(msg)
        wait(lambda: outputs and outputs[-1].header.stamp == header.stamp,
             what='time-aligned cluster')
        assert len(outputs[-1].detections) == 1
        detection = outputs[-1].detections[0]
        assert detection.latest_stamp == stamps[-1] and detection.point_count == len(points)
        return detection

    moving = window_detection(1100., [.15 * i for i in range(6)])
    check(np.allclose([moving.position.x, moving.size.x], [10.75, .30], atol=1e-5),
          'low window motion compensation recovers size and latest measured position')
    jitter = window_detection(1101., [0., .2, 0., .2, 0., .2])
    check(np.allclose([jitter.position.x, jitter.size.x], [10.1, .50], atol=1e-5),
          'inconsistent motion retains the original cluster bounds')
    stop(p)

    def tracker(name, overrides=None):
        ns='/'+name
        rospy.set_param(ns+'/map_frame','map')
        params=dict(base['kalman_filter'])
        params.update(overrides or {})
        rospy.set_param(ns+'/kalman_filter',params)
        values=watch(ns+'/tracks',TargetStateArray)
        p=start(['rosrun','et3_kalman','kalman_filter_node','__ns:='+ns,'__name:=kalman_filter'],name)
        pubs=[rospy.Publisher(ns+'/detections/'+s,DetectionArray,queue_size=30) for s in ['high','low']]
        wait(lambda: all(pub.get_num_connections() for pub in pubs),what=name+' subscriber')
        return p,pubs,values
    def obs(pub, source, x=None, stamp=None, support=None, y=0.0, z=0.3):
        message = DetectionArray()
        message.header = Header(stamp=stamp or rospy.Time.now(), frame_id='map')
        message.source = source
        message.window_start = support or message.header.stamp
        message.frame_count = 1
        if x is not None:
            detection = Detection()
            detection.position.x = x
            detection.position.y = y
            detection.position.z = z
            detection.size.x = .5
            detection.size.y = .4
            detection.size.z = .6
            detection.point_count = 20
            detection.latest_stamp = support or message.header.stamp
            message.detections = [detection]
        pub.publish(message)
        return message.header.stamp

    p,pubs,values=tracker('qa_high')
    for _ in range(2):obs(pubs[0],0,2.);time.sleep(.16)
    time.sleep(.2)
    check(not any(m.targets for m in values),'two high observations do not confirm a track')
    # 连续间隔设置内重新产生三帧，第三帧后发布。
    for _ in range(3):obs(pubs[0],0,2.);time.sleep(.1)
    wait(lambda:any(m.targets for m in values),what='third high hit')
    check(True,'three consecutive high hits confirm')
    time.sleep(1.0)
    check(not values[-1].targets,'tracks expire without incoming observations')
    stop(p)

    p,pubs,values=tracker('qa_low')
    for i in range(31):
        stamp=rospy.Time.now()
        obs(pubs[0],0,stamp=stamp)
        if i%10==0 and i<=20:obs(pubs[1],1,10.,stamp=stamp)
        time.sleep(.1)
        if i in (9, 19):
            has_confirmed_track = any(message.targets for message in values)
            check(not has_confirmed_track, f'low tentative remains unpublished at step {i}')
    check(any(m.targets and m.targets[0].last_source==1 for m in values), '1Hz low track reaches three hits while high misses at 10Hz')
    check(values[-1].targets, 'low track survives longer than high timeout between low frames')
    stop(p)

    for miss_limit in (0, 2):
        process, publishers, snapshots = tracker('qa_miss_limit_' + str(miss_limit), {
            'maximum_missed_frames': miss_limit, 'min_confirm_hits': 1,
            'low_lost_timeout': 10.0, 'reorder_delay': 0.0, 'publish_hz': 40.0,
        })
        first_hit = obs(publishers[1], 1, 10.0)
        wait(lambda: snapshots and snapshots[-1].targets, what='first low-frequency hit')
        original_id = snapshots[-1].targets[0].id

        # 在每次低频检测之间插入高频空帧。输出定时器的节拍也不能计作漏检。
        for miss_number in range(1, miss_limit + 2):
            frame_stamp = obs(publishers[0], 0)
            # 低频框仍只含上次命中的历史点，不能当作新的实测命中。
            obs(publishers[1], 1, 10.0, stamp=frame_stamp, support=first_hit)
            after_processing = frame_stamp + rospy.Duration(0.12)
            wait(lambda: snapshots[-1].header.stamp >= after_processing,
                 what='track snapshot after detection frame')
            targets = snapshots[-1].targets
            if miss_number <= miss_limit:
                check(len(targets) == 1 and targets[0].last_seen == first_hit,
                      f'limit {miss_limit}: keep last measurement on miss {miss_number}')
            else:
                check(not targets, f'limit {miss_limit}: suppress track on miss {miss_number}')

        new_hit = obs(publishers[0], 0, 10.1)
        wait(lambda: snapshots[-1].targets and snapshots[-1].targets[0].last_seen == new_hit,
             what='valid observation restores publication')
        check(snapshots[-1].targets[0].id == original_id,
              'other source restores the original ID before internal expiry')
        stop(process)

    p,pubs,values=tracker('qa_nms')
    for _ in range(5):
        stamp=rospy.Time.now()
        obs(pubs[1],1,20.4,stamp=stamp) # 低频先到，位置有累积拖影
        time.sleep(.035)
        obs(pubs[0],0,20.,stamp=stamp)
        time.sleep(.1)
    wait(lambda:any(m.targets for m in values),what='NMS track')
    states=[m.targets for m in values if m.targets]
    check(all(len(ts)==1 and ts[0].last_source==0 and abs(ts[0].position.x-20)<.01 for ts in states),
          'far high observations suppress low ghosts even when low callback arrives first')
    stop(p)

    p,pubs,values=tracker('qa_overlap')
    first=rospy.Time.now()
    for _ in range(5):
        obs(pubs[1],1,10.,support=first);time.sleep(.22)
    time.sleep(.2)
    check(not any(m.targets for m in values), 'repeated old support in overlapping windows cannot confirm a one-frame false positive')
    stop(p)

    p,pubs,values=tracker('qa_motion')
    measurements = {}
    for frame_index in range(12):
        offset = 0.012 if frame_index % 2 else -0.012
        position = (2.0 + frame_index * 0.05 + offset, -offset, 0.3 + offset)
        latest_stamp = obs(pubs[0], 0, position[0], y=position[1], z=position[2])
        measurements[latest_stamp] = position
        time.sleep(0.1)

    # 再发一帧空检测，让关联模型继续预测，但不产生新的实测坐标。
    empty_stamp = obs(pubs[0], 0)
    def published_after_miss():
        for message in reversed(values):
            if message.header.stamp < empty_stamp + rospy.Duration(0.2):
                break
            if message.targets and message.targets[0].last_seen == latest_stamp:
                return True
        return False
    wait(published_after_miss, what='held measurement after an empty detection frame')
    observed_ids = set()
    observed_stamps = set()
    for message in list(values):
        for target in message.targets:
            measured_position = measurements[target.last_seen]
            published_position = (target.position.x, target.position.y, target.position.z)
            assert published_position == measured_position and not target.predicted
            assert (target.velocity.x, target.velocity.y, target.velocity.z) == (0, 0, 0)
            assert not any(target.covariance)
            observed_ids.add(target.id)
            observed_stamps.add(target.last_seen)
    check(len(observed_ids) == 1 and len(observed_stamps) >= 2,
          'same track ID publishes exact XYZ for each observation and holds it across a miss')
    stamp=rospy.Time.now()-rospy.Duration(10)
    obs(pubs[0],0,100.,stamp=stamp)
    time.sleep(.2)
    check(all(abs(t.position.x)<10 for t in values[-1].targets),'out-of-order old observation cannot corrupt track')
    stop(p)

    # 未知坐标系外参不能初始化；合法 external 接口初始化后也固定。
    ns='/qa_external'
    rospy.set_param(ns, {'map_frame':'map','lidar_frame':'ws_scan','localization':{'mode':'external','input_topic':'/qa/external_raw','background_duration':.15,'background_min_frames':2}})
    ext_values=watch(ns+'/cloud_map',PointCloud2)
    p=start(['rosrun','et3_localization','localization_node','__ns:='+ns,'__name:=localization'],'external')
    ep=rospy.Publisher(ns+'/localization/external_transform',TransformStamped,queue_size=1,latch=True)
    cp=rospy.Publisher('/qa/external_raw',PointCloud2,queue_size=1)
    wait(lambda:ep.get_num_connections()>0 and cp.get_num_connections()>0,what='external interface')
    tf=TransformStamped();tf.header.frame_id='wrong';tf.child_frame_id='ws_scan';tf.transform.rotation.w=1.;ep.publish(tf)
    time.sleep(.1)
    cp.publish(pc.create_cloud_xyz32(Header(stamp=rospy.Time.now(),frame_id='ws_scan'),[(2,0,0)]));time.sleep(.1)
    check(not ext_values,'external localization waits for transform with correct frame direction')
    tf.header.frame_id='map';tf.transform.translation.x=3.;ep.publish(tf);time.sleep(.1)
    cp.publish(pc.create_cloud_xyz32(Header(stamp=rospy.Time.now(),frame_id='ws_scan'),[(2,0,0)]))
    wait(lambda:ext_values,what='external transformed cloud')
    check(np.allclose(list(pc.read_points(ext_values[-1],field_names=('x','y','z')))[0],[5,0,0]),'reserved field localization interface accepts T_map_lidar')
    stop(p)

    # 伪串口使用参考程序生成的固定帧，避免收端和测试共享同一份 CRC 实现。
    with tempfile.TemporaryDirectory() as temporary:
        device_path = Path(temporary) / 'radio'
        rospy.set_param('/qa_serial', {
            'device': str(device_path), 'baud_rate': 115200,
            'reconnect_delay_seconds': .05, 'diagnostic_period_seconds': .03,
            'stale_after_seconds': .25,
        })
        diagnostics = watch('/qa_serial/status', DiagnosticArray)
        match_status = watch('/qa_serial/match_status', MatchStatus)
        match_results = watch('/qa_serial/match_result', MatchResult)
        position_messages = watch('/qa_serial/position', Position)
        match_infos = watch('/qa_serial/match_info', MatchInfo)
        receiver = start(['rosrun', 'et3_serial_receiver', 'serial_receiver.py',
                          '__name:=qa_serial'], 'radio')
        def serial_status():
            return diagnostics[-1].status[0].message if diagnostics else None
        wait(lambda: serial_status() == 'disconnected', what='radio with missing device')
        def attach_terminal():
            master, slave = os.openpty()
            device_path.symlink_to(os.ttyname(slave))
            os.close(slave)
            wait(lambda: serial_status() == 'waiting for frame', what='radio connected')
            return master
        terminal = attach_terminal()
        try:
            valid_frame = bytes.fromhex('a5 02 00 03 1c 01 00 01 02 fd ed')
            damaged = valid_frame[:-1] + bytes([valid_frame[-1] ^ 1])
            os.write(terminal, b'noise' + damaged + valid_frame[:3])
            time.sleep(.05)
            os.write(terminal, valid_frame[3:] + valid_frame)
            wait(lambda: serial_status() == 'receiving', what='radio reassembled frames')
            counters = {item.key: item.value for item in diagnostics[-1].status[0].values}
            check(counters['received_frames'] == '2' and counters['rejected_frames'] == '1',
                  'serial framing recovers after noise and CRC error')
            wait(lambda: serial_status() == 'expired', what='radio data expiration')
            # 链路接受了 CRC 正确的短帧，但它不足以解码比赛时钟。
            check(not match_status, 'short match payload cannot produce a clock event')
            referee_clock = bytes.fromhex('a5 0b 00 03 08 01 00 41 90 01 08 07 06 05 04 03 02 01 45 f3')
            blue_wins = bytes.fromhex('a5 01 00 04 41 02 00 02 9c b8')
            os.write(terminal, referee_clock[:8])
            time.sleep(.05)
            os.write(terminal, referee_clock[8:] + blue_wins)
            wait(lambda: match_status and match_results, what='referee match clock and result')
            clock = match_status[-1]
            check((clock.game_type, clock.game_progress, clock.remaining_seconds,
                   clock.referee_sync_timestamp) == (1, 4, 400, 0x0102030405060708),
                  'fragmented referee frame decodes game type, phase, clock and sync timestamp')
            check(len(match_results) == 1 and match_results[0].winner == MatchResult.BLUE_WINS,
                  'adjacent result frame publishes one blue-win event')
            os.write(terminal, valid_frame[:4])
        finally:
            device_path.unlink()
            os.close(terminal)
        wait(lambda: serial_status() == 'disconnected', what='radio unplug')
        terminal = attach_terminal()
        try:
            os.write(terminal, valid_frame[4:] + valid_frame)
            wait(lambda: serial_status() == 'receiving', what='radio reconnected')
            counters = {item.key: item.value for item in diagnostics[-1].status[0].values}
            check(counters['received_frames'] == '5',
                  'serial reconnect discards partial frames from the old session')
            # 第二个 PTY 模拟独立裁判上报口，帧字节由参考工程的编码器生成。
            position_frame = bytes.fromhex('a5 18 00 06 93 01 0a 64 00 c8 00 e7 03 6f 00 '
                                           '2c 01 90 01 f4 01 58 02 09 03 6f 00 bc 02 20 03 95 9e')
            os.write(terminal, position_frame)
            wait(lambda: position_messages, what='radio position array')
            position = position_messages[-1]
            slots = {slot: (position.x_cm[slot], position.y_cm[slot])
                     for slot in range(6) if position.x_cm[slot] or position.y_cm[slot]}
            check(slots == {0: (100, 200), 2: (300, 400), 3: (500, 600), 5: (700, 800)},
                  '0x0A01 maps wire order 1/3/4/7 into T-DT six-slot enemy array')
            # 0x0201 帧由 radar_station_2027/tools/rm2027_protocol.py 生成。
            # 参考实现：robot_id=109 是蓝方，robot_id=9 是红方。
            blue_status = bytes.fromhex('a5 11 00 07 b6 01 02 6d 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 87 76')
            os.write(terminal, blue_status)
            wait(lambda: match_infos and match_infos[-1].self_color == 0,
                  what='robot id >=100 publishes blue self colour')
            check(match_infos[-1].self_color == 0, 'robot id 109 maps to blue')
            red_status = bytes.fromhex('a5 11 00 08 98 01 02 09 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 e3 19')
            os.write(terminal, red_status)
            wait(lambda: match_infos and match_infos[-1].self_color == 2,
                  what='robot id <100 publishes red self colour')
            check(match_infos[-1].self_color == 2, 'robot id 9 maps to red')
            referee_terminal, referee_slave = os.openpty()
            rospy.set_param('/qa_referee', {
                'device': os.ttyname(referee_slave), 'baud_rate': 115200,
                'field_frame': 'referee_field', 'position_timeout_seconds': .4,
                'report_period_seconds': .05, 'reconnect_delay_seconds': .05,
                'command_period_seconds': .05, 'sentry_period_seconds': .05,
                'state_period_seconds': .05, 'sentry_position_timeout_seconds': 2.0,
                'default_self_color': 2, 'mirror_when_self_blue': True,
                'field_length_m': 28., 'field_width_m': 15.,
                'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
                'enable_decisions': False, 'enable_sentry_positions': False,
            })
            map_markers = watch('/qa_referee/markers', MarkerArray)
            map_node = start(['rosrun', 'et3_serial_receiver', 'referee_link.py',
                              '__name:=qa_referee', 'fusion/targets:=/qa_referee/targets'],
                             'referee_link')
            referee_targets = rospy.Publisher('/qa_referee/targets', FusionTargetArray, queue_size=1)
            try:
                wait(lambda: map_markers, what='local referee map')
                wait(lambda: referee_targets.get_num_connections() > 0, what='referee fusion subscriber')
                fused = FusionTargetArray()
                fused.header.stamp = rospy.Time.now()
                fused.header.frame_id = 'map'
                for target_id, (x, y) in {0: (1., 2.), 2: (3., 4.), 3: (5., 6.), 5: (7., 8.)}.items():
                    target = FusionTarget()
                    target.target_id = target_id
                    target.x_m, target.y_m = x, y
                    target.observation_age_seconds = 0.
                    target.source = FusionTarget.SOURCE_CAMERA_LIDAR
                    target.valid = True
                    fused.targets.append(target)
                for _ in range(4):
                    referee_targets.publish(fused)
                    time.sleep(.05)
                wait(lambda: any(m.action == 0 for m in map_markers[-1].markers), what='field markers')
                positions = {m.id: (m.pose.position.x, m.pose.position.y)
                             for m in map_markers[-1].markers if m.action == 0}
                check(positions == {0: (1, 2), 2: (3, 4), 3: (5, 6), 5: (7, 8)},
                      'fused targets show in field metres and exclude missing slots')
                expected_report = bytes.fromhex(
                    'a5 30 00 00 1e 05 03 64 00 c8 00 00 00 00 00 2c 01 90 01 f4 01 58 02 '
                    '00 00 00 00 bc 02 20 03' + ' 00' * 24 + ' 6e 91')
                report = bytearray()
                while len(report) < len(expected_report):
                    assert select.select([referee_terminal], [], [], 2)[0], 'missing map report'
                    report.extend(os.read(referee_terminal, len(expected_report) - len(report)))
                check(bytes(report) == expected_report, 'separate referee port emits exact reference 0x0305 frame')
                os.write(terminal, referee_clock)
                wait(lambda: all(m.action == 2 for m in map_markers[-1].markers),
                     what='expired positions cleared')
                while select.select([referee_terminal], [], [], 0)[0]:
                    os.read(referee_terminal, 4096)
                check(not select.select([referee_terminal], [], [], .15)[0],
                      'old positions expire independently of other radio traffic')
            finally:
                stop(map_node)
                os.close(referee_terminal)
                os.close(referee_slave)
        finally:
            os.close(terminal)
            stop(receiver)

    # 裁判下行、比赛状态汇总与自主决策（伪串口）。
    with tempfile.TemporaryDirectory() as temporary:
        radio_terminal, radio_slave = os.openpty()
        referee_terminal, referee_slave = os.openpty()
        rospy.set_param('/qa_decision_radio/receiver', {
            'device': os.ttyname(radio_slave), 'baud_rate': 115200,
            'reconnect_delay_seconds': .05, 'diagnostic_period_seconds': .05,
            'stale_after_seconds': .5,
        })
        radio_state = watch('/qa_decision_radio/receiver/state', RadioState)
        radio_password = watch('/qa_decision_radio/receiver/password', RadioPassword)
        radio_link_status = watch('/qa_decision_radio/receiver/status', DiagnosticArray)
        radio_node = start(['rosrun', 'et3_serial_receiver', 'serial_receiver.py',
                            '__ns:=/qa_decision_radio', '__name:=receiver'], 'decision_radio')
        rospy.set_param('/qa_decisions/referee_link', {
            'device': os.ttyname(referee_slave), 'baud_rate': 115200,
            'field_frame': 'referee_field', 'position_timeout_seconds': .4,
            'report_period_seconds': .05, 'command_period_seconds': .05,
            'sentry_period_seconds': .05, 'state_period_seconds': .05,
            'sentry_position_timeout_seconds': 2.0, 'reconnect_delay_seconds': .05,
            'default_self_color': 2, 'mirror_when_self_blue': True,
            'field_length_m': 28., 'field_width_m': 15.,
            'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
            'enable_decisions': True, 'enable_sentry_positions': True,
            'double_vulnerability_timer_seconds': [300., 180.],
            'double_vulnerability_outpost_hp': 1000.,
            'double_vulnerability_base_hp': 5000.,
            'dart_trigger_enabled': True,
        })
        referee_state = watch('/qa_decisions/referee_link/state', RefereeState)
        referee_node = start(['rosrun', 'et3_serial_receiver', 'referee_link.py',
                              '__ns:=/qa_decisions', '__name:=referee_link',
                              'fusion/targets:=/qa_decisions/targets',
                              'radio/password:=/qa_decision_radio/receiver/password'],
                             'decision_referee')
        armor_publisher = rospy.Publisher(
            '/qa_decisions/referee_link/armor_fortify_request', ArmorFortify,
            queue_size=1)
        fusion_publisher = rospy.Publisher('/qa_decisions/targets', FusionTargetArray,
                                           queue_size=1)
        sequence = [0]

        def send_to(terminal, command, payload):
            sequence[0] = (sequence[0] + 1) % 256
            os.write(terminal, referee_proto.encode_frame(command, payload, sequence[0]))

        def read_command(terminal, command, timeout=3.0, predicate=None):
            buffer = bytearray()
            end = time.time() + timeout
            while time.time() < end:
                ready = select.select([terminal], [], [], max(0., end - time.time()))[0]
                if not ready:
                    break
                buffer.extend(os.read(terminal, 4096))
                while True:
                    start = buffer.find(b'\xa5')
                    if start < 0:
                        buffer.clear()
                        break
                    if len(buffer) < 5:
                        break
                    length = int.from_bytes(buffer[1:3], 'little')
                    total = 9 + length
                    if len(buffer) < total:
                        break
                    frame = bytes(buffer[:total])
                    del buffer[:total]
                    decoded = referee_proto.decode_frame(frame)
                    if decoded and decoded[0] == command:
                        if predicate is None or predicate(decoded[1]):
                            return decoded[1]
            return None

        try:
            wait(lambda: referee_state, what='referee state publisher')
            wait(lambda: radio_link_status, what='decision radio link online')
            time.sleep(.2)
            # 无线电扩展状态 0x0A02~0x0A06
            send_to(radio_terminal, referee_proto.RADIO_HP,
                    struct.pack('<6H', 100, 0, 200, 300, 0, 400))
            send_to(radio_terminal, referee_proto.RADIO_AMMO,
                    struct.pack('<5H', 1, 2, 3, 4, 5))
            send_to(radio_terminal, referee_proto.RADIO_TEAM_STATUS,
                    struct.pack('<HHII', 10, 20, 0x1234, 0x5678))
            send_to(radio_terminal, referee_proto.RADIO_BUFFS, bytes(range(47)))
            send_to(radio_terminal, referee_proto.RADIO_PASSWORD, b'ABCDEF')
            wait(lambda: radio_state and radio_state[-1].password_received
                 and list(radio_state[-1].hp) == [100, 0, 200, 300, 0, 400],
                 what='radio extended state')
            state = radio_state[-1]
            check((list(state.ammo) == [1, 2, 3, 4, 5]
                   and state.remaining_coins == 10 and state.total_coins == 20
                   and state.active_buffs == 0x1234
                   and state.terrain_and_control == 0x5678
                   and list(state.buff_data) == list(range(47))
                   and bytes(state.password) == b'ABCDEF'),
                  '0x0A02-0x0A06 populate radio state and password')
            check(radio_password and bytes(radio_password[-1].password) == b'ABCDEF',
                  '0x0A06 publishes password')

            # 裁判下行：身份、比赛状态、血量、飞镖、标记、雷达状态。
            send_to(referee_terminal, referee_proto.ROBOT_STATUS,
                    struct.pack('<BBHHHHHfB', 9, 3, 400, 500, 10, 100, 80, 15., 0))
            send_to(referee_terminal, referee_proto.GAME_STATUS,
                    struct.pack('<BHQ', (4 << 4) | 1, 299, 0))
            send_to(referee_terminal, referee_proto.GAME_ROBOT_HP,
                    struct.pack('<HHHHhHHHHHHH', 100, 0, 200, 300, 0, 400,
                                500, 4000, 900, 4500, 10, 20))
            send_to(referee_terminal, referee_proto.DART_INFO,
                    struct.pack('<BH', 60, 1 | (1 << 3) | (2 << 6)))
            send_to(referee_terminal, referee_proto.RADAR_MARK, struct.pack('<H', 42))
            send_to(referee_terminal, referee_proto.RADAR_INFO,
                    bytes([1 | (1 << 3), 0]) + struct.pack('<HHH', 0, 0, 0))
            wait(lambda: referee_state and referee_state[-1].game_progress == 4
                 and referee_state[-1].mark_progress == 42
                 and referee_state[-1].vulnerability == 1
                 and referee_state[-1].ally_outpost_hp == 500,
                 what='referee downlink state')
            state = referee_state[-1]
            check((state.self_color == 2 and state.robot_level == 3
                   and state.robot_current_hp == 400 and state.robot_maximum_hp == 500
                   and abs(state.bullet_speed_limit - 15.) < 1e-4
                   and state.ally_base_hp == 4000
                   and state.enemy_base_hp == 4500 and state.damage_difference == 0
                   and state.dart_target == 2 and state.dart_count == 1
                   and state.double_vulnerability_triggered == 2),
                  '0x0201/0x0003/0x0105/0x020C/0x020E summarized into RefereeState')

            # 0x0121：计时触发 + 雷达状态 -> radar_cmd=1
            payload = read_command(
                referee_terminal, referee_proto.ROBOT_INTERACTION,
                predicate=lambda data: data[:2] == struct.pack('<H', 0x0121)
                and data[6] == 1)
            check(payload is not None, '0x0121 radar command sent with radar_cmd=1')

            # 0x0A06 密码 -> 下一帧 0x0121 password_cmd=2
            send_to(radio_terminal, referee_proto.RADIO_PASSWORD, b'ABCDEF')
            wait(lambda: radio_password and bytes(radio_password[-1].password) == b'ABCDEF',
                 what='password for decision node')
            time.sleep(.1)
            payload = read_command(
                referee_terminal, referee_proto.ROBOT_INTERACTION,
                predicate=lambda data: data[:2] == struct.pack('<H', 0x0121)
                and data[7] == 2 and data[8:14] == b'ABCDEF')
            check(payload is not None, '0x0121 sends guessed password after 0x0A06')

            # 装甲加固请求 -> 0x0121 armor_fortify_cmd / 中心点
            request = ArmorFortify()
            request.header.stamp = rospy.Time.now()
            request.enabled = True
            request.counter = 5
            request.center_x_cm = 100
            request.center_y_cm = 200
            wait(lambda: armor_publisher.get_num_connections() > 0,
                 what='armor fortify subscriber')
            armor_publisher.publish(request)
            payload = read_command(
                referee_terminal, referee_proto.ROBOT_INTERACTION,
                predicate=lambda data: data[:2] == struct.pack('<H', 0x0121)
                and data[14] == 5
                and struct.unpack_from('<HH', data, 15) == (100, 200))
            check(payload is not None, '0x0121 carries armor fortify command and center')

            # 0x0297：把对方位置发给己方哨兵
            fused = FusionTargetArray()
            fused.header.stamp = rospy.Time.now()
            for target_id, (x, y) in {0: (1., 2.), 2: (3., 4.)}.items():
                target = FusionTarget()
                target.target_id = target_id
                target.x_m, target.y_m = x, y
                target.observation_age_seconds = 0.
                target.source = FusionTarget.SOURCE_CAMERA_LIDAR
                target.valid = True
                fused.targets.append(target)
            wait(lambda: fusion_publisher.get_num_connections() > 0,
                 what='referee fusion subscriber')
            fusion_publisher.publish(fused)
            payload = read_command(
                referee_terminal, referee_proto.ROBOT_INTERACTION,
                predicate=lambda data: data[:2] == struct.pack('<H', 0x0297))
            check(payload is not None, '0x0297 sentry interaction is emitted')
            positions = struct.unpack_from('<12f', payload, 6)
            check(abs(positions[0] - 1.) < 1e-3 and abs(positions[1] - 2.) < 1e-3
                  and abs(positions[4] - 3.) < 1e-3 and abs(positions[5] - 4.) < 1e-3,
                  '0x0297 carries opponent field positions in metres')

            # 新一局 / 非比赛阶段应清零本地易伤决策计数。
            send_to(referee_terminal, referee_proto.GAME_STATUS,
                    struct.pack('<BHQ', (3 << 4) | 1, 0, 0))
            wait(lambda: referee_state and referee_state[-1].game_progress == 3
                 and referee_state[-1].double_vulnerability_triggered == 0
                 and referee_state[-1].double_vulnerability_sent == 0,
                 what='new game resets decision counters')
            check(True, 'leaving match phase resets double-vulnerability counters')
        finally:
            stop(referee_node)
            stop(radio_node)
            os.close(referee_terminal)
            os.close(referee_slave)
            os.close(radio_terminal)
            os.close(radio_slave)

    # 相机桥：宿主 state.json -> CameraObservationArray，类别映射与快照超时。
    with tempfile.TemporaryDirectory() as temporary:
        state_path = Path(temporary) / 'state.json'
        rospy.set_param('/qa_camera_bridge/camera_bridge', {
            'state_file': str(state_path), 'poll_period_seconds': .02,
            'stale_after_seconds': .2, 'default_self_color': -1,
            'robot_numbers': [1, 2, 3, 4, 5, 7],
            'class_ids': {'blue': [0, 1, 2, 3, 254, 5],
                          'red': [6, 7, 8, 9, 254, 11]},
        })
        bridge_observations = watch('/qa_camera_bridge/camera/observations', CameraObservationArray)
        bridge_match = rospy.Publisher('/qa_camera_bridge/match_info', MatchInfo, queue_size=1)
        bridge = start(['rosrun', 'et3_camera_bridge', 'camera_bridge.py',
                        '__ns:=/qa_camera_bridge', '__name:=camera_bridge',
                        'match_info:=/qa_camera_bridge/match_info'], 'camera_bridge')

        def publish_state(sequence, targets, observation_ms=None, timestamp_ms=None):
            snapshot = {'sequence': sequence,
                        'timestamp_ms': int(time.time() * 1000) if timestamp_ms is None else timestamp_ms,
                        'targets': targets}
            if observation_ms is not None:
                snapshot['observation_timestamp_ms'] = observation_ms
            state_path.write_text(json.dumps(snapshot))

        try:
            time.sleep(.2)
            # 空场冷启动：observation 为 0，但快照新鲜，桥必须发布空数组。
            publish_state(0, [])
            wait(lambda: bridge_observations and not bridge_observations[-1].observations,
                 what='cold-start empty snapshot publishes empty array')
            check(True, 'empty scene publishes a valid empty observation array')
            # 己方颜色未知时，两张表各自唯一的类别仍要返回绝对阵营。
            publish_state(1, [{'track_id': 9, 'class_id': 7, 'confidence': .9,
                               'class_confidence': .8, 'position': [3.0, 4.0]}])
            wait(lambda: bridge_observations and bridge_observations[-1].observations,
                 what='camera bridge observation with unknown self colour')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id, observation.x_m, observation.y_m,
                   observation.position_valid) == (2, 2, 3.0, 4.0, True),
                  'unknown self colour still resolves red-only class 7')
            publish_state(2, [{'track_id': 10, 'class_id': 1, 'position': [1.0, 2.0]}])
            wait(lambda: bridge_observations and bridge_observations[-1].observations
                 and bridge_observations[-1].observations[0].class_id == 1,
                 what='blue-only class with unknown self colour')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id) == (0, 2),
                  'unknown self colour still resolves blue-only class 1')

            # 已知己方颜色后，只出现在对方表里的类别也必须保留。
            wait(lambda: bridge_match.get_num_connections() > 0, what='bridge match info subscriber')
            known_colour = MatchInfo(); known_colour.self_color = 2; known_colour.match_time = 0
            for _ in range(3):
                bridge_match.publish(known_colour); time.sleep(.03)
            publish_state(3, [{'track_id': 10, 'class_id': 1, 'position': [1.0, 2.0]}])
            wait(lambda: bridge_observations and bridge_observations[-1].observations
                 and bridge_observations[-1].observations[0].class_id == 1,
                 what='opponent class observation despite known self colour')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id) == (0, 2),
                  'blue-only class 1 resolves to blue robot 2 when self is red')
            publish_state(4, [{'track_id': 9, 'class_id': 7, 'position': [3.0, 4.0]}])
            wait(lambda: bridge_observations and bridge_observations[-1].observations
                 and bridge_observations[-1].observations[0].class_id == 7,
                 what='own-side class with known self colour')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id) == (2, 2),
                  'red-only class 7 resolves to red robot 2 when self is red')

            # 两张表共有的 254 无法单凭类别判定阵营，应保留未知。
            publish_state(5, [{'track_id': 11, 'class_id': 254, 'position': [1.0, 2.0]}])
            wait(lambda: bridge_observations and bridge_observations[-1].observations
                 and bridge_observations[-1].observations[0].class_id == 254,
                 what='shared class observation')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id) == (-1, 0),
                  'shared class 254 stays unknown instead of using table order')

            # 同一帧的红蓝两个观测都要送达。
            publish_state(6, [{'track_id': 12, 'class_id': 7, 'position': [1.0, 2.0]},
                              {'track_id': 13, 'class_id': 1, 'position': [1.5, 2.5]}])
            wait(lambda: bridge_observations and len(bridge_observations[-1].observations) == 2,
                 what='mixed red/blue camera frame')
            identities = sorted((int(item.side), int(item.robot_id))
                                for item in bridge_observations[-1].observations)
            check(identities == [(0, 2), (2, 2)],
                  'same frame keeps both red and blue identities')

            # -1 未知类别与已知类别同帧时必须都能序列化并送达。
            publish_state(7, [{'track_id': 12, 'class_id': 7, 'position': [1.0, 2.0]},
                              {'track_id': 13, 'class_id': -1, 'position': [1.5, 2.5]}])
            wait(lambda: bridge_observations
                 and len(bridge_observations[-1].observations) == 2
                 and sorted(int(item.class_id) for item in bridge_observations[-1].observations)
                 == [-1, 7],
                 what='mixed known/unknown class frame')
            observations = bridge_observations[-1].observations
            check(sorted(int(item.class_id) for item in observations) == [-1, 7],
                  'unknown class -1 does not break the whole observation array')

            # 生产端写文件时间可以新，但观测时间过期时必须判为断流。
            publish_state(8, [{'track_id': 9, 'class_id': 7, 'position': [3.0, 4.0]}],
                          observation_ms=int((time.time() - 1.0) * 1000))
            wait(lambda: bridge_observations and not bridge_observations[-1].observations,
                 what='stale observation timestamp publishes empty array')

            # 兼容只有 timestamp_ms 的旧快照。
            publish_state(9, [{'track_id': 9, 'class_id': 7, 'position': [3.0, 4.0]}],
                          timestamp_ms=int((time.time() - 1.0) * 1000))
            wait(lambda: bridge_observations and not bridge_observations[-1].observations,
                 what='legacy timestamp_ms fallback also expires')
        finally:
            stop(bridge)

    # 融合层：无线电优先、相机+激光雷达、仅相机/仅激光雷达和按来源的漏检帧数限制。
    rospy.set_param('/qa_fusion/fusion', {
        'publish_period_seconds': .02,
        'prediction_horizon_seconds': 0.,
        'radio_uses_latest_measurement_directly': True,
        'radio_observation_timeout_seconds': .2,
        'camera_observation_timeout_seconds': .2,
        'lidar_observation_timeout_seconds': .2,
        'radio_maximum_missed_frames': 2,
        'camera_maximum_missed_frames': 1,
        'lidar_maximum_missed_frames': 2,
        'lidar_camera_time_window_seconds': .2,
        'lidar_camera_gate_meters': .9,
        'association_history_length': 20,
        'process_noise_position': 10., 'process_noise_velocity': 100.,
        'initial_position_variance': 1., 'initial_velocity_variance': 9.,
        'camera_measurement_variance': 1., 'lidar_measurement_variance': .25,
        'radio_measurement_variance': .25, 'maximum_prediction_interval_seconds': .5,
        'default_self_color': 2, 'mirror_when_self_blue': True,
        'field_length_m': 28., 'field_width_m': 15.,
        'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
        'ignored_sentinel_x_cm': 2800, 'ignored_sentinel_y_cm': 1500,
        'robot_numbers': [1, 2, 3, 4, 5, 7],
    })
    fused_output = watch('/qa_fusion/fusion/targets', FusionTargetArray)
    camera_pub = rospy.Publisher('/qa_fusion/camera/observations', CameraObservationArray, queue_size=2)
    lidar_pub = rospy.Publisher('/qa_fusion/tracks', TargetStateArray, queue_size=2)
    radio_pub = rospy.Publisher('/qa_fusion/radio/position', Position, queue_size=2)
    match_pub = rospy.Publisher('/qa_fusion/radio/match_info', MatchInfo, queue_size=1)
    fusion_node = start(['rosrun', 'et3_fusion', 'fusion', '__ns:=/qa_fusion'], 'fusion')
    try:
        wait(lambda: camera_pub.get_num_connections() > 0 and lidar_pub.get_num_connections() > 0
             and radio_pub.get_num_connections() > 0 and match_pub.get_num_connections() > 0,
             what='fusion subscribers')
        info = MatchInfo(); info.self_color = 2; info.match_time = 0
        for _ in range(3):
            match_pub.publish(info); time.sleep(.03)

        def output(slot):
            for message in reversed(fused_output):
                for target in message.targets:
                    if target.target_id == slot:
                        return target
            return None

        def emit_camera(robot_id=2, x=5., y=0., side=0):
            message = CameraObservationArray()
            message.header.stamp = rospy.Time.now(); message.header.frame_id = 'map'
            observation = CameraObservation()
            observation.header.stamp = message.header.stamp
            observation.side = side; observation.robot_id = robot_id; observation.class_id = 7
            observation.x_m = x; observation.y_m = y
            observation.confidence = .9; observation.class_confidence = .8
            observation.position_valid = True
            message.observations.append(observation)
            camera_pub.publish(message)

        def emit_lidar(track_id=42, x=5.1, y=0.):
            message = TargetStateArray()
            message.header.stamp = rospy.Time.now(); message.header.frame_id = 'map'
            track = TargetState(); track.id = track_id
            track.position.x = x; track.position.y = y; track.position.z = 0.
            track.last_seen = message.header.stamp; track.last_source = 1
            track.predicted = False
            message.targets.append(track)
            lidar_pub.publish(message)

        def emit_radio(x_cm=1000, y_cm=0):
            message = Position(); message.header.stamp = rospy.Time.now()
            message.x_cm = [0] * 6; message.y_cm = [0] * 6
            message.x_cm[1] = x_cm; message.y_cm[1] = y_cm
            radio_pub.publish(message)

        def emit_vision():
            # 先让相机观测进入融合，再发激光雷达；否则两者同一瞬间到达时关联可能还没投票。
            emit_camera()
            wait(lambda: output(1) and output(1).valid
                 and output(1).source in (FusionTarget.SOURCE_CAMERA,
                                          FusionTarget.SOURCE_CAMERA_LIDAR),
                 what='camera observation before lidar')
            time.sleep(.03)
            emit_lidar()

        # 槽 1 是蓝方 2 号机器人；己方为红方时它就是无线电里的敌方目标。
        emit_vision()
        wait(lambda: output(1) and output(1).valid
             and output(1).source == FusionTarget.SOURCE_CAMERA_LIDAR, what='camera+lidar fused')
        check(abs(output(1).x_m - 5.05) < .2, 'camera and lidar both update the same filter')
        emit_radio()
        wait(lambda: output(1) and output(1).source == FusionTarget.SOURCE_RADIO, what='radio priority')
        check(abs(output(1).x_m - 10.) < 1e-3, 'valid radio position is used directly')
        time.sleep(.3)
        emit_vision()
        wait(lambda: output(1) and output(1).source == FusionTarget.SOURCE_CAMERA_LIDAR,
             what='radio expiry falls back to camera+lidar')
        time.sleep(.25)
        emit_camera()
        wait(lambda: output(1) and output(1).source == FusionTarget.SOURCE_CAMERA,
             what='lidar expiry falls back to camera only')
        time.sleep(.25)
        emit_lidar()
        wait(lambda: output(1) and output(1).source == FusionTarget.SOURCE_LIDAR,
             what='camera expiry can fall back to lidar only')
        time.sleep(.25)
        wait(lambda: output(1) and not output(1).valid, what='all sources expire')
        emit_camera()
        wait(lambda: output(1) and output(1).source == FusionTarget.SOURCE_CAMERA,
             what='camera reacquire')
        empty_camera = CameraObservationArray(); empty_camera.header.stamp = rospy.Time.now()
        camera_pub.publish(empty_camera); time.sleep(.03)
        empty_camera.header.stamp = rospy.Time.now()
        camera_pub.publish(empty_camera)
        wait(lambda: output(1) and not output(1).valid,
             what='camera miss frames limit stops output before time timeout')
    finally:
        stop(fusion_node)

    # GICP 自动定位：合成场地点云 + 已知雷达位姿，验证配准结果和 TF 方向。
    with tempfile.TemporaryDirectory() as temporary:
        points = []
        for x in np.arange(-5, 5.01, .4):
            for y in np.arange(-4, 4.01, .4):
                points.append((x, y, 0.))
        for x in np.arange(-5, 5.01, .4):
            for z in np.arange(.2, 2.01, .2):
                points += [(x, -4, z), (x, 4, z)]
        for y in np.arange(-4, 4.01, .4):
            for z in np.arange(.2, 2.01, .2):
                points += [(-5, y, z), (5, y, z)]
        for cx, cy in [(-2, -1), (2, 1.5)]:
            for dx in np.arange(-.5, .51, .2):
                for dy in np.arange(-.5, .51, .2):
                    for z in np.arange(0, 1.01, .2):
                        points.append((cx + dx, cy + dy, z))
        points = np.asarray(points)
        map_path = Path(temporary) / 'map.pcd'
        with open(map_path, 'w') as stream:
            stream.write('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n'
                         'COUNT 1 1 1\n')
            stream.write(f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                         f'POINTS {len(points)}\nDATA ascii\n')
            for point in points:
                stream.write(f'{point[0]} {point[1]} {point[2]}\n')
        yaw = math.radians(20.)
        rotation = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                             [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        translation = np.array([2., -1., 1.5])
        source = (points - translation) @ rotation  # R^T (p_map - t)
        rospy.set_param('/qa_gicp/localization', {
            'mode': 'gicp', 'input_topic': '/qa_gicp/raw',
            'gicp_map_pcd': str(map_path), 'gicp_accumulate_frames': 10,
            'gicp_angular_grid_deg': .5, 'gicp_voxel_size': .2,
            'gicp_max_correspondence_distance': 1.5, 'gicp_fitness_threshold': .05,
            'gicp_crop_min': [-1000, -1000, -1000],
            'gicp_crop_max': [1000, 1000, 1000],
            'gicp_initial_translation': [1.5, -.5, 1.2],
            'gicp_initial_rpy_deg': [0, 0, 15],
        })
        gicp_extrinsics = watch('/qa_gicp/extrinsics', TransformStamped)
        gicp_node = start(['rosrun', 'et3_localization', 'localization_node',
                           '__ns:=/qa_gicp', '__name:=localization'], 'gicp')
        gicp_raw = rospy.Publisher('/qa_gicp/raw', PointCloud2, queue_size=2)
        try:
            wait(lambda: gicp_raw.get_num_connections() > 0, what='gicp input subscriber')
            for _ in range(30):
                gicp_raw.publish(pc.create_cloud_xyz32(
                    Header(stamp=rospy.Time.now(), frame_id='ws_scan'),
                    source.tolist()))
                time.sleep(.08)
                if gicp_extrinsics:
                    break
            wait(lambda: gicp_extrinsics, what='gicp extrinsic')
            fitted = gicp_extrinsics[-1]
            position = fitted.transform.translation
            quaternion = fitted.transform.rotation
            fitted_yaw = math.degrees(math.atan2(
                2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                1 - 2 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)))
            check(fitted.header.frame_id == 'map' and fitted.child_frame_id == 'ws_scan'
                  and np.linalg.norm([position.x - translation[0],
                                      position.y - translation[1],
                                      position.z - translation[2]]) < .05
                  and abs(fitted_yaw - 20.) < 2.,
                  'gicp registration recovers T_map_lidar from field cloud')
        finally:
            stop(gicp_node)

    # 跨源身份关联：一条新轨迹同时落入两个相机槽的门限时，选择空间更近的一个。
    rospy.set_param('/qa_fusion_vote/fusion', {
        'publish_period_seconds': .02, 'prediction_horizon_seconds': 0.,
        'radio_uses_latest_measurement_directly': True,
        'radio_observation_timeout_seconds': .2, 'camera_observation_timeout_seconds': .5,
        'lidar_observation_timeout_seconds': .5,
        'radio_maximum_missed_frames': 2, 'camera_maximum_missed_frames': 5,
        'lidar_maximum_missed_frames': 5,
        'lidar_camera_time_window_seconds': .2, 'lidar_camera_gate_meters': .9,
        'association_history_length': 20,
        'process_noise_position': 10., 'process_noise_velocity': 100.,
        'initial_position_variance': 1., 'initial_velocity_variance': 9.,
        'camera_measurement_variance': 1., 'lidar_measurement_variance': .25,
        'radio_measurement_variance': .25, 'maximum_prediction_interval_seconds': .5,
        'default_self_color': 2, 'mirror_when_self_blue': True,
        'field_length_m': 28., 'field_width_m': 15.,
        'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
        'ignored_sentinel_x_cm': 2800, 'ignored_sentinel_y_cm': 1500,
        'robot_numbers': [1, 2, 3, 4, 5, 7],
    })
    vote_output = watch('/qa_fusion_vote/fusion/targets', FusionTargetArray)
    vote_camera = rospy.Publisher('/qa_fusion_vote/camera/observations', CameraObservationArray,
                                  queue_size=2)
    vote_lidar = rospy.Publisher('/qa_fusion_vote/tracks', TargetStateArray, queue_size=2)
    vote_match = rospy.Publisher('/qa_fusion_vote/radio/match_info', MatchInfo, queue_size=1)
    vote_node = start(['rosrun', 'et3_fusion', 'fusion', '__ns:=/qa_fusion_vote'], 'fusion_vote')
    try:
        wait(lambda: vote_camera.get_num_connections() > 0 and vote_lidar.get_num_connections() > 0
             and vote_match.get_num_connections() > 0, what='fusion vote subscribers')
        vote_info = MatchInfo(); vote_info.self_color = 2; vote_info.match_time = 0
        for _ in range(3):
            vote_match.publish(vote_info); time.sleep(.03)

        def vote_target(slot):
            for message in reversed(vote_output):
                for item in message.targets:
                    if item.target_id == slot:
                        return item
            return None

        camera_array = CameraObservationArray()
        camera_array.header.stamp = rospy.Time.now(); camera_array.header.frame_id = 'map'
        for robot_id, x in ((2, 5.0), (4, 5.6)):
            observation = CameraObservation()
            observation.header.stamp = camera_array.header.stamp
            observation.side = 0; observation.robot_id = robot_id; observation.class_id = 1
            observation.x_m = x; observation.y_m = 0.; observation.confidence = .9
            observation.position_valid = True
            camera_array.observations.append(observation)
        vote_camera.publish(camera_array)
        wait(lambda: vote_target(1) and vote_target(3) and vote_target(1).source == 3
             and vote_target(3).source == 3, what='two camera slots observed')
        lidar_array = TargetStateArray()
        lidar_array.header.stamp = rospy.Time.now(); lidar_array.header.frame_id = 'map'
        lidar_track = TargetState(); lidar_track.id = 77
        lidar_track.position.x = 5.5; lidar_track.position.y = 0.; lidar_track.position.z = 0.
        lidar_track.last_seen = lidar_array.header.stamp; lidar_track.last_source = 1
        lidar_track.predicted = False
        lidar_array.targets.append(lidar_track)
        vote_lidar.publish(lidar_array)
        wait(lambda: vote_target(3) and vote_target(3).source == 2,
             what='lidar votes for nearest camera slot')
        check(vote_target(1).source != 2,
              'nearer camera slot wins regardless of slot number order')

        # 两条轨迹最近的都是槽 1，但只有 5.22 m 的轨迹也能分给槽 3。
        def tracks_at(stamp, entries):
            array = TargetStateArray()
            array.header = Header(stamp=rospy.Time.now(), frame_id='map')
            for ident, x in entries:
                track = TargetState(id=ident, last_seen=stamp)
                track.position.x = x
                array.targets.append(track)
            vote_lidar.publish(array)

        tracks_at(rospy.Time.now(), [(78, 5.22), (79, 4.4)])
        wait(lambda: vote_target(1).source == 2 and vote_target(3).source == 2
             and vote_target(1).x_m < 4.9 and vote_target(3).x_m < 5.45,
             what='one-to-one assignment with competing tracks')
        check(True, 'two nearby camera identities get distinct lidar measurements')

        # 两个槽做完全相同的运动，相距 16 m。一个按时间到达，一个延迟到达。
        # 新相机位置已越过距离门限，必须按 last_seen 查历史才能匹配。
        def pair_camera(offset):
            frame = CameraObservationArray()
            frame.header = Header(stamp=rospy.Time.now(), frame_id='map')
            for robot, x, confidence in [(1, -4., .9), (3, 12., .9), (3, 21., .2)]:
                frame.observations.append(CameraObservation(
                    side=0, robot_id=robot, x_m=x + offset, position_valid=True,
                    confidence=confidence))
            vote_camera.publish(frame)
            return frame

        initial = pair_camera(0.)
        wait(lambda: vote_target(0).source == 3 and vote_target(2).source == 3,
             what='new slots before delayed lidar')
        check(abs(vote_target(2).x_m - 12.) < 1e-5, 'one observation per camera identity')
        stamp = initial.header.stamp + rospy.Duration(.005)
        tracks_at(stamp, [(80, -3.9)])
        wait(lambda: vote_target(0).source == 2, what='chronological reference')
        pair_camera(1.5)
        wait(lambda: vote_target(2).x_m > 12.5, what='second camera sample')
        tracks_at(stamp, [(81, 12.1)])
        wait(lambda: vote_target(2).source == 2, what='delayed lidar matched to camera history')
        first, second = vote_target(0), vote_target(2)
        check(abs(second.x_m - first.x_m - 16.) < 1e-4
              and abs(second.velocity_x_mps - first.velocity_x_mps) < 1e-4,
              'delayed and chronological fusion give identical position and velocity')
        vote_camera.publish(initial)
        tracks_at(stamp, [(81, 12.7)])
        time.sleep(.06)
        check(abs(vote_target(2).x_m - second.x_m) < 1e-5,
              'old camera frames and repeated lidar last_seen do not move the filter')
    finally:
        stop(vote_node)

    # camera_radio 模式：相机+无线电，不订阅/不使用激光雷达，无线电优先。
    rospy.set_param('/qa_fusion_radio/fusion', {
        'input_mode': 'camera_radio',
        'publish_period_seconds': .02, 'prediction_horizon_seconds': 0.,
        'radio_uses_latest_measurement_directly': True,
        'radio_observation_timeout_seconds': .2, 'camera_observation_timeout_seconds': .5,
        'lidar_observation_timeout_seconds': .5,
        'radio_maximum_missed_frames': 2, 'camera_maximum_missed_frames': 5,
        'lidar_maximum_missed_frames': 5,
        'lidar_camera_time_window_seconds': .2, 'lidar_camera_gate_meters': .9,
        'association_history_length': 20,
        'process_noise_position': 10., 'process_noise_velocity': 100.,
        'initial_position_variance': 1., 'initial_velocity_variance': 9.,
        'camera_measurement_variance': 1., 'lidar_measurement_variance': .25,
        'radio_measurement_variance': .25, 'maximum_prediction_interval_seconds': .5,
        'default_self_color': 2, 'mirror_when_self_blue': True,
        'field_length_m': 28., 'field_width_m': 15.,
        'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
        'ignored_sentinel_x_cm': 2800, 'ignored_sentinel_y_cm': 1500,
        'robot_numbers': [1, 2, 3, 4, 5, 7],
    })
    radio_only_output = watch('/qa_fusion_radio/fusion/targets', FusionTargetArray)
    radio_only_camera = rospy.Publisher('/qa_fusion_radio/camera/observations',
                                        CameraObservationArray, queue_size=2)
    radio_only_lidar = rospy.Publisher('/qa_fusion_radio/tracks', TargetStateArray,
                                       queue_size=2)
    radio_only_radio = rospy.Publisher('/qa_fusion_radio/radio/position', Position,
                                       queue_size=2)
    radio_only_match = rospy.Publisher('/qa_fusion_radio/radio/match_info', MatchInfo,
                                       queue_size=1)
    radio_only_node = start(['rosrun', 'et3_fusion', 'fusion',
                             '__ns:=/qa_fusion_radio'], 'fusion_camera_radio')
    try:
        wait(lambda: radio_only_camera.get_num_connections() > 0
             and radio_only_radio.get_num_connections() > 0
             and radio_only_match.get_num_connections() > 0,
             what='camera_radio fusion subscribers')
        info = MatchInfo(); info.self_color = 2; info.match_time = 0
        for _ in range(3):
            radio_only_match.publish(info); time.sleep(.03)

        def radio_target(slot):
            for message in reversed(radio_only_output):
                for item in message.targets:
                    if item.target_id == slot:
                        return item
            return None

        camera_array = CameraObservationArray()
        camera_array.header.stamp = rospy.Time.now(); camera_array.header.frame_id = 'map'
        observation = CameraObservation()
        observation.header.stamp = camera_array.header.stamp
        observation.side = 0; observation.robot_id = 2; observation.class_id = 1
        observation.x_m = 5.; observation.y_m = 0.; observation.confidence = .9
        observation.position_valid = True
        camera_array.observations.append(observation)
        radio_only_camera.publish(camera_array)
        wait(lambda: radio_target(1) and radio_target(1).source == 3,
             what='camera fallback in camera_radio mode')

        # 激光雷达轨迹在 camera_radio 模式下不应参与融合。
        lidar_array = TargetStateArray()
        lidar_array.header.stamp = rospy.Time.now(); lidar_array.header.frame_id = 'map'
        lidar_track = TargetState(); lidar_track.id = 91
        lidar_track.position.x = 5.; lidar_track.position.y = 0.
        lidar_track.last_seen = lidar_array.header.stamp; lidar_track.last_source = 1
        lidar_track.predicted = False
        lidar_array.targets.append(lidar_track)
        radio_only_lidar.publish(lidar_array)
        time.sleep(.15)
        check(radio_target(1).source == 3,
              'camera_radio mode ignores lidar tracks')

        position = Position(); position.header.stamp = rospy.Time.now()
        position.x_cm = [0] * 6; position.y_cm = [0] * 6
        position.x_cm[1] = 900; position.y_cm[1] = 0
        radio_only_radio.publish(position)
        wait(lambda: radio_target(1) and radio_target(1).source == 1,
             what='radio priority in camera_radio mode')
        check(radio_target(1).x_m > 8.5,
              'camera_radio mode uses radio position before camera')
    finally:
        stop(radio_only_node)

    # 雷达内部 KF 开关：true/false 都必须能启动、确认并发布轨迹。
    def run_tracker_test(namespace, use_internal_kf):
        rospy.set_param('/' + namespace + '/map_frame', 'map')
        rospy.set_param('/' + namespace + '/kalman_filter', {
            'use_internal_kf': use_internal_kf, 'min_confirm_hits': 1,
            'maximum_missed_frames': 2, 'reorder_delay': .02, 'publish_hz': 20,
        })
        tracks = watch('/' + namespace + '/tracks', TargetStateArray)
        node = start(['rosrun', 'et3_kalman', 'kalman_filter_node',
                      '__ns:=/' + namespace, '__name:=kalman_filter'], 'kf_' + namespace)
        publisher = rospy.Publisher('/' + namespace + '/detections/high', DetectionArray,
                                    queue_size=2)
        try:
            wait(lambda: publisher.get_num_connections() > 0,
                 what='tracker subscriber ' + namespace)
            for index in range(3):
                stamp = rospy.Time.now()
                message = DetectionArray()
                message.header.stamp = stamp; message.header.frame_id = 'map'
                message.window_start = stamp - rospy.Duration(.1)
                message.frame_count = 1; message.source = DetectionArray.HIGH
                detection = Detection()
                detection.position.x = 1. + .05 * index
                detection.position.y = 0.; detection.position.z = 0.
                detection.size.x = .5; detection.size.y = .5; detection.size.z = 1.
                detection.point_count = 10; detection.latest_stamp = stamp
                message.detections.append(detection)
                publisher.publish(message)
                time.sleep(.12)
            wait(lambda: tracks, what='tracker output ' + namespace)
            check(bool(tracks), 'internal KF ' + ('on' if use_internal_kf else 'off')
                  + ' publishes tracks')
        finally:
            stop(node)

    run_tracker_test('qa_kf_true', True)
    run_tracker_test('qa_kf_false', False)

    # 双频确认回归：两次低频命中、一次高频、一次应被高频抑制的低频框，
    # 窗口过去后再来一次独立低频命中。三种 KF 配置都必须只确认一条轨迹。
    def run_dual_frequency_test(namespace, internal_kf):
        settings = {
            'min_confirm_hits': 3, 'reorder_delay': .02, 'publish_hz': 20,
            'nms_distance_threshold': .7, 'nms_time_window': .1,
            'low_confirmation_gap': 1.5, 'high_confirmation_gap': .35,
            'low_lost_timeout': 3.0, 'high_lost_timeout': .8,
        }
        if internal_kf is not None:
            settings['use_internal_kf'] = internal_kf
        rospy.set_param('/' + namespace + '/map_frame', 'map')
        rospy.set_param('/' + namespace + '/kalman_filter', settings)
        tracks = watch('/' + namespace + '/tracks', TargetStateArray)
        node = start(['rosrun', 'et3_kalman', 'kalman_filter_node',
                      '__ns:=/' + namespace, '__name:=kalman_filter'],
                     'dual_' + namespace)
        high_pub = rospy.Publisher('/' + namespace + '/detections/high', DetectionArray,
                                   queue_size=2)
        low_pub = rospy.Publisher('/' + namespace + '/detections/low', DetectionArray,
                                  queue_size=2)

        def publish(source, x, y):
            stamp = rospy.Time.now()
            message = DetectionArray()
            message.header.stamp = stamp; message.header.frame_id = 'map'
            message.window_start = stamp - rospy.Duration(.1)
            message.frame_count = 1; message.source = source
            detection = Detection()
            detection.position.x = x; detection.position.y = y; detection.position.z = 0.
            detection.size.x = .5; detection.size.y = .5; detection.size.z = 1.
            detection.point_count = 10; detection.latest_stamp = stamp
            message.detections.append(detection)
            (high_pub if source == DetectionArray.HIGH else low_pub).publish(message)

        try:
            wait(lambda: high_pub.get_num_connections() > 0
                 and low_pub.get_num_connections() > 0,
                 what='dual-frequency subscriber ' + namespace)
            publish(DetectionArray.LOW, 2.0, 5.0); time.sleep(.04)
            publish(DetectionArray.LOW, 2.05, 5.0); time.sleep(.04)
            publish(DetectionArray.HIGH, 2.0, 5.0); time.sleep(.03)
            # 这一帧低频框与刚才的高频观测重叠，应被抑制，且不重置低频命中计数。
            publish(DetectionArray.LOW, 2.0, 5.0)
            time.sleep(.25)
            publish(DetectionArray.LOW, 2.05, 5.0)
            wait(lambda: any(message.targets for message in tracks),
                 what='dual-frequency confirmation ' + namespace)
            confirmed = [item for message in tracks for item in message.targets]
            check(len(confirmed) == 1,
                  'dual-frequency confirms one track with KF '
                  + ('on' if internal_kf is True else 'off' if internal_kf is False
                     else 'omitted'))
        finally:
            stop(node)

    run_dual_frequency_test('qa_dual_kf_on', True)
    run_dual_frequency_test('qa_dual_kf_off', False)
    run_dual_frequency_test('qa_dual_kf_default', None)

    # 参数错误应明确退出，不能带错误范围继续运行。
    rospy.set_param('/qa_invalid/map_frame','map')
    rospy.set_param('/qa_invalid/foreground_Kdtree/accumulated_hz',0.)
    p=start(['rosrun','et3_foreground','foreground_node','__ns:=/qa_invalid','__name:=foreground_Kdtree'],'invalid')
    wait(lambda:p.poll() is not None,what='invalid parameter failure')
    check(p.returncode != 0,'invalid accumulation frequency rejected at startup')
    print('ALL INTEGRATION CHECKS PASSED',flush=True)
finally:
    for p in reversed(processes):stop(p)
    for log in logs:log.close()
