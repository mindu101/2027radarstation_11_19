#!/usr/bin/env python3
# 来源：本工程在独立 Noetic Master 上用合成点云、检测帧及伪串口验证节点。
"""容器内 ROS 集成测试。独立 master 11339，不连接实机驱动，不改正式 YAML。"""
import json
import math
import os
import signal
import select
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
    from et3_serial_receiver.msg import MatchResult, MatchStatus
    from et3_vision_interface.msg import (CameraObservation, CameraObservationArray,
                                          FusionTarget, FusionTargetArray, MatchInfo)
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2 as pc
    from visualization_msgs.msg import MarkerArray
    from et3_radar_msgs.msg import (CloudWindow, Detection, DetectionArray, TargetState,
                                    TargetStateArray)
    rospy.init_node('et3_integration', anonymous=True, disable_signals=True)
    base = yaml.safe_load((ROOT / 'src/lidar/localization/config/radar.yaml').read_text())
    received = {}
    subscribers = []
    def watch(topic, cls):
        values = []
        received[topic] = values
        subscribers.append(rospy.Subscriber(topic, cls, lambda m: values.append(m), queue_size=200))
        return values

    cfg = yaml.safe_load(yaml.safe_dump(base))
    cfg['localization'].update(background_duration=.3, background_min_frames=3,
                               translation=[1., 2., 0.], rotation_rpy_deg=[0., 0., 90.],
                               input_topic='/qa/raw', background_voxel_size=0.)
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
            # 0x0201 帧由 radar_station_2027/tools/rm2027_protocol.py 生成，robot_id=101 即红方。
            robot_status = bytes.fromhex('a5 12 00 07 7c 01 02 65 11 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 73 fb')
            os.write(terminal, robot_status)
            wait(lambda: match_infos and match_infos[-1].self_color == 2,
                  what='robot status publishes self colour')
            referee_terminal, referee_slave = os.openpty()
            rospy.set_param('/qa_referee', {
                'device': os.ttyname(referee_slave), 'baud_rate': 115200,
                'field_frame': 'referee_field', 'position_timeout_seconds': .4,
                'report_period_seconds': .05, 'reconnect_delay_seconds': .05,
                'default_self_color': 2, 'mirror_when_self_blue': True,
                'field_length_m': 28., 'field_width_m': 15.,
                'field_to_map_yaw_deg': 0., 'field_to_map_x_m': 0., 'field_to_map_y_m': 0.,
            })
            map_markers = watch('/qa_referee/markers', MarkerArray)
            map_node = start(['rosrun', 'et3_serial_receiver', 'referee_map.py',
                              '__name:=qa_referee', 'fusion/targets:=/qa_referee/targets',
                              'radio/match_info:=/qa_referee/match_info'],
                             'referee_map')
            referee_targets = rospy.Publisher('/qa_referee/targets', FusionTargetArray, queue_size=1)
            referee_match = rospy.Publisher('/qa_referee/match_info', MatchInfo, queue_size=1)
            try:
                wait(lambda: map_markers, what='local referee map')
                wait(lambda: referee_targets.get_num_connections() > 0, what='referee fusion subscriber')
                info = MatchInfo(); info.self_color = 2; info.match_time = 0
                referee_match.publish(info)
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
                    referee_match.publish(info)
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

    # 相机桥：宿主 state.json -> CameraObservationArray，类别映射与快照超时。
    with tempfile.TemporaryDirectory() as temporary:
        state_path = Path(temporary) / 'state.json'
        rospy.set_param('/qa_camera_bridge/camera_bridge', {
            'state_file': str(state_path), 'poll_period_seconds': .02,
            'stale_after_seconds': .2, 'default_self_color': 2,
            'robot_numbers': [1, 2, 3, 4, 5, 7],
            'class_ids': {'blue': [0, 1, 2, 3, 5, 254], 'red': [6, 7, 8, 9, 11, 254]},
        })
        bridge_observations = watch('/qa_camera_bridge/camera/observations', CameraObservationArray)
        bridge = start(['rosrun', 'et3_camera_bridge', 'camera_bridge.py',
                        '__ns:=/qa_camera_bridge', '__name:=camera_bridge',
                        'match_info:=/qa_camera_bridge/match_info'], 'camera_bridge')
        try:
            time.sleep(.2)
            state_path.write_text(json.dumps({
                'sequence': 1, 'timestamp_ms': int(time.time() * 1000),
                'targets': [{'track_id': 9, 'class_id': 7, 'confidence': .9,
                             'class_confidence': .8, 'position': [3.0, 4.0]}]}))
            wait(lambda: bridge_observations and bridge_observations[-1].observations,
                 what='camera bridge observation')
            observation = bridge_observations[-1].observations[0]
            check((observation.side, observation.robot_id, observation.x_m, observation.y_m,
                   observation.position_valid) == (2, 2, 3.0, 4.0, True),
                  'camera class id maps to red robot 2 in map metres')
            state_path.write_text(json.dumps({
                'sequence': 2, 'timestamp_ms': int((time.time() - 1.0) * 1000),
                'targets': [{'track_id': 9, 'class_id': 7, 'position': [3.0, 4.0]}]}))
            wait(lambda: bridge_observations and not bridge_observations[-1].observations,
                 what='stale camera snapshot publishes empty observation array')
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
