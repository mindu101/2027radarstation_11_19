#!/usr/bin/env python3
"""容器内 ROS 集成测试。独立 master 11339，不连接实机驱动，不改正式 YAML。"""
import os
import signal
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
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs import point_cloud2 as pc
    from visualization_msgs.msg import MarkerArray
    from et3_radar_msgs.msg import CloudWindow, Detection, DetectionArray, TargetStateArray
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
    pipeline = start(['roslaunch', '--port='+str(PORT), 'et3_localization', 'radar.launch', 'config:='+str(config)], 'pipeline')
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
    check(any(m.ns=='velocity' and len(m.points)==2 for a in topics['markers/tracks'] for m in a.markers), 'KF velocity arrows in map')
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
    def obs(pub, source, x=None, stamp=None, support=None):
        message = DetectionArray()
        message.header = Header(stamp=stamp or rospy.Time.now(), frame_id='map')
        message.source = source
        message.window_start = support or message.header.stamp
        message.frame_count = 1
        if x is not None:
            detection = Detection()
            detection.position.x = x
            detection.position.z = .3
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
    for i in range(35):
        obs(pubs[0],0,2.+i*.05+(.012 if i%2 else -.012));time.sleep(.1)
    wait(lambda:any(m.targets for m in values),what='motion estimate')
    state=next(m.targets[0] for m in reversed(values) if m.targets)
    check(.25<state.velocity.x<.75,'KF estimates ~0.5m/s motion from noisy positions')
    covariance=np.array(state.covariance).reshape(4,4)
    check(np.isfinite(covariance).all() and np.allclose(covariance,covariance.T) and np.linalg.eigvalsh(covariance).min()>0,
          'KF covariance is finite, symmetric and positive definite')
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
