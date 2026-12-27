#!/usr/bin/env python3
"""離線驗證定位：重播錄檔的 /scan、/tf（只留 odom → 車身），同時開好幾個 AMCL（一半開著隨機撒點、一半關掉），看誰會跳掉。
模擬的 /odom 就是真值（地圖座標），所以誤差＝AMCL 位置 − /odom。
做法（VAR 環境變數，逗號分開）：now＝現在的設定；off＝不隨機撒點；filt＝不撒點＋濾掉行人的光達；skip＝不撒點＋光束略過；fskip＝兩個都用。
AMCL 的亂數種子固定 ⇒ 每個重複用不同的起始偏差（第 0 個沒有，其餘 3 cm、1.5°），同一號的各種做法起點相同。
用法：amcl_replay.py <布局> <種子> <批次> <組別> <輸出.json> [倍速=2] [每種幾個=3] [從第一次規劃後幾秒開始=0] [長度 s=999]
要先 source ROS 和 install；用自己的 ROS_DOMAIN_ID，不影響正在跑的模擬。"""
import csv, json, math, os, signal, subprocess, sys, tempfile, time
import numpy as np, yaml
os.environ.setdefault('ROS_DOMAIN_ID', '93')
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState

lay, k, B, C, out = sys.argv[1:6]
RATE, NR = float((sys.argv + ['2'])[6] if len(sys.argv) > 6 else 2), int(sys.argv[7]) if len(sys.argv) > 7 else 3
T0, LEN = (float(sys.argv[8]) if len(sys.argv) > 8 else 0.0), (float(sys.argv[9]) if len(sys.argv) > 9 else 999.0)
row = next(csv.DictReader(open(f'evaluation/results/{B}/{lay}_crossing_k{k}_{C}.csv')))
r = SequentialReader(); r.open(StorageOptions(uri=row['bag'], storage_id=''), ConverterOptions('cdr', 'cdr'))
VAR = os.environ.get('VAR', 'now,off,filt,skip,fskip').split(',')
TY = {'/scan': LaserScan, '/scan_filtered': LaserScan, '/tf': TFMessage, '/tf_static': TFMessage, '/odom': Odometry, '/plan': Path}
ev, st, od, tplan = [], [], [], None
st_of = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
while r.has_next():
    tp, d, w = r.read_next()
    if tp not in TY: continue
    m = deserialize_message(d, TY[tp])
    if tp == '/plan':
        if tplan is None: tplan = w * 1e-9
    elif tp == '/tf_static': st.append(m)
    elif tp == '/odom':
        p = m.pose.pose; od.append((st_of(m.header), p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w), w * 1e-9))
    elif tp == '/tf':
        t = [x for x in m.transforms if x.header.frame_id == 'odom']
        if t: ev.append((st_of(t[0].header), 'tf', TFMessage(transforms=t)))
    else: ev.append((st_of(m.header), 'scan' if tp == '/scan' else 'filt', m))
od = np.array(od); od = od[np.r_[True, np.diff(od[:, 0]) > 0]]
s0 = float(np.interp(tplan, od[:, 4], od[:, 0])) + T0; s1 = s0 + LEN
ev = sorted((e for e in ev if s0 - 1.0 <= e[0] <= s1), key=lambda e: e[0])
x0 = [float(np.interp(s0 - 1.0, od[:, 0], od[:, i])) for i in (1, 2, 3)]
cfg = yaml.safe_load(open('src/ammr_navigation/config/nav2_params.yaml'))['amcl']['ros__parameters']
tmp = tempfile.mkdtemp(prefix='amclr_'); procs, names = [], []
def start(cmd): procs.append(subprocess.Popen(cmd, stdout=open(f'{tmp}/{len(procs)}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True))
try:
    rclpy.init(); n = rclpy.create_node('amcl_replay')
    start(['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '-r', '__node:=ms93', '-p', f'yaml_filename:={os.getcwd()}/src/ammr_bringup/maps/{lay}.yaml', '-p', 'use_sim_time:=true'])
    LC = ['ms93']
    rng = np.random.default_rng(int(k))
    for i in range(NR):
        dx = rng.normal(0, [0.03, 0.03, math.radians(1.5)]) if i else np.zeros(3)
        for tag in VAR:
            c = dict(cfg, tf_broadcast=False, use_sim_time=True, set_initial_pose=True, initial_pose=dict(x=x0[0] + float(dx[0]), y=x0[1] + float(dx[1]), z=0.0, yaw=x0[2] + float(dx[2])))
            if tag != 'now': c.update(recovery_alpha_slow=0.0, recovery_alpha_fast=0.0)
            if 'skip' in tag: c.update(laser_model_type='likelihood_field_prob', do_beamskip=True, beam_skip_distance=0.5, beam_skip_threshold=0.3, beam_skip_error_threshold=0.9)
            if tag in ('filt', 'fskip'): c['scan_topic'] = '/scan_filtered'
            nm = f'{tag}{i}'; f = f'{tmp}/{nm}.yaml'; yaml.safe_dump({'/**': {'ros__parameters': c}}, open(f, 'w'))
            start(['ros2', 'run', 'nav2_amcl', 'amcl', '--ros-args', '-r', f'__node:={nm}', '--params-file', f, '-r', f'amcl_pose:=/{nm}/pose', '-r', f'particle_cloud:=/{nm}/pc', '-r', f'initialpose:=/{nm}/ip'])
            names.append(nm); LC.append(nm)
    pc = n.create_publisher(Clock, '/clock', 10); ps = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data); pf = n.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
    pt = n.create_publisher(TFMessage, '/tf', 100)
    pst = n.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    got = {q: [] for q in names}
    def cb(q):
        def f(m): got[q].append((st_of(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.covariance[0] + m.pose.covariance[7]))
        return f
    for q in names: n.create_subscription(PoseWithCovarianceStamped, f'/{q}/pose', cb(q), QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def clk(s): m = Clock(); m.clock.sec = int(s); m.clock.nanosec = int((s % 1) * 1e9); pc.publish(m)
    al = {}
    for m in st:
        for t in m.transforms: al[(t.header.frame_id, t.child_frame_id)] = t
    pst.publish(TFMessage(transforms=list(al.values())))
    for tr in (1, 3):                                                   # configure、activate
        for q in LC:
            c = n.create_client(ChangeState, f'/{q}/change_state')
            if not c.wait_for_service(20.0): raise RuntimeError(f'{q} 沒起來')
            rq = ChangeState.Request(); rq.transition.id = tr; fu = c.call_async(rq); te = time.time() + 20
            while not fu.done() and time.time() < te: clk(ev[0][0]); rclpy.spin_once(n, timeout_sec=0.02)
            if not (fu.done() and fu.result().success): raise RuntimeError(f'{q} 轉換 {tr} 失敗')
    w0 = time.time(); lastc = 0
    for s, tp, m in ev:
        dt = (s - ev[0][0]) / RATE - (time.time() - w0)
        if dt > 0: time.sleep(dt)
        if s - lastc > 0.01: clk(s); lastc = s
        (pt if tp == 'tf' else ps if tp == 'scan' else pf).publish(m); rclpy.spin_once(n, timeout_sec=0)
        for _ in range(4): rclpy.spin_once(n, timeout_sec=0)
    te = time.time() + 1.5
    while time.time() < te: rclpy.spin_once(n, timeout_sec=0.05)
    res = dict(lay=lay, k=int(k), B=B, C=C, rate=RATE, wall=round(time.time() - w0, 1), scans=sum(e[1] == 'scan' for e in ev), out={})
    for q in names:
        X = np.array(got[q]); e = np.hypot(X[:, 1] - np.interp(X[:, 0], od[:, 0], od[:, 1]), X[:, 2] - np.interp(X[:, 0], od[:, 0], od[:, 2])) if len(X) else np.array([np.nan])
        j = np.where(e > 1.0)[0]
        res['out'][q] = dict(n=len(X), med=round(float(np.median(e)), 3), end=round(float(e[-1]), 2), p95=round(float(np.percentile(e, 95)), 3), max=round(float(e.max()), 2), varmax=round(float(X[:, 3].max()), 3) if len(X) else None, lost_at=round(float(X[j[0], 0] - s0), 1) if len(j) else None)
    for t in VAR: v = [res['out'][f'{t}{i}'] for i in range(NR)]; print(lay, k, f'{t:6s}', '跳掉', sum(x['lost_at'] is not None for x in v), '中位', [x['med'] for x in v], '95%', [x['p95'] for x in v], '最大', [x['max'] for x in v])
    open(out, 'a').write(json.dumps(res, ensure_ascii=False) + '\n')
finally:
    for p in procs:
        try: os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError: pass
