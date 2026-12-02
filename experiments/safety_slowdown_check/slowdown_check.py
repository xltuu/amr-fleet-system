#!/usr/bin/env python3
"""안전 노드의 저속·정지가 걸린 순간에 실제 손님·다른 로봇이 옆에 있었는지 대조한다.

    python3 unconfirmed_check.py <실행 폴더>     # rosbag/(safety/status), gt_poses.jsonl이 있는 하네스 실행 폴더

- safety/status (10 Hz, 시뮬레이션 시각): detail 문장으로 규칙을 나눈다
- gt_poses.jsonl (tools/harness/record_gt_poses.py, 10 Hz): 그 시각의 로봇·손님 실제 위치
- 거리: 로봇 몸(0.565 x 0.537 m 사각형) 표면에서 손님(반경 0.2 m)·다른 로봇(같은 사각형을 원 0.28 m로 근사) 표면까지
"""
import bisect
import collections
import json
import math
import re
import sys
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

HALF_L, HALF_W, GUEST_R, ROBOT_R = 0.2825, 0.2685, 0.2, 0.28
run = Path(sys.argv[1])

gt = [json.loads(line) for line in (run / 'gt_poses.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
gt_t = [g['t'] for g in gt]


def body_gap(robot, x, y):
    """로봇 사각형 표면에서 점 (x, y)까지 거리."""
    rx, ry, yaw = robot[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = (x - rx) * c + (y - ry) * s, -(x - rx) * s + (y - ry) * c
    return math.hypot(max(abs(lx) - HALF_L, 0.0), max(abs(ly) - HALF_W, 0.0))


def guest_speed(i, gid):
    j = max(0, i - 5)
    a, b = gt[j]['guests'].get(gid), gt[i]['guests'].get(gid)
    if a is None or b is None or gt[i]['t'] <= gt[j]['t']:
        return 0.0
    return math.hypot(b[0] - a[0], b[1] - a[1]) / (gt[i]['t'] - gt[j]['t'])


def rule_of(detail):
    if '확정 전' in detail:
        return '움직이는 물체(확정 전) 저속 0.3'
    if '움직이는 장애물' in detail and '저속' in detail:
        return '움직이는 장애물 근접 저속 0.3'
    if '움직이는 장애물' in detail:
        return '움직이는 장애물 1 m 안 0.6'
    if 'TTC' in detail:
        return 'TTC'
    if '진행 경로' in detail and '밖' not in detail:
        return '진행 경로에 장애물 (정지)'
    if '근접' in detail:
        return '근접 (진행 경로 밖) 0.6'
    return detail[:20] or '제한 없음'


reader = SequentialReader()
reader.open(StorageOptions(uri=str(run / 'rosbag'), storage_id='sqlite3'), ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
last = {}
total = collections.Counter()
klass = collections.defaultdict(collections.Counter)
gaps = collections.defaultdict(list)
robot_time = collections.Counter()
while reader.has_next():
    topic, data, _ = reader.read_next()
    m = re.match(r'^/(amr_\d\d)/safety/status$', topic)
    if not m:
        continue
    msg = deserialize_message(data, get_message(types[topic]))
    rid = m.group(1)
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    prev = last.get(rid)
    last[rid] = (t, msg.detail, msg.level)
    if prev is None or not 0 < t - prev[0] < 1.0:
        continue
    dt, detail = t - prev[0], prev[1]
    rule = rule_of(detail) if prev[2] else '제한 없음'
    robot_time[rid] += dt
    total[rule] += dt
    if rule == '제한 없음':
        continue
    i = min(bisect.bisect_left(gt_t, prev[0]), len(gt) - 1)
    me = gt[i]['robots'].get(rid)
    if me is None:
        continue
    said = re.search(r'(\d+\.\d+) m', detail)
    said = float(said.group(1)) if said else 0.4
    guest = min(((body_gap(me, g[0], g[1]) - GUEST_R, gid) for gid, g in gt[i]['guests'].items()), default=(9.9, ''))
    other = min((body_gap(me, r[0], r[1]) - ROBOT_R for oid, r in gt[i]['robots'].items() if oid != rid), default=9.9)
    gaps[rule].append(max(guest[0], 0.0))
    near = said + 0.3            # 추적 위치 오차·모양 차이 여유
    if guest[0] <= near:
        k = '손님이 옆에 있고 걷는 중' if guest_speed(i, guest[1]) >= 0.2 else '손님이 옆에 있지만 서 있음'
    elif other <= near:
        k = '손님은 없고 다른 로봇이 옆'
    else:
        k = '옆에 아무도 없음'
    klass[rule][k] += dt

all_t = sum(robot_time.values())
print(f'로봇 시간 합 {all_t:.0f} s (시뮬레이션, 로봇 {len(robot_time)}대)')
print('\n규칙별 시간')
for rule, v in total.most_common():
    print(f'  {v:7.1f} s  {100 * v / all_t:5.1f} %  {rule}')
for rule in klass:
    v = total[rule]
    print(f'\n[{rule}] {v:.1f} s')
    for k, x in klass[rule].most_common():
        print(f'  {x:7.1f} s  {100 * x / v:5.1f} %  {k}')
    g = sorted(gaps[rule])
    if g:
        print(f'  가장 가까운 손님까지 거리: 중앙 {g[len(g) // 2]:.2f} m, 90 % {g[int(len(g) * 0.9)]:.2f} m')
