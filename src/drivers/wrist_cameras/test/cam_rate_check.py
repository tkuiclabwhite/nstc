#!/usr/bin/env python3
"""量兩腕 D435i 的實際頻率，順便看相機開著時其他東西有沒有被拖慢。只讀、不發任何東西。

    python3 ~/nstc/src/drivers/wrist_cameras/test/cam_rate_check.py --secs 60 --tag cam_only 2>&1 | tee ~/cam_rate_cam_only.log

量 camera_info（很小，不會像量大張影像那樣量不準），每秒記一次：
- 收到幾張（= 送到 ROS 的頻率）；--align 多量 aligned_depth_to_color
- 相機時間戳的間隔：> 1.5 個影格（30 fps 是 50 ms）= 相機那邊就掉了幾張
- realsense2_camera_node 各自的 CPU%（/proc，100% = 一顆核心）、系統 load
- 對照：driver 的 /joint_states（只算名字是馬達 ID 的那筆）、兩隻手 /cb_*_hand_state
最後印每個主題的 中位數／最低 10%／最低、掉幀數，CSV 存 ~/sp3_task_logs/cam_rate_<tag>_<時間>.csv。
"""
import argparse
import csv
import os
import statistics
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, JointState

CAMS = ('right_wrist_cam', 'left_wrist_cam')
STREAMS = ('color', 'depth')
CLK = os.sysconf('SC_CLK_TCK')


def rs_pids():
    """realsense2_camera_node 的 pid → 節點名（從命令列的 __node:= 找，找不到用 pid）。"""
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = f.read().decode(errors='ignore').split('\0')
        except OSError:
            continue
        if not args or not args[0].endswith('realsense2_camera_node'):
            continue
        name = next((a.split(':=', 1)[1] for a in args if a.startswith('__node:=')), pid)
        out[int(pid)] = name
    return out


def cpu_ticks(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            parts = f.read().rsplit(')', 1)[1].split()
        return int(parts[11]) + int(parts[12])      # utime + stime
    except OSError:
        return None


class Check(Node):
    def __init__(self, fps, streams):
        super().__init__('cam_rate_check')
        self.frame = 1.0 / fps
        self.count = defaultdict(int)
        self.drop = defaultdict(int)
        self.last_stamp = {}
        for cam in CAMS:
            for s in streams:
                key = f'{cam}/{s}'
                self.create_subscription(CameraInfo, f'/{cam}/{s}/camera_info',
                                         lambda m, k=key: self._info(k, m), qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._js, 50)
        for side in ('right', 'left'):
            self.create_subscription(JointState, f'/cb_{side}_hand_state',
                                     lambda m, k=f'hand_{side}': self._inc(k), 10)

    def _inc(self, key):
        self.count[key] += 1

    def _info(self, key, msg):
        self.count[key] += 1
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        prev = self.last_stamp.get(key)
        if prev is not None and t > prev:
            gap = t - prev
            if gap > 1.5 * self.frame:
                self.drop[key] += round(gap / self.frame) - 1
        self.last_stamp[key] = t

    def _js(self, msg):
        if msg.name and msg.name[0].isdigit():
            self.count['joint_states(driver)'] += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=60.0, help='量幾秒（預設 60）')
    ap.add_argument('--fps', type=float, default=30.0, help='相機設定的 fps（算掉幀用，預設 30）')
    ap.add_argument('--tag', default='run', help='存檔名稱用，例如 cam_only／system')
    ap.add_argument('--align', action='store_true', help='也量對齊後的深度（aligned_depth_to_color，launch 要 align:=true）')
    a = ap.parse_args()

    rclpy.init()
    streams = STREAMS + (('aligned_depth_to_color',) if a.align else ())
    node = Check(a.fps, streams)
    cam_keys = [f'{c}/{s}' for c in CAMS for s in streams]
    keys = cam_keys + ['joint_states(driver)', 'hand_right', 'hand_left']
    per_sec = defaultdict(list)
    drops = defaultdict(int)
    cpu = defaultdict(list)
    loads = []
    rows = []
    pids = rs_pids()
    prev_ticks = {p: cpu_ticks(p) for p in pids}
    print(f'realsense 節點：{pids or "沒找到（相機沒開？）"}；量 {a.secs:g} 秒（前 3 秒暖機不算）')

    start = time.monotonic()
    tick_t = start
    warm = 3.0
    while time.monotonic() - start < a.secs + warm:
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        if now - tick_t < 1.0:
            continue
        dt = now - tick_t
        tick_t = now
        counts = {k: node.count.pop(k, 0) / dt for k in keys}
        dropped = {k: node.drop.pop(k, 0) for k in keys}
        cur = rs_pids()
        cpu_now = {}
        for p, name in cur.items():
            t1, t0 = cpu_ticks(p), prev_ticks.get(p)
            if t1 is not None and t0 is not None:
                cpu_now[name] = (t1 - t0) / CLK / dt * 100
            prev_ticks[p] = t1
        load1 = os.getloadavg()[0]
        if now - start < warm:
            continue
        for k in keys:
            per_sec[k].append(counts[k])
            drops[k] += dropped[k]
        for n, v in cpu_now.items():
            cpu[n].append(v)
        loads.append(load1)
        rows.append({'t': round(now - start - warm, 1), 'load1': round(load1, 2),
                     **{k: round(counts[k], 1) for k in keys},
                     **{f'drop:{k}': dropped[k] for k in cam_keys},
                     **{f'cpu:{n}': round(v) for n, v in cpu_now.items()}})
        line = '  '.join(f'{k.replace("_wrist_cam", "").replace("aligned_depth_to_color", "align")} {counts[k]:5.1f}' for k in keys)
        print(f'{rows[-1]["t"]:5.0f}s load {load1:5.1f}  {line}  cpu ' +
              ' '.join(f'{n.replace("_wrist_cam", "")} {v:.0f}%' for n, v in cpu_now.items()), flush=True)

    print('\n==== 結果（每秒幾張：中位數／最低 10%／最低；掉幀 = 相機時間戳跳過的張數）')
    for k in keys:
        v = sorted(per_sec[k])
        if not v or max(v) == 0:
            print(f'{k:24s} 沒收到')
            continue
        p10 = v[max(0, int(len(v) * 0.1) - 1)]
        extra = f'  掉幀 {drops[k]}（{drops[k] / max(1, sum(v) + drops[k]) * 100:.0f}%）' if k in cam_keys else ''
        print(f'{k:24s} {statistics.median(v):5.1f} / {p10:5.1f} / {v[0]:5.1f}{extra}')
    for n, v in cpu.items():
        print(f'CPU {n:20s} 平均 {statistics.mean(v):4.0f}%  最高 {max(v):4.0f}%（100% = 一顆核心）')
    if loads:
        print(f'load 平均 {statistics.mean(loads):.1f}  最高 {max(loads):.1f}（{os.cpu_count()} 核）')

    out_dir = os.path.expanduser('~/sp3_task_logs')
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f'cam_rate_{a.tag}_{time.strftime("%Y%m%d_%H%M%S")}.csv')
    fields = sorted({f for r in rows for f in r}, key=lambda f: (f != 't', f != 'load1', f))
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(f'存檔 {path}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
