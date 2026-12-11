#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""夾持測試自動記錄（Q2-6，TEST_Q2.md 第 4 組；2026-12-08 使用者要的：「我只負責夾」）。

在旁邊聽 /hand/status：網頁（或任何人）每做完一次夾持，就自動記一列 —— 壓力零點、結束原因、
哪根手指觸發、花多久、結束時的位置與壓力；夾完後再看 HOLD 秒壓力（這段時間輕拉瓶子），
記下扣掉零點的總和一開始多少、最低多少、最後多少，掉多少 %（滑了壓力會掉）。

藥瓶照排程自動輪：每隻手 b1 × 3 → b2 × 3 → b4 × 3（--bottles、--repeat 可以改），
每次記完印「下一次：右手 b2 第 1 次」。在這個終端打字（再按 Enter）可以改：
    b1 / b2 / b4 …   兩隻手跳到這瓶的第 1 次（之後照排程往下；排程外的瓶子只用一次）
    x                上一列作廢（夾壞了重來；CSV 的 void 欄填 1，不刪）
    q                結束

壓感要常駐訂閱才看得到夾完之後的壓力，所以一開始會送 {'cmd':'touch','on':true}，結束時關掉
（常駐訂閱時 handpackage 的控制迴路會稍微鈍一點；跑任務管理時不要開這支，它的抬起檢查會把常駐關掉）。

輸出 ~/sp3_task_logs/grip_YYYYMMDD.csv（UTF-8 BOM，Excel 直接開）。

用法（手的系統開著時，另開終端）：
    python3 ~/nstc/src/handpackage/test/record_grip.py
"""
import argparse
import csv
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

FINGERS = ['thumb', 'index', 'middle', 'ring', 'little']
SIDE_ZH = {'right': '右手', 'left': '左手'}
HOLD_MIN = 100     # 跟任務管理 hand.hold_min_mass 一樣：扣掉零點的總和 ≥ 這個才算夾著
FIELDS = ['time', 'hand', 'bottle', 'trial', 'mode', 'threshold', 'relax', 'base', 'reason', 'trigger', 'duration_s',
          'end_position', 'end_mass', 'net_total_end', 'hold_net_first', 'hold_net_min', 'hold_net_last',
          'hold_drop_pct', 'held', 'void', 'note']


class Recorder(Node):
    def __init__(self, args):
        super().__init__('grip_recorder')
        self.args = args
        self.pub = self.create_publisher(String, '/hand/cmd', 10)
        self.create_subscription(String, '/hand/status', self._on_status, 10)
        self.lock = threading.Lock()
        self.status = None
        self.active = False
        self.cur = None               # 進行中的這次：{t0, hands, mode, threshold, base}
        self.holding = []             # 夾完在看壓力的：[{row, side, base, t_end, samples}]
        self.count = {'right': 0, 'left': 0}
        self.override = {}            # side -> 打字指定的下一瓶
        self.last_rows = []
        day = time.strftime('%Y%m%d')
        d = os.path.expanduser(args.dir)
        os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, f'grip_{day}.csv')
        # 欄位改過（例如 12-08 加 relax）而當天的檔案是舊欄位：另開一個檔，不要接在舊表頭下面（欄位會錯開）
        n = 1
        while os.path.exists(self.path) and os.path.getsize(self.path) > 0:
            with open(self.path, encoding='utf-8-sig', newline='') as f:
                if next(csv.reader(f), None) == FIELDS:
                    break
            n += 1
            self.path = os.path.join(d, f'grip_{day}_{n}.csv')
        self.create_timer(0.5, self._keep_touch)
        self._touch_sent = 0.0

    # ---- 排程 ----
    def next_bottle(self, side):
        if side in self.override:
            return self.override[side], None
        i = self.count[side]
        bs = self.args.bottles
        k = i // self.args.repeat
        return (bs[k] if k < len(bs) else bs[-1]), i % self.args.repeat + 1

    def say_next(self):
        parts = []
        for s in self.args.hands:
            b, n = self.next_bottle(s)
            parts.append(f'{SIDE_ZH[s]} {b}' + (f' 第 {n} 次' if n else ''))
        print('  下一次：' + '；'.join(parts), flush=True)

    # ---- 壓感常駐 ----
    def send(self, d):
        self.pub.publish(String(data=json.dumps(d)))

    def _keep_touch(self):
        s = self.status
        if s is not None and not s.get('touch_hold') and time.time() - self._touch_sent > 2.0:
            self.send({'cmd': 'touch', 'on': True})
            self._touch_sent = time.time()

    # ---- 狀態 ----
    def _on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.status = s
            g = s.get('grip') or {}
            now = time.time()
            if g.get('active'):
                if not self.active:
                    self.cur = {'t0': now, 'hands': list(g.get('hands') or []), 'mode': g.get('mode'),
                                'threshold': g.get('threshold'), 'base': {}}
                    print(f'\n夾持開始：{"、".join(SIDE_ZH.get(h, h) for h in self.cur["hands"])}', flush=True)
                for side, b in (g.get('base') or {}).items():
                    if b:
                        self.cur['base'][side] = b
                self.active = True
            elif self.active:
                self.active = False
                self._grip_end(g, s, now)
            self._hold_tick(s, now)

    def _grip_end(self, g, s, now):
        cur = self.cur or {'t0': now, 'hands': [], 'base': {}}
        reason = g.get('reason', '')
        base_all = dict(cur['base'])
        base_all.update({k: v for k, v in (g.get('base') or {}).items() if v})
        hands = cur['hands'] or [h for h in ('right', 'left') if f'{h}:' in reason]
        for side in hands:
            part = next((p.strip() for p in reason.split('；') if p.strip().startswith(f'{side}:')), reason)
            hit = (g.get('hit') or {}).get(side) or []
            trig = [FINGERS[i] for i, v in enumerate(hit) if v and i < len(FINGERS)]
            h = (s.get('hands') or {}).get(side) or {}
            mass = h.get('mass')
            base = base_all.get(side)
            bottle, trial = self.next_bottle(side)
            if self.override.pop(side, None) is None:
                self.count[side] += 1          # 臨時指定的那瓶不佔排程
            row = {
                'time': time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(cur['t0'])),
                'hand': side, 'bottle': bottle, 'trial': trial or '',
                'mode': g.get('mode', cur.get('mode')), 'threshold': g.get('threshold', cur.get('threshold')),
                'relax': (g.get('relax') or {}).get(side, 0),
                'base': base, 'reason': part, 'trigger': trig,
                'duration_s': round(now - cur['t0'], 2),
                'end_position': h.get('position'), 'end_mass': mass,
                'net_total_end': self._net_total(mass, base),
                'void': '', 'note': '',
            }
            self.holding.append({'row': row, 'side': side, 'base': base, 't_end': now, 'samples': []})
            print(f'  {SIDE_ZH.get(side, side)} {bottle}：{part}｜零點 {base}｜結束壓力 {mass}'
                  f'｜扣零點總和 {row["net_total_end"]}｜看 {self.args.hold:g} 秒壓力（可以輕拉）…', flush=True)

    @staticmethod
    def _net_total(mass, base):
        if not mass:
            return None
        base = base or [0] * len(mass)
        return sum(m - b for m, b in zip(mass, base))

    def _hold_tick(self, s, now):
        keep = []
        for hd in self.holding:
            mass = ((s.get('hands') or {}).get(hd['side']) or {}).get('mass')
            v = self._net_total(mass, hd['base'])
            if v is not None:
                hd['samples'].append(v)
            if now - hd['t_end'] >= self.args.hold:
                self._write(hd)
            else:
                keep.append(hd)
        self.holding = keep

    def _write(self, hd):
        row, sm = hd['row'], hd['samples']
        if sm:
            first, low, last = sm[0], min(sm), sm[-1]
            row.update(hold_net_first=first, hold_net_min=low, hold_net_last=last,
                       hold_drop_pct=round(100.0 * (first - low) / first, 1) if first > 0 else '',
                       held=1 if last >= HOLD_MIN else 0)
            if not hd['base']:                 # 沒開始閉合（零點不合理、等不到壓力）：沒有零點，總和沒意義
                row.update(hold_net_first='', hold_net_min='', hold_net_last='', hold_drop_pct='', held='')
        else:
            row.update(hold_net_first='', hold_net_min='', hold_net_last='', hold_drop_pct='', held='')
        new = not os.path.exists(self.path) or os.path.getsize(self.path) == 0
        with open(self.path, 'a', encoding='utf-8-sig' if new else 'utf-8', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(FIELDS)
            w.writerow([json.dumps(row.get(k), ensure_ascii=False) if isinstance(row.get(k), (list, dict))
                        else ('' if row.get(k) is None else row.get(k)) for k in FIELDS])
        self.last_rows.append(row)
        held = {1: '夾著', 0: '沒夾住'}.get(row['held'], '沒有開始閉合／沒有壓力資料')
        print(f'  記好了：{SIDE_ZH.get(hd["side"])} {row["bottle"]}｜{held}'
              f'（總和 一開始 {row["hold_net_first"]}、最低 {row["hold_net_min"]}、最後 {row["hold_net_last"]}，'
              f'掉 {row["hold_drop_pct"]}%）', flush=True)
        self.say_next()

    def void_last(self):
        """上一列作廢：CSV 再補一列同樣內容、void=1（不改舊列，Excel 篩 void 就好）。次數退回。"""
        with self.lock:
            if self.holding or self.active:
                print('  這次還沒記好（夾持中或在看壓力），等「記好了」出來再打 x', flush=True)
                return
            if not self.last_rows:
                print('  還沒有記錄可以作廢', flush=True)
                return
            row = dict(self.last_rows.pop())
            row['void'] = 1
            row['note'] = '作廢（上一列同一次）'
            with open(self.path, 'a', encoding='utf-8', newline='') as f:
                csv.writer(f).writerow([json.dumps(row.get(k), ensure_ascii=False) if isinstance(row.get(k), (list, dict))
                                        else ('' if row.get(k) is None else row.get(k)) for k in FIELDS])
            if row['trial']:                   # 排程裡的才退回（臨時指定的沒佔排程）
                self.count[row['hand']] = max(0, self.count[row['hand']] - 1)
            print(f'  作廢：{SIDE_ZH.get(row["hand"])} {row["bottle"]} {row["time"]}', flush=True)
            self.say_next()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bottles', default='b1,b2,b4', help='每隻手依序測的藥瓶（逗號分隔）')
    ap.add_argument('--repeat', type=int, default=3, help='每瓶幾次')
    ap.add_argument('--hands', default='right,left', help='排程印哪幾隻手')
    ap.add_argument('--hold', type=float, default=5.0, help='夾完之後看幾秒壓力（這段時間輕拉）')
    ap.add_argument('--dir', default='~/sp3_task_logs', help='CSV 放哪')
    args = ap.parse_args()
    args.bottles = [b.strip() for b in args.bottles.split(',') if b.strip()]
    args.hands = [h.strip() for h in args.hands.split(',') if h.strip()]

    rclpy.init()
    node = Recorder(args)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(f'記錄到 {node.path}\n打 b1/b2/b4 改下一瓶、x 上一列作廢、q 結束', flush=True)
    t0 = time.time()
    while node.status is None and time.time() - t0 < 5.0:
        time.sleep(0.1)
    if node.status is None:
        print('5 秒沒收到 /hand/status —— handpackage 有開嗎？（ROS_DOMAIN_ID 一樣嗎？）繼續等…', flush=True)
    node.say_next()
    try:
        for line in sys.stdin:
            cmd = line.strip()
            if cmd == 'q':
                break
            if cmd == 'x':
                node.void_last()
            elif cmd:
                with node.lock:
                    for s in args.hands:
                        if cmd in args.bottles:          # 排程裡的瓶子：跳到那瓶第 1 次，之後照排程往下
                            node.count[s] = args.bottles.index(cmd) * args.repeat
                            node.override.pop(s, None)
                        else:                            # 排程外的：只有下一次用這瓶
                            node.override[s] = cmd
                node.say_next()
    except KeyboardInterrupt:
        pass
    finally:
        node.send({'cmd': 'touch', 'on': False})
        time.sleep(0.3)
        print(f'\n結束，記錄在 {node.path}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
