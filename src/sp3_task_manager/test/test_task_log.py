"""任務紀錄（task_log.py，不需要 ROS）。

    cd ~/nstc/src/sp3_task_manager && python3 -m pytest test -q
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sp3_task_manager import task_log  # noqa: E402


def _rec(task_id='T1'):
    r = task_log.new_record(task_id, dry_run=['vision'], speed=30.0, tilt_deg=40.0)
    r.update(bottle_class='b1', arm_request='auto', place_target='tray_1', timeout_s=60.0,
             bottle_cm=np.array([37.512, 18.9, 85.8]), bottle_size_m=[0.0829, 0.0923])
    return r


def test_stage_times_first_entry_and_max_retry():
    r = _rec()
    task_log.mark_stage(r, 0, 0)
    t0 = r['stage_times']['0']
    task_log.mark_stage(r, 2, 1)
    task_log.mark_stage(r, 0, 1)          # 重試又進到 0：時間留第一次的
    task_log.mark_stage(r, 3, 0)
    assert r['stage_times']['0'] == t0
    assert set(r['stage_times']) == {'0', '2', '3'}
    assert r['retry_count'] == 1
    task_log.mark_stage(None, 1, 0)       # 沒有紀錄（測試區）不出錯


def test_finish_success_has_no_fail_stage():
    r = task_log.finish(_rec(), 'success', '', 'OK', stage=6, stage_name='退回')
    assert r['result'] == 'success' and r['fail_stage'] is None and r['error_code'] == ''
    assert r['duration_s'] >= 0


def test_finish_failed_records_stage():
    r = task_log.finish(_rec(), 'failed', 'MAN-E-004', '抓取失敗', stage=4, stage_name='驗證')
    assert (r['fail_stage'], r['fail_stage_name'], r['error_code']) == (4, '驗證', 'MAN-E-004')


def test_write_and_read_back(tmp_path):
    r1 = task_log.finish(_rec('T1'), 'success', '', 'OK task_id=T1', stage=6)
    r1['hold_mass'] = [120, 80, 0, 0, 0]
    r1['stage_times'] = {'0': 0.0, '6': 21.37}
    path = task_log.write(r1, str(tmp_path))
    r2 = task_log.finish(_rec('T2'), 'failed', 'MAN-E-004', '沒夾到, 有逗號 "引號"', stage=3, stage_name='抓取')
    assert task_log.write(r2, str(tmp_path)) == path          # 同一天同一個檔
    raw = open(path, 'rb').read()
    assert raw.startswith(b'\xef\xbb\xbf') and raw.count(b'\xef\xbb\xbf') == 1   # Excel 要的 BOM 只在開頭
    rows = task_log.read_csv(path)
    assert [r['task_id'] for r in rows] == ['T1', 'T2']
    assert list(rows[0].keys()) == task_log.FIELDS
    assert rows[0]['bottle_cm'] == [37.51, 18.9, 85.8]          # numpy 也寫得出來、取兩位
    assert rows[0]['hold_mass'] == [120, 80, 0, 0, 0]
    assert rows[0]['stage_times'] == {'0': 0.0, '6': 21.37}
    assert rows[0]['dry_run'] == ['vision']
    assert rows[1]['message'] == '沒夾到, 有逗號 "引號"'
    assert rows[1]['fail_stage'] == '3' and rows[1]['error_code'] == 'MAN-E-004'
    lines = open(path.replace('.csv', '.jsonl'), encoding='utf-8').read().splitlines()
    assert len(lines) == 2
    j = json.loads(lines[1])
    assert j['result'] == 'failed' and j['fail_stage'] == 3 and len(j['start_time']) == 19


def test_write_creates_dir_and_expands_user(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    path = task_log.write(task_log.finish(_rec(), 'canceled', '', '已取消', stage=2), '~/logs/sub')
    assert path.startswith(str(tmp_path)) and os.path.exists(path)
    assert task_log.read_csv(path)[0]['fail_stage_name'] == ''   # 沒給階段名
