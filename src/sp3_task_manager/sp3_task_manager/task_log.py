"""取放任務紀錄（OKR A1-2 Q2-8、A1-3 紀錄欄位；Q3 的 ≥20 次測試報告從這裡產生）。不依賴 ROS，方便單元測試。

每個 /manip/pick_place 任務結束（成功、失敗、取消）寫一筆，每天一組檔案：
    <dir>/tasks_YYYYMMDD.csv     一列一個任務，給 Excel 看（UTF-8 BOM；巢狀欄位寫成 JSON 字串）
    <dir>/tasks_YYYYMMDD.jsonl   一行一個任務，完整資料（之後跟總計畫的紀錄格式對齊時用這份轉）
網頁測試區的指令不記。欄位見 FIELDS；總計畫的任務資料紀錄格式出來後再對（OKR Q2-12）。
"""
import csv
import json
import os
import time

# CSV 欄位順序（JSONL 也是這些 key）
FIELDS = [
    'task_id', 'start_time', 'end_time', 'duration_s',
    'result',              # success / failed / canceled
    'error_code',          # MAN-E-00x，成功、取消為空
    'message',             # result.message
    'bottle_class', 'arm_request', 'arm_used', 'place_target', 'timeout_s',
    'retry_count',         # 抓取重試了幾次（0 = 第一次就成功或第一次就失敗收工）
    'fail_stage',          # 失敗、取消時在哪個階段（0 辨識～6 退回）；成功為空
    'fail_stage_name',
    'stage_times',         # {階段號: 第一次進入的時間（任務開始後幾秒）}
    'bottle_cm',           # 最後一次辨識到的藥瓶中心，量測座標 [前, 右, 高] cm
    'bottle_size_m',       # [直徑, 高] m
    'grasp_target_cm',     # 抓取時掌心的目標（量測座標，沒加實機高度補償）
    'grasp_palm_sim_cm',   # 到抓取位置時 MoveIt 模擬的掌心（URDF FK）
    'grasp_palm_real_cm',  # 到抓取位置時照實機馬達讀數算的掌心（看不到機構下垂；沒有實機 = 空）
    'grip_reason',         # handpackage 夾持結束的原因（哪幾根手指到門檻）
    'hold_mass',           # 抬起後五指壓力讀數
    'hold_base',           # 夾持開始時的壓力零點
    'hold_total',          # 扣掉零點的總和（≥ hold_min_mass 才算夾住）
    'tilt_deg', 'place_tilt_deg', 'speed',
    'dry_run',             # 哪幾段是模擬的（vision / arm / hand），空 = 全部實機
]

STAMP_FMT = '%Y-%m-%d %H:%M:%S'


def new_record(task_id='', **kw):
    """空白紀錄，開始時間 = 現在。其他欄位之後填。"""
    rec = {k: None for k in FIELDS}
    rec.update(task_id=task_id, start_time=time.time(), stage_times={}, retry_count=0)
    rec['_t0'] = time.monotonic()
    rec.update(kw)
    return rec


def mark_stage(rec, stage, retry=0):
    """進入某個階段：第一次進入記時間，retry 取最大的。"""
    if rec is None:
        return
    rec['stage_times'].setdefault(str(stage), round(time.monotonic() - rec['_t0'], 2))
    rec['retry_count'] = max(rec.get('retry_count') or 0, int(retry))


def finish(rec, result, error_code='', message='', stage=-1, stage_name=''):
    """任務結束：補結束時間、結果；失敗、取消時記停在哪個階段。"""
    rec['end_time'] = time.time()
    rec['duration_s'] = round(time.monotonic() - rec['_t0'], 2)
    rec['result'] = result
    rec['error_code'] = error_code or ''
    rec['message'] = message
    if result != 'success' and stage >= 0:
        rec['fail_stage'], rec['fail_stage_name'] = stage, stage_name
    return rec


def _round(v):
    if isinstance(v, float):
        return round(v, 2)
    if isinstance(v, (list, tuple)):
        return [_round(x) for x in v]
    if isinstance(v, dict):
        return {k: _round(x) for k, x in v.items()}
    if hasattr(v, 'tolist'):         # numpy
        return _round(v.tolist())
    return v


def to_row(rec):
    """紀錄 → JSONL 用的 dict（時間轉成字串、數字取兩位）。"""
    d = {k: _round(rec.get(k)) for k in FIELDS}
    for k in ('start_time', 'end_time'):
        if d[k] is not None:
            d[k] = time.strftime(STAMP_FMT, time.localtime(d[k]))
    return d


def csv_cell(v):
    if v is None:
        return ''
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, (list, dict)):
        return json.dumps(v, ensure_ascii=False)
    return str(v)


def write(rec, log_dir):
    """寫一筆（CSV 一列 + JSONL 一行）。回傳 CSV 路徑。檔案不存在就建，CSV 加表頭。"""
    log_dir = os.path.expanduser(log_dir)
    os.makedirs(log_dir, exist_ok=True)
    day = time.strftime('%Y%m%d', time.localtime(rec.get('start_time') or time.time()))
    row = to_row(rec)
    path_csv = os.path.join(log_dir, f'tasks_{day}.csv')
    new = not os.path.exists(path_csv) or os.path.getsize(path_csv) == 0
    with open(path_csv, 'a', encoding='utf-8-sig' if new else 'utf-8', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(FIELDS)
        w.writerow([csv_cell(row[k]) for k in FIELDS])
    with open(os.path.join(log_dir, f'tasks_{day}.jsonl'), 'a', encoding='utf-8') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    return path_csv


def read_csv(path):
    """讀回紀錄（給報告、測試用）：巢狀欄位轉回 list／dict。"""
    out = []
    with open(path, encoding='utf-8-sig', newline='') as f:
        for r in csv.DictReader(f):
            for k, v in r.items():
                if v[:1] in ('[', '{'):
                    try:
                        r[k] = json.loads(v)
                    except ValueError:
                        pass
            out.append(r)
    return out
