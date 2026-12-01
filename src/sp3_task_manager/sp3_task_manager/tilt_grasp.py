"""從上方抓時手腕往下彎（傾斜夾取，2026-12-01 使用者要的）。純計算（numpy + armpackage 的 kinematics），方便單元測試。

為什麼：靈巧手只有大拇指能側擺，其他四指只能直彎；掌心正朝下夾藥罐有機率失敗，使用者實機試過四指往下 30～45° 比較好夾。

角度怎麼定義：手掌先照現在的「從上方」擺（掌心朝下、手指水平），再繞手掌的左右軸讓指尖往下 tilt 度
（= 第 7 軸 *wrist1Joint 的方向，它的轉軸剛好是手掌左右軸）。主控只給角度，最後的姿態由程式算：
- 掌心點還是在瓶蓋正上方（水平位置不動），高度 = 現在的 palm_gap_cm + 傾斜要多抬的（extra_height_m）+ grasp.tilt_extra_cm。
  為什麼不能「停在現在的位置再把手腕彎下去」：掌心點在第 7 軸前方 13.6 cm、指尖約 24 cm，
  彎 30° 掌心會往下 6.5 cm、指尖往下約 12 cm（45°：9 cm、17 cm），藥罐才 8～9 cm 高，手掌壓進瓶蓋、指尖撞桌子。
- 要多抬多少：用手的外形（手指伸直，demo_poses.hand_in_palm）算「手離瓶子 1 cm 時掌心要在瓶頂上方多高」，
  傾斜的減掉 0° 的（0° 維持現在調好的 palm_gap_cm）。手指張開的實際形狀跟 URDF 不一樣，所以留 tilt_extra_cm 讓人實測微調。
- 手指的水平朝向（掌心朝下時手指指哪）不影響夾法（藥罐是圓的），但手臂到不到得了要看它
  （掌心朝下時手指能轉的範圍很窄，見 CLAUDE.md pose_demo 一節）→ 用跟 moveit_bridge 一樣的 IK 找到得了的（find_yaws）。
  原本 36 個方向一個一個解（feasible_yaws，留著當對照），.200 忙的時候一次要 15～22 秒（2026-12-01 實測）；
  find_yaws 先用 IK 的 axis 模式直接解出一個到得了的方向，再往兩邊每 10° 接著解，.200 上 0.5～1 秒。
"""
import copy
import os
import sys

import numpy as np
import yaml

from sp3_task_manager import demo_poses as dp
from sp3_task_manager import grasp_plan as gp

DOWN = np.array([0.0, 0.0, -1.0])
UP = np.array([0.0, 0.0, 1.0])
MAX_TILT = 60.0          # 手腕往下最多幾度（網頁欄位、/manip/tilt 的上限）
YAW_STEP = 10.0          # 手指水平朝向每幾度試一次
TRY_YAWS = 4             # 送給 moveit_bridge 最多試幾個朝向（被拒絕就換下一個）
HAND_GAP_M = 0.01        # 算「要多抬多少」時，手離瓶子多遠
# 掃手指朝向時 IK 早一點放棄（到不了的朝向每個起點都要跑到放棄，最花時間）。2026-12-01 離線比 18 種擺法：
# 預設（stall 20、200 次）每個 2.4 秒（.200 上 9～10 秒）；這組 1.4 秒，第一個試的朝向 18 種都一樣，只少找到 2 個邊上的朝向
SCAN_IK = {'stall': 8, 'iters': 120}
N_START = 4              # find_yaws：axis 模式最多找幾個不同的起始方向（可行範圍可能分成兩段）


def tilted_R(arm, tilt_deg, fingers_deg):
    """掌心朝下、手指水平朝 fingers_deg（demo_poses.palm_R 的定義：0 = 朝前、+ = 往外側）→ 指尖往下 tilt_deg。
    回傳手掌姿態（base_link 3×3，欄 = 掌心朝向、手掌左右、手指方向；同 moveit_bridge palm_R_fingers）。"""
    R = dp.palm_R(arm, DOWN, fingers_deg)
    a, z = R[:, 0], R[:, 2]
    t = np.radians(tilt_deg)
    z2 = np.cos(t) * z + np.sin(t) * a          # 手指往掌心那側（往下）轉
    a2 = np.cos(t) * a - np.sin(t) * z          # 掌心跟著往手腕那側翹
    return np.column_stack([a2, np.cross(z2, a2), z2])


def standoff_top_m(hand, arm, tilt_deg, size_m, gap_m=HAND_GAP_M):
    """手（hand = demo_poses.hand_in_palm，掌心座標）離藥瓶 gap 時，掌心要在瓶頂正上方多高（m）。
    藥瓶 size_m = (直徑, 直徑, 高)，直立。手指水平朝向不影響（圓柱對垂直軸對稱），用 0。"""
    h = float(size_m[2])
    obj = gp.bottle_obstacle('t', [0.0, 0.0, -h / 2], size_m, 0.0)      # 瓶頂在原點
    return dp.standoff(np.zeros(3), UP, tilted_R(arm, tilt_deg, 0.0), hand, obj, gap_m)


def extra_height_m(hand, arm, tilt_deg, size_m, gap_m=HAND_GAP_M):
    """傾斜比正上方（0°）多抬多少（m，≥ 0）。0° 時是 0（維持現在的 palm_gap_cm）。"""
    if tilt_deg <= 0:
        return 0.0
    return max(0.0, standoff_top_m(hand, arm, tilt_deg, size_m, gap_m) - standoff_top_m(hand, arm, 0.0, size_m, gap_m))


def _circ(a, b):
    """兩個角度（度）差多少，0～180。"""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def order_yaws(ok, step=YAW_STEP, pref=None, n=TRY_YAWS):
    """到得了的手指朝向（度，每 step 一個）→ 要依序試的 n 個。
    pref 有給：離 pref 近的先。沒給：最長的那一段連續可行範圍的中間先（離關節極限最遠），再往兩邊；
    挑出來的彼此至少差 2 個 step（只差一點點的被拒絕，旁邊那個多半也不行）。"""
    ok = sorted({round(float(y) % 360.0, 6) for y in ok})
    if not ok:
        return []
    if pref is not None:
        center = float(pref)
    else:
        s = set(ok)
        best, center = -1, ok[0]
        for y in ok:                                    # 每一段從「前一格不可行」的地方開始數
            if round((y - step) % 360.0, 6) in s and len(s) * step < 360.0:
                continue
            run = [y]
            while round((run[-1] + step) % 360.0, 6) in s and len(run) * step < 360.0:
                run.append(round((run[-1] + step) % 360.0, 6))
            if len(run) > best:
                best, center = len(run), (y + (len(run) - 1) * step / 2.0) % 360.0
    out = []
    for y in sorted(ok, key=lambda v: _circ(v, center)):
        if all(_circ(y, o) >= 2 * step - 1e-6 for o in out):
            out.append(y)
        if len(out) >= n:
            break
    return [((y + 180.0) % 360.0) - 180.0 for y in out]      # -180～180


def feasible_yaws(ik, arm, points_m, tilt_deg, seeds, step=YAW_STEP, ik_kw=None):
    """（完整掃一圈：36 個方向一個一個解，慢；任務管理用 find_yaws，這個留著當對照、單元測試比對）
    points_m（base_link m，模擬的目標：已經加上高度補償）每一點都解得出 IK 的手指朝向（度）。
    ik = armpackage kinematics.ChainIK（跟 moveit_bridge 同樣的關節範圍，見 load_kinematics）。
    先解第一點（通常是抓取位置），解得出才用那組解當起點解其他點。ik_kw 預設 SCAN_IK（早一點放棄）。"""
    kw = SCAN_IK if ik_kw is None else ik_kw
    out = []
    for yaw in np.arange(-180.0, 180.0, step):
        R = tilted_R(arm, tilt_deg, yaw)
        q_prev, ok = None, True
        for p in points_m:
            s = ([q_prev] if q_prev is not None else []) + list(seeds)
            sols = ik.solve_many(np.asarray(p, float), s, R=R, max_sols=1, **kw)
            if not sols:
                ok = False
                break
            q_prev = sols[0]
        if ok:
            out.append(float(yaw))
    return out


def _wrap(deg):
    """角度換到 -180～180（不含 180）。"""
    return ((deg + 180.0) % 360.0) - 180.0


def yaw_of_R(arm, tilt_deg, R):
    """手掌姿態 R（欄 = 掌心、手掌左右、手指；手腕往下 tilt_deg）→ tilted_R 的手指朝向（度）。
    tilted_R(arm, t, ψ) = 繞垂直軸轉 ±ψ × tilted_R(arm, t, 0)（左右手正負號不同），手掌左右軸一直是水平的，用它比。"""
    y0 = tilted_R(arm, tilt_deg, 0.0)[:, 1]
    y90 = tilted_R(arm, tilt_deg, 90.0)[:, 1]
    sgn = 1.0 if np.cross(y0, y90)[2] > 0 else -1.0
    y = np.asarray(R, float)[:, 1]
    return _wrap(sgn * float(np.degrees(np.arctan2(np.cross(y0, y)[2], y0 @ y))))


def axis_ik(ik, tilt_deg):
    """同一條手臂的 IK，工具座標繞手掌左右軸（Y）轉 -tilt：新的 +X = 手上 (cos t, 0, sin t) 這根軸。
    「手腕往下 t、手指朝哪都可以」= 這根軸朝正下方（tilted_R 的 cos t·掌心 + sin t·手指 = 原本的正下方），
    所以 ChainIK 的 axis 模式（工具 +X 對準 axis、繞它轉多少都可以）用 axis=DOWN 一次就解得出來。
    不改 armpackage 的 kinematics.py：複製一份 IK，只換 T_tool。"""
    t = -np.radians(tilt_deg)
    T = np.eye(4)
    T[:3, :3] = [[np.cos(t), 0.0, np.sin(t)], [0.0, 1.0, 0.0], [-np.sin(t), 0.0, np.cos(t)]]
    ik2 = copy.copy(ik)
    ik2.T_tool = ik.T_tool @ T
    return ik2


def find_yaws(ik, arm, points_m, tilt_deg, seeds, step=YAW_STEP, ik_kw=None, n_start=N_START):
    """跟 feasible_yaws 一樣回傳「每一點都解得出 IK 的手指朝向（度，每 step 一個）」，但不用 36 個方向都試：
    1. 第一點用 axis_ik（手指朝向不限）從 seeds 解，解出來的手指朝向就是一個到得了的方向（最多找 n_start 個不同的，
       可行範圍可能分成兩段）；一個都解不出來 = 手指朝哪都到不了，馬上回 []。
    2. 從每個起始方向往兩邊每 step 接著解：每一點用「旁邊那個方向同一點的解」、「這個方向上一點的解」當起點
       （跟旁邊的解很接近，解得出來的幾次就收斂），解不出來就停。
    2026-12-01 離線比 96 種擺法：第一個要試的方向 80 種跟完整掃描一樣，10 種是可行範圍分兩段、先試另一段（也到得了），
    沒有完整掃描找得到、這裡找不到的；快 11 倍（到不了的快 40 倍）。.200 上一次 0.5～1 秒（完整掃描 15～22 秒）。
    萬一 axis 模式解得出來、格子上的方向卻都接不上，退回完整掃描。"""
    kw = SCAN_IK if ik_kw is None else ik_kw
    pts = [np.asarray(p, float) for p in points_m]
    ik_ax = axis_ik(ik, tilt_deg)
    starts = []
    for s in seeds:
        q, ok = ik_ax.solve(pts[0], s, axis=DOWN, **kw)
        if not ok:
            continue
        y = _wrap(round(yaw_of_R(arm, tilt_deg, ik(q)[:3, :3]) / step) * step)
        if all(_circ(y, o) > step / 2 for o, _ in starts):
            starts.append((y, q))
            if len(starts) >= n_start:
                break
    if not starts:
        return []

    def check(yaw, prev):
        """這個方向每一點都解得出？prev = 起點（每一點一個，None = 用這個方向上一點的解）。回傳每一點的解或 None。"""
        R = tilted_R(arm, tilt_deg, yaw)
        out, last = [], None
        for i, p in enumerate(pts):
            ss = [x for x in (prev[i], last) if x is not None]
            sols = ik.solve_many(p, ss, R=R, max_sols=1, **kw)
            if not sols:
                return None
            last = sols[0]
            out.append(last)
        return out

    feas = {}
    for y0, q0 in starts:
        if y0 in feas:
            continue
        sol = None
        for cand in (y0, _wrap(y0 + step), _wrap(y0 - step)):     # 四捨五入到格子上可能剛好出界：旁邊的也試
            if cand in feas:
                break
            sol = check(cand, [q0] + [None] * (len(pts) - 1))
            if sol:
                y0 = cand
                break
        if not sol:
            continue
        feas[y0] = sol
        for d in (step, -step):
            y, prev = y0, sol
            for _ in range(int(round(360.0 / step))):
                y = _wrap(y + d)
                if y in feas:
                    break
                s2 = check(y, prev)
                if not s2:
                    break
                feas[y], prev = s2, s2
    if not feas:
        return feasible_yaws(ik, arm, points_m, tilt_deg, seeds, step, ik_kw)
    return sorted(float(y) for y in feas)


def load_kinematics(arm, lib_dir, urdf, joint_limits_yaml):
    """armpackage 的 IK（kinematics.ChainIK），關節範圍同 moveit_bridge：URDF ∩ joint_limits.yaml ∩ 線材刻度範圍
    ∩ 離站姿最多 MAX_TRAVEL（同 pose_demo.load_kinematics）。lib_dir = armpackage 的 scripts 安裝位置。回傳 (ik, 關節名, 起點清單)。"""
    if lib_dir not in sys.path:
        sys.path.insert(0, lib_dir)
    import arm_config as ac
    from kinematics import ChainIK, chain_limits
    with open(joint_limits_yaml, encoding='utf-8') as f:
        lim = yaml.safe_load(f)
    over = {k: (v['min_position'], v['max_position']) for k, v in lim['joint_limits'].items()
            if v.get('has_position_limits')}
    joints = ac.ARMS[arm]['joints']
    lo, hi = chain_limits(urdf, joints, over)
    tlo, thi = ac.tick_range(arm)
    lo = np.maximum.reduce([lo, tlo, ac.STAND - ac.MAX_TRAVEL])
    hi = np.minimum.reduce([hi, thi, ac.STAND + ac.MAX_TRAVEL])
    rng = np.random.default_rng(0)                          # 固定的起點：每次結果一樣
    seeds = [np.clip(ac.STAND, lo, hi)] + [rng.uniform(lo, hi) for _ in range(9)]
    return ChainIK(urdf, 'base_link', ac.ARMS[arm]['tip'], ac.TOOL_OFFSET, lo, hi), joints, seeds


def default_paths(prefix_fn, share_fn):
    """ROS 安裝位置 → (armpackage scripts 目錄, URDF, joint_limits.yaml)。prefix_fn / share_fn = ament 的 get_package_prefix / share。"""
    return (os.path.join(prefix_fn('armpackage'), 'lib', 'armpackage'),
            os.path.join(share_fn('seven_axis_arm_urdf'), 'urdf', 'seven_axis_arm_urdf.urdf'),
            os.path.join(share_fn('seven_axis_arm_moveit_config'), 'config', 'joint_limits.yaml'))
