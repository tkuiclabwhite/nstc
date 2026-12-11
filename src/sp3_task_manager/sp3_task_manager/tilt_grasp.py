"""從上方抓時手腕往下彎（傾斜夾取，2026-12-01 使用者要的）。純計算（numpy + armpackage 的 kinematics），方便單元測試。

為什麼：靈巧手只有大拇指能側擺，其他四指只能直彎；掌心正朝下夾藥罐有機率失敗，使用者實機試過四指往下 30～45° 比較好夾。

角度怎麼定義：手掌先照現在的「從上方」擺（掌心朝下、手指水平），再繞手掌的左右軸讓指尖往下 tilt 度
（= 第 7 軸 *wrist1Joint 的方向，它的轉軸剛好是手掌左右軸）。主控只給角度，最後的姿態由程式算：
- 掌心點還是在瓶蓋正上方（水平位置不動），高度 = 現在的 palm_gap_cm + 傾斜要多抬的（extra_height_m）+ grasp.tilt_extra_cm。
  為什麼不能「停在現在的位置再把手腕彎下去」：掌心點在第 7 軸前方 13.6 cm、指尖約 24 cm，
  彎 30° 掌心會往下 6.5 cm、指尖往下約 12 cm（45°：9 cm、17 cm），藥罐才 8～9 cm 高，手掌壓進瓶蓋、指尖撞桌子。
- 要多抬多少：用手的外形（手指伸直，demo_poses.hand_in_palm）算「手離瓶子 1 cm 時掌心要在瓶頂上方多高」，
  傾斜的減掉 0° 的（0° 維持現在調好的 palm_gap_cm）。手指張開的實際形狀跟 URDF 不一樣，所以留 tilt_extra_cm 讓人實測微調。
  2026-12-08 起再跟「實際張開的手勢（open_pos）離瓶子 grasp.tilt_clear_cm」比、取高的（grasp_extra_m）：40° 時大拇指在掌心
  後下方，粗的 b1 原本的高度手會碰到瓶子、把它推走。
- 手指的水平朝向（掌心朝下時手指指哪）不影響夾法（藥罐是圓的），但手臂到不到得了要看它
  （掌心朝下時手指能轉的範圍很窄，見 CLAUDE.md pose_demo 一節）→ 用跟 moveit_bridge 一樣的 IK 找到得了的（find_yaws）。
  原本 36 個方向一個一個解（feasible_yaws，留著當對照），.200 忙的時候一次要 15～22 秒（2026-12-01 實測）；
  find_yaws 先用 IK 的 axis 模式直接解出一個到得了的方向，再往兩邊每 10° 接著解，.200 上 0.5～1 秒。

抓取中心（2026-12-02 使用者要的，grasp.grip_center_cm）：手指閉合時真正夾住東西的地方不在掌心點，在掌心點
「往掌心外 4.5、往大拇指側 1.7、沿手指 4.2 cm」附近（手的模型推的：URDF 手指關節 + LinkerHand O6 刻度對應，
open_pos 閉到 grip_target 時大拇指尖跟食指、中指尖的距離 = 瓶子直徑的中點；b1～b4、瓶蓋 Ø3 只差 0.8 cm 以內）。
它跟著手轉，所以「掌心點對準瓶子」時，夾的位置在桌面上偏到手指方向：0° 4.2 cm、30° 1.4、45° 約 0，往大拇指側一直 1.7。
做法：水平改成抓取中心對準瓶子軸心（掌心往回退，退多少看角度和手指方向），高度一樣是掌心高度（palm_gap_cm + 多抬）。
- 挑手指方向：IK 的工具點從掌心點移到抓取中心（grip_tool），目標 = 瓶子軸心、高度 = 掌心高度 + 抓取中心比掌心高多少
  （這個只跟角度有關，跟手指方向無關），所以 find_yaws 的做法不用改；送給 bridge 時再換回掌心（palm_target）。
- 多抬多少（extra_height_m）：在抓取中心對準瓶子的擺法下算（瓶子是圓的，手指方向不影響），跟「0° 掌心對準瓶子」比
  （使用者實測過的高度）。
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
TILT_CLEAR_M = 0.005     # grasp_extra_m：張開的手離瓶子多遠（設定檔 grasp.tilt_clear_cm 沒寫時用）
# 掃手指朝向時 IK 早一點放棄（到不了的朝向每個起點都要跑到放棄，最花時間）。2026-12-01 離線比 18 種擺法：
# 預設（stall 20、200 次）每個 2.4 秒（.200 上 9～10 秒）；這組 1.4 秒，第一個試的朝向 18 種都一樣，只少找到 2 個邊上的朝向
SCAN_IK = {'stall': 8, 'iters': 120}
N_START = 4              # find_yaws：axis 模式最多找幾個不同的起始方向（可行範圍可能分成兩段）
# moveit_bridge 移動的走法（choose_yaws 照著模擬，數字抄 moveit_bridge.py，那邊改了這裡要跟著改）：
# 目標離目前掌心不到 PRE_DIST、姿態差不到 30°、任一軸不用轉超過 SMALL_JOINT → 微調（直接轉過去）；
# 不然走一般流程：預備點（目標沿掌心反方向退 PRE_DIST）→ 每 CART_STEP 解一次 IK 直線靠近目標，途中解不到就拒絕（joint_limit）
PRE_DIST = 0.10
CART_STEP = 0.01
MAX_JUMP = 0.35          # 直線段相鄰兩點任一軸轉超過這麼多（rad）= 姿勢跳了
HOLD_DIST = 0.05         # 直線靠近整段固定姿態不行時，只固定目標前這麼遠
SMALL_JOINT = np.radians(45)
LINE_ITERS = 100         # 直線段每一步的 IK 疊代上限（同 bridge）
ROUTE_SOLS = 3           # 直線靠近不行時，同一個方向再換幾組終點姿勢試（bridge 會解很多組、挑 4 組試）


def tilted_R(arm, tilt_deg, fingers_deg):
    """掌心朝下、手指水平朝 fingers_deg（demo_poses.palm_R 的定義：0 = 朝前、+ = 往外側）→ 指尖往下 tilt_deg。
    回傳手掌姿態（base_link 3×3，欄 = 掌心朝向、手掌左右、手指方向；同 moveit_bridge palm_R_fingers）。"""
    R = dp.palm_R(arm, DOWN, fingers_deg)
    a, z = R[:, 0], R[:, 2]
    t = np.radians(tilt_deg)
    z2 = np.cos(t) * z + np.sin(t) * a          # 手指往掌心那側（往下）轉
    a2 = np.cos(t) * a - np.sin(t) * z          # 掌心跟著往手腕那側翹
    return np.column_stack([a2, np.cross(z2, a2), z2])


THUMB_SIDE = {'right': 1.0, 'left': -1.0}      # 大拇指在手掌座標 +Y（右手）／−Y（左手）那側（URDF thumb_cmc_yaw 的位置）


def grip_vec(arm, grip_cm):
    """設定檔 grasp.grip_center_cm [往掌心外, 往大拇指側, 沿手指]（cm）→ 這隻手的手掌座標（m，+X 掌心、+Z 手指）。
    沒給或全 0 回 None（= 掌心點對準，原本的做法）。"""
    if grip_cm is None or not np.any(np.asarray(grip_cm, float)):
        return None
    g = np.asarray(grip_cm, float) / 100.0
    return np.array([g[0], THUMB_SIDE[arm] * g[1], g[2]])


def grip_shift(arm, tilt_deg, fingers_deg, grip_m):
    """抓取中心相對掌心點的水平位移（base_link m，z = 0）：掌心要往回退這麼多，抓取中心才會在目標正上方。"""
    if grip_m is None:
        return np.zeros(3)
    v = tilted_R(arm, tilt_deg, fingers_deg) @ grip_m
    return np.array([v[0], v[1], 0.0])


def grip_drop(arm, tilt_deg, grip_m):
    """抓取中心比掌心點高多少（m，通常是負的）：只跟角度有關（手指方向 = 繞垂直軸轉，高度不變）。"""
    return 0.0 if grip_m is None else float((tilted_R(arm, tilt_deg, 0.0) @ grip_m)[2])


def palm_target(p_m, arm, tilt_deg, fingers_deg, grip_m):
    """目標（水平 = 抓取中心要對準的位置、高度 = 掌心高度，base_link m）→ 掌心要去的位置。"""
    return np.asarray(p_m, float) - grip_shift(arm, tilt_deg, fingers_deg, grip_m)


# 手指（LinkerHand O6）：handpackage 的 0～255 → URDF 手指關節角。handpackage hand_config.ARC_MAX（255 = 0 rad、0 = 握緊上限，
# 左右手相同），被動關節照 URDF 的 mimic。手的外形要用實際手勢算：2026-12-02 open_pos 大拇指橫擺 20，大拇指尖在掌心下方 8.8 cm
# （手指伸直時只有 4.5），粗的 b1 放開後抬 5 cm 大拇指還在瓶子旁邊，回 ready 掃到
HAND_ARC_MAX = [0.58, 1.36, 1.6, 1.6, 1.6, 1.6]
HAND_JOINTS = ['thumb_cmc_pitch', 'thumb_cmc_yaw', 'index_mcp_pitch', 'middle_mcp_pitch', 'ring_mcp_pitch', 'pinky_mcp_pitch']
HAND_MIMIC = {'thumb_ip': ('thumb_cmc_pitch', 1.86), 'index_dip': ('index_mcp_pitch', 0.89),
              'middle_dip': ('middle_mcp_pitch', 0.89), 'ring_dip': ('ring_mcp_pitch', 0.89),
              'pinky_dip': ('pinky_mcp_pitch', 0.89)}
HAND_PREFIX = {'right': 'rh_', 'left': 'lh_'}


def finger_q(arm, cmd):
    """手勢（handpackage 6 軸 0～255，例如 hand.open_pos）→ URDF 手指關節角 {關節名: rad}。cmd = None 回空的（= 伸直）。"""
    if cmd is None:
        return {}
    h = HAND_PREFIX[arm]
    q = {h + n: (255.0 - float(v)) / 255.0 * HAND_ARC_MAX[i] for i, (n, v) in enumerate(zip(HAND_JOINTS, cmd))}
    for m, (src, k) in HAND_MIMIC.items():
        q[h + m] = k * q[h + src]
    return q


def place_tilt(grasp_tilt, untilt):
    """放下藥瓶時手腕往下幾度：抓的角度 − 放下回正（grasp.place_untilt_deg、網頁 /manip/untilt），最低 0。
    2026-12-02 實機：用抓的角度放下，瓶子斜斜的（夾起來後瓶子在手上會轉一點），放的時候手腕回正一點。"""
    return max(0.0, float(grasp_tilt) - max(0.0, float(untilt)))


def untilt_dz_cm(arm, grasp_tilt, place_tilt_deg, grip_m):
    """放下回正時掌心高度要改多少（cm）：藥瓶當成從抓取中心直直掛著（夾的位置沒滑），角度改了抓取中心在掌心下方多遠也變了
    （45° → 30° 少 0.15 cm、45° → 0° 少 1.65 cm），掌心跟著改，瓶底才會一樣停在放置面上方 place_gap_cm。沒設定抓取中心 = 0。"""
    return 100.0 * (grip_drop(arm, grasp_tilt, grip_m) - grip_drop(arm, place_tilt_deg, grip_m))


def grip_tool(ik, grip_m):
    """同一條手臂的 IK，工具點從掌心點移到抓取中心（手掌座標 grip_m）。複製一份，不改原本的。"""
    if grip_m is None:
        return ik
    T = np.eye(4)
    T[:3, 3] = grip_m
    ik2 = copy.copy(ik)
    ik2.T_tool = ik.T_tool @ T
    return ik2


def standoff_top_m(hand, arm, tilt_deg, size_m, gap_m=HAND_GAP_M, grip_m=None):
    """手（hand = demo_poses.hand_in_palm，掌心座標）離藥瓶 gap 時，掌心要在瓶頂上方多高（m）。
    grip_m = None：掌心點在瓶子軸心正上方；有給：抓取中心在軸心正上方（掌心往回退）。
    藥瓶 size_m = (直徑, 直徑, 高)，直立。手指水平朝向不影響（圓柱對垂直軸對稱），用 0。"""
    h = float(size_m[2])
    obj = gp.bottle_obstacle('t', [0.0, 0.0, -h / 2], size_m, 0.0)      # 瓶頂在原點
    start = -grip_shift(arm, tilt_deg, 0.0, grip_m)
    return dp.standoff(start, UP, tilted_R(arm, tilt_deg, 0.0), hand, obj, gap_m)


def extra_height_m(hand, arm, tilt_deg, size_m, gap_m=HAND_GAP_M, grip_m=None):
    """這個角度、擺法（grip_m 見 standoff_top_m）比「0° 掌心對準瓶子」（使用者實測過、palm_gap_cm 調好的）多抬多少（m，≥ 0）。
    0° 且沒有抓取中心時是 0。"""
    if tilt_deg <= 0 and grip_m is None:
        return 0.0
    return max(0.0, standoff_top_m(hand, arm, tilt_deg, size_m, gap_m, grip_m)
               - standoff_top_m(hand, arm, 0.0, size_m, gap_m))


def grasp_extra_m(hand, open_hand, arm, tilt_deg, size_m, palm_gap_m, clear_m=TILT_CLEAR_M, grip_m=None):
    """抓取時掌心要比 palm_gap 多抬多少（m，≥ 0）：取下面兩個高的。
    ① extra_height_m（手指伸直、跟 0° 比的相對值，2026-12-01 起的做法）。
    ② 手腕往下時：照實際張開的手勢（open_hand = hand_in_palm(finger_q=open_pos)）、手離藥瓶 clear_m，掌心在瓶頂上方多高 − palm_gap。
    為什麼加 ②（2026-12-08 實機）：40° 下手時手碰到藥瓶、把瓶子推走，b1 明顯可以再高 2～3 cm 還夾得到。伸直的模型看不到
    大拇指橫擺 20 時大拇指在掌心後下方約 6.4 cm，粗的 b1（Ø8.3）掌心離瓶頂 1.8 時大拇指、四指根部都貼著瓶口邊緣；
    clear 0.5 → b1 掌心離瓶頂 4.7（+2.9），b2～b4 ① 比較高（不變）。0° 不用 ②（0° 是使用者實測調好的 palm_gap，
    張開的大拇指在粗瓶子的瓶身範圍裡、模型會要抬 9.5 cm，但實際是在瓶蓋旁邊）。"""
    geo = extra_height_m(hand, arm, tilt_deg, size_m, grip_m=grip_m)
    if tilt_deg <= 0 or open_hand is None:
        return geo
    return max(geo, standoff_top_m(open_hand, arm, tilt_deg, size_m, clear_m, grip_m) - float(palm_gap_m))


def _circ(a, b):
    """兩個角度（度）差多少，0～180。"""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def rank_yaws(ok, step=YAW_STEP, pref=None):
    """到得了的手指朝向（度，每 step 一個）全部排好順序（-180～180）：
    pref 有給：離 pref 近的先。沒給：最長的那一段連續可行範圍的中間先（離關節極限最遠），再往兩邊。"""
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
    return [((y + 180.0) % 360.0) - 180.0 for y in sorted(ok, key=lambda v: _circ(v, center))]


def _spaced(ys, step, n):
    """依序挑，彼此至少差 2 個 step（只差一點點的被拒絕，旁邊那個多半也不行），最多 n 個。"""
    out = []
    for y in ys:
        if all(_circ(y, o) >= 2 * step - 1e-6 for o in out):
            out.append(y)
        if len(out) >= n:
            break
    return out


def order_yaws(ok, step=YAW_STEP, pref=None, n=TRY_YAWS):
    """到得了的手指朝向（度，每 step 一個）→ 要依序試的 n 個（rank_yaws 的順序，彼此至少差 2 個 step）。"""
    return _spaced(rank_yaws(ok, step, pref), step, n)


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
    """跟 feasible_yaws 一樣回傳「每一點都解得出 IK 的手指朝向（度，每 step 一個）」，但不用 36 個方向都試（yaw_solutions）。
    2026-12-01 離線比 96 種擺法：第一個要試的方向 80 種跟完整掃描一樣，10 種是可行範圍分兩段、先試另一段（也到得了）；
    快 11 倍（到不了的快 40 倍）。.200 上一次 0.5～1 秒（完整掃描 15～22 秒）。"""
    return sorted(float(y) for y in yaw_solutions(ik, arm, points_m, tilt_deg, seeds, step, ik_kw, n_start))


def yaw_solutions(ik, arm, points_m, tilt_deg, seeds, step=YAW_STEP, ik_kw=None, n_start=N_START):
    """{手指朝向（度）: 每一點的 IK 解}，只列每一點都解得出來的朝向。
    1. 第一點用 axis_ik（手指朝向不限）從 seeds 解，解出來的手指朝向就是一個到得了的方向（最多找 n_start 個不同的，
       可行範圍可能分成兩段）；一個都解不出來 = 手指朝哪都到不了，馬上回 {}。
    2. 只看第一點，從每個起始方向往兩邊每 step 接著解（用旁邊那個方向的解當起點，解得出來的幾次就收斂），
       找出第一點可行的整段。
    3. 那一段裡每個方向再解其他點：起點 = 這個方向上一點的解、同一段裡最近成功的同一點的解；先從一頭往另一頭，
       沒解到的再從另一頭回來一次。
    為什麼第 2 步只看第一點（2026-12-02 改）：原本三點一起接著解，起始方向的其他點解不出來就一步都走不出去，
    再退回完整掃描（960 種擺法退回 58 次，.200 上一次 5～20 秒）——靠近身體時抓取點可行的範圍比較寬，
    預抓、抬起只有其中一小段，起始方向常常不在那一小段裡（例：右手桌面 (10, 4) 30°：起點 −114°，三點都行的是 −140～−120°）。"""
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

    def solve(i, yaw, ss):
        sols = ik.solve_many(pts[i], [x for x in ss if x is not None], R=tilted_R(arm, tilt_deg, yaw), max_sols=1, **kw)
        return sols[0] if sols else None

    first, runs = {}, []                        # 第一點：{朝向: 解}、每一段（依序的朝向）
    for y0, q0 in starts:
        got = None
        for cand in (y0, _wrap(y0 + step), _wrap(y0 - step)):     # 四捨五入到格子上可能剛好出界：旁邊的也試
            if cand in first:
                break
            q = solve(0, cand, [q0])
            if q is not None:
                got = (cand, q)
                break
        if got is None:
            continue
        y0, q = got
        first[y0] = q
        sides = []
        for d in (-step, step):
            y, prev, side = y0, q, []
            for _ in range(int(round(360.0 / step))):
                y = _wrap(y + d)
                if y in first:
                    break
                prev = solve(0, y, [prev])
                if prev is None:
                    break
                first[y] = prev
                side.append(y)
            sides.append(side)
        runs.append(sides[0][::-1] + [y0] + sides[1])

    feas = {}
    for run in runs:
        for order in (run, run[::-1]):          # 從一頭到另一頭，沒解到的再從另一頭回來
            near = [None] * len(pts)            # 同一段裡最近成功的每一點的解
            for y in order:
                if y in feas:
                    near = feas[y]
                    continue
                sols = [first[y]]
                for i in range(1, len(pts)):
                    q = solve(i, y, [near[i], sols[-1]])
                    if q is None:
                        break
                    sols.append(q)
                if len(sols) == len(pts):
                    feas[y] = near = sols
    return feas


def _line_ok(ik, q0, p0, p1, a, R, hold):
    """同 moveit_bridge._line：q0（掌心在 p0）直線走到 p1，每 CART_STEP 解一次 IK；離 p0 hold 以內固定整個姿態 R，
    再過去只要求掌心朝 a。途中解不到、姿勢跳了 → False（不檢查碰撞：場景在 bridge 那邊）。"""
    n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / CART_STEP)))
    q = np.asarray(q0, float)
    for k in range(1, n + 1):
        pk = p0 + (p1 - p0) * k / n
        Rk = R if np.linalg.norm(pk - p0) <= hold + 1e-6 else None
        qn, ok = ik.solve(pk, q, R=Rk, axis=a, q_rest=q, iters=LINE_ITERS)
        if not ok or np.abs(qn - q).max() > MAX_JUMP:
            return False
        q = qn
    return True


def approach_ok(ik, q, p, R):
    """moveit_bridge 一般流程的最後 PRE_DIST 直線靠近（終點姿勢 q、掌心在 p、手掌姿態 R）做不做得到：
    同 bridge 先試整段固定姿態、再只固定目標前 HOLD_DIST、再只固定目標，有一種可以就算可以。"""
    p = np.asarray(p, float)
    a = ik(q)[:3, 0]
    return any(_line_ok(ik, q, p, p - a * PRE_DIST, a, R, h) for h in (np.inf, HOLD_DIST, 0.0))


def route_ok(ik, sols, points_m, R, route, seeds=()):
    """照 moveit_bridge 的走法，依 route（points_m 的索引，依移動順序）走一趟做不做得到：
    第一點從遠處過來（一般流程：終點 + 直線靠近）；之後每一點從上一點的姿勢微調（任一軸不超過 SMALL_JOINT），
    微調不行就當作一般流程（那一點要能直線靠近）。sols = yaw_solutions 那個方向每一點的解；
    第一點直線靠近不行時再從 seeds 解幾組終點姿勢試（bridge 會解很多組挑著試）。"""
    pts = [np.asarray(p, float) for p in points_m]
    i0 = route[0]
    firsts = [sols[i0]]
    if not approach_ok(ik, firsts[0], pts[i0], R):
        more = ik.solve_many(pts[i0], list(seeds), R=R, max_sols=ROUTE_SOLS, iters=2 * LINE_ITERS)
        firsts = [q for q in more if np.abs(q - sols[i0]).max() > 0.1 and approach_ok(ik, q, pts[i0], R)][:1]
        if not firsts:
            return False
    q = firsts[0]
    for i in route[1:]:
        q2, ok = ik.solve(pts[i], q, R=R, q_rest=q, iters=2 * LINE_ITERS)
        if ok and np.abs(q2 - q).max() <= SMALL_JOINT:
            q = q2
            continue
        q2 = sols[i]
        if not approach_ok(ik, q2, pts[i], R):
            return False
        q = q2
    return True


def choose_yaws(ik, arm, points_m, tilt_deg, seeds, route=None, pref=None, n=TRY_YAWS, step=YAW_STEP, ik_kw=None,
                grip_m=None):
    """手指要依序試哪幾個朝向。points_m = 目標（水平 = 要對準的位置、高度 = 掌心高度，見 palm_target）；
    grip_m（grip_vec）有給 = 抓取中心對準，沒給 = 掌心點對準。回傳 (照 moveit_bridge 走法檢查過的, 只看終點的)：
    只看終點的 = order_yaws(find_yaws)（原本的挑法）；route 有給（見 route_ok）就照排好的順序一個一個模擬 bridge 的走法，
    挑做得到的前 n 個（彼此至少差 2 個 step，太近的不用算）。route = None 時兩個一樣。
    為什麼（2026-12-02）：只看終點挑的方向，bridge 最後 10 cm 直線靠近常常卡到關節極限（手腕往下 45° 時預備點在終點
    上方 7、往手指方向 7 cm），每被拒絕一次要 7～9 秒；.200 log 12-01 19:5x 左手 (−30, 29, 13) 45°：試 +10／+30／−10
    都被拒絕（27 秒），照 bridge 走法模擬也是這三個不行、−20／+40 可以。"""
    # 抓取中心對準：IK 的工具點 = 抓取中心，目標高度 = 掌心高度 + 抓取中心比掌心高多少（跟手指方向無關）
    dz = np.array([0.0, 0.0, grip_drop(arm, tilt_deg, grip_m)])
    pts = [np.asarray(p, float) for p in points_m]
    sols = yaw_solutions(grip_tool(ik, grip_m), arm, [p + dz for p in pts], tilt_deg, seeds, step, ik_kw)
    ranked = rank_yaws(list(sols), step, pref)
    plain = _spaced(ranked, step, n)
    if route is None:
        return plain, plain
    good = []
    for y in ranked:
        if any(_circ(y, g) < 2 * step - 1e-6 for g in good):
            continue
        # bridge 那邊是掌心點：每一點換回掌心的位置（關節角一樣）
        palms = [palm_target(p, arm, tilt_deg, y, grip_m) for p in pts]
        if route_ok(ik, sols[_wrap(y)], palms, tilted_R(arm, tilt_deg, y), route, seeds):
            good.append(y)
            if len(good) >= n:
                break
    return good, plain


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
