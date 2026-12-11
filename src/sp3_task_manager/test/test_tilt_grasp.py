"""手腕往下（傾斜夾取，tilt_grasp.py）。不需要 ROS；IK、手的外形用 repo 裡的 armpackage（找不到就跳過那幾項）。

    cd ~/nstc/src/sp3_task_manager && python3 -m pytest test -q
"""
import os
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))

from sp3_task_manager import demo_poses as dp  # noqa: E402
from sp3_task_manager import grasp_plan as gp  # noqa: E402
from sp3_task_manager import ready_path as rp  # noqa: E402
from sp3_task_manager import tilt_grasp as tg  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'task_manager.yaml'), encoding='utf-8'))
ARM_SCRIPTS = os.path.join(HERE, '..', '..', 'armpackage', 'armpackage', 'scripts')
URDF = os.path.join(HERE, '..', '..', 'armpackage', 'seven_axis_arm_urdf', 'urdf', 'seven_axis_arm_urdf.urdf')
LIMITS = os.path.join(HERE, '..', '..', 'armpackage', 'seven_axis_arm_moveit_config', 'config', 'joint_limits.yaml')
B1 = (0.0829, 0.0829, 0.0923)
B2 = (0.0494, 0.0494, 0.078)


@pytest.mark.parametrize('arm', ['right', 'left'])
@pytest.mark.parametrize('tilt', [0.0, 15.0, 30.0, 45.0])
@pytest.mark.parametrize('fingers', [-90.0, 0.0, 40.0])
def test_tilted_R(arm, tilt, fingers):
    R = tg.tilted_R(arm, tilt, fingers)
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9) and np.linalg.det(R) == pytest.approx(1.0)
    flat = dp.palm_R(arm, tg.DOWN, fingers)
    t = np.radians(tilt)
    assert R[:, 2][2] == pytest.approx(-np.sin(t))                 # 指尖往下 tilt 度
    assert -R[:, 0][2] == pytest.approx(np.cos(t))                 # 掌心離正下方 tilt 度
    assert np.allclose(R[:, 1], flat[:, 1])                        # 繞手掌左右軸轉，左右軸不變
    assert np.allclose(R[:, 2][:2] / np.cos(t), flat[:, 2][:2])    # 手指水平朝向不變
    if tilt == 0:
        assert np.allclose(R, flat)


def test_order_yaws_longest_run_center():
    ok = [-90, -80, -70, 40, 50, 60, 70, 80, 90, 100]                 # 兩段：-90～-70、40～100
    ys = tg.order_yaws(ok)
    assert ys[0] == pytest.approx(70.0)                              # 長的那段的中間
    assert all(y in [float(v) for v in ok] for y in ys)
    assert len(ys) <= tg.TRY_YAWS
    assert all(tg._circ(a, b) >= 2 * tg.YAW_STEP - 1e-6 for i, a in enumerate(ys) for b in ys[i + 1:])


def test_order_yaws_wraps_and_pref():
    ok = [-180, -170, 160, 170]                                      # 跨過 ±180 的一段：160～-170（中間 175）
    ys = tg.order_yaws(ok)
    assert tg._circ(ys[0], 175.0) <= tg.YAW_STEP / 2 + 1e-6
    assert all(-180.0 <= y < 180.0 for y in ys)
    assert tg.order_yaws([-40, -30, -20, 0, 10, 20], pref=10)[0] == pytest.approx(10.0)
    assert tg.order_yaws([]) == []
    full = list(range(-180, 180, 10))                                 # 每個方向都可以：不會無限迴圈
    assert len(tg.order_yaws(full)) == tg.TRY_YAWS


class FakeIK:
    """手指朝 [-30, 30] 度才解得出來（看 R 的手指水平方向）。"""
    def __init__(self, arm):
        self.arm, self.calls = arm, 0

    def solve_many(self, p, seeds, R=None, max_sols=None, **kw):
        assert kw == tg.SCAN_IK            # 掃朝向時 IK 早一點放棄
        self.calls += 1
        z = R[:, 2]
        flat = dp.palm_R(self.arm, tg.DOWN, 0.0)[:, 2]
        ang = np.degrees(np.arctan2(np.cross(flat, z)[2], flat @ z))
        return [np.zeros(7)] if abs(ang) <= 30.0 + 1e-6 else []


def test_feasible_yaws_logic():
    ik = FakeIK('right')
    pts = [np.array([0.3, -0.2, -0.3]), np.array([0.3, -0.2, -0.22])]
    ok = tg.feasible_yaws(ik, 'right', pts, 30.0, [np.zeros(7)])
    assert len(ok) == 7 and min(ok) <= -30 + 1e-6 and max(ok) >= 30 - 1e-6     # 每 10° 一個：-30～30
    assert tg.order_yaws(ok)[0] == pytest.approx(0.0)


@pytest.fixture(scope='module')
def kit():
    if not os.path.exists(os.path.join(ARM_SCRIPTS, 'kinematics.py')) or not os.path.exists(URDF):
        pytest.skip('找不到 armpackage 的 kinematics.py 或 URDF')
    from sp3_task_manager.arm_shape import ArmShape
    shape = ArmShape(URDF, lambda pkg: os.path.join(HERE, '..', '..', 'armpackage', pkg))
    ik, joints, seeds = tg.load_kinematics('right', ARM_SCRIPTS, URDF, LIMITS)
    return ik, joints, seeds, dp.hand_in_palm(shape, 'right', joints)


def test_extra_height(kit):
    hand = kit[3]
    assert tg.extra_height_m(hand, 'right', 0.0, B1) == 0.0
    for size in (B1, B2):
        e30, e45 = (tg.extra_height_m(hand, 'right', t, size) for t in (30.0, 45.0))
        assert 0.0 <= e30 <= e45 < 0.04                              # 斜越多抬越多，幾 cm 以內
    assert tg.extra_height_m(hand, 'right', 45.0, B2) > 0.01           # 矮瘦的 b2 45° 要多抬 1 cm 以上（離線算 1.8）


@pytest.mark.parametrize('arm', ['right', 'left'])
@pytest.mark.parametrize('tilt', [0.0, 30.0, 45.0])
def test_yaw_of_R(arm, tilt):
    for yaw in np.arange(-180.0, 180.0, 15.0):
        assert tg._circ(tg.yaw_of_R(arm, tilt, tg.tilted_R(arm, tilt, yaw)), yaw) < 1e-6
        assert -180.0 <= tg.yaw_of_R(arm, tilt, tg.tilted_R(arm, tilt, yaw)) < 180.0


def _grasp_points(hand, table_xy, tilt, size=B1):
    """藥瓶在桌面座標 table_xy：抓取、預抓、抬起三點（模擬的目標：加上高度補償，base_link m），同任務管理。"""
    h = size[2] * 100
    c = gp.table_to_meas([table_xy[0], table_xy[1], h / 2], CFG['table'], CFG['frames'])
    g = c + [0.0, 0.0, h / 2 + CFG['grasp']['palm_gap_cm'] + tg.extra_height_m(hand, 'right', tilt, size) * 100]
    return [gp.from_meas(p + [0.0, 0.0, rp.real_z_comp_cm(CFG['ready_pose'], p[0])], CFG['frames'])
            for p in (g, g + [0.0, 0.0, CFG['grasp']['pregrasp_cm']], g + [0.0, 0.0, 5.0])]


@pytest.mark.parametrize('tilt', [30.0, 45.0])
def test_axis_ik(kit, tilt):
    """axis_ik 解出來的姿勢 = 手腕往下 tilt 度（手指朝向是它自己挑的），掌心在目標上。"""
    ik, _, seeds, hand = kit
    p = _grasp_points(hand, [18.9, 28.0], tilt)[0]
    q, ok = tg.axis_ik(ik, tilt).solve(p, seeds[0], axis=tg.DOWN)
    assert ok
    T = ik(q)
    assert np.allclose(T[:3, 3], p, atol=1e-3)
    assert np.allclose(T[:3, :3], tg.tilted_R('right', tilt, tg.yaw_of_R('right', tilt, T[:3, :3])), atol=5e-3)
    assert np.allclose(ik.T_tool, tg.axis_ik(ik, 0.0).T_tool)          # 原本的 IK 沒被改到


def test_find_yaws_real_ik(kit):
    """右手、b1 在桌面座標 (18.9, 28)：傾 30° 手指朝前（0°）到得了，第一個試的就是朝前附近；
    跟完整掃描（feasible_yaws）挑的第一個一樣（2026-12-01 實測兩個都是 0）。"""
    ik, _, seeds, hand = kit
    pts = _grasp_points(hand, [18.9, 28.0], 30.0)
    ok = tg.find_yaws(ik, 'right', pts, 30.0, seeds)
    assert 0.0 in ok
    assert abs(tg.order_yaws(ok)[0]) <= 30.0
    full = tg.feasible_yaws(ik, 'right', pts, 30.0, seeds)
    assert tg._circ(tg.order_yaws(ok)[0], tg.order_yaws(full)[0]) <= tg.YAW_STEP + 1e-6


def test_find_yaws_near_body(kit):
    """藥瓶靠近身體 (18.9, 12)：只有手指朝內約 90° 一小段到得了（離線算：30° → [-90]）。"""
    ik, _, seeds, hand = kit
    ok = tg.find_yaws(ik, 'right', _grasp_points(hand, [18.9, 12.0], 30.0), 30.0, seeds)
    assert ok and all(-130.0 <= y <= -50.0 for y in ok)


def test_find_yaws_start_outside_all_points(kit, monkeypatch):
    """靠近身體 (10, 4) 30°：抓取點解出的起始方向（約 −114°）預抓、抬起都不行，三點都行的是 −140～−120°。
    2026-12-02 前三點一起接著解，一步都走不出去、退回完整掃描（.200 上 5～20 秒）；現在先找抓取點的整段再檢查其他點。"""
    ik, _, seeds, hand = kit
    monkeypatch.setattr(tg, 'feasible_yaws', lambda *a, **k: pytest.fail('不應該退回完整掃描'))
    ok = tg.find_yaws(ik, 'right', _grasp_points(hand, [10.0, 4.0], 30.0), 30.0, seeds)
    assert ok and all(-150.0 <= y <= -110.0 for y in ok)


def _meas_sim(table_xyz):
    """桌面座標 → 模擬目標（量測座標加高度補償 → base_link m），同 ArmClient.tilt_yaws。"""
    m = gp.table_to_meas(list(table_xyz), CFG['table'], CFG['frames'])
    return gp.from_meas(m + [0.0, 0.0, rp.real_z_comp_cm(CFG['ready_pose'], m[0])], CFG['frames'])


@pytest.fixture(scope='module')
def left_kit():
    if not os.path.exists(os.path.join(ARM_SCRIPTS, 'kinematics.py')) or not os.path.exists(URDF):
        pytest.skip('找不到 armpackage 的 kinematics.py 或 URDF')
    ik, _, seeds = tg.load_kinematics('left', ARM_SCRIPTS, URDF, LIMITS)
    return ik, seeds


def test_choose_yaws_matches_bridge_log(left_kit):
    """.200 log 2026-12-01 19:5x（測試區移到座標，左手）：
    (−30, 29, 13) 45° 只看終點先試 +10／+30／−10，moveit_bridge 都回「最後 10 cm 直線靠近途中碰到關節極限」；
    (−29, 30, 13) 45° 同樣三個都被拒；同一點 30° 手指 +10 到了。照 bridge 走法檢查後要排除被拒的、留下到得了的。"""
    ik, seeds = left_kit
    good, plain = tg.choose_yaws(ik, 'left', [_meas_sim((-30, 29, 13))], 45.0, seeds, route=[0])
    assert plain[:3] == [10.0, 30.0, -10.0]
    assert good and not set(good) & {10.0, 30.0, -10.0}
    good, plain = tg.choose_yaws(ik, 'left', [_meas_sim((-29, 30, 13))], 45.0, seeds, route=[0])
    assert plain and good == []
    good, plain = tg.choose_yaws(ik, 'left', [_meas_sim((-30, 29, 13))], 30.0, seeds, route=[0])
    assert good and good[0] == plain[0] == 10.0
    assert tg.choose_yaws(ik, 'left', [_meas_sim((-30, 29, 13))], 30.0, seeds)[0] == plain    # route 沒給 = 只看終點


def test_choose_yaws_pick_route(kit):
    """取放流程（預抓 → 抓取 → 抬起）在常用的位置：檢查後第一個跟只看終點的一樣（不會多排除）。"""
    ik, _, seeds, hand = kit
    for xy in ([18.9, 28.0], [18.9, 12.0]):
        good, plain = tg.choose_yaws(ik, 'right', _grasp_points(hand, xy, 45.0), 45.0, seeds, route=[1, 0, 2])
        assert good and good[0] == plain[0]


def test_place_route_includes_retreat(kit):
    """.200 log 2026-12-03 14:44（右手 b1 → tray_1，放下手腕往下 20°）：只檢查「上方 → 放下 → 回上方」挑到手指 +0°，
    放開後抬到模擬掌心 前 41.4、右 25、高 105.4（離瓶頂 3 cm）時 bridge 回「掌心朝這個方向可以，手指轉不到這個角度」。
    把抬起那點一起檢查（route [1, 0, 2]）要排除 +0°、還找得到別的朝向。目標用 bridge log 的模擬掌心（當時掌心對準）。"""
    ik, _, seeds, _ = kit
    place, above, retreat = (gp.from_meas(p, CFG['frames']) for p in ([41.3, 25.0, 97.0], [41.3, 25.0, 102.0],
                                                                      [41.4, 25.0, 105.4]))
    good, plain = tg.choose_yaws(ik, 'right', [place, above], 20.0, seeds, route=[1, 0, 1])
    assert good[0] == 0.0
    good, plain = tg.choose_yaws(ik, 'right', [place, above, retreat], 20.0, seeds, route=[1, 0, 2])
    assert good and 0.0 not in good


def test_bridge_constants():
    """choose_yaws 照 moveit_bridge 的走法模擬：數字要跟 moveit_bridge.py 一樣（那邊改了這裡要跟著改）。"""
    import re
    src = open(os.path.join(ARM_SCRIPTS, 'moveit_bridge.py'), encoding='utf-8').read()

    def val(name):
        m = re.search(rf'^{name}\s*=\s*([^#\n]+)', src, re.M)
        assert m, name
        return eval(m.group(1), {'np': np})                         # noqa: S307  自己 repo 的常數
    assert val('PRE_DIST') == tg.PRE_DIST and val('CART_STEP') == tg.CART_STEP
    assert val('MAX_JUMP') == tg.MAX_JUMP and val('HOLD_DIST') == tg.HOLD_DIST
    assert val('SMALL_JOINT') == pytest.approx(tg.SMALL_JOINT) and val('IK_ITERS') == tg.LINE_ITERS


GRIP = [4.5, 1.7, 4.2]       # 手的模型推的抓取中心（2026-12-02）。設定檔 2026-12-03 改回全 0（掌心對準），這裡照樣驗證模型


def test_thumb_side_matches_urdf():
    """THUMB_SIDE（往大拇指側 = 手掌座標 ±Y）要跟 URDF 一樣：右手大拇指底座在 +Y、左手在 −Y。"""
    if not os.path.exists(URDF):
        pytest.skip('找不到 URDF')
    from sp3_task_manager.arm_shape import ArmShape
    shape = ArmShape(URDF, lambda pkg: os.path.join(HERE, '..', '..', 'armpackage', pkg), meshes=False)
    for arm, h in (('right', 'rh_'), ('left', 'lh_')):
        T = np.linalg.inv(shape.link_T(h + 'hand_base_link', {})) @ shape.link_T(h + 'thumb_metacarpals_base2', {})
        assert np.sign(T[1, 3]) == tg.THUMB_SIDE[arm]


def test_grip_vec():
    assert tg.grip_vec('right', None) is None and tg.grip_vec('left', [0, 0, 0]) is None
    r, l = tg.grip_vec('right', [4.5, 1.7, 4.2]), tg.grip_vec('left', [4.5, 1.7, 4.2])
    assert np.allclose(r, [0.045, 0.017, 0.042]) and np.allclose(l, [0.045, -0.017, 0.042])
    assert len(CFG['grasp']['grip_center_cm']) == 3
    assert len(CFG['grasp'].get('place_grip_center_cm', CFG['grasp']['grip_center_cm'])) == 3


@pytest.mark.parametrize('arm', ['right', 'left'])
@pytest.mark.parametrize('tilt', [0.0, 30.0, 45.0])
@pytest.mark.parametrize('yaw', [-120.0, -60.0, 0.0, 40.0])
def test_grip_center_lands_on_target(arm, tilt, yaw):
    """送給 bridge 的掌心（palm_target）+ 手的姿態 × 抓取中心 = 水平剛好在目標上、高度 = 掌心高度 + grip_drop。"""
    g = tg.grip_vec(arm, GRIP)
    p = np.array([0.40, -0.19 if arm == 'right' else 0.19, -0.17])
    palm = tg.palm_target(p, arm, tilt, yaw, g)
    grip = palm + tg.tilted_R(arm, tilt, yaw) @ g
    assert np.allclose(grip[:2], p[:2], atol=1e-9)
    assert palm[2] == pytest.approx(p[2]) and grip[2] == pytest.approx(p[2] + tg.grip_drop(arm, tilt, g))
    assert tg.palm_target(p, arm, tilt, yaw, None) == pytest.approx(p)          # 沒設定 = 掌心點對準


def test_grip_shift_size():
    """掌心往回退多少（模型值 [4.5, 1.7, 4.2]）：沿手指 0° 4.2、30° 1.4、45° 約 0；往大拇指側一直 1.7。"""
    g = tg.grip_vec('right', [4.5, 1.7, 4.2])
    for tilt, along in ((0.0, 4.2), (30.0, 1.39), (45.0, -0.21)):
        sh = tg.grip_shift('right', tilt, 0.0, g) * 100
        f = tg.tilted_R('right', 0.0, 0.0)[:, 2]                    # 手指水平方向（0°）
        side = tg.tilted_R('right', 0.0, 0.0)[:, 1]
        assert sh @ f == pytest.approx(along, abs=0.02) and sh @ side == pytest.approx(1.7, abs=0.02)


def test_choose_yaws_grip(kit):
    """抓取中心對準：IK 解出來的姿勢 = 抓取中心在瓶子軸心上（工具點換成抓取中心），取放路線也做得到。"""
    ik, _, seeds, hand = kit
    g = tg.grip_vec('right', GRIP)
    pts = _grasp_points(hand, [18.9, 28.0], 30.0)
    good, plain = tg.choose_yaws(ik, 'right', pts, 30.0, seeds, route=[1, 0, 2], grip_m=g)
    assert good
    y = good[0]
    R = tg.tilted_R('right', 30.0, y)
    palm = tg.palm_target(pts[0], 'right', 30.0, y, g)
    q = ik.solve_many(palm, seeds, R=R, max_sols=1)[0]
    T = ik(q)
    assert np.allclose((T[:3, 3] + T[:3, :3] @ g)[:2], pts[0][:2], atol=2e-3)


def test_extra_height_grip(kit):
    """抓取中心對準時要多抬的：0° 不用（跟原本一樣），斜的幾 cm 以內（離線算 b1 30° 0.5、45° 1.5；b2 1.4、1.5）。"""
    hand = kit[3]
    g = tg.grip_vec('right', GRIP)
    for size in (B1, B2):
        assert tg.extra_height_m(hand, 'right', 0.0, size, grip_m=g) == 0.0
        for t in (30.0, 45.0):
            assert 0.0 <= tg.extra_height_m(hand, 'right', t, size, grip_m=g) < 0.03


def test_find_yaws_unreachable(kit):
    """手指朝哪都到不了（桌面座標 (5, 30) 傾 60°，完整掃描也是 []）：很快回 []。"""
    ik, _, seeds, hand = kit
    assert tg.find_yaws(ik, 'right', _grasp_points(hand, [5.0, 30.0], 60.0), 60.0, seeds) == []


def test_raised():
    p = gp.plan(np.array([40.0, 19.0, 85.0]), B1, 'right', CFG['grasp'])
    r = gp.raised(p, 1.5)
    for k in ('pregrasp', 'grasp', 'lift'):
        assert np.allclose(getattr(r, k), getattr(p, k) + [0, 0, 1.5])
    assert r.arm == p.arm and r.approach == p.approach and np.allclose(r.center, p.center)


def test_arm_offset():
    """位置校正（2026-12-08）：arm_offset_cm = 實機偏多少（扣掉），arm_z_offset_cm 照樣加；auto 兩隻手一樣才補。"""
    pytest.importorskip('std_msgs')                                     # adapters 要 ROS（沒 source 時跳過）
    from sp3_task_manager import adapters
    ac = adapters.ArmClient.__new__(adapters.ArmClient)
    ac.cfg = {'arm_offset_cm': {'right': [2.0, -1.0, -1.5], 'left': [0.0, 0.0, 0.0]}, 'arm_z_offset_cm': {'right': 0.5}}
    assert np.allclose(ac._offset('right'), [-2.0, 1.0, 2.0])
    assert np.allclose(ac._offset('left'), 0.0) and np.allclose(ac._offset('auto'), 0.0)
    ac.cfg = {'arm_offset_cm': {'right': [2.0, 0.0, 0.0], 'left': [2.0, 0.0, 0.0]}}
    assert np.allclose(ac._offset('auto'), [-2.0, 0.0, 0.0])
    off = CFG['grasp']['arm_offset_cm']
    assert all(len(off[a]) == 3 for a in ('left', 'right'))


def test_config_defaults():
    g = CFG['grasp']
    assert g['tilt_extra_cm'] == 0.0
    assert 0.0 <= g['tilt_deg'] <= tg.MAX_TILT                          # 2026-12-03 鎖 40°（網頁欄位拿掉）
    assert 0.0 <= g['place_untilt_deg'] <= tg.MAX_TILT


# ---------------------------------------------------------------------------
# 放下回正（2026-12-02）
# ---------------------------------------------------------------------------
def test_place_tilt():
    assert tg.place_tilt(40, 15) == 25
    assert tg.place_tilt(10, 15) == 0          # 最低 0
    assert tg.place_tilt(40, 0) == 40          # 0 = 跟抓的角度一樣
    assert tg.place_tilt(40, -5) == 40         # 負的當 0


@pytest.mark.parametrize('arm', ['right', 'left'])
def test_untilt_dz_keeps_bottle_bottom(arm):
    """藥瓶從抓取中心直直掛著：抓的時候、放的時候瓶底在掌心下方的距離 + 掌心高度改的量 要一樣。"""
    g = tg.grip_vec(arm, [4.5, 1.7, 4.2])
    for t0, t1 in [(45, 30), (45, 0), (30, 15), (40, 40)]:
        dz = tg.untilt_dz_cm(arm, t0, t1, g)
        # 抓取中心高度（相對掌心）+ 掌心改的量：放下時抓取中心要停在原本（不回正時）的位置
        assert np.isclose(tg.grip_drop(arm, t1, g) * 100 + dz, tg.grip_drop(arm, t0, g) * 100)
    assert np.isclose(tg.untilt_dz_cm(arm, 45, 30, g), -0.15, atol=0.02)
    assert np.isclose(tg.untilt_dz_cm(arm, 45, 0, g), -1.65, atol=0.02)
    assert tg.untilt_dz_cm(arm, 45, 30, None) == 0.0


# ---------------------------------------------------------------------------
# 張開手勢的手外形（放開藥瓶後抬多高，2026-12-02）
# ---------------------------------------------------------------------------
def test_finger_q_matches_handpackage_and_urdf():
    import re
    hc = os.path.join(HERE, '..', '..', 'handpackage', 'handpackage', 'hand_config.py')
    if not os.path.exists(hc) or not os.path.exists(URDF):
        pytest.skip('找不到 handpackage hand_config.py 或 URDF')
    m = re.search(r'^ARC_MAX\s*=\s*(\[[^\]]*\])', open(hc, encoding='utf-8').read(), re.M)
    assert eval(m.group(1)) == tg.HAND_ARC_MAX                       # noqa: S307  只有數字
    urdf = open(URDF, encoding='utf-8').read()
    for h in ('rh_', 'lh_'):
        for name, (src, k) in tg.HAND_MIMIC.items():
            mm = re.search(rf'<joint\s+name="{h}{name}".*?<mimic\s+joint="{h}{src}"\s+multiplier="([-\d.]+)"', urdf, re.S)
            assert mm is not None and float(mm.group(1)) == pytest.approx(k), (h, name)
    q = tg.finger_q('right', [255, 0, 255, 255, 255, 255])
    assert q['rh_thumb_cmc_yaw'] == pytest.approx(1.36) and q['rh_index_mcp_pitch'] == 0.0
    assert tg.finger_q('left', None) == {}


@pytest.fixture(scope='module')
def hands():
    if not os.path.exists(os.path.join(ARM_SCRIPTS, 'kinematics.py')) or not os.path.exists(URDF):
        pytest.skip('找不到 armpackage 的 kinematics.py 或 URDF')
    from sp3_task_manager.arm_shape import ArmShape
    shape = ArmShape(URDF, lambda pkg: os.path.join(HERE, '..', '..', 'armpackage', pkg))
    out = {}
    for arm in ('right', 'left'):
        _, joints, _ = tg.load_kinematics(arm, ARM_SCRIPTS, URDF, LIMITS)
        out[arm] = (dp.hand_in_palm(shape, arm, joints),
                    dp.hand_in_palm(shape, arm, joints, finger_q=tg.finger_q(arm, CFG['hand']['open_pos'])))
    return out


@pytest.mark.parametrize('arm', ['right', 'left'])
def test_open_hand_thumb_lower(arm, hands):
    """open_pos 大拇指橫擺過來（20）：手最低處在掌心下方約 8.8 cm，手指伸直只有 4.5（掌心座標 +X = 掌心外）。"""
    straight, opened = hands[arm]
    assert straight[:, 0].max() * 100 == pytest.approx(4.5, abs=0.3)
    if CFG['hand']['open_pos'][1] <= 50:
        assert opened[:, 0].max() * 100 > 7.5


@pytest.mark.parametrize('arm', ['right', 'left'])
def test_clear_top_open_hand(arm, hands):
    """放開後抬起：張開手勢離 b1 3 cm 要比原本（place_gap 1 + palm_gap 1 + 多抬 + lift 5）高；細的 b2 不會比較低。"""
    straight, opened = hands[arm]
    g = tg.grip_vec(arm, [4.5, 1.7, 4.2])
    t0, t1 = 40.0, tg.place_tilt(40.0, 15.0)
    for size, must_raise in ((B1, True), (B2, False)):
        old = 1 + 1 + tg.extra_height_m(straight, arm, t0, size, grip_m=g) * 100 + tg.untilt_dz_cm(arm, t0, t1, g) + 5
        new = tg.standoff_top_m(opened, arm, t1, size, 0.03, g) * 100
        if must_raise:
            assert new > old + 1.0
        assert max(old, new) >= old


@pytest.mark.parametrize('arm', ['right', 'left'])
def test_grasp_extra_open_hand(arm, hands):
    """2026-12-08：40° 抓取高度也看實際張開的手勢（離瓶子 tilt_clear_cm）。b1 掌心離瓶頂 1.8 → 約 4.7，
    細的 b2 維持伸直模型的值；0°、沒給張開手勢 = 原本的 extra_height_m。"""
    straight, opened = hands[arm]
    gap = CFG['grasp']['palm_gap_cm'] / 100.0
    clear = CFG['grasp']['tilt_clear_cm'] / 100.0
    old_b1 = tg.extra_height_m(straight, arm, 40.0, B1)
    new_b1 = tg.grasp_extra_m(straight, opened, arm, 40.0, B1, gap, clear)
    assert (gap + new_b1) * 100 == pytest.approx(4.7, abs=0.4) and new_b1 > old_b1 + 0.02
    assert tg.grasp_extra_m(straight, opened, arm, 40.0, B2, gap, clear) == pytest.approx(
        tg.extra_height_m(straight, arm, 40.0, B2))
    assert tg.grasp_extra_m(straight, opened, arm, 0.0, B1, gap, clear) == 0.0
    assert tg.grasp_extra_m(straight, None, arm, 40.0, B1, gap, clear) == pytest.approx(old_b1)
    assert 0.0 <= CFG['grasp']['tilt_clear_cm'] <= 2.0


# ---------------------------------------------------------------------------
# 手指角度發給 MoveIt（2026-12-08，adapters.FingerStates）
# ---------------------------------------------------------------------------
def test_finger_states_parse_and_names():
    pytest.importorskip('sensor_msgs')
    from sp3_task_manager import adapters
    FS = adapters.FingerStates
    order = list(tg.HAND_JOINTS)
    # SDK 的格式（.200 /cb_right_hand_state）：有名字照名字對，順序亂了也一樣
    assert FS.parse(order, [250, 20, 250, 250, 250, 250]) == [250, 20, 250, 250, 250, 250]
    assert FS.parse(order[::-1], [6, 5, 4, 3, 2, 1]) == [1, 2, 3, 4, 5, 6]
    assert FS.parse([], [1, 2, 3, 4, 5, 6, 7]) == [1, 2, 3, 4, 5, 6]          # 沒名字照順序、多的不要
    assert FS.parse([], [1, 2, 3]) is None
    assert FS.parse([], [-5, 300, 0, 0, 0, 0])[:2] == [0.0, 255.0]            # 超出 0～255 夾回來
    # 發出去的名字都是 URDF 的手指關節（含被動關節），左右各 11 個
    if os.path.exists(URDF):
        import xml.etree.ElementTree as ET
        urdf_joints = {j.get('name') for j in ET.parse(URDF).getroot().iter('joint')}
        assert FS.NAMES <= urdf_joints and len(FS.NAMES) == 22


def test_finger_states_message():
    pytest.importorskip('sensor_msgs')
    from sp3_task_manager import adapters

    class Clock:
        def now(self):
            class T:
                def to_msg(self):
                    return None
            return T()

    class Node:
        def get_clock(self):
            return Clock()
    fs = adapters.FingerStates.__new__(adapters.FingerStates)
    fs.node = Node()                                                          # 假的 JointState（stamp 不檢查型別）
    fs._msg = lambda: type('M', (), {'name': [], 'position': [], 'header': type('H', (), {})()})()
    m = fs.message({'right': [250, 20, 250, 250, 250, 250]})
    q = dict(zip(m.name, m.position))
    want = tg.finger_q('right', [250, 20, 250, 250, 250, 250])
    assert q == pytest.approx(want) and all(n.startswith('rh_') for n in q)
    assert q['rh_thumb_cmc_yaw'] > 1.0                                        # open_pos 大拇指橫擺過來
