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


def test_config_defaults():
    g = CFG['grasp']
    assert g['tilt_deg'] == 0.0 and g['tilt_extra_cm'] == 0.0           # 預設 = 原本的抓法
    assert 0.0 <= g['tilt_deg'] <= tg.MAX_TILT
