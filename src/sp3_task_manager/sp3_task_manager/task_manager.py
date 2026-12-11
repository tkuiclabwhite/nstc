"""子三任務管理：接主控的取放任務，串接藥瓶辨識、手臂、手。

對外（L2，給主控）
    /manip/pick_place  Action，型別用主控的 interfaces/action/ExecuteTaskPlan
                       goal 的 keys/values 欄位見 goal.py
    /manip/status      std_msgs/String（JSON），1 Hz：state IDLE / BUSY / ERROR / ESTOP
    /estop             std_msgs/Bool，True = 急停（測試平台用；正式型別待定）
給網頁（SP3TaskInterface）
    /manip/test_cmd    std_msgs/String（JSON）：測試區指令（回站姿、預備姿勢、移到某點、移到某瓶上方），格式見 try_cmd.py
    /manip/test_result std_msgs/String（JSON）：{"id", "cmd", "ok", "message"}
    /manip/pose        std_msgs/String（JSON），2 Hz：左右手掌心（模擬、實機）、要抓的藥瓶、最後的掌心目標，
                       各有 base_link（m）與桌面座標（cm）
    /manip/target      std_msgs/String（JSON）：要抓的藥瓶（RobotViewer 畫綠色）
    /manip/speed       std_msgs/Float64：手臂速度（Dynamixel 單位，1～80），之後的任務、測試都用這個；
                       馬上轉送 /arm_speed_cmd。/manip/status 的 speed 是現在的值

流程階段（S3-05 feedback.stage）：0 辨識、1 規劃、2 接近、3 抓取、4 驗證、5 放置、6 退回。
Feedback.status 格式：'<階段號> <階段名>｜retry=<n>｜<說明>'，progress = 完成的階段 / 7。
Result.error_code 是 errors.py 的序號（0 = 成功），message 開頭是完整錯誤碼。

參數
    config   設定檔路徑（預設 share/sp3_task_manager/config/task_manager.yaml）
    dry_run  要模擬哪幾段：true / all = 全部、false = 全部接實機、或 vision,arm,hand 任意組合
             （例如 vision = 假藥瓶、手臂和手真的動）。沒給（config）= 用設定檔的 dry_run.modules。
             設定檔的 dry_run.fail 可模擬模擬段的失敗
"""
import json
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from interfaces.action import ExecuteTaskPlan
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from sp3_task_manager.adapters import LATCHED_QOS
from sp3_task_manager import adapters, dry_run as dry_mod, goal as goal_mod, grasp_plan, try_cmd
from sp3_task_manager import task_log, tilt_grasp
from sp3_task_manager.tilt_grasp import MAX_TILT
from sp3_task_manager.arm_shape import ArmShape, real_ticks_converter
from sp3_task_manager.errors import (BOTTLE_NOT_FOUND, ESTOP, GRASP_FAILED, OK, OUT_OF_RANGE, TIMEOUT,
                                     TaskError, code_text)

SWITCH_ARM = (GRASP_FAILED, OUT_OF_RANGE)    # 這隻手到不了或規劃失敗：換另一隻手試

SPEED_MAX = 80.0   # 實機最多 80（Dynamixel 單位；2026-12-08 50 → 80，real_arm_bridge MAX_SPEED）
STAGES = ['辨識', '規劃', '接近', '抓取', '驗證', '放置', '退回']


class Canceled(Exception):
    pass


class TaskManager(Node):
    def __init__(self):
        super().__init__('sp3_task_manager')
        default_cfg = os.path.join(get_package_share_directory('sp3_task_manager'),
                                   'config', 'task_manager.yaml')
        self.declare_parameter('config', default_cfg)
        # ros2 run -p dry_run:=true 會被當成 bool，所以不限型別，一律轉字串解析
        self.declare_parameter('dry_run', 'config', ParameterDescriptor(dynamic_typing=True))
        with open(self.get_parameter('config').value, encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)
        dry = self.get_parameter('dry_run').value
        if dry in ('', 'config'):      # launch 沒給 → 用設定檔
            dry = self.cfg['dry_run'].get('modules')
        self.dry_run = dry_mod.parse(dry)
        # real_arm：true / false 覆蓋設定檔的 real_arm.required（launch real_arm:=false = 只測 MoveIt，不用另一份設定檔）
        self.declare_parameter('real_arm', 'config', ParameterDescriptor(dynamic_typing=True))
        real = str(self.get_parameter('real_arm').value).strip().lower()
        if real in ('true', 'false'):
            self.cfg.setdefault('real_arm', {})['required'] = real == 'true'
        elif real not in ('', 'config'):
            raise ValueError(f'real_arm 只接受 true / false / config，收到 {real!r}')

        self.state = 'IDLE'
        self.task_id = ''
        self.stage = -1
        self.last_error = ''
        self.feedback_text = ''     # 最新一筆 feedback.status、上一個任務的 result.message：放進 /manip/status，
        self.last_message = ''      # 讓不是送任務的那一方（網頁）也看得到（rosbridge 訂不到 action 的 feedback topic）
        self.estop = False
        self._lock = threading.Lock()
        self._busy = False
        self._gh = None
        self._deadline = float('inf')
        self._arm_used = None
        self._holding = None         # 上一個任務沒給放置點、藥瓶還在哪隻手上（ready／站姿不改那隻手的手勢）
        self._others = []            # 這次任務的其他藥瓶（場景用）
        self._last_lift = None       # 最近一次抓取的抬起點（arm, 點, 是否手腕往下, 手指朝向, approach），_clear_view 用
        self._test_cancel = False   # 網頁測試區按了取消
        self._grasp_tilt = None      # 這次抓取用的手腕往下：(角度, 多抬幾 cm)；放置要用一樣的（藥瓶在手上的相對位置）
        self._prefetch = None        # 抓取途中先算放置朝向的執行緒（_prefetch_place）
        # 任務紀錄（OKR Q2-8）：每個任務結束寫一筆到 log.dir 的 tasks_YYYYMMDD.csv／.jsonl（task_log.py）
        log_cfg = self.cfg.get('log') or {}
        self._log_dir = log_cfg.get('dir', '~/sp3_task_logs') if log_cfg.get('enabled', True) else None
        self._rec = None

        # 執行中的任務要一邊等其他 topic，所以訂閱放另一個 callback group、用多執行緒 executor
        sub_group = MutuallyExclusiveCallbackGroup()
        def client(name, real, dry):
            return (dry if name in self.dry_run else real)(self, self.cfg, sub_group)

        self.vision = client('vision', adapters.VisionClient, adapters.DryVisionClient)
        self.arm = client('arm', adapters.ArmClient, adapters.DryArmClient)
        self.hand = client('hand', adapters.HandClient, adapters.DryHandClient)
        # 靈巧手實際的手指角度發給 MoveIt（/joint_states），規劃、碰撞檢查算到真的手形（2026-12-08，見 adapters.FingerStates）
        self.fingers = adapters.FingerStates(self) if self.cfg['hand'].get('publish_finger_states', True) else None

        self.create_subscription(Bool, '/estop', self._estop_cb, 10, callback_group=sub_group)
        self.pub_status = self.create_publisher(String, '/manip/status', 10)
        # 要抓的藥瓶（只給 RobotViewer 畫，跟 /arm_ik_obstacles 分開：它不是障礙物）。
        # {"class", "objects": [stick]}，objects 空 = 沒有目標。辨識到時發、之後跟 /manip/status 一起每秒重發，任務結束 10 秒後清掉
        self.pub_target = self.create_publisher(String, '/manip/target', LATCHED_QOS)
        self._target = None
        self._target_until = float('inf')
        self.create_timer(1.0, self._publish_status, callback_group=sub_group)

        # 網頁測試區、座標顯示
        self.create_subscription(String, '/manip/test_cmd', self._test_cb, 10, callback_group=sub_group)
        self.create_subscription(Float64, '/manip/speed', self._speed_cb, 10, callback_group=sub_group)
        self.create_subscription(Float64, '/manip/tilt', self._tilt_cb, 10, callback_group=sub_group)
        self.create_subscription(Float64, '/manip/untilt', self._untilt_cb, 10, callback_group=sub_group)
        self.pub_test = self.create_publisher(String, '/manip/test_result', 10)
        self.pub_pose = self.create_publisher(String, '/manip/pose', 10)
        self._shape, self._ticks_to_q = self._load_fk()
        self._q_sim, self._q_real = {}, (0.0, {})     # 模擬的關節角；(收到時間, 實機馬達刻度)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10, callback_group=sub_group)
        self.create_timer(0.5, self._publish_pose, callback_group=sub_group)

        self._server = ActionServer(
            self, ExecuteTaskPlan, '/manip/pick_place',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        dry = '、'.join(m for m in dry_mod.MODULES if m in self.dry_run)
        real = '要實機跟隨' if self.cfg.get('real_arm', {}).get('required', True) else '只看 MoveIt，不管實機'
        self.get_logger().info(f'等待取放任務：/manip/pick_place{f"（模擬：{dry}）" if dry else ""}（手臂：{real}）')

    # ------------------------------------------------------------------
    # 狀態
    # ------------------------------------------------------------------
    def _publish_status(self):
        d = {'state': self.state, 'task_id': self.task_id,
             'stage': self.stage, 'stage_name': STAGES[self.stage] if self.stage >= 0 else '',
             'last_error': self.last_error, 'feedback': self.feedback_text, 'last_message': self.last_message,
             'dry_run': [m for m in dry_mod.MODULES if m in self.dry_run], 'speed': self.arm.speed,
             'tilt': self.arm.tilt, 'untilt': self.arm.place_untilt,
             'stamp': time.time()}
        self.pub_status.publish(String(data=json.dumps(d, ensure_ascii=False)))
        if self._target is not None and time.monotonic() > self._target_until:
            self._target = None
        self.pub_target.publish(String(data=json.dumps(self._target or {'class': '', 'objects': []})))

    def _estop_cb(self, msg):
        if msg.data and not self.estop:
            self.get_logger().error('收到急停')
            self.hand.stop()
            self.arm.stop('急停')
            self.state = 'ESTOP'
        elif not msg.data and self.estop:
            self.get_logger().info('急停解除')
            self.state = 'BUSY' if self._busy else 'IDLE'
        self.estop = bool(msg.data)
        self._publish_status()

    # ------------------------------------------------------------------
    # 等待（轉接層都透過這兩個等，取消、急停、逾時都在這裡檢查）
    # ------------------------------------------------------------------
    def _check(self):
        if self.estop:
            raise TaskError(ESTOP, '急停中')
        if (self._gh is not None and self._gh.is_cancel_requested) or self._test_cancel:
            raise Canceled()
        if time.monotonic() > self._deadline:
            raise TaskError(TIMEOUT, f'超過任務時限（階段：{STAGES[self.stage] if self.stage >= 0 else self.task_id}）')

    def sleep(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self._check()
            time.sleep(0.02)

    def wait_until(self, pred, timeout, code, what):
        """pred() 回傳非 None 就結束並回傳該值；超過 timeout 丟 TaskError(code, what)。"""
        end = time.monotonic() + timeout
        while True:
            self._check()
            v = pred()
            if v is not None:
                return v
            if time.monotonic() > end:
                raise TaskError(code, what)
            time.sleep(0.02)

    # ------------------------------------------------------------------
    # Action
    # ------------------------------------------------------------------
    def _on_goal(self, request):
        with self._lock:
            if self.estop:
                self.get_logger().warning('拒絕任務：急停中')
                return GoalResponse.REJECT
            if self._busy:
                self.get_logger().warning(f'拒絕任務：{self.task_id} 還在執行')
                return GoalResponse.REJECT
            self._busy = True     # 在這裡就佔住，免得兩個 goal 同時被接受
        return GoalResponse.ACCEPT

    def _feedback(self, stage, retry, detail):
        self.stage = stage
        fb = ExecuteTaskPlan.Feedback()
        fb.status = f'{stage} {STAGES[stage]}｜retry={retry}｜{detail}'
        fb.progress = float(stage) / len(STAGES)
        task_log.mark_stage(self._rec, stage, retry)
        self._gh.publish_feedback(fb)
        self.feedback_text = fb.status
        self._publish_status()
        self.get_logger().info(f'[{self.task_id}] {fb.status}')

    def _execute(self, gh):
        t0 = time.monotonic()
        self._gh = gh
        self._deadline = float('inf')
        self._arm_used = None
        self._last_lift = None
        self.task_id = ''
        self.state, self.stage, self.last_error = 'BUSY', -1, ''
        self.feedback_text = ''
        self._target, self._target_until = None, float('inf')
        self._rec = task_log.new_record(dry_run=[m for m in dry_mod.MODULES if m in self.dry_run],
                                        speed=self.arm.speed, tilt_deg=self.arm.tilt)
        result = ExecuteTaskPlan.Result()
        outcome = 'failed'
        try:
            # goal 格式錯也要記得是哪個任務：先記主控送來的原始 task_id
            raw = dict(zip(gh.request.subtask.parameter_keys, gh.request.subtask.parameter_values))
            self._rec['task_id'] = str(raw.get('task_id', ''))
            g = goal_mod.parse(gh.request.subtask.parameter_keys,
                               gh.request.subtask.parameter_values, self.cfg)
            self.task_id = g.task_id
            self._rec.update(task_id=g.task_id, bottle_class=g.bottle_class, arm_request=g.arm,
                             place_target=g.place_target, timeout_s=g.timeout_s)
            self._deadline = t0 + g.timeout_s
            note = self._run(g)
            gh.succeed()
            result.success, result.error_code = True, OK
            result.message = f'OK task_id={g.task_id} duration_s={time.monotonic() - t0:.1f}｜{note}'
            self.state = 'IDLE'
            outcome = 'success'
        except Canceled:
            self.hand.stop()
            self.arm.drop_held()
            gh.canceled()
            result.success, result.error_code = False, OK
            result.message = f'已取消 task_id={self.task_id} duration_s={time.monotonic() - t0:.1f}'
            self.state = 'IDLE'
            outcome = 'canceled'
        except TaskError as e:
            self.hand.stop()
            self.arm.drop_held()
            gh.abort()
            result.success, result.error_code = False, e.code
            result.message = f'{e} task_id={self.task_id} duration_s={time.monotonic() - t0:.1f}'
            self.last_error = code_text(e.code)
            self.state = 'ESTOP' if self.estop else 'ERROR'
        except Exception as e:      # 程式錯誤也要讓主控收到結果，不能卡住
            self.get_logger().error(f'未預期的錯誤：{e!r}')
            self.hand.stop()
            self.arm.drop_held()
            gh.abort()
            result.success, result.error_code = False, GRASP_FAILED
            result.message = f'{code_text(GRASP_FAILED)} 程式錯誤：{e!r}'
            self.state = 'ERROR'
        finally:
            self.get_logger().info(f'[{self.task_id}] 結果：{result.message}')
            self._write_log(outcome, result)
            self.last_message = result.message
            self._target_until = time.monotonic() + 10.0
            self._gh = None
            with self._lock:
                self._busy = False
            self._publish_status()
        return result

    def _write_log(self, outcome, result):
        """任務紀錄寫一筆（task_log）。寫不了只記警告，不影響任務結果。"""
        rec, self._rec = self._rec, None
        if rec is None or self._log_dir is None:
            return
        try:
            rec['task_id'] = rec['task_id'] or self.task_id
            rec['arm_used'] = self._arm_used
            code = code_text(result.error_code) if outcome == 'failed' else ''
            task_log.finish(rec, outcome, code, result.message, self.stage,
                            STAGES[self.stage] if self.stage >= 0 else '')
            path = task_log.write(rec, self._log_dir)
            self.get_logger().info(f'[{rec["task_id"]}] 紀錄寫到 {path}')
        except Exception as e:      # noqa: BLE001  紀錄失敗不能讓任務失敗
            self.get_logger().warning(f'任務紀錄寫不了：{e!r}')

    def _palm_now(self, arm):
        """現在的掌心（量測座標 cm）：{'sim': [...], 'real': [...]}，算不出來的不放（任務紀錄用）。"""
        if self._shape is None:
            return {}
        t_real, ticks = self._q_real
        q_real = self._ticks_to_q(ticks) if self._ticks_to_q and ticks and time.monotonic() - t_real < 1.0 else {}
        out = {}
        for k, q in (('sim', self._q_sim), ('real', q_real)):
            try:
                if q:
                    out[k] = grasp_plan.to_meas(self._shape.palm(q, arm), self.cfg['frames']).tolist()
            except Exception:       # noqa: BLE001  關節不齊（例如還沒收到）就不記
                pass
        return out

    def _speed_cb(self, msg):
        v = float(msg.data)
        if not 1.0 <= v <= SPEED_MAX:
            self.get_logger().warn(f'速度 {v:g} 不在 1～{SPEED_MAX:g}，不理它')
            return
        self.arm.set_speed(v)
        self.get_logger().info(f'手臂速度改成 {v:g}')
        self._publish_status()

    def _tilt_cb(self, msg):
        """手腕往下幾度（從上方抓時指尖往下，0 = 掌心正朝下）。執行中不改：預抓和抓取的姿態要一樣。"""
        v = float(msg.data)
        if not 0.0 <= v <= MAX_TILT:
            self.get_logger().warn(f'手腕往下 {v:g}° 不在 0～{MAX_TILT:g}，不理它')
            return
        if self._busy:
            self.get_logger().warn(f'手腕往下 {v:g}° 沒改：{self.task_id or "任務"} 還在執行（預抓和抓取的姿態要一樣），做完再改')
            return
        self.arm.set_tilt(v)
        self.get_logger().info(f'手腕往下改成 {v:g}°（{"掌心正朝下" if v == 0 else "之後從上方抓都用這個角度"}）')
        self._publish_status()

    def _untilt_cb(self, msg):
        """放下回正幾度：放藥瓶時手腕往下 = 抓的角度 − 這個（最低 0）。執行中也可以改，下一次放下開始用。"""
        v = float(msg.data)
        if not 0.0 <= v <= MAX_TILT:
            self.get_logger().warn(f'放下回正 {v:g}° 不在 0～{MAX_TILT:g}，不理它')
            return
        self.arm.set_untilt(v)
        self.get_logger().info(f'放下回正改成 {v:g}°（放藥瓶時手腕往下 = 抓的角度 − {v:g}，最低 0）')
        self._publish_status()

    # ------------------------------------------------------------------
    # 網頁測試區（不跑完整流程）：跟取放任務共用 _busy，同時只做一件事
    # ------------------------------------------------------------------
    def _test_cb(self, msg):
        try:
            c = try_cmd.parse(msg.data, self.cfg)
        except ValueError as e:
            try:
                d = json.loads(msg.data)
                c = {'id': d.get('id', ''), 'cmd': d.get('cmd', '?')}
            except (ValueError, AttributeError):
                c = {'id': '', 'cmd': '?'}
            self._test_result(c, False, f'指令格式不對：{e}')
            return
        if c['cmd'] == 'cancel':
            if self._busy and self.task_id == 'TEST':
                self._test_cancel = True
            return
        with self._lock:
            reason = '急停中' if self.estop else (f'{self.task_id or "任務"} 還在執行' if self._busy else '')
            if not reason:
                self._busy = True
        if reason:
            self._test_result(c, False, f'沒有執行：{reason}')
            return
        threading.Thread(target=self._run_test, args=(c,), daemon=True).start()

    def _test_status(self, text):
        self.feedback_text = text
        self._publish_status()
        self.get_logger().info(f'[TEST] {text}')

    def _run_test(self, c):
        t0 = time.monotonic()
        self.task_id, self.state, self.stage, self.last_error = 'TEST', 'BUSY', -1, ''
        self._test_cancel = False
        self._deadline = t0 + self.cfg['timeouts'].get('test_s', 120.0)
        ok, text = False, ''
        try:
            self.arm.set_speed()
            if c['cmd'] == 'stand':
                self._test_status('回站姿')
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, []))   # 場景先放桌子、小桌子再動
                note = self._hands_to('both', 'stand_pos')     # 先張開再下去：站姿附近一直是全張開（錄路線時也是）
                text = f'回到站姿（{self.arm.stand(self)}）{note}'
            elif c['cmd'] == 'ready':
                self._test_status(f'回預備姿勢（{c["arm"]}）')
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, []))
                text = f'回到預備姿勢（{self.arm.ready(self, c["arm"])}）'
                text += self._hands_to(c['arm'], 'open_pos')
            elif c['cmd'] == 'record_ready':
                self._test_status('錄 ready 路線：左手、右手依序舉到 ready')
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, []))
                text = self.arm.record_ready(self) + self._hands_to('both', 'open_pos')
            elif c['cmd'] == 'move':
                tf = try_cmd.both_frames(c['pos_cm'], self.cfg)['table']
                self._test_status(f'移到 桌面 右 {tf[0]}、前 {tf[1]}、上 {tf[2]}（{c["arm"]}、{c["approach"]}）')
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, []))
                if c['approach'] == 'top' and self.arm.pose_mode():
                    arm, yaw, _ = self._tilted_move(c['pos_cm'], c['arm'], '測試：移到指定點')
                    text = (f'{arm} 手到了（手腕往下 {self.arm.tilt:g}°、手指 {yaw:+.0f}°{self._grip_note(arm, yaw)}）'
                            + self._reach_note(c['pos_cm'], arm))
                else:
                    arm = self.arm.move(self, c['pos_cm'], c['approach'], c['arm'], '測試：移到指定點')
                    text = f'{arm} 手到了' + self._reach_note(c['pos_cm'], arm)
            else:   # bottle
                self._test_status(f'找 {c["cls"]}')
                xyz, size, others = self.vision.locate(self, c['cls'])
                self._target = {'class': c['cls'],
                                'objects': [grasp_plan.bottle_obstacle(c['cls'], xyz, size, 0.0, oid='sp3_target')]}
                self._target_until = float('inf')
                pos = try_cmd.above_bottle(xyz, size, c['above'], self.cfg['frames'])
                self._test_status(f'移到 {c["cls"]} 瓶頂上方 {c["above"]:g} cm')
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, others))
                if self.arm.pose_mode():
                    # 手腕往下／抓取中心：照手的外形多抬（同取放流程），上方 cm 填 palm_gap_cm（1）就是抓取時的姿勢
                    arm, yaw, extra = self._tilted_move(pos, c['arm'], f'測試：移到 {c["cls"]} 上方', size=size)
                    text = (f'{arm} 手到了 {c["cls"]} 瓶頂上方 {c["above"]:g} + {extra:.1f} cm'
                            f'（手腕往下 {self.arm.tilt:g}°、手指 {yaw:+.0f}°{self._grip_note(arm, yaw)}）')
                else:
                    arm = self.arm.move(self, pos, 'top', c['arm'], f'測試：移到 {c["cls"]} 上方')
                    text = f'{arm} 手到了 {c["cls"]} 瓶頂上方 {c["above"]:g} cm'
                text += self._reach_note(grasp_plan.to_meas(xyz, self.cfg['frames']), arm)
            ok = True
            self.state = 'IDLE'
        except Canceled:
            self.arm.stop('網頁測試取消')
            text, self.state = '已取消', 'IDLE'
        except TaskError as e:
            text, self.last_error = str(e), code_text(e.code)
            self.state = 'ESTOP' if self.estop else 'ERROR'
        except Exception as e:      # noqa: BLE001  程式錯誤也要回報，不能卡在 BUSY
            self.get_logger().error(f'[TEST] 未預期的錯誤：{e!r}')
            text, self.state = f'程式錯誤：{e!r}', 'ERROR'
        finally:
            text += f' duration_s={time.monotonic() - t0:.1f}'
            self.last_message = text
            self._target_until = time.monotonic() + 10.0
            self._deadline = float('inf')
            with self._lock:
                self._busy = False
            self._test_result(c, ok, text)
            self._publish_status()

    def _tilted_move(self, pos_cm, arm_choice, what, size=None):
        """測試區：手腕往下（self.arm.tilt）移到 pos_cm（量測座標 cm）。size（藥瓶）有給就照手的外形多抬（同取放流程）。
        auto 時照 arm_order、可及範圍表一隻一隻試（手指朝向要知道是哪隻手才算得出來）。回傳 (手, 手指朝向, 多抬幾 cm)。"""
        order = grasp_plan.arm_order(arm_choice, pos_cm)
        if arm_choice == 'auto':
            order = [a for a in order if a in grasp_plan.reachable_arms(pos_cm, self.cfg)] or order
        errs = []
        for a in order:
            extra = self.arm.tilt_extra_cm(a, size) if size is not None else 0.0
            p = np.asarray(pos_cm, float) + [0.0, 0.0, extra]
            try:
                yaw = self.arm.move_tilted(self, p, a, self.arm.tilt_yaws(self, a, [p], route=[0]), what)
                return a, yaw, extra
            except TaskError as e:
                if e.code not in SWITCH_ARM:
                    raise
                errs.append((a, e))
        if len(errs) == 1:
            raise errs[0][1]
        raise TaskError(errs[0][1].code, '｜'.join(f'{"左" if a == "left" else "右"}手：{e.detail}' for a, e in errs))

    def _grip_note(self, arm, yaw):
        """有設定抓取中心時，說掌心往回退了多少（測試結果、任務回報用）。"""
        sh = tilt_grasp.grip_shift(arm, self.arm.tilt, yaw, self.arm.grip_m(arm))
        if not sh.any():
            return ''
        d = grasp_plan.to_meas(sh, self.cfg['frames']) - grasp_plan.to_meas(np.zeros(3), self.cfg['frames'])
        return f'、抓取中心對準，掌心退 前 {-d[0]:+.1f}、右 {-d[1]:+.1f} cm'

    def _reach_note(self, pos_cm, arm):
        """workspace 表（設定檔的可及範圍）算不算得到：測試時順便驗證表對不對。"""
        inside = arm in grasp_plan.reachable_arms(pos_cm, self.cfg)
        return f'（可及範圍表：{"範圍內" if inside else "範圍外"}）'

    def _test_result(self, c, ok, text):
        self.get_logger().info(f'[TEST] 結果：{"OK" if ok else "失敗"} {text}')
        self.pub_test.publish(String(data=json.dumps(
            {'id': c.get('id', ''), 'cmd': c.get('cmd'), 'ok': ok, 'message': text}, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # 座標顯示（/manip/pose）：掌心用 URDF 算（只讀關節，不讀 STL），實機用馬達刻度經 arm_config 換算
    # ------------------------------------------------------------------
    def _load_fk(self):
        try:
            urdf = os.path.join(get_package_share_directory('seven_axis_arm_urdf'), 'urdf',
                                'seven_axis_arm_urdf.urdf')
            shape = ArmShape(urdf, get_package_share_directory, meshes=False)
        except Exception as e:      # noqa: BLE001
            self.get_logger().warning(f'讀不到手臂 URDF，網頁不顯示掌心座標：{e}')
            return None, None
        try:
            conv = real_ticks_converter(os.path.join(get_package_prefix('armpackage'), 'lib', 'armpackage'))
        except Exception:           # noqa: BLE001
            conv = None
        return shape, conv

    def _joint_cb(self, msg):
        if not msg.name:
            return
        if msg.name[0].isdigit():   # driver：馬達 ID、刻度
            self._q_real = (time.monotonic(), {int(n): p for n, p in zip(msg.name, msg.position)})
        else:                       # MoveIt：關節名、rad
            self._q_sim.update(zip(msg.name, msg.position))

    def _publish_pose(self):
        d = {'palm': {}, 'target': None, 'goal': None, 'stamp': time.time()}
        if self._shape is not None:
            t_real, ticks = self._q_real
            q_real = self._ticks_to_q(ticks) if self._ticks_to_q and ticks and time.monotonic() - t_real < 1.0 else {}
            for arm in ('left', 'right'):
                d['palm'][arm] = {
                    k: try_cmd.both_frames(grasp_plan.to_meas(self._shape.palm(q, arm), self.cfg['frames']), self.cfg)
                    if q else None for k, q in (('sim', self._q_sim), ('real', q_real))}
        if self._target and self._target['objects']:
            o = self._target['objects'][0]
            c = [(a + b) / 2 for a, b in zip(o['a'], o['b'])]
            d['target'] = dict(try_cmd.both_frames(grasp_plan.to_meas(c, self.cfg['frames']), self.cfg),
                               **{'class': self._target['class']})
        goal = getattr(self.arm, 'last_goal', None)
        if goal is not None:
            d['goal'] = dict(try_cmd.both_frames(goal[0], self.cfg), arm=goal[1], what=goal[2])
        self.pub_pose.publish(String(data=json.dumps(d, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # 取放流程
    # ------------------------------------------------------------------
    def _run(self, g):
        gc = self.cfg['grasp']
        max_retry = self.cfg['retries']['grasp']
        # 先回預備姿勢（ready pose，2026-11-19 決定）：第一個任務從 stand 舉上來，之後本來就在 ready（手臂端直接回成功）。
        # 位置在設定檔 ready_pose（via = path：照錄好的路線兩隻手一起走；move：/arm_move 移過去；arm_ready：手臂端 /arm_ready）。場景先放桌子
        self._feedback(0, 0, '回預備姿勢')
        self.arm.set_speed()
        self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, []))
        self.get_logger().info(f'[{g.task_id}] 回到預備姿勢：{self.arm.ready(self)}{self._hands_to("both", "open_pos")}')
        for retry in range(max_retry + 1):
            try:
                poses, size = self._pick(g, retry)
                break
            except TaskError as e:
                if e.code != GRASP_FAILED:
                    raise
                # 最後一次也要張開（2026-12-08 第 5 組：重試用完手就握著停在桌上，使用者發現）。手臂留在原地，下一個任務會先回 ready
                self._back_off()
                if retry == max_retry:
                    raise
                self.get_logger().warning(f'[{g.task_id}] 抓取失敗，重試：{e}')

        retreat_note = ''
        if g.place_target:
            self._join_prefetch()        # 抓取途中先算的放置朝向（_prefetch_place）：等它算完，下面直接用快取
            tgt, approach, above, place, retreat, tilted, p_tilt = self._place_points(
                poses.arm, self._grasp_tilt, size, g.place_target)
            note = ''
            bottom = np.asarray(tgt['pos_cm'], float)
            h_cm = float(size[2]) * 100.0
            if tilted:
                g_tilt = self._grasp_tilt[0]
                if self._rec is not None:
                    self._rec['place_tilt_deg'] = p_tilt
                yaws, retreat = self._place_yaws(poses.arm, place, above, retreat, p_tilt)
                if p_tilt != g_tilt:
                    note = f'（手腕往下 {g_tilt:g}° → {p_tilt:g}° 放下）'
            self._feedback(5, 0, f'移到 {g.place_target} 上方{note}')
            if tilted:
                yaw = self.arm.move_tilted(self, above, poses.arm, yaws, '移到放置點上方', tilt=p_tilt, place=True)
                if p_tilt != g_tilt:
                    # MoveIt 裡手上的藥瓶是抓的時候掛上去的（跟著手轉了），重新掛成直立：瓶底在放置面上方 place_gap + lift
                    c = np.asarray(tgt['pos_cm'], float) + [0.0, 0.0, gc.get('place_gap_cm', 1.0) + gc['lift_cm']
                                                            + float(size[2]) * 50.0]
                    self.arm.detach(self)
                    self.arm.attach(self, poses.arm,
                                    grasp_plan.held_obstacle(grasp_plan.from_meas(c, self.cfg['frames']), size))
            else:
                self.arm.move(self, above, approach, poses.arm, '移到放置點上方')
            # 放下那一步桌子上方的加厚暫時改小：實機跟隨開著時 moveit_bridge 也檢查實機的位置（比模擬低 0.17 × 前），
            # 實機瓶底離桌 place_gap_cm（1）一定在加厚（3）裡面（2026-11-19 實機三次都 collision）。抬起後改回來
            self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, self._others,
                                                          table_top_margin_cm=gc['place_table_margin_cm']))
            if tilted:
                self.arm.move_tilted(self, place, poses.arm, [yaw], '放下', tilt=p_tilt, place=True)
            else:
                self.arm.move(self, place, approach, poses.arm, '放下')
            self.hand.open(self, poses.arm)
            self.arm.detach(self)
            try:
                if tilted:
                    self.arm.move_tilted(self, retreat, poses.arm, [yaw], '放下後抬起', tilt=p_tilt, place=True)
                else:
                    self.arm.move(self, retreat, approach, poses.arm, '放下後抬起')
            except TaskError as e:
                # 藥瓶已經放好了，抬起被拒絕（到不了、會撞、找不到路）不算任務失敗：照常回 ready（直接轉會撞到就先往上抬、
                # 再不行交給 moveit_bridge 規劃）。2026-12-03 實機 b1：放好、手張開後抬起被拒，整個任務回 MAN-E-002。
                # 執行到一半失敗（exec_failed）、取消、急停照常往上丟（實機已經停了）
                if not any(r in e.detail for r in adapters.ArmClient.TILT_RETRY):
                    raise
                self.get_logger().warning(f'[{g.task_id}] 放下後抬起沒做到（藥瓶已經放好，直接回預備姿勢）：{e}')
                retreat_note = f'（放下後抬起沒做到：{e.detail}）'
            # 放好的藥瓶放回場景當障礙物（放開時 detach 會把它從 MoveIt 整個拿掉）：回 ready 直接轉過去的路線檢查才看得到它，
            # 會撞到就改交給 moveit_bridge 規劃繞開。下一個任務開始時場景重放，就不在了
            placed = (f'{g.bottle_class}_placed', grasp_plan.from_meas(bottom + [0.0, 0.0, h_cm / 2], self.cfg['frames']), size)
            self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, self._others + [placed]))

        self._feedback(6, 0, '回預備姿勢')      # 任務之間停在 ready，收工才按 Stand
        self.get_logger().info(f'[{g.task_id}] 回到預備姿勢：{self.arm.ready(self)}')
        self._holding = None if g.place_target else poses.arm
        held = '' if g.place_target else '（沒有放置點，藥瓶還在手上）'
        return f'{poses.arm} 手 {g.bottle_class} → {g.place_target or "—"}{held}{retreat_note}'

    def _place_points(self, arm, grasp_tilt, size, target):
        """放置的幾個點（量測座標 cm）→ (tgt, approach, 上方, 放下, 放開後抬起, tilted, 放下的手腕角度)。
        grasp_tilt = 抓的時候 (手腕往下, 多抬 cm)，None = 不是從上方姿態模式抓的。放置前、抓取途中先算（_prefetch_place）都用這個。"""
        gc = self.cfg['grasp']
        tgt = self.cfg['place_targets'][target]
        approach = tgt.get('approach', 'top')
        above, place = grasp_plan.place_poses(tgt, gc, size, approach)
        tilted = grasp_tilt is not None and approach == 'top'
        p_tilt = 0.0
        if tilted:
            # 抓的時候手腕往下：藥瓶在手上的相對位置一樣（掌心在瓶頂上方多抬 extra）。放下時手腕回正一點（放下回正，
            # 2026-12-02 實機：用抓的角度放，瓶子斜斜的），藥瓶當成從抓取中心直直掛著，角度改了掌心高度跟著改（tilt_grasp.untilt_dz_cm）；
            # 手指水平朝向可以不一樣（藥瓶對垂直軸對稱），照放置點重新挑。水平用放下的抓取中心對準放置點（place=True）
            g_tilt, g_extra = grasp_tilt
            p_tilt = tilt_grasp.place_tilt(g_tilt, self.arm.place_untilt)
            dz = g_extra + tilt_grasp.untilt_dz_cm(arm, g_tilt, p_tilt, self.arm.grip_m(arm, place=True))
            above, place = above + [0.0, 0.0, dz], place + [0.0, 0.0, dz]
        # 放開後抬到手（照外形、張開手勢）離瓶頂 place_retreat_cm 再走（2026-12-02 實機：回 ready 掃到剛放好的藥瓶）：
        # 手腕往下時指尖在掌心下方 6～7 cm，只抬 lift_cm（5）手指還在瓶子兩側。藥瓶放開後掉到放置面上
        bottom = np.asarray(tgt['pos_cm'], float)
        retreat = np.array(above, dtype=float)
        if approach == 'top':
            z = bottom[2] + float(size[2]) * 100.0 + self.arm.clear_top_cm(arm, p_tilt, size,
                                                                          gc.get('place_retreat_cm', 3.0), place=True)
            retreat[2] = max(retreat[2], z)
        return tgt, approach, above, place, retreat, tilted, p_tilt

    def _prefetch_place(self, g, arm, grasp_tilt, size):
        """抓取途中（移到預抓位置、夾、抬起的時候）另一條執行緒先算放置的手指朝向（2026-12-08 使用者要的「邊動邊算」）。
        結果存在 ArmClient 的快取，放置時直接拿到：原本抬起確認夾住後才算，手停著等 1.5～3 秒（.200 忙的時候更久）。
        算不出來（到不了）不管，放置時會再算一次、照常報錯。ArmClient 的計算有鎖：抓取重試要算新的朝向時會先等它算完。"""
        if not g.place_target or grasp_tilt is None:
            return

        def work():
            try:
                _, _, above, place, retreat, tilted, p_tilt = self._place_points(arm, grasp_tilt, size, g.place_target)
                if tilted:
                    self._place_yaws(arm, place, above, retreat, p_tilt)
            except TaskError:
                pass                 # 到不了：放置時再算一次、照常報錯
            except Exception as e:   # noqa: BLE001 先算只是省時間，出錯不影響任務
                self.get_logger().warning(f'先算放置的手指朝向出錯（放置時再算）：{e!r}')
        self._join_prefetch()
        self._prefetch = threading.Thread(target=work, name='place_prefetch', daemon=True)
        self._prefetch.start()

    def _join_prefetch(self):
        t, self._prefetch = self._prefetch, None
        if t is not None:
            t.join()

    def _place_yaws(self, arm, place, above, retreat, tilt):
        """放置時手指要朝哪（ArmClient.tilt_yaws）：上方 → 放下 → 放開後抬起 都要做得到。回傳 (朝向, 抬起的位置)。
        2026-12-03 實機 b1：原本只檢查上方、放下，挑到手指朝前；放開後要抬到手離瓶頂 place_retreat_cm（比上方高 3.4 cm），
        手腕往下 20°、手指朝前在那個高度轉不到，bridge 拒絕。沒有一個朝向三點都行：照原本只看上方、放下挑，放開後只抬回上方。"""
        if retreat[2] > above[2] + 0.5:
            try:
                return (self.arm.tilt_yaws(self, arm, [place, above, retreat], route=[1, 0, 2], tilt=tilt, place=True),
                        retreat)
            except TaskError as e:
                if e.code != OUT_OF_RANGE:
                    raise
                self.get_logger().warning(f'放開後抬到掌心高 {retreat[2]:.1f} cm 的話手指朝哪都不行（{e.detail}），'
                                          f'放開後只抬回上方 {above[2]:.1f} cm')
        return (self.arm.tilt_yaws(self, arm, [place, above], route=[1, 0, 1], tilt=tilt, place=True),
                np.array(above, dtype=float))

    def _locate(self, g, retry):
        """找藥瓶。重試時（抓空之後手臂還在藥瓶旁邊）原地看不到 → 抬離藥瓶、回 ready 讓開相機再看一次，還看不到才 MAN-E-003。
        2026-12-08 使用者決定：第 5 組 5-3 抓空重試 5 次只成功 1 次，其餘都是重新辨識 5 秒內看不到藥瓶。"""
        try:
            return self.vision.locate(self, g.bottle_class)
        except TaskError as e:
            if retry == 0 or e.code != BOTTLE_NOT_FOUND:
                raise
            self.get_logger().warning(f'[{g.task_id}] 重試時看不到 {g.bottle_class}（{e}），手臂先回 ready 再看一次')
        self._feedback(0, retry, f'看不到 {g.bottle_class}，手臂先回 ready 再看一次')
        self._clear_view()
        return self.vision.locate(self, g.bottle_class)

    def _clear_view(self):
        """手臂讓開相機：先抬到這次抓取的抬起點（藥瓶正上方，姿勢跟抓的時候一樣、不會轉手腕掃到東西），再回 ready。
        抬不起來（規劃失敗）只記警告，照樣回 ready（ready 走之前也有碰撞檢查）。"""
        lift, self._last_lift = self._last_lift, None
        if lift is not None:
            arm, pt, tilted, yaw, approach = lift
            try:
                if tilted:
                    self.arm.move_tilted(self, pt, arm, [yaw], '抬離藥瓶')
                else:
                    self.arm.move(self, pt, approach, arm, '抬離藥瓶')
            except TaskError as e:
                if e.code == ESTOP:
                    raise
                self.get_logger().warning(f'抬離藥瓶失敗，直接回 ready：{e}')
        self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, self._others or []))
        self.get_logger().info(f'回到預備姿勢（讓開相機）：{self.arm.ready(self)}')

    def _pick(self, g, retry):
        self._feedback(0, retry, f'找 {g.bottle_class}')
        xyz, size, others = self._locate(g, retry)
        center = grasp_plan.to_meas(xyz, self.cfg['frames'])
        if self._rec is not None:
            self._rec.update(bottle_cm=center, bottle_size_m=list(size))
        self._target = {'class': g.bottle_class,
                        'objects': [grasp_plan.bottle_obstacle(g.bottle_class, xyz, size, 0.0, oid='sp3_target')]}
        self._publish_status()
        reachable = grasp_plan.reachable_arms(center, self.cfg)
        if not reachable:
            raise TaskError(OUT_OF_RANGE, f'{g.bottle_class} 在 {center.round(1).tolist()} cm，'
                                          '超出兩隻手的可及範圍')
        if g.place_target:          # 抓起來就不換手，所以要選放置點也搆得到的那隻
            place_reach = grasp_plan.reachable_arms(self.cfg['place_targets'][g.place_target]['pos_cm'], self.cfg)
            both = [a for a in reachable if a in place_reach]
            if not both:
                raise TaskError(OUT_OF_RANGE, f'沒有一隻手同時搆得到 {g.bottle_class}（{"、".join(reachable)} 手）'
                                              f'和 {g.place_target}（{"、".join(place_reach) or "都搆不到"}）')
            reachable = both
        if g.arm in ('left', 'right') and g.arm not in reachable:
            raise TaskError(OUT_OF_RANGE, f'{g.bottle_class} 在 {center.round(1).tolist()} cm，'
                                          f'{g.arm} 手搆不到藥瓶或放置點（{"、".join(reachable)} 手可以）')

        self._feedback(1, retry, f'{g.bottle_class} 在 {center.round(1).tolist()} cm，'
                                 f'障礙物：桌子{"、" + "、".join(o[0] for o in others) if others else ""}')
        self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, others))
        self._others = others        # 放置時要重發場景（桌子加厚改小）
        self.arm.set_speed()

        # 選手（S3-01：運動規劃負責）：主控有指定就用那隻；auto 時兩隻手算出來的位置一樣（top / front）
        # 就送 auto 讓 moveit_bridge 依 IK、碰撞挑，不一樣（side）才由這裡照左右依序試
        cands = [a for a in grasp_plan.arm_order(g.arm, center) if a in reachable]
        plans = {a: grasp_plan.plan(center, size, a, self.cfg['grasp']) for a in cands}
        # 手腕往下（傾斜夾取，2026-12-01，只用在從上方抓）：姿態要指定是哪隻手，所以不交給 moveit_bridge 選手；
        # 掌心照手的外形多抬（tilt_grasp.py），手指水平朝向挑到得了的
        tilt = self.arm.tilt if self.cfg['grasp']['approach'] == 'top' else 0.0
        # 抓取中心（2026-12-02）有設定時 0° 也一樣：掌心要依手指方向往回退，手指方向要由這裡挑
        pose = self.cfg['grasp']['approach'] == 'top' and self.arm.pose_mode()
        extras = {}
        if pose:
            extras = {a: self.arm.tilt_extra_cm(a, size) for a in cands}
            plans = {a: grasp_plan.raised(p, extras[a]) for a, p in plans.items()}
            tries = [(a, [a]) for a in cands]
        elif len(cands) == 2 and grasp_plan.same_poses(plans['right'], plans['left']):
            tries = [('auto', cands)]
        else:
            tries = [(a, [a]) for a in cands]

        err, yaw = None, None
        self._grasp_tilt = None
        for choice, hands in tries:
            self._feedback(2, retry, f'{"、".join(hands)} 手開掌、{choice} 移到預抓位置'
                                     + (f'（手腕往下 {tilt:g}°、掌心多抬 {extras[choice]:.1f} cm）' if pose else ''))
            try:
                for h in hands:
                    self.hand.open(self, h)
                    if h == self._holding:      # 上一個任務留在手上的藥瓶在這裡放掉了
                        self._holding = None
                if pose:
                    p = plans[choice]
                    yaws = self.arm.tilt_yaws(self, choice, [p.grasp, p.pregrasp, p.lift], route=[1, 0, 2])   # 預抓 → 抓取 → 抬起
                    self._prefetch_place(g, choice, (tilt, extras[choice]), size)     # 放置的朝向邊動邊算
                    yaw = self.arm.move_tilted(self, p.pregrasp, choice, yaws, '移到預抓位置')
                    arm = choice
                else:
                    arm = self.arm.move(self, plans[hands[0]].pregrasp, plans[hands[0]].approach,
                                        choice, '移到預抓位置')
                break
            except TaskError as e:
                if e.code not in SWITCH_ARM:
                    raise
                err = e
        else:
            raise err

        poses = plans[arm]
        self._arm_used = arm
        self._feedback(3, retry, f'{arm} 手靠近並夾持'
                       + (f'（手腕往下 {tilt:g}°、手指 {yaw:+.0f}°{self._grip_note(arm, yaw)}）' if pose else ''))
        if pose:
            if tilt > 0:
                # 手腕往下時手指最低處離桌比較近（45°、矮的藥瓶約 3 cm，桌子上方加厚也是 3）：夾取這一步加厚暫時改小（同放下），抬起後改回
                self.arm.set_obstacles(self, grasp_plan.scene(
                    self.cfg, others, table_top_margin_cm=self.cfg['grasp']['place_table_margin_cm']))
            self.arm.move_tilted(self, poses.grasp, arm, [yaw], '移到抓取位置')
        else:
            self.arm.move(self, poses.grasp, poses.approach, arm, '移到抓取位置')
        # 抓空重試看不到藥瓶時，從這裡抬離藥瓶再回 ready（_clear_view）
        self._last_lift = (arm, poses.lift, bool(pose), yaw, poses.approach)
        if self._rec is not None:
            palm = self._palm_now(arm)
            self._rec.update(grasp_target_cm=poses.grasp, grasp_palm_sim_cm=palm.get('sim'),
                             grasp_palm_real_cm=palm.get('real'), grip_reason=None, hold_mass=None,
                             hold_base=None, hold_total=None)
        self.hand.last_grip_reason, self.hand.last_hold = '', None   # 上一次的不要記到這一次
        try:
            self.hand.grip(self, arm, g.bottle_class)
        finally:
            if self._rec is not None:
                self._rec['grip_reason'] = getattr(self.hand, 'last_grip_reason', None)
        self.arm.attach(self, arm, grasp_plan.held_obstacle(xyz, size))   # 之後的移動會算手上的藥瓶

        self._feedback(4, retry, f'抬起 {self.cfg["grasp"]["lift_cm"]:g} cm 確認夾住')
        if pose:
            self.arm.move_tilted(self, poses.lift, arm, [yaw], '抬起')
            if tilt > 0:
                self.arm.set_obstacles(self, grasp_plan.scene(self.cfg, others))
            self._grasp_tilt = (tilt, extras[arm])
        else:
            self.arm.move(self, poses.lift, poses.approach, arm, '抬起')
        try:
            self.hand.holding(self, arm)
        finally:
            hold = getattr(self.hand, 'last_hold', None)
            if self._rec is not None and hold:
                self._rec.update(hold_mass=hold.get('mass'), hold_base=hold.get('base'), hold_total=hold.get('total'))
        return poses, size

    def _hands_to(self, arm, which):
        """ready 到位後擺 open_pos（大拇指橫擺 100，抓瓶蓋用）、回站姿前擺 stand_pos（全張開）。
        手上還有藥瓶的那隻不動。回傳附加說明（給 log／測試結果）。"""
        sides = [s for s in (('left', 'right') if arm == 'both' else (arm,)) if s != self._holding]
        note = self.hand.pose(self, sides, which)
        return f'；{note}' if note else ''

    def _back_off(self):
        """重試前：剛剛用的那隻手張開。手臂留在原地，下一輪會先移到預抓位置。"""
        if self._arm_used is None:
            return
        try:
            self.arm.detach(self)
            self.hand.open(self, self._arm_used)
        except TaskError as e:
            self.get_logger().warning(f'重試前張開手失敗：{e}')


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
