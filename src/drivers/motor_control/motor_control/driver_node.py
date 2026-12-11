#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int16MultiArray
from nstc_msgs.msg import HeadPackage 
from rclpy.qos import QoSProfile, DurabilityPolicy
import threading
from collections import defaultdict
from dynamixel_sdk import *

# ==== 系列位址定義 ====
# X-Series (XM540, XH540, XM430)
ADDR_X_TORQUE_ENABLE          = 64
ADDR_X_GOAL_POSITION          = 116
ADDR_X_PROFILE_VELOCITY       = 112
ADDR_X_PRESENT_CURRENT        = 126  # 2 bytes, signed, 1mA
ADDR_X_PRESENT_VELOCITY       = 128  # 4 bytes, signed
ADDR_X_PRESENT_POSITION       = 132  # 4 bytes, signed
ADDR_X_INDIRECT_WRITE_START   = 578

# P-Series / Pro-Series（舊 PRO：H42-20-S300-R、H54-100-S500-R，兩種控制表位址相同）
ADDR_P_TORQUE_ENABLE          = 562
ADDR_P_GOAL_POSITION          = 596
ADDR_P_PROFILE_VELOCITY       = 600
ADDR_P_PRESENT_POSITION       = 611  # 4 bytes, signed
ADDR_P_PRESENT_VELOCITY       = 615  # 4 bytes, signed
ADDR_P_PRESENT_CURRENT        = 621  # 2 bytes, signed, 1mA  (619-620 reserved)
ADDR_P_INDIRECT_WRITE_START   = 49

# GroupSyncRead 視窗（電流+速度+位置）
# X: addr=126, len=10 → [Cur(2)][Vel(4)][Pos(4)]
# P: addr=611, len=12 → [Pos(4)][Vel(4)][reserved(2)][Cur(2)]
ADDR_X_READ_START = ADDR_X_PRESENT_CURRENT   # 126
LEN_X_READ        = 10
ADDR_P_READ_START = ADDR_P_PRESENT_POSITION  # 611
LEN_P_READ        = 12

# 共通位址 (Indirect Data)
ADDR_INDIRECT_DATA_WRITE      = 634 
LEN_INDIRECT_DATA_WRITE       = 8   

PROTOCOL_VERSION              = 2.0

# Protocol 2.0 狀態封包的 error byte：bit7 = Alert（馬達 Hardware Error Status 有警示），
# bit0~6 才是這個指令本身的錯誤。Alert 時指令照樣執行、讀值有效，所以判斷成功只看 bit0~6。
ERR_MASK_NO_ALERT = 0x7F
DEFAULT_BAUDRATE              = 1000000
ALL_TARGET_IDS                = list(range(1, 31))

class DynamixelDriver(Node):
    def __init__(self):
        super().__init__('dynamixel_driver_node')
        self.declare_parameter('baudrate', DEFAULT_BAUDRATE)
        # self.declare_parameter('ports', ['/dev/U2D2_P1','/dev/U2D2_P2','/dev/U2D2_P3']) 
        self.declare_parameter('ports', ['/dev/U2D2_P1','/dev/U2D2_P2']) 
        self.baudrate = self.get_parameter('baudrate').value
        self.port_list = self.get_parameter('ports').value

        # 狀態儲存
        self.joint_data = defaultdict(lambda: {
            'present': 2048, 'goal': 2048, 'velocity': 0,
            'present_velocity': 0, 'present_current': 0
        })
        self.head_map = {1: 28, 2: 29, 3: 30}
        self.data_lock = threading.Lock()
        self.torque_requests = []
        self.id_port_map = {} # 格式: {mid: (gw, gr, ph, is_p_series)}

        # 扭力實際狀態：開機時從馬達讀回 Torque Enable，之後每次寫入成功就更新。
        # 這是硬體讀回的值，不是指令快取；沒連上的馬達記為 0。
        self.torque_enable = {mid: 0 for mid in ALL_TARGET_IDS}
        # latched：motionpackage／網頁晚啟動或重連，一訂閱就會拿到最後一次的完整狀態
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.torque_state_pub = self.create_publisher(Int16MultiArray, '/torque_state', latched)

        self._init_hardware()
        self._publish_torque_state()

        # ROS 介面
        self.joint_pub       = self.create_publisher(JointState, '/joint_states', 10)
        self.velocity_pub    = self.create_publisher(JointState, '/joint_velocities', 10)
        self.current_pub     = self.create_publisher(JointState, '/joint_currents', 10)
        # depth 1（2026-12-07）：只要最新的目標。原本 10：迴圈只有 ~37 Hz（一輪 ~27 ms），指令 50 Hz 進來時佇列塞滿 10 則
        # → 每輪拿到的是 10 則之前的目標，實測指令→馬達開始動 ~270 ms（rl_reach 實機因此劇烈抖動）；20 Hz 發 → ~115 ms。
        # _command_cb 只是更新最新 goal，丟掉舊的不影響任何人（MoveIt / real_arm_bridge 也只要最新的）。
        self.joint_sub = self.create_subscription(JointState, '/joint_commands', self._command_cb, 1)
        self.torque_sub = self.create_subscription(Int16MultiArray, '/set_torque', self._torque_cb, 10)
        self.head_sub = self.create_subscription(HeadPackage, 'Head_Topic', self._head_cb, 10)

        # 建議走路控制提升至 20Hz (0.05s)，診斷時可維持 0.5s
        self.timer = self.create_timer(0.02, self._control_loop)

        # 每秒重發扭力狀態：rosbridge 不一定會把 latched 訊息補給晚連上的網頁，
        # 定期重發讓網頁／motionpackage 不管何時連上，最多 1 秒就校正。
        self.torque_state_timer = self.create_timer(1.0, self._periodic_torque_state)

    def _init_hardware(self):
        pk = PacketHandler(PROTOCOL_VERSION)
        valid_ports = []
        for port_name in self.port_list:
            ph = PortHandler(port_name)
            if ph.openPort() and ph.setBaudRate(self.baudrate):
                self.get_logger().info(f"Port 成功開啟: {port_name}")
                valid_ports.append(ph)

        if not valid_ports:
            self.get_logger().error("無可用 Port，請檢查權限或連線！")
            return

        port_tools = {}
        for ph in valid_ports:
            port_tools[ph] = {
                'gw': GroupSyncWrite(ph, pk, ADDR_INDIRECT_DATA_WRITE, LEN_INDIRECT_DATA_WRITE),
                'gr_x': GroupSyncRead(ph, pk, ADDR_X_READ_START, LEN_X_READ),
                'gr_p': GroupSyncRead(ph, pk, ADDR_P_READ_START, LEN_P_READ)
            }

        for mid in ALL_TARGET_IDS:
            for ph in valid_ports:
                model_num, result, _ = pk.ping(ph, mid)
                if result == COMM_SUCCESS:
                    # --- 自動判定系列 ---
                    # 2026-11 新機配置（跟 web/js/motor_spec.js 一致）：
                    #   腿部 16–27 全是 PRO：H54-100-S500-R 16/19/22/25、H42-20-S300-R 其餘 8 顆；其他 ID 是 X 系列
                    #   （舊配置只有 16–19、22–25 是 H42，20/21/26/27 是 X）
                    is_p_series = (16 <= mid <= 27)
                    
                    read_addr = ADDR_P_PRESENT_POSITION if is_p_series else ADDR_X_PRESENT_POSITION
                    tools = port_tools[ph]
                    current_gr = tools['gr_p'] if is_p_series else tools['gr_x']
                    
                    # 讀取初始位置
                    val, result, _ = pk.read4ByteTxRx(ph, mid, read_addr)
                    if result == COMM_SUCCESS:
                        if val > 0x7FFFFFFF: val -= 4294967296
                        with self.data_lock:
                            self.joint_data[mid]['present'] = val
                            self.joint_data[mid]['goal'] = val
                    
                    current_gr.addParam(mid)
                    self.id_port_map[mid] = (tools['gw'], current_gr, ph, is_p_series)

                    # 開機不再無條件關扭力：
                    #   馬達斷過電 → 扭力本來就是 OFF，X 系列的 indirect 映射（RAM）也掉了，照常重寫。
                    #   只重開 launch、馬達沒斷電 → 映射還在，跳過重寫，扭力保持原狀，機器人不會軟掉。
                    t_addr = ADDR_P_TORQUE_ENABLE if is_p_series else ADDR_X_TORQUE_ENABLE
                    te = self._read_torque_enable(ph, pk, mid, t_addr)
                    if not self._indirect_address_ok(ph, pk, mid):
                        if te:
                            self.get_logger().warn(
                                f"ID {mid:02d} 扭力開著但 Indirect Address 不符，必須關扭力重寫（這顆會洩力）")
                        self._setup_single_indirect_address(ph, pk, mid)
                        te = 0
                    self.torque_enable[mid] = te

                    # 扭力開著時，初始目標用馬達「原本的 Goal Position」而不是現在位置，
                    # 否則負重下的下垂量會被當成新目標，每重開一次就沉一點。
                    if te:
                        g_addr = ADDR_P_GOAL_POSITION if is_p_series else ADDR_X_GOAL_POSITION
                        gval, gres, gerr = pk.read4ByteTxRx(ph, mid, g_addr)
                        if gres == COMM_SUCCESS and (gerr & ERR_MASK_NO_ALERT) == 0:
                            if gval > 0x7FFFFFFF: gval -= 4294967296
                            with self.data_lock:
                                self.joint_data[mid]['goal'] = gval

                    self.get_logger().info(
                        f"ID {mid:02d} 初始化成功 ({'P-Series' if is_p_series else 'X-Series'})，"
                        f"扭力={'ON' if te else 'OFF'}")
                    break
        total = len(self.id_port_map)
        self.get_logger().info(f"硬體初始化完成，共連接 {total}/{len(ALL_TARGET_IDS)} 顆馬達。")


    def _read_torque_enable(self, ph, pk, mid, t_addr):
        """從馬達讀回 Torque Enable，失敗重試 3 次，仍失敗視為 OFF。"""
        for _ in range(3):
            v, res, err = pk.read1ByteTxRx(ph, mid, t_addr)
            if res == COMM_SUCCESS and (err & ERR_MASK_NO_ALERT) == 0:
                return 1 if v else 0
        return 0

    def _indirect_address_ok(self, ph, pk, mid):
        """逐格比對 Indirect Address 映射（Profile Velocity 4 byte + Goal Position 4 byte）。"""
        is_p = self.id_port_map[mid][3]
        base_idx = ADDR_P_INDIRECT_WRITE_START if is_p else ADDR_X_INDIRECT_WRITE_START
        src_vel = ADDR_P_PROFILE_VELOCITY if is_p else ADDR_X_PROFILE_VELOCITY
        src_pos = ADDR_P_GOAL_POSITION if is_p else ADDR_X_GOAL_POSITION
        expected = [src_vel + i for i in range(4)] + [src_pos + i for i in range(4)]
        for i, want in enumerate(expected):
            val, res, err = pk.read2ByteTxRx(ph, mid, base_idx + i * 2)
            if res != COMM_SUCCESS or (err & ERR_MASK_NO_ALERT) != 0 or val != want:
                return False
        return True

    def _publish_torque_state(self):
        """發布完整扭力狀態：index 0 對應 ID 1，1 = ON、0 = OFF。"""
        msg = Int16MultiArray()
        msg.data = [self.torque_enable.get(mid, 0) for mid in ALL_TARGET_IDS]
        self.torque_state_pub.publish(msg)

    def _periodic_torque_state(self):
        # 還有扭力指令排隊沒處理時先不發，否則會把網頁剛按下的狀態蓋回舊值
        with self.data_lock:
            if self.torque_requests:
                return
        self._publish_torque_state()

    def _setup_single_indirect_address(self, ph, pk, mid):
        """設定間接位址映射：將 Velocity 與 Goal Position 映射到 Indirect Data 區塊"""
        is_p = self.id_port_map[mid][3]
        base_idx = ADDR_P_INDIRECT_WRITE_START if is_p else ADDR_X_INDIRECT_WRITE_START
        src_vel = ADDR_P_PROFILE_VELOCITY if is_p else ADDR_X_PROFILE_VELOCITY
        src_pos = ADDR_P_GOAL_POSITION if is_p else ADDR_X_GOAL_POSITION
        torque_addr = ADDR_P_TORQUE_ENABLE if is_p else ADDR_X_TORQUE_ENABLE

        # 必須先關閉扭力才能寫入 Indirect Address
        pk.write1ByteTxRx(ph, mid, torque_addr, 0)

        # 映射 Profile Velocity (4 Bytes)
        for i in range(4):
            pk.write2ByteTxRx(ph, mid, base_idx + (i * 2), src_vel + i)
        # 映射 Goal Position (4 Bytes)
        for i in range(4):
            pk.write2ByteTxRx(ph, mid, base_idx + 8 + (i * 2), src_pos + i)

    def _command_cb(self, msg: JointState):
        with self.data_lock:
            for i, name in enumerate(msg.name):
                try:
                    mid = int(name)
                    if mid in self.id_port_map:
                        self.joint_data[mid]['goal'] = int(msg.position[i])
                        if len(msg.velocity) > i:
                            self.joint_data[mid]['velocity'] = int(msg.velocity[i])
                except: pass

    def _torque_cb(self, msg: Int16MultiArray):
        if len(msg.data) < 2: return
        target_id, state = msg.data[0], msg.data[1]
        with self.data_lock:
            ids = [target_id] if target_id != 0 else list(self.id_port_map.keys())
            for mid in ids:
                self.torque_requests.append((mid, state))

    def _head_cb(self, msg: HeadPackage):
        real_id = self.head_map.get(msg.id)
        if real_id in self.id_port_map:
            with self.data_lock:
                self.joint_data[real_id]['goal'] = int(msg.position)
                self.joint_data[real_id]['velocity'] = int(msg.speed)

    def _control_loop(self):
        pk = PacketHandler(PROTOCOL_VERSION)
        
        # --- 0. Torque 處理 ---
        current_reqs = []
        with self.data_lock:
            if self.torque_requests:
                current_reqs = self.torque_requests[:]
                self.torque_requests.clear()

        for mid, state in current_reqs:
            if mid in self.id_port_map:
                _, _, ph, is_p = self.id_port_map[mid]
                t_addr = ADDR_P_TORQUE_ENABLE if is_p else ADDR_X_TORQUE_ENABLE

                if state == 0:
                    # 關閉扭力：直接寫入
                    res, _ = pk.write1ByteTxRx(ph, mid, t_addr, 0)
                    if res != COMM_SUCCESS:
                        self.get_logger().error(f"ID {mid} Torque OFF 失敗: {pk.getTxRxResult(res)}")
                    else:
                        self.torque_enable[mid] = 0
                        self.get_logger().info(f"ID {mid} Torque 狀態已切換至 0")

                elif state == 1:
                    # 開啟扭力：正確順序 = 先對齊 Goal Position → 再開 torque，避免暴衝
                    # 步驟 1：直接從硬體讀取最新位置
                    # （joint_data['present'] 是上一輪 read 的值，可能落後 50ms，若使用者
                    #   剛移動手臂就立刻開扭力，會用到舊位置導致馬達暴衝回錯誤目標）
                    r_addr = ADDR_P_PRESENT_POSITION if is_p else ADDR_X_PRESENT_POSITION
                    fresh_pos, rr, _ = pk.read4ByteTxRx(ph, mid, r_addr)
                    if rr == COMM_SUCCESS:
                        if fresh_pos > 0x7FFFFFFF:
                            fresh_pos -= 4294967296
                    else:
                        with self.data_lock:
                            fresh_pos = self.joint_data[mid]['present']

                    # 步驟 2：更新 data struct（goal 和 present 都對齊到最新位置）
                    with self.data_lock:
                        self.joint_data[mid]['present'] = fresh_pos
                        self.joint_data[mid]['goal'] = fresh_pos

                    # 步驟 3：先把 Goal Position 寫進馬達暫存器（此時扭力仍 OFF，馬達不動）
                    g_addr = ADDR_P_GOAL_POSITION if is_p else ADDR_X_GOAL_POSITION
                    pk.write4ByteTxRx(ph, mid, g_addr, fresh_pos & 0xFFFFFFFF)

                    # 步驟 4：檢查 Indirect Address（掉電後可能重設）
                    base_idx = ADDR_P_INDIRECT_WRITE_START if is_p else ADDR_X_INDIRECT_WRITE_START
                    expected = ADDR_P_PROFILE_VELOCITY if is_p else ADDR_X_PROFILE_VELOCITY
                    val, result, _ = pk.read2ByteTxRx(ph, mid, base_idx)
                    if result != COMM_SUCCESS or val != expected:
                        self._setup_single_indirect_address(ph, pk, mid)   # 內含關扭力
                        self.torque_enable[mid] = 0

                    # 步驟 5：最後才開扭力（馬達 Goal Position 已是正確值，不會暴衝）
                    res, _ = pk.write1ByteTxRx(ph, mid, t_addr, 1)
                    if res != COMM_SUCCESS:
                        self.get_logger().error(f"ID {mid} Torque ON 失敗: {pk.getTxRxResult(res)}")
                    else:
                        self.torque_enable[mid] = 1
                        self.get_logger().info(f"ID {mid} Torque 狀態已切換至 1")

        # 有處理扭力指令就回報一次實際結果（寫入失敗的那顆會維持原值）
        if current_reqs:
            self._publish_torque_state()

        # --- 1. 並列讀取 (保持不變) ---
        active_ports = list(set(ph for _, _, ph, _ in self.id_port_map.values()))
        def read_task(ph):
            mids_on_port = [mid for mid, info in self.id_port_map.items() if info[2] == ph]
            unique_grs = set(info[1] for mid, info in self.id_port_map.items() if info[2] == ph)
            for gr in unique_grs:
                if gr.txRxPacket() != COMM_SUCCESS: continue
                updates = {}
                for mid in mids_on_port:
                    is_p = self.id_port_map[mid][3]
                    if is_p:
                        pos_addr = ADDR_P_PRESENT_POSITION
                        vel_addr = ADDR_P_PRESENT_VELOCITY
                        cur_addr = ADDR_P_PRESENT_CURRENT
                    else:
                        pos_addr = ADDR_X_PRESENT_POSITION
                        vel_addr = ADDR_X_PRESENT_VELOCITY
                        cur_addr = ADDR_X_PRESENT_CURRENT

                    entry = {}
                    if gr.isAvailable(mid, pos_addr, 4):
                        val = gr.getData(mid, pos_addr, 4)
                        if val > 0x7FFFFFFF: val -= 4294967296
                        entry['present'] = val
                    if gr.isAvailable(mid, vel_addr, 4):
                        val = gr.getData(mid, vel_addr, 4)
                        if val > 0x7FFFFFFF: val -= 4294967296
                        entry['present_velocity'] = val
                    if gr.isAvailable(mid, cur_addr, 2):
                        val = gr.getData(mid, cur_addr, 2)
                        if val > 0x7FFF: val -= 65536
                        entry['present_current'] = val
                    if entry:
                        updates[mid] = entry

                with self.data_lock:
                    for mid, entry in updates.items():
                        self.joint_data[mid].update(entry)

        threads = [threading.Thread(target=read_task, args=(p,)) for p in active_ports]
        for t in threads: t.start()
        for t in threads: t.join()

        # --- 2. 發佈 ROS 狀態 ---
        now = self.get_clock().now().to_msg()
        with self.data_lock:
            sorted_ids   = sorted(self.id_port_map.keys())
            names        = [str(i) for i in sorted_ids]
            positions    = [float(self.joint_data[i]['present'])             for i in sorted_ids]
            velocities   = [float(self.joint_data[i]['present_velocity'])    for i in sorted_ids]
            currents     = [float(self.joint_data[i]['present_current'])     for i in sorted_ids]

        pos_msg = JointState()
        pos_msg.header.stamp = now; pos_msg.name = names; pos_msg.position = positions
        self.joint_pub.publish(pos_msg)

        vel_msg = JointState()
        vel_msg.header.stamp = now; vel_msg.name = names; vel_msg.velocity = velocities
        self.velocity_pub.publish(vel_msg)

        cur_msg = JointState()
        cur_msg.header.stamp = now; cur_msg.name = names; cur_msg.effort = currents
        self.current_pub.publish(cur_msg)

        # --- 3. 並列寫入 (這部分加入了速度數值監控) ---
        def write_task(ph):
            mids_on_port = [mid for mid, info in self.id_port_map.items() if info[2] == ph]
            if not mids_on_port: return
            gw = self.id_port_map[mids_on_port[0]][0]
            gw.clearParam()
            
            with self.data_lock:
                for mid in mids_on_port:
                    # 1. 雖然接收了 raw_vel，但我們不再使用它來限制速度
                    raw_vel = max(0, self.joint_data[mid]['velocity']) 
                    
                    # 2. 直接將輸出速度設為 0
                    # 在 Dynamixel 協議中，Profile Velocity = 0 代表「不限制速度 (Infinite Velocity)」
                    # if raw_vel == 0:
                    #     final_vel = 60  # 約 13 RPM，這是一個相對平穩且安全的起立速度
                    # else:
                    #     final_vel = raw_vel
                    
                    final_vel = raw_vel
                    
                    # 3. 獲取目標位置
                    goal = self.joint_data[mid]['goal']

                    # 封裝並傳送至馬達
                    param = int(final_vel).to_bytes(4, 'little', signed=True) + \
                            int(goal).to_bytes(4, 'little', signed=True)
                    gw.addParam(mid, param)
            
            gw.txPacket()

        threads = [threading.Thread(target=write_task, args=(p,)) for p in active_ports]
        for t in threads: t.start()
        for t in threads: t.join()

def main(args=None):
    rclpy.init(args=args)
    node = DynamixelDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
