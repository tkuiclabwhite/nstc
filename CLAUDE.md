# nstc — 交接說明（給接手的 Claude 對話）

國科會醫院具身機器人計畫**子計畫三（操作 Manipulation）**的測試平台 ROS2 系統：雙七軸手臂（Dynamixel XM540 ×14）、
Linker Hand O6 ×2、ZED X Mini、頭部馬達 3 顆。負責人楊舒凱。回覆一律用**繁體中文**。

人看的指令在 `COMMANDS.md`；各套件細節看各自的 README。本檔記的是「為什麼長這樣、還有什麼沒做、哪些規矩」。

## 規矩（使用者定的）

- **不要替使用者 commit／push 本 repo**（GitHub tkuiclabwhite/nstc，他用 `git_sync.sh` 自己推）。
- 建置、安裝、長時間執行的指令**列給使用者自己打**；唯讀的查詢可以直接跑。
- `~/ros2_adult` 是大人型系統，**不改**（本 repo 2026-11-12 從它獨立出來，之後各自發展）。
- 密碼、token 不寫進任何文件或指令範例。`linkerhand-ros2-sdk` 的 `setting.yaml` 有 sudo 密碼，別外流。
- 原網頁檔是 CRLF，改完維持 CRLF。

## 機器

| 機器 | 用途 |
|---|---|
| 本機（桌機，RTX 3060） | 開發、Isaac；`~/nstc` 是 .11 的鏡像 |
| `172.17.121.11`（Jetson AGX Orin） | **nstc 以這台為準**（2026-11-13 使用者決定）；無線網卡另有 `192.168.1.200`（同一台） |
| `172.17.121.10` | 另一台測試機，也有 nstc 與 ros2_adult；網頁影像串流在 `:8080` |

登入資訊問使用者，不要寫進檔案。備份：`~/backup_from10_20261112`、`~/backup_from10_20261113/{ros2_adult,nstc}`、`~/nstc_old_20261113`（拆分前本機舊版）。

## 系統拆分（2026-11-12～13，已完成）

- 從 ros2_adult 搬來：motor_control、handpackage、linkerhand-ros2-sdk、zed-ros2-wrapper、imageprocess、motionpackage。
  不搬：usb_cam、walking、strategy、http_server、熱點、拍照。
- `tku_msgs` → `nstc_msgs`（挑 17 msg＋15 srv，py、package.xml、網頁 messageType 全改）。
- `config/` 取代 strategy 資料夾（`strategy.ini` → `nstc/Parameter`）；stand.ini／29.ini 手臂 1～14 全 2048（armpackage 的刻度換算依賴這點）。
- `src/drivers/`：**之後會被正式硬體取代的測試平台驅動**（motor_control、linkerhand-ros2-sdk、zed-ros2-wrapper）＋主控 demo。
  handpackage、motionpackage、imageprocess 使用者說留在 `src/` 根層。
- arm_ws 已併入 `src/armpackage`（URDF、MoveIt 設定、橋接）；手臂說明 README 還在舊 arm_ws，未搬。
- `launch/nstc.launch.py` 用路徑啟動：ZED、driver、motionpackage、雙手、影像 4 節點、rosbridge、web_video_server、手臂 MoveIt。
- `web/` 只留 5 頁＋RobotViewer。

## 網頁修正（2026-11-23）

- **motor_area 一直閃 0**（`web/js/Interface.js`）：`/joint_states` 除了 driver_node（name = 馬達 ID、刻度）還有 armpackage MoveIt 的
  joint_state_broadcaster（URDF 關節名、弧度）。原本每筆先填 0、只填數字 ID → MoveIt 那筆把整排刷成 0。改成整筆沒有數字 ID 就跳過、
  沒帶到的馬達保留原值。ros2_adult 同一個修正也推到 .200 的 `~/ros2_adult`（使用者要的）。
- **扭力狀態同步**（使用者要的）：以 motionpackage 的扭力記錄（訂 `/set_torque`、`/package/GetTorqueState`）為準。只「加」程式：
  - `ImageProcessInterface.html`：`isHeadTorqueOn` 原本每次開頁面都從關開始 → 連線時查服務（28/29/30 都開才算開），再訂 `/set_torque`
    （ID 0 = 全身）。查詢還沒回來時收到的 topic 先暫存、回來後再套（舊的查詢結果不蓋掉新指令），服務 3 秒沒回就只靠 topic。
  - `MotionControlInterface.html`：原本只在連線時 `LoadTorqueState()` 一次 → 加訂 `/set_torque`，更新 `motorTorqueStates` 後呼叫 `refreshTorqueUI()`。
  - 兩頁都照 ZedTemp 的寫法每次 connection 先退訂再重訂（enterAddress 重連後 rosbridge 端訂閱會不見）。
  - 本機 headless Chrome（CDP，假 WebSocket、攔 publish、假 callService、`ros.emit` 模擬）測 20 項全過，沒連機器人。
  - 限制：後端是**指令紀錄不是讀硬體**；只重啟 motionpackage（driver 沒重啟）會歸零、跟硬體不符；直接寫馬達（不經 `/set_torque`）
    的程式不會被記到；MotionControl 原本的 `LoadTorqueState` 回應若晚於 topic 訊息，會用查詢結果蓋掉（開頁面那一瞬間，沒改它）。
  - `framer_design_interface/` 新版：nstc 本機與 .11 都沒有，沒處理。

## 子三任務管理 `src/sp3_task_manager`（2026-11-13）

對應子三文件 S3-01 的「任務管理」模組；介面照 **S3-05**（文件在 `~/Desktop/國科會計畫範例/SP3_文件工具包`，GitHub tkuiclabwhite/nstc-sp3-docs）。

- Action `/manip/pick_place`，型別**用主控 demo 的 `interfaces/action/ExecuteTaskPlan`**（套件名 `interfaces` 不能改，否則跟主控不通）。
  goal 是 keys／values 字串陣列，keys 照 S3-05 PickPlace：task_id、bottle_class（b1～b4）、arm（auto/left/right 或 0/1/2）、place_target、timeout_s（預設 30）。
- feedback 階段 0 辨識／1 規劃／2 接近／3 抓取／4 驗證／5 放置／6 退回；error_code uint8 1～8＝MAN-E-001～008，完整碼寫在 message 開頭。
- `/manip/status`（std_msgs/String JSON，1 Hz，IDLE／BUSY／ERROR／ESTOP）、`/estop`（std_msgs/Bool）。
- 所有測試平台介面包在 `adapters.py`（`/bottle_detections_3d`、armpackage 的 `/arm_move` 等、handpackage 的 `/hand/cmd`、`/hand/status`）；換正式硬體只改這檔。
- dry_run 可分段：設定檔 `dry_run.modules`（vision／arm／hand 任意組合），launch `dry_run:=` 有給就覆蓋（2026-11-17）。
  全部模擬時本機 7 種情境測過；**分段模擬與實機版還沒測**。
- 實機跟隨檢查（`/arm_real_status` 的 state／settled，`real_arm.required`）是 2026-11-17 別人在 .11 上加的。
- 信心值門檻、多幀平滑交給 bottle_localization，任務管理只等一筆新的偵測（2026-11-17 拿掉自己的平均）。
- 避障用**方案 A**（2026-11-17 使用者定）：任務管理把桌子（設定檔 `table`，暫時寫死）＋**其他**藥瓶整份發到
  `/arm_ik_obstacles`，要抓的那瓶不算障礙物。別人在 .11 寫的方案 B（safe_lift 過渡點）使用者沒同意，已拿掉。
  直線靠近的碰撞檢查 moveit_bridge 已有（moveit_bridge.py 約 878 行）。
  RobotViewer 網頁每 0.5 秒整份發一次 `/arm_ik_obstacles`（舊格式 = 來源 web），手臂端已改成依來源分開，不再互相蓋掉。
- 急停、移動中被中斷（取消／逾時／狀態中斷）時送 `/arm_real_enable false`（S3-05 §9 要求停止手臂）。
- 頭部：發 `nstc_msgs/HeadPackage` 到 `Head_Topic`（id 1 = pan 28 號、2 = tilt 29 號、3 = roll 30 號；position 刻度、speed），
  driver_node 收。轉頭後相機外參會失準，要等 head_tf 第 4 階段（動態 TF）。
- 單元測試 22 項：`cd src/sp3_task_manager && python3 -m pytest test -q`（本機有 pytest 外掛衝突時加 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`）。
  本機沒編 `interfaces`，節點跑不起來；要實測得在 .11 build。
- 與 S3-05 的差異（ExecuteTaskPlan、JSON 狀態、Bool 急停）是暫時做法；使用者說 ExecuteTaskPlan「只是 demo」，**S3-05 不改**。
  改這裡的名稱、欄位、階段、錯誤碼時，要提醒使用者文件那邊也要對。

## 主計畫主控 demo `src/drivers/ros2_task_plan_demo`

來源 owen-kdweng/ros2_task_plan_demo，**只改了** Action 名稱（`/manip/pick_place`）和 client_gui 的預設 keys／values，README 開頭有註記。
`ros2 run task_plan_demo client_gui` 當主控送任務。

## 同步 .11 的做法

改完**直接同步**，不用先檢查 .11 有沒有人改（使用者 2026-11-17 說「直接同步就好」）：
`rsync -av --relative --exclude __pycache__ --exclude .pytest_cache ./<檔案> iclab@172.17.121.11:~/nstc/`，
同步後在 .11 跑一次單元測試。（.11 上別人也會直接改，11/17 有人沒討論就加了方案 B，使用者知道。）

## 手臂負責人 2026-11-17 已改（moveit_bridge.py，.11 上，還沒推 GitHub）

`/arm_ik_obstacles` 支援 `{"source", "objects"}`（依來源分開存，舊格式 = web）、`/arm_attach`（attach／detach）、
`/arm_stop`（取消軌跡）、`/arm_ik_status` 結果加 `cmd`、`arm`、`reason`（bad_request／busy／unreachable／joint_limit／
collision／plan_failed／exec_failed／canceled／moveit_down／internal）。任務管理已照這些改（2026-11-17）：
- 只認 `cmd` 對得上的結果（`cmd = None` 是狀態通知）。
- reason → 錯誤碼在 adapters.py `ARM_REASON_CODE`：unreachable／joint_limit／bad_request = MAN-E-002，其他 = MAN-E-004。
- auto 選手：兩隻手位置一樣（front／top）就送 `arm: auto` 給 bridge 選，side 才自己照左右試；兩隻手都會先開掌。
- 夾住後（抬起前）attach `sp3_held`，放下、重試、失敗時 detach。
- 急停／中斷：`/arm_stop` + `/arm_real_enable false`。
- 還沒回答：重開實機跟隨時，是模擬回到實機姿勢還是實機衝向模擬。

## task_manager.yaml 逐項調整（2026-11-17 進行中）

順序 frames → table → workspace → place_targets → grasp → hand → retries／timeouts → obstacles → dry_run。
- frames：照 armpackage `MEAS_ORIGIN`（120.2），使用者定。離地 120.2（STL）vs 119.5（捲尺）未判定；
  可靠的是 ZED 量到 base_link 比桌面高 39.0 cm，所以 `table.top_cm` = 81.2（量測座標，不是捲尺離地高度）。
  判定方法：量右肩轉軸離地，CAD 預測 121.7，若約 121.0 就請手臂負責人改 MEAS_ORIGIN。
- **桌面座標**（使用者 2026-11-17 定）：原點 = 桌緣上正對 base_link 中線（base_link 前 16 cm）、桌面高；[右, 前, 上] cm。
  workspace、之後的 place_targets 都用這套。
- workspace：**改用 reach_test 實測表**（使用者 2026-11-17 選 A）。從上方、掌心離桌 10，離中線往自己那側
  0／10／18.9／30／40／50 → 最遠往前 16／22／24／24／22／14，左右手相同、內插；`front_min_cm` 2（前 0 在 18.9、30 joint_limit）。
  表外（跨到另一側）當搆不到——跨中線沒測過，要測用 `reach_test scan --arm left --rights -10 -20`（負的 = 跨過去）。
  歷史：先用左手指尖實量三點的肩膀球模型（扣指尖到掌心 10.8 cm），實測平均寬 3 cm、中線寬 7.5，已拿掉。
- table：edge 16（11/18 改 12.5）、top 81.2、depth 75、width 150、center 0（使用者 2026-11-17 給）。
- obstacles 尺寸照 bottle_localization 每類別的 bottle_dims（已是）。
- **測試工具 `reach_test`**（2026-11-17）：`ros2 run sp3_task_manager reach_test scan|obstacles`，直接對 moveit_bridge 測
  實際極限（跟球模型比）與 6 種避障擺法，場景來源 `sp3_test`（11/18 改名 `reach_test`：sp3_ 開頭會被任務管理當成自己的）。使用者要先跑這個確認極限與避障，再填 place_targets。
- place_targets：使用者說先一個就好（tray_1，位置還沒給）。
- **2026-11-17 reach_test 第一輪**：幾乎全是 collision，原因是手本身插進桌子，不是範圍。URDF 算手＋手腕相對掌心點的外形：
  手指方向 −14.9（含手腕）～+10.7 cm、左右 −4～+11（拇指側）、掌心法向 −4～+4.5。掌心最低離桌：front 手指朝上 14.9、
  手指橫放拇指朝下 11、拇指朝上約 5、top 4.5。**從前方抓桌上 8～9 cm 的藥瓶，手指一定要橫放（拇指朝上）或改 top**。
  → 調 `grasp` 時要加「掌心離桌高度」與 `fingers`，現在 grasp_plan 把掌心放在藥瓶中心高度（約 4 cm），front 一定撞。
  工具的 busy（送太快）已修，加了 `--fingers`。
- **從上方抓**（使用者 2026-11-17：本來就要從上方抓）：`grasp.approach: top`，reach_test 預設改 `--dir top --up 10`、
  避障案例改成從上方的版本。從前方測過手指 ±90、掌心離桌 6：右肩前方都到不了（沒再追，因為不用）。
- **reach_test 從上方第一輪（2026-11-17 17:0x）**：
  - 左手（掌心離桌 10）實際最遠前：右 0 → 16、−10 → 22、−18.9 → 24、−30 → 24、−40 → 22、−50 → 14；
    模型 23.5／26.5／27.5／26／22／15，平均寬 3.1 cm（中線差最多 7.5）。前 0 常 joint_limit（太靠身體）。
  - 右手幾乎全 exec_failed／plan_failed：**right_arm_controller 卡在 unconfigured**。launch.log：load_controller 的服務回應
    逾時沒送到 spawner（開機負載重），spawner 重載撞「already loaded」退出。Humble 啟動競爭，偶發（11/16 兩次都正常）。
    手動救：`ros2 control set_controller_state right_arm_controller inactive` 再 `active`。
    根治在手臂端（seven_axis_arm_moveit_config 的 MoveIt 產生的 spawn，每個控制器各一個 spawner 同時開）：
    建議改成一個 spawner 一次開全部控制器，或加長 timeout——要跟手臂負責人說。
  - reach_test 開頭已加控制器檢查（兩隻手不是 active 就停）。
  - 避障 3、5、6 PASS（緊貼一瓶、上方板子、桌面下都正確擋下）；1、2、4 失敗是右手控制器，要重測。
- **看結果不用 RViz**（使用者 2026-11-17：RViz 太麻煩——AGX 是 ROS_LOCALHOST_ONLY=1、桌機 domain 77，rviz_relay 只轉 TF／標記）：
  reach_test obstacles 每項存 PNG（`~/reach_test_out/…/caseN.png`）＋印手離各物體最近距離。`arm_shape.py` 從 URDF 碰撞模型
  算手臂外形（FK 跟 armpackage ChainFK 比過誤差 0），手指當伸直。**使用者跑完，我用 scp 抓圖回來看、跟他報告。**
  抓圖：`sshpass … rsync -a iclab@192.168.1.200:reach_test_out/ <scratchpad>/rt_out/`（scp 多來源會失敗）。
- **避障第二輪（2026-11-17 17:49，控制器都 active）**：右手 6/6；左手 4/6——第 1、2 項 plan_failed（試 4 秒），圖上左手停在站姿沒動；
  同一個目標第 4 項卻成功（手肘往外甩到右 −35 繞上來）→ **左手從站姿（手在桌面下、桌緣後）規劃到桌面上不穩定**，不是避障錯。
  旁邊 15 cm 的瓶：手離 +2.8 cm（含 1 cm 餘裕）；前方 15 cm 的瓶：+0.4～0.6 cm（手指朝前偏內約 30°，指尖快碰到）。
- reach_test 加了 `point`（移到一點停住讓人量，Enter 回站姿）、obstacles 會印實體物品擺放位置、`--pause` 時先停讓人擺好再動、
  `--cases` 挑項目。準備上實機（2026-11-17）：實機跟隨開著時 moveit_bridge 會把目標往上補 0.17×前（REAL_Z_COMP），
  要量的是實機掌心有沒有真的在目標高度。
- **point 模擬（2026-11-17 18:0x）**：右手 5 點全到（離桌 5.5／3.5／1.5 跟掌心高度一起降，手最低處在掌心下 4.5 cm）。
  左手同 5 點（鏡像）：1、3 到；2（−18.9,12,8）、4（−18.9,3,8）plan_failed；5（0,10,8）joint_limit。
  → **左手從站姿出發規劃約一半失敗**（含避障那輪共 9 次失敗 4 次；右手 11/11），**左右不完全對稱**（中線右手到、左手 joint_limit；
  scan 時左手中線到 16 是從旁邊的點挪過去的）。都要找手臂負責人。workspace 表左右共用，左手中線附近偏寬。
  使用者說右手那半實機有點問題，2026-11-17 實機先只測左手。
- `ros2 topic pub --once` 送 `/arm_real_enable` 沒生效（狀態還是 off、沒有「沒開：」）：還沒連上就送出、訊息掉了。
  COMMANDS.md 的 `/arm_real_enable`、`/estop` 都改成 `--once -w 1`。實機跟隨開著時打開的當下是模擬移到實機姿勢（不會衝）。
  實機跟隨一次管兩隻手（arm_config 的 calibrated），只開左手要把右手 calibrated 暫改 False（手臂負責人的檔，要使用者同意）。
- **實機第一次（2026-11-17 18:3x，左手 point −18.9,12,10）：剛從站姿往旁邊抬時拇指撞桌子，使用者斷電**（沒到終點，settle log 沒有目標紀錄）。
  REAL_Z_COMP 在站姿附近（前 ≈ 0）≈ 0，所以不是終點補償的問題。兩個假設：①模擬路徑本身離桌子太近 ②實機跟不上模擬、各關節直接往
  最新目標轉（抄捷徑），路線跟模擬不同。→ reach_test 加了**路徑記錄**：移動中記 /joint_states（模擬 = 關節名 rad、實機 = 馬達 ID 刻度
  經 arm_config.ticks_to_rad），印整段路徑離物體最近的時間與掌心位置，圖上畫掌心路線（綠 = 模擬、紫 = 實機）。
  **模擬結果（18:31）：模擬路徑本身穿過桌子 13.1 cm**（第 2.4 秒，掌心在 右 −27.9、前 4.7、上 −6.7）：站姿→預備點那段
  從桌面下往前掃進桌子再抬起。moveit_bridge `_direct` 每 1.5° 用 /check_state_validity 檢查，照理會擋 → 懷疑 MoveIt 場景沒有桌子
  （bridge 自己的清單有，所以「目標在桌子裡」擋得下）或碰撞設定排除。reach_test 已加：路徑插進物體時問 MoveIt 那一刻姿勢有沒有撞、
  列出 MoveIt 場景物體（/get_planning_scene WORLD_OBJECT_NAMES）。下垂（終點才補償）那則訊息先不送，原因不是它。
  第二次（18:35）同一點路線不同：先往旁邊、往後甩（掌心到 右 −55、前 −27），再在桌面上 ~5 cm 越過桌緣，最近 2 cm
  ＝使用者說的「側舉時撞到」。→ MoveIt 路線隨機：有時穿過桌子（手臂端漏檢，待查原因），有時只留 2 cm。
- **`table.margin_cm: 3`**（2026-11-17）：場景裡的桌子上、前後、左右各加厚 3 cm。終點的 _real_free 檢查比的是實機的手對加厚的桌子，
  從上方抓手最低在掌心下 4.5，最矮 b2 掌心 8.8 → 手最低 4.3，所以最多 4 cm。reach_test 印的 table 距離是對加厚後的桌子。
  加厚後同點跑 5 次（18:38）：3 次到、2 次 plan_failed；成功的路徑離加厚桌 +1.1／0.0／+0.4（離真桌 ≥ 3 cm），沒再穿過桌子。
- **穿過桌子的原因（推測，待手臂負責人確認）**：moveit_bridge `_sync_scene` 在 `/apply_planning_scene` 還沒 ready 時直接 return、
  不重試也不報錯 → 開機後第一次發的場景沒進 MoveIt；bridge 自己的清單有（終點檢查擋得下），但路徑檢查問 MoveIt 看不到桌子。
  實機撞桌那次也是 18:16 重開後的第一次測試。→ **任務管理 set_obstacles、reach_test scene 發完都問 /get_planning_scene
  確認物體真的在（少了或多了就重發），5 秒（`obstacles.scene_confirm_s`）還不行就不動手臂**（任務管理回 MAN-E-004）。
  package.xml 加 moveit_msgs。
- **實機第二次（18:50，加厚 3 cm＋場景確認）**：拇指撞桌改善很多，但側舉高度還是不夠（目測差 ~5 cm）。輸出資料夾是空的（中途停了）。
  推測：手臂往旁邊伸（掌心離肩膀遠）時機構下垂，馬達讀數看不到；REAL_Z_COMP 只看「前」、只補終點。要量：
  `reach_test point -50 -10 15 --arm left --real --speed 10`（桌緣後、桌面上 15，側伸）量實際高度。table.margin_cm 最多可到 4。
- **左肩轉軸實量離地 121.5 cm**（2026-11-17），模型 120.2 + 1.475 = 121.7 → **MEAS_ORIGIN 120.2 是對的**；bottle_localization
  robot_reference 的 119.5 偏低 0.5～0.7（不是使用者的套件，告知負責人）。桌高若 80.5，量測座標桌面應 80.5，模型 81.2 偏高＝保守。
- **給手臂負責人的清單（2026-11-17 整理給使用者轉）**：①下垂補償只在終點、只看前 → 要用到整段路徑、看離肩水平距離
  ②_sync_scene 服務沒 ready 直接 return 不重試 ③左手從站姿規劃約一半失敗（14 次失敗 6）、中線左右不對稱
  ④路徑往旁邊甩到右 −55～−67 ⑤right_arm_controller spawner 競爭。已確認不用改：MEAS_ORIGIN、重開跟隨不會衝。
- **完整流程模擬（2026-11-18）**：.11 上用 `~/sp3_flow_test.yaml`（主設定檔副本：required false、fail ''、tray_1 = [32.4, 25.0, 93.2]）
  ＋`dry_run:=vision,hand`，手臂在 MoveIt 裡動：**成功**（右手 b1 → tray_1，87 秒），第一次移到預抓位置失敗、重試一次後成功（原因待查）。
  踩到：①driver 啟動時馬達沒上電 → /joint_states 名稱空的 → MAN-E-005（要先上電再開 nstc.launch；required false 時是否跳過此檢查待決定）
  ②預設 timeout_s 30 不夠（只到預抓就 17 秒），送任務要給 150；預設值是 S3-05 的，要改得連文件一起改。
  網頁橘色半透明手臂 = MoveIt 模擬（moveit_bridge 轉 /ik_viewer/joint_state，只有手臂關節，手指不會動）；藍色 = /joint_commands。
- **子三任務網頁 `web/SP3TaskInterface.html`（2026-11-18，使用者要的，暫代總計畫主控）**：導覽列加了 SP3Task（js/nav.js）。
  不用 roslib：web/js/roslib 是 1.2.0 沒有 ROS 2 action；1.4.1 也沒有，2.x 改成 ES module，換掉會壞其他 5 頁 → 直接講 rosbridge 2.0 JSON。
  rosbridge 坑：①`send_action_goals_in_new_thread` 預設 false → 送 goal 的那條連線卡到任務結束，所以狀態／急停／取消走常駐連線、
  每個任務另開一條（取消用 goal id，rosbridge 的 client_handler_list 是類別共用的，跨連線可取消）
  ②goal 被拒絕或 server 沒開時 rosbridge 卡死在等結果、不回任何東西（那條 thread 洩漏）→ 網頁 5 秒沒 feedback 就判定沒被接受；
  送出前看 /manip/status 是 BUSY／ESTOP 就不給按。已測：訂閱 /manip/status OK、headless 載入無 JS 錯誤；**送任務、取消還沒實測**。
  使用者決定：不做原始 keys／values 欄位；急停不確認、解除要確認；總計畫 demo 不動。
- 網頁看得到 client_gui 送的任務：**rosbridge 訂不到 action 的 feedback topic**（它只在 `interfaces.msg` 找型別，
  `ExecuteTaskPlan_FeedbackMessage` 在 interfaces.action，log：Unable to import msg class）→ 任務管理把 `feedback`（最新 status 字串）、
  `last_message`（上一個 result.message）加進 /manip/status，每次 feedback 立刻發一筆（2026-11-18）。**S3-05 的狀態欄位要跟著對。**
  網頁用 /manip/status 看別人的任務（不能取消）。本機私有 rosbridge（domain 91、port 9097）＋headless Chrome（CDP）模擬狀態序列測過。
- 任務管理每秒重發自己的障礙物（adapters `_republish`）：/arm_ik_obstacles 不是 latched，RobotViewer 晚開會看不到。
  RobotViewer 顯示功能本機測過正常；使用者第一次沒看到 = 頁面開在任務發障礙物之後。
- **RobotViewer 顯示別的來源的障礙物（2026-11-18，使用者跟手臂負責人談過、同意改）**：樣板加 `startExtObstacles()`，訂 /arm_ik_obstacles，
  `{source, objects}` 且 source ≠ web 的畫成半透明青色；放在獨立的 `extObsRoot`（位姿抄 base_link），**不掛進機器人底下**
  （幽靈手臂 clone 整個 worldGroup 會被複製、網頁碰撞檢查也會掃到）。HUD 多一行。本機 headless 測過（WebGL 要 `--use-angle=swiftshader
  --enable-unsafe-swiftshader`）。RobotViewer.html 要使用者在 .11 跑 build_viewer.py 重新產生。夾在手上的（/arm_attach）沒畫。
- **手臂負責人 2026-11-18 的修改（已拉回本機）**：spawn_controllers 改成一個 spawner 依序開、call timeout 30（⑤）；
  每個動作前 `_ensure_scene` 確認場景真的在 MoveIt（②）；**真正穿過桌子的原因：Humble MoveIt 不檢查規劃出來的路線**，
  現在 `_plan_checked` 逐點查、撞到 -13 重規劃；移到預備點／回站姿多一種「先往正上方抬過物體（物體最高點 +10／18 cm）再直接轉」
  的路（④，也應該改善③）；結果 note 會寫「路線：…」。**①下垂補償（整段路徑、看側伸距離）沒改**，③左右不對稱沒處理。
- **要抓的藥瓶另外顯示（2026-11-18）**：任務管理發 `/manip/target`（JSON {class, objects:[stick]}，跟 /manip/status 一起每秒發，
  任務結束 10 秒後清空），RobotViewer 畫亮綠色；障礙物青色。不能借 /object_position（網頁會把 trackedProp 當自己的物體發給 MoveIt）。
  RobotViewer 兩種都「內容沒變不重畫」。本機私有 rosbridge＋CDP 測過。
- **固定物 `fixtures`（2026-11-18）**：使用者說手後面有黏在架子上的小桌子，從站姿要先側舉；手臂端新的「先往上抬」直直往上會撞它，
  場景裡卻沒有。task_manager.yaml 加 `fixtures`（桌面座標方塊 center/size，加厚 table.margin_cm），scene() 與 reach_test 都會放。
  **尺寸位置待使用者量**，目前空的。reach_test point 圖：紫色（實機馬達）停在站姿 = 實機跟隨關著，不是路徑差很多。
- 放置高度 bug（待使用者選放手高度）：place_targets 寫死掌心離桌 12，手上瓶子高 9.2（b1）時瓶底只離桌 1.8 < 桌子加厚 3 → collision。
  建議改成放置點 = 盤面、掌心 = 盤面 + 瓶高 + palm_gap + 放手高度（A：3.5 cm）。
- reach_test 加 `bottle` 模式（2026-11-18）：收 2 秒 /bottle_detections_3d 平均，掌心到瓶頂正上方 `--above`（預設 10）cm，
  其他看到的藥瓶當障礙物；印影像的桌面座標讓人跟捲尺比。使用者後來決定加小桌子：fixtures back_shelf（長 50 對稱、寬 20、離地 101～107、前緣離「base_link」5.5）。
  **URDF 的 base_link 不在立柱中間**：立柱在 base_link 後 1.4～4.3 cm，肩關節在 x = 0；使用者說的 base_link 應該是立柱前面，
  所以前緣放在 base_link 後 6.9（待確認）。站姿手臂在那個高度最後到後 6.2 → 小桌子只加厚 0.5（fixtures 可各自設 margin_cm）；
  起點就碰到的物體 moveit_bridge 會暫時不算，所以不能讓站姿碰到。
- **桌子、小桌子改以網頁三軸（= URDF base_link）為準（2026-11-18）**：base_link 在肩關節轉軸那條線上，在立柱前面 1.35 cm 的空中
  （量測座標「前 0」= 立柱前表面，MEAS_ORIGIN x −0.0135）。使用者對照三軸定：桌緣 base_link 前 **12**（原本 16；中途說過 12.5、13）、
  小桌子前緣後 **9**（後緣 29；前後不加厚，左右上下 1.5，fixtures margin_cm 可給 [前後, 左右, 上下]）。
  桌板 72～80 離地，試過 `table.bottom_cm: 72` 只畫桌板 → 站姿的手在桌板下，規劃讓手指從桌板下往前伸、實機撞桌 → **改回實心到地板**；大桌前後加厚 2（margin_cm [2, 3, 3]；0 時手貼桌緣邊舉邊往前，3 會讓站姿碰到）；桌板下面空了，站姿手在桌板下（掌心離地 67）。
  桌面座標原點跟著往後 4 → workspace「前」全部 +4、front_min 6；tray 的 pos_cm 是量測座標沒變（桌面座標前 19）；
  假藥瓶照桌面座標寫，實際往身體靠 4。站姿離加厚後的桌子 0.6、離小桌子 2.6（URDF 算）。
- **任務第 0 步、第 6 步改回 ready pose（2026-11-19 使用者：「直接改回 ready」，不要退回 stand 的備案）**：`arm.ready()`；
  手臂端還沒有 /arm_ready 前任務會在第 0 步 MAN-E-007。launch 加 `real_arm:=true/false`（覆蓋 real_arm.required；false 也不檢查
  driver /joint_states），**不再需要 ~/sp3_flow_test.yaml**；主設定檔 `dry_run.fail` 改回 ''。
- **SP3Task 網頁改版（2026-11-19，使用者要的）**：上方控制列（急停、Stand、Ready pose、狀態）；右上原本的狀態區改成「測試」：
  移到座標（桌面／base_link）、移到影像某瓶上方，**由任務管理執行**（使用者選，帶場景與實機檢查），`/manip/test_cmd` →
  `/manip/test_result`，解析在 `try_cmd.py`；失敗把 `[reason]` 翻白話（unreachable／joint_limit = 到不了、plan_failed = 找不到路）。
  「座標」區吃 `/manip/pose`（URDF FK 算掌心，`ArmShape(meshes=False)`；實機用 arm_config 換刻度），base_link 與桌面座標並列。
  Ready 按鈕送 `/arm_ready`（**格式我們先定：std_msgs/String {"arm": "both|left|right"}，結果 cmd = ready**），
  沒人訂閱就回「手臂端還沒有 /arm_ready」（使用者選）。測試結果附「可及範圍表：範圍內／外」= 驗證 workspace 表。
  本機：dry_run 實跑 test 指令＋headless 網頁對假任務管理測過；.11 上還沒實測。
  待做：reach_test scan 改從 ready 出發、plan_failed 重試、分開記「IK 到不了／找不到路」（等 ready 做好）。
- **SP3Task 速度欄位（2026-11-19，使用者要的；launch 參數不要）**：控制列「速度」（Dynamixel 單位 1～50）→ `/manip/speed`
  std_msgs/Float64 → 任務管理記在 `arm.speed`、馬上轉送 `/arm_speed_cmd`，之後的任務、測試、Stand、Ready 都用它；
  `/manip/status` 多 `speed` 欄位，網頁欄位跟著它。重開任務管理回到設定檔 `grasp.arm_speed`（30）。
  moveit_bridge 只有一個速度，最後送的人贏（RobotViewer、reach_test 送的會被下一個任務／測試蓋回）。
- **11/19 使用者說手臂負責人改好了，但 .11 與 GitHub 都沒有**：.11 跑的是 `~/nstc/src/armpackage`（不是 ros2_adult），
  moveit_bridge.py 最後改 11/18 16:58、沒有 /arm_ready；ros2_adult GitHub 最後 11/13。已請使用者叫他放上 .11 再看。
- **ready pose 位置定了（2026-11-19 使用者在網頁測試區抓的，「之後都用這組」）**：桌面座標 左 (−50, 15, 20)、右 (50, 15, 20)，
  掌心朝下（top）＝量測 前 28.4、右 ±50、高 101.2（先抓的 (±25, 15, 10) 實機太低 → (±35, 15, 15) → 錄路線實機測過後使用者再改成左右 50、高 +5）。寫在 task_manager.yaml `ready_pose`；`via: move` = ArmClient.ready
  用 /arm_move 依序移左、右手（已在那裡 = bridge 微調），`via: arm_ready` = 手臂端 /arm_ready（做好後切；它的 ready 要對到這兩點）。
  任務第 0、6 步、網頁 Ready 按鈕都走這個；網頁測試區 stand／ready 前先放場景。掌心離桌 20 → 手最低離桌約 15.5（URDF 算：手最低處在掌心後下方，b1 高 9.2）。
  .11 上第一次測時：使用者在 RobotViewer 填桌面座標（它是量測座標，高 = 離地）→ 離肩 111 cm，提醒過兩套座標的差別。
- **ready 路線錄起來、兩隻手同時走（2026-11-19 使用者：「存起來、同時送兩個路徑」，速度 stand↔ready 都 30）**：`via: path`（預設）。
  為什麼存整條路：只存終點關節角、每顆馬達直接轉，手指會掃進桌子。.11 log（14:26）：一隻手站姿→ready 15～19 秒，
  其中規劃只 2～4 秒，大部分是 MoveIt 繞路的執行＋最後 10 cm 慢速直線；「先往上抬」要抬到 118.5（小桌子 107＋1.5＋10）撞到 → 只剩 MoveIt。
  `ready_path.py`（純 numpy，有單元測試）＋ adapters `record_ready`／`_path_go`／`_path_hits`／`_exec_path`：
  錄 = 手在站姿、/arm_move 左再右、記 MoveIt /joint_states，左右各一段存 `config/ready_path.yaml`（設定檔 `path_file`）；
  走 = 兩段按進度同步成一條 14 軸軌跡，任務管理**直接**送 MoveIt `/execute_trajectory`（不經 moveit_bridge，同 bridge 回站姿的做法），
  走前每 1.5° `/check_state_validity`（同時最多 8 個請求：服務佇列只有 10，一次全送會被丟掉——本機測到）；回站姿倒過來；
  手在別處先直接轉到 ready。不能用（沒錄、位置改了、會撞）→ 退回 move／`/arm_stand`。實機跟隨沒開時錄的目標自己補 0.17×前（`real_z_comp`）。
  網頁控制列加「錄 ready 路線」（confirm）。本機假 MoveIt 整合測試 7 種情況過（scratchpad sim_ready_path.py）。
  .11 17:22 錄（只有模擬），實機「快很多」，但**左手越過桌緣時拇指擦到桌角**（右手沒事）：URDF 算左手自己的路線舉到掌心高 83 就往前，
  越過桌緣時手最低只比桌面高約 4 cm（模擬沒撞，實機左手側伸比模擬低）；右手的先舉到 113 才往前（31 cm）。
  URDF 左右鏡像（同一組關節角 = 鏡像姿勢，FK 確認；錄到的左右 ready 終點關節角一模一樣）→ 設定檔 `mirror: right` 兩隻手都用右手的路線，
  舊檔案不用重錄（load 時套用）；錄的時候只舉右手。實機左手側伸會往下垂（約 4 cm 以上），給手臂負責人下垂補償當資料。
- **ready (±50, 15, 20) 18:30 重錄（實機跟隨開著、只舉右手）**：實機左手拇指又輕碰桌子一下；實機右手 ready 比左手高 1 cm，
  使用者量右肩馬達比左肩高 0.5。到位紀錄：照馬達讀數算的掌心高 左 104.5、右 104.4（一樣）→ 差的 1 cm 是機構（安裝高度＋變形）。
  URDF：路線在 34% 拇指只比桌面高 1.8、在桌緣後 2.9（離真的桌子 3.2）。那段手臂幾乎伸直：往上 1 cm 要轉 10～13°、往後只要 2～5°。
  → `ready_pose.adjust_cm`（ready_path.adjust／apply_adjust，ArmClient._ready_rec 套用、快取）左手 edge [-2, 0, 1]、end [0, 0, 1]：
  經過桌角離真的桌子 3.2 → 5.5、ready 左手 +1 cm；往後 3 逆解不到。arm_shape 加讀 URDF 關節範圍。
  實機確認「轉的路線沒問題了」（2026-11-19）→ 網頁「錄 ready 路線」按鈕拿掉（record_ready 指令還在，要重錄用 ros2 topic pub）；
  `ready_pose.speed` 30 → 50（使用者），_exec_path 走的時候 /arm_speed_cmd 也送 50（實機馬達不能比軌跡慢，不然跟不上、抄近路），
  走完切回 grasp.arm_speed 30。URDF 算一趟 8.9 → 6.9 秒（加速度也跟著速度比例，所以只快 2 秒）。**速度 50 還沒上實機**。
  照路線走時用 `ready_pose.speed`（不是網頁速度欄位 /manip/speed），走完切回 arm.speed（網頁設的值）。
- **2026-11-19 19:11 另一邊同步到 .11 時用舊檔蓋掉** adapters.py、task_manager.py、SP3TaskInterface.html、COMMANDS.md、CLAUDE.md、README
  （git_sync 19:16 commit 7094796 也是舊的；那份有新的 /manip/speed 速度欄位）。19:3x 從對話紀錄重建我的版本，再把 /manip/speed 合併進去。
  **改 .11 前先確認對方沒有同時在同步同一批檔案**（rsync 會整個檔案蓋掉，不會合併）。
- **reach_test scan 改從 ready 出發（2026-11-19 使用者：「可以測手的極限範圍了」）**：任務管理開著就送 /manip/test_cmd ready
  （照錄好的路線），沒開用 /arm_move；每列先回 ready；plan_failed 回 ready 重試 `--retry`（預設 2）；分開標 ✓／✗ IK／C 撞／P 找不到路；
  印 workspace 表可直接貼、每點存 scan.csv。本機用假 moveit_bridge 回應測過邏輯，.11 還沒實測。
- **11/19 20:33 .11 log 看到的兩個問題 → 21:xx 已改（使用者：「tray 高度要根據瓶子」「你直接改吧」）**：
  ① 放 tray 撞 `sp3_table↔手上的 sp3_held`：原本 tray pos_cm 是掌心、離桌 12 寫死，瓶底 = 12 − 1 − 瓶高（b1 1.8 < 加厚 3）。
     **改**：place_targets 的「高」改成放置面（81.2 = 桌面，tray 厚度待量），掌心 = 放置面 + 瓶高 + palm_gap + `grasp.place_gap_cm`（1）。
     實機跟隨開著時 moveit_bridge 往上補 0.17×前（tray 前 32 → 5.5），模擬的瓶底高於加厚、實機剛好在目標（使用者確認補償後實機高度準）；
     實機跟隨沒開時任務管理自己補（`ArmClient.sim_z_comp`，用 ready_pose.real_z_comp），模擬才跟開實機時一樣。
     左手實機再低約 1 cm（機構）→ `grasp.arm_z_offset_cm: {left: 1}`，ArmClient.move 每個 /arm_move 都加（使用者 11/19 說好）；
     兩隻手補的不同時 auto 不交給 bridge，照 arm_order 一隻一隻試。ready 錄好的路線用自己的 adjust_cm，不重複。
  ② 錄好的 ready 路線被拒 `路線第 1/139 點會撞到：lh_thumb_distal↔html_sp3_table`：左手在站姿時拇指就在桌子加厚裡（只動右手時左手也被檢查）。
     跟 19:11 覆蓋無關（原本的 _path_hits 也沒處理）。**改**：`_path_hits` 先檢查起點，起點就碰到的那對先放行、分開後就不放行，
     只在路程前 `START_TOUCH_FRAC`（20%）內放行（同 moveit_bridge 的做法）。本機假 MoveIt 回應測過四種情況，.11 還沒實測。
  ③ `reach_test scan --arm left` 不給測，但右手沒加 --real 也跟著實機動：**bug**，原本固定等 1.5 秒，新節點還沒收到
     /arm_real_status 就當「關著」。改成等到收到為止（5 秒沒收到 = real_arm_bridge 沒開），測到一半被打開也會停。
- **reach_test scan 右手實測（11/19 21:01，掌心離桌 10，csv 在 .11 ~/reach_test_out/20261119_210151_scan_right）**：沒有 plan_failed。
  最遠（前，桌面座標）：右 0 ≥28、10 ≥34、18.9 34、30 34、40 32、50 ≥26（≥ = 最後一點都到了，還沒找到極限）；
  最近：右 0 → 0、10 → 4、18.9 → 8、30 → 6、40、50 → 0（joint_limit），近端不是單調的，front_min 一個數不夠。
  21:25 補 0、10、50（--beyond 20）、21:32 --up 18：最遠 0 → 28（up 18 時 ≥34）、10、18.9、30 → 34、40 → 32、50 → 26，兩個高度一樣。
  → **workspace 已更新**：reach_front_cm 照實測（取小的）、新增 `reach_near_cm` 表（近端 0/4/8/6/0/0，兩列中間取遠的、不內插），
  front_min_cm 只在沒表時用。左手 22:10 抽測 18.9、40：近 8／0、遠 34／32，跟右手一模一樣 → 兩隻手共用一張表確認。
- **11/19 22:20 dry_run:=vision,hand real_arm:=false 全流程**：Ready／Stand 照錄好的路線（兩隻手一起、倒著走）OK；
  b1、b3 右手→tray_1，b2、b4 左手→tray_2 全部成功（放置不再撞）。測試區 auto 右 30 前 32 失敗、卻回報左手「離肩膀太遠」：
  左手 +1 讓 auto 改成任務管理一隻一隻試，只回報最後一隻的錯。**改**：auto 只試可及範圍表搆得到的手（都搆不到才兩隻都試），
  都失敗時每隻手的原因都列出來。重測：右手 unreachable（離肩膀 56 > 55）。原因：scan 是開實機跟隨量的，bridge 把模擬目標補高
  0.17×前（98.9），只看模擬時沒補（91.2）→ **改**：sim_z_comp 從只用在放置改成 ArmClient.move 每一步都加（實機跟隨沒開時），
  模擬跟開實機時停在一樣的地方；record_ready 不再自己補（move 會補）。
  重測：第 7 項右手到了；Stand→Ready 照錄好的路線。
  另：22:27 那次 stand→ready 退回 move：`路線第 2/85 點會撞到 lh_thumb_distal↔桌子`——起點沒碰、第 2 點才碰（站姿拇指離加厚 0.6，
  差零點幾度）→ **改**：「起點就碰到」放寬成路程前 `START_WINDOW_FRAC`（5%）內碰到的，一樣要在 20% 前分開、分開後再碰就不走。
- **11/19 22:49 實機 dry_run:=vision,hand：放置三次都 collision**「右手從上方：實機的位置（比模擬低 5.5 cm）會撞到東西」。
  moveit_bridge 實機跟隨開著時**也檢查實機的位置**（我原本以為只檢查模擬），實機瓶底離桌 1 在桌子上方加厚 3 裡。
  **改**：放下那一步桌子上方加厚暫時改成 `grasp.place_table_margin_cm`（0.5），放開、抬起後改回（grasp_plan.scene 的 table_top_margin_cm）。
  22:58 重測：b1 放下 joint_limit（微調時實機位置撞 → 一般流程最後 10 cm 碰關節極限）、b3 collision、b2（左手）成功。
  推論（bridge 沒列碰到什麼）：實機位置檢查 = 場景物體上移 5.5，手最低處離桌約 6.5，tray（右 25 前 19）離假藥瓶 b1 只有 9.3 cm，
  手掌真的會壓到 b1、擦到 b3。**改**：tray 移到桌面座標 (±25, 28)（離 b1 17、b3 19 cm）。tray 真正位置還沒定。
  使用者量：b2 放下時實機掌心離桌 13.5（預期 9.8，高 3.7）→ 前 41（tray 原位前 32）0.17×前 補太多？給手臂負責人（下垂補償）。
  Ready／Stand 照錄好的路線 OK，測試區右 30 前 32 實機到了。
- **11/19 23:17 實機 tray (±25, 28)：b1～b4 四個任務都成功**。放下時照馬達讀數掌心比要的高 5.5～6.9（補償 +7、實機只低 1.1～1.5）。
- **11/19 尺量 4 點（測試區移到座標）**：右 25 前 28 上 11 → 14.3；左同 → 15.8；右 18.9 前 12 上 10 → 12.8；左同 → 14.5。
  實際下垂（補償 − 多出來的）：右 前41 3.7、前25 1.5；左（扣掉 +1）3.2、0.8。≈ 0.14×(前 − 14.5)，不是單純比例（或掌心點定義差固定值）。
  左手 +1 之後反而比右手高 1.5～1.7 → **arm_z_offset_cm 左手改回 0**（ready 路線的 adjust_cm +1 沒動）。
  補償太多 → 實機抓取掌心高約 3 cm、放下瓶子掉約 4 cm；不能從任務管理往下減（bridge 實機位置檢查會撞桌），要手臂端改。
- **給手臂負責人的第三批（11/19 晚整理，使用者轉）**：①下垂補償補太多（上面 4 點＋放置紀錄）②實機位置會撞時列出碰到哪兩個物體
  ③/arm_ready、側舉預備姿勢不用做了（任務管理錄好的路線取代）④not_ready 可不做 ⑤之前還沒做的：_obstacle_top 抬太高、
  起點碰到的物體整段不算、掌心偏移（等我們量）、_sync_scene 不重試、spawner 競爭。
- **scan 測完停在 ready 舉著 → 右手過熱（11/19）**：scan 改成只舉測的那隻手（test_cmd ready 帶 arm），測完回站姿（任務管理開著就照路線）。
- **2026-11-19 開會決定：stand／ready pose 兩種姿勢**：stand = 現在手放下的站姿；ready = 雙手舉到桌子上方準備。
  只有第一次跑任務前 stand → ready，任務之間都回 ready。側舉只用在 stand ↔ ready，其他移動照常規劃（moveit_bridge 兩種走法）。
  手臂負責人還沒動 11/18 的清單 → 依這個決定重新整理給他（11/19）。任務管理（主控）要怎麼改使用者等等再說，**先不改**。
- **2026-11-18 收工時已整理給手臂負責人（第二批，使用者轉）**：①「先往上抬」高度算太高（旁邊藥瓶、小桌子都算、圓柱多算半徑）
  ②加小桌子後只剩 MoveIt 隨機規劃 → 要固定「側舉預備姿勢」③站姿手指朝前、離真的桌角幾 cm，實機離開／回站姿手指撞桌
  ④起點碰到的物體整段不算 → 限制加厚 ⑤實機掌心偏移（前 +4、左不夠 2，影像準）待 `reach_test bottle --fingers 0/90` 分辨
  ⑥下垂補償還沒改（待子三多點量測）。也告知他 RobotViewer 樣板加了障礙物、目標顯示。
  子三待辦：--fingers 測偏移、多點下垂、放置高度（等使用者選 A）、retries.grasp 改 2？、告知 bottle_localization 119.5。
- **給手臂負責人的第二批（使用者說晚點一起整理，2026-11-18 累積）**：①「先往上抬」_obstacle_top 把旁邊的藥瓶、後面的小桌子都算進
  「路線下方」→ 要抬到 103～118.5 cm，左右手都抬不上去；直立圓柱最高點多算半徑 ②加了小桌子後「先往上抬」一定撞小桌，
  只剩 MoveIt 隨機規劃，左手約一半失敗（規劃結果無效、繞遠路 >30°、路線撞到）→ 希望固定的「側舉預備姿勢」（站姿每顆馬達直接轉過去、
  手往外抬高過桌面，回站姿反過來）③下垂補償（第一批 ①）還沒改。
- **RobotViewer 收不到障礙物的 QoS 坑（2026-11-18）**：rosbridge 訂閱時，若當下所有發布者都是 TRANSIENT_LOCAL 就用 TRANSIENT_LOCAL 訂
  （rosbridge 自己的發布者一律 TRANSIENT_LOCAL）。RobotViewer 自己就經 rosbridge 發 /arm_ik_obstacles，所以先開網頁再開 reach_test／
  任務管理時，網頁的訂閱是 TRANSIENT_LOCAL，VOLATILE 的發布者收不到（WARN：requesting incompatible QoS … DURABILITY）。
  → /arm_ik_obstacles、/manip/target 改用 `adapters.LATCHED_QOS`（TRANSIENT_LOCAL, depth 1）發；本機私有 rosbridge 重現並驗證過。
- 黃色手指要動（使用者問）：網頁幽靈手臂吃 `/ik_viewer/joint_state` 任何 URDF 關節名，模擬手時任務管理可以發手指角度到那裡（不用改網頁）——還沒做。
  網頁顯示 sp3 障礙物、真手時黃色手指跟著動：要改 RobotViewer，使用者要先跟手臂負責人討論。
- **假藥瓶改成每類一瓶（2026-11-18）**：`dry_run.bottles`（桌面座標 [右, 前]＋[直徑, 高]，立在桌面上）；要抓的是目標、其他的當障礙物。
  b1 右肩正前方、b2 左肩正前方（前 12）、b3／b4 各在外側 16 cm。取代舊的 bottle_base_link_m／bottle_size_m。
- **tray_2（左手）**：place_targets 改成 tray_1 = 桌面 右 25、前 15、掌心離桌 12（右手），tray_2 = 鏡像（左手），都還是暫定。
  任務管理選手時只留「藥瓶和放置點都搆得到」的手（抓起來不換手），沒有就 MAN-E-002。b1 → tray_2 會被擋。
- **成果展示 `pose_demo`（2026-11-24，使用者要的：成果報告展示位置控制）**：掌心到藥瓶正上方 15 cm → 原地換姿態（手掌繞掌心轉、
  掌心傾 30° 繞一圈）→ 繞著藥瓶（掌心對著瓶頂、傾 45°）→ 回 ready → 站姿；每步記誤差存 CSV。使用者選：兩種都做、上半球 45°、要誤差表。
  - 走 moveit_bridge `/arm_ik_target`（任意姿態，`/arm_ik_arm` 設成那隻手、做完改回 auto），不經任務管理；繼承 reach_test.Tester，
    場景來源也用 `reach_test`。中途停下時場景（藥瓶）保留，`pose_demo --clear` 清。
  - 離線分析（armpackage kinematics.py + URDF 外形）：**掌心朝下時手指能轉的範圍很窄**（手肘 RforarmJoint 只能 ±80°），
    右肩前方前 12 只有朝內 65～80°、前 18～21 約 30°；固定手指朝前幾乎都到不了 → `demo_poses.Planner` 先用 IK 規劃手指
    （起點取範圍中間、之後盡量維持、轉不到就近調整，原地轉手掌幅度看範圍）。**靠身體那側到不了**，前方（遠離身體）到得了 →
    繞的順序 外側 → 前方 → 內側。每步 15°：30° 時有一軸要轉 52°，超過 bridge 微調的 SMALL_JOINT 45°。
  - 建議擺位：桌面 右 10～30、前 18～21（左手鏡像，URDF 左右完全對稱）→ 規劃 39 步全到、全是微調（不開實機補償時）；
    實機補償開著時原地轉手掌常被略過。到達起點後依實際姿勢重新規劃（bridge 挑的姿勢可能不同）；實際關節角跟規劃差 > 3° 也重規劃。
  - 誤差都跟「模擬的目標 = 目標 + 0.17×前」比：實機馬達照模擬的關節角轉，馬達讀數算的掌心本來就跟模擬一樣高，跟原始目標比會多出假的 5 cm。
    機構下垂看不到，要尺量。
  - rclpy 預設的 Ctrl+C handler 會先關 context，之後 /arm_stop 發不出去 → pose_demo 用 `SignalHandlerOptions.NO`。
    reach_test 也有同樣問題（Ctrl+C 清場景會失敗），還沒改。
  - 本機用假 moveit_bridge 測過（scratchpad fake_bridge.py：plan-only、全跑、略過、執行失敗、實機跟隨、Ctrl+C、--clear）；
    影像模式本機沒有 vision_msgs 沒測；**.11 上還沒實測**。
  - **第二版（2026-11-24 下午，使用者測完要的）**：速度預設 50；**手離藥瓶 2 cm**（`--gap`，`demo_poses.hand_in_palm`
    取最後一軸之後跟手掌一起動的 link 外形、`standoff` 二分找掌心位置）；角度只做 30°、45°；新預設 `--parts sides`：
    正上方手指朝前 → 外側 30/45 → 測試手指朝上／朝下（使用者選「左右 45° 時手指轉朝上/下」）→ 正上方 → 內側同樣 → 正上方。
    測試步（Step.test）一定送給 bridge，終端機印判斷（擋下 = 預期）；非測試步碰到東西自動離遠（alts，每 0.5 cm，使用者選）。
    終端機每步一行＋總表（錄影用）。舊的 spin/orbit 留成選項。
  - 離線發現：手離瓶子 2 cm 時掌心低，正上方手指朝前到得了；但**實機補償 +0.17×前 讓模擬掌心高 5～6 cm → 前 ≤ 22 起點到不了**
    → 擺位改成 右 18.9～30、前 26～28（補償開關都 7/7）。內側 45° 2 cm 會碰桌子 → 3 cm。手指朝上／下多半手腕轉不到。
  - 使用者回報：實機跟隨中途斷、肩膀洩力（懷疑電池）。real_arm_bridge 停跟隨不關扭力；馬達 Shutdown = 52（過熱、電氣、過載，
    不含電壓）→ 洩力是過載／過熱保護，電量低→出力不足→過載。建議 self_check 看錯誤與電壓、重新上電。
    arm_settle_log 今天右肩 8 號停穩時常落後 13～50 刻度。launch.log 沒有 real_arm_bridge 自己的訊息（停跟隨的原因看不到）。
  - pose_demo 加實機跟隨中斷偵測（使用者同意）：開始時跟隨開著 → 每步送出前後、等停穩時、停留後檢查；狀態不是 follow
    或 3 秒沒收到 /arm_real_status → FollowLost：/arm_stop + 任務管理 cancel、印 real_arm_bridge 的 msg、那步記沒做。
    假 bridge 測過 off（附原因）與 silent（不再發狀態）兩種。
  - **2026-11-24 17:xx 使用者回報「比剛剛還糟」**：我建議的 `--at 18.9 26 --gap 4 --real` 起點到不了（只驗過 gap 2）→
    規劃失敗就停、還沒舉到 ready；場景在按 Enter 後才放，網頁也沒藥瓶。改：①一開始就放場景（plan-only／失敗也看得到，
    沒動手臂時場景留著）②固定手指的非測試步轉不到 → 只對掌心朝向解一次、挑最接近的手指角度，說明「往外偏 N°」
    ③擺位改 右 18.9～25、前 28（gap 2～4、補償開關都剛好朝前）。另：解不到（ik）就不再往外試候選距離、測試步只用 10 個起點、
    起點實際姿勢跟規劃一樣就不重算（前 20 規劃 21 → 3.4 秒）；規劃時沒收訊息會誤判跟隨中斷 → 看起來斷了先再等 3 秒。
    **教訓：給使用者的指令參數組合要先離線驗過。**
  - **17:35 實機 ready 之後第一步就被擋「會撞到藥瓶」**：moveit_bridge 規劃前檢查掌心點在不在物體裡面（`surface_dist`，
    INSIDE_TOL 0.3 cm），**stick 被當成兩端半圓球的膠囊**（頂端多一個半徑 ≈ 5.1 cm，頂 96.6）；MoveIt 碰撞是平頂圓柱（頂 91.4）。
    掌心在瓶頂上方 → 一定被擋；gap 2 時 11 步擋 10 步、gap 4 擋 6 步。假 bridge 沒做這個檢查，所以本機沒測到。
    改（使用者同意）：pose_demo 的目標藥瓶改發**方柱**（`bottle_box`，兩邊都是平頂）；`make_clearance` 照 bridge 的檢查
    （`bridge_surface_dist`，用沒補高度的目標）一起算。離線 gap 2/3/4 × 補償開關：7/7、沒有會被擋的；假 bridge（加了同樣檢查）
    gap 2、3 + 實機跟隨跑完。**要跟手臂負責人說**：surface_dist／object_top_bottom 的 stick 跟 MoveIt 的 CYLINDER 不一致。
    實機建議 `--gap 3 --real`。
  - **17:56 實機跑完 7 步**，但 result.csv 的 z_comp_cm 全是 0、手離瓶子 10 cm、掌心誤差 70 mm：開始時實機跟隨是關的（17:47 自己停了），
    規劃沒補，按 Enter 前使用者在網頁打開 → bridge 補了 7 cm。改：按 Enter 後跟隨狀態跟規劃時不一樣就重新規劃；
    開始時關著、中途被打開 → `FollowTurnedOn`（FollowLost 的子類）停下。
  - **錄影用重播 `--replay`**（使用者 18:0x：要錄影，省掉計算、動作平滑；選「每顆馬達直接轉過去、會碰到的段照上次路線」
    「被擋下的測試步只印結果」）：`demo_replay.py`（純 numpy，test_demo_replay.py）。正常跑時 execute 錄每步的模擬路徑
    （reach_test 的 path 記錄）與到了的關節角 → `poses.json`（含 ready 關節角、場景、follow）。重播：段落先檢查（make_clearance
    含實機往下的位置＋bridge 掌心檢查，再 MoveIt /check_state_validity），直接交給 MoveIt `/execute_trajectory`
    （ready_path.time_path 排時間，同任務管理照路線走），每步等停穩、停 --hold、量誤差。follow 不一樣就拒絕（補償在關節角裡）。
    假 bridge（加了 /execute_trajectory、/check_state_validity）測過：錄→重播 gap 2、3 全過；ready→起點直接轉一定碰到 → 照錄的路線。
    **.11 上還沒實測**（直接送 /execute_trajectory 只給一隻手的 7 軸，任務管理是 14 軸）。
  - **繞圈 `--parts ring` 改成預設**（使用者 18:3x：左右環繞只有 4 個到達點太少；選繞圈、手指測試預設不做、擺位維持右 18.9 前 28）：
    `demo_poses.ring_sequence`（與 sides 共用 `_side_step`）：正上方 → 30°、45° 各繞 RING_AZ 8 個方向 → 外、內 60° → 正上方。
    離線（scratchpad scan_more／scan_ring）：右 18.9 前 28 b1 gap 3 補償開 19/20（45° 靠身體到不了），手指都朝前；前 24 也 19/20
    但手指偏 17～29°；前 12（b1 設定檔位置）21/25 但偏 20～100°；細的 b3 有幾步要離到 3.5～5 cm。假 bridge 錄→重播都過；
    重播 20 步約 44 秒（--hold 0）。
  - **2026-11-26 手勢**（使用者實機：從瓶子上方抓瓶蓋，大拇指橫擺 250 抓不到，先 100、同日改 50）：`hand.open_pos` 改
    `[250, 50, 250, 250, 250, 250]`（第 2 軸 = 大拇指橫擺），新增 `stand_pos` 全 250。HandClient.pose（離線的手跳過、只回說明）。
    擺手勢的時機：ready 到位後 open_pos（任務第 0 步、網頁 Ready、錄 ready 路線之後）；抓前／放下／重試前照舊 open_pos；
    網頁 Stand **先**擺 stand_pos 再下去（站姿附近一直是全張開，跟錄路線時一樣）。任務第 6 步回 ready 不動手（放下時已是 open_pos；
    沒放置點時藥瓶還在手上）。`_holding` 記上一個沒放置點的任務藥瓶在哪隻手，ready／Stand 不改那隻。131 測試過。
  - **2026-11-26 夾持**（使用者實機：門檻 50、目標 100 抓得到藥罐，低於 100 食指碰大拇指；目標 0 空抓會傷手、壓力不用那麼大）：
    `grip_threshold` 250 → 50，新增 `grip_target` [100, 50, 100, 100, 100, 100]（大拇指橫擺維持 50；原本寫死在 HandClient.grip 的 [0]*6）。門檻是**每指各自**
    （那根手指 40 格總和），不是五指總和；任一指到門檻就算夾到。`hold_min_mass` 100（五指總和）還沒跟著調，看實測。
  - **2026-11-26 Ready/Stand 走起來一頓一頓**（使用者：「定速下小卡卡的」）：實機錄（`motion_probe.py`，在 .200 /tmp）：
    馬達一直在轉（速度／平均 0.90～0.94、沒有停頓），最快一軸只到 0.51 rad/s（速度 50 上限 1.2），實機落後 0.2～0.3 秒
    → 不是馬達 Profile Acceleration、也不是每顆馬達的 Profile Velocity，是 `time_path` 每個轉角都減速（掌心 0→25→9→22→13→32… cm/s）。
    改：ready_path `smooth`（沿路程高斯 σ 5°、兩端奇對稱 = 起終點與方向不變）＋`prepare`；`time_path(corner_k, plateau_deg)`，
    `READY_TIMING` = 轉角加速度 ×2（不超過 MAX_ACC）、轉角限速前後 15° 一起算——只用在照路線走（pose_demo 重播用預設 = 原本排法）。
    `_path_go` 磨圓的會撞就走原本的折線（log「磨圓的路線第…，改走原本的路線」）。右手加 `adjust_cm.right.edge [-2, 0, 1]`
    （桌角 3.4 → 5.5 cm，但 26～29% 離小桌子 3.5 → 2.9；全程最近仍是 12% 離小桌子 1.5，原本就有）。
    離線（URDF）：一趟 9.3 → 8.05 秒、掌心起伏 6 → 3 次（只有左手 adjust 時 7.3 秒、1 次），掌心偏離原路線 ≤ 1.1 cm、離加厚物體不比原路線近。
    使用者說右手碰到東西是拍攝貼的板子，不用管。U2D2 latency_timer 已是 1 ms（udev 規則）；馬達 Return Delay Time 還是出廠 250（500 µs），沒改。
    **20:05 同步後被另一邊用舊檔整份蓋掉**（adapters.py 20:05、task_manager.yaml／CLAUDE.md 20:17，對方加 grip_target 時）→ 使用者 20:13 之後
    測的都是舊走法（log 沒有「磨圓」）。20:4x 以 .200 當時版本為底重新套上。**改 .200 的檔案前一定要先拉 .200 最新版，不要用自己手上的舊檔整份蓋**。
  - **2026-11-26 下垂補償改小**（使用者：「右手好像灌水」，前 25.4 目標離桌 15 → 尺量 17.9；使用者說「直接改」moveit_bridge）：
    照馬達讀數 18.1（到位紀錄 #950：模擬比目標高 4.3、實機比模擬低 1.2）→ 看不到的機構下垂只剩 0.2，0.17 × 前（11-11 定的，當時
    看不到的部分有 0.12 × 前）已經補太多。改成 **0.14 ×（前 − 14.5）**（11-19 四點擬合，11-26 這點算 1.5、實際 1.4）：
    moveit_bridge `REAL_Z_COMP` 0.14 + 新增 `REAL_Z_FROM` 14.5；任務管理 `ready_pose.real_z_comp` 0.14 + `real_z_from_cm` 14.5，
    公式集中在 `ready_path.real_z_comp_cm`（adapters sim_z_comp、錄 ready、pose_demo make_z_comp 都用它），單元測試檢查兩邊數字一樣。
    影響：前 25 補 4.3 → 1.5、前 41（tray）7.0 → 3.8、前 50 8.5 → 5.0。11-19 的 ready 路線、pose_demo 的錄影（poses.json）是用 0.17 錄的
    （補償在關節角裡），ready 會比設定的高約 3 cm（不用重錄）；可及範圍表是用 0.17 量的，最遠那格可能差 1～2 cm。前 40 以上只量過 1 點，要再量。
    .200 改前備份 `~/backup_20261126_ready_smooth/`（19:58 的狀態）、`~/backup_20261126_z_comp/`（20:4x 的狀態），使用者確認後刪。136 測試過；**實機還沒測**。
  - **速度感（2026-11-26 使用者問：速度上限真的是 50？馬達沒這麼慢）**：50 是 real_arm_bridge 的 `MAX_SPEED`（手臂負責人定，1.2 rad/s）；
    馬達 Velocity Limit：XM540-W270 128（3.1 rad/s）、XH540-W270 167（4.0 rad/s）（self_check latest.json）；MoveIt joint_limits 2.38 rad/s、
    加速度 1.0 rad/s²。**卡的是加速度不是速度**：照路線走用 MoveIt 的慣例「加速度 = 1.0 × 速度倍率」= 0.5 rad/s²，最快一軸只到上限的 37%；
    速度 80 也只 8.05 → 7.7 秒，加速度 1.5 → 6.2 秒、2.0 → 5.4 秒（路線長 132°、轉角多，直線理想 2.5～4.3 秒）。
    一般移動（moveit_bridge，速度 30）加速度只有 0.30 rad/s²（line 1591 速度、加速度倍率同一個）。
    使用者同意（21:0x）→ `ready_pose.accel: 1.5`（`time_path(accel=)`，轉角也用它；沒寫 = 跟著速度縮）：Ready 8.05 → 6.21、
    Stand 8.01 → 6.18 秒，最快一軸 0.63 rad/s。一般移動（moveit_bridge）沒改。備份 `~/backup_20261126_accel/`。137 測試過；**實機還沒測**。
  - 21:0x 使用者回報補償改了還是差 2、左手更多：**moveit_bridge 從 14:39 跟 nstc.launch 一起開、沒重開**（只重開了 task_manager），
    還在用 0.17（模擬停在離桌 19.3 = 15 + 4.3）。bridge 沒參數、不會自己動手臂，可以單獨重開：
    `pkill -f moveit_bridge.py` 再 `ros2 run armpackage moveit_bridge.py --ros-args -r __node:=moveit_bridge`。
  - **move_group 洗版的 WARN（2026-11-26，使用者選「只讓 move_group 不印」）**：「Unable to transform object from frame 'zed_…' to
    planning frame 'base_link'」= ZED 的 zed_camera_link 那棵 TF 沒接到 base_link（接的人是 bottle_localization 開的相機 TF，
    `dry_run:=vision` 沒開影像、或頭部馬達沒上電時就斷開），move_group 每次更新場景對 6 個座標系各印一次（14:39 開機到 21:16 印了 28802 次）。
    對手臂沒影響。改手臂負責人的 `seven_axis_arm_moveit_config/launch/move_group.launch.py`：照 Humble generate_move_group_launch 原樣抄，
    只多 `ros_arguments` 讓 `moveit_ros.planning_scene_monitor.planning_scene_monitor` 只印 ERROR（QUIET_LOGGERS）。.200 上驗過：
    launch 解析出兩個 move_group 節點都帶參數、rcl 的具名 logger 等級有效（WARN 擋、ERROR 照印、別的 logger 不受影響）。
    symlink 安裝不用重編，要整個 nstc.launch 重開才生效。備份 `~/backup_20261126_movegroup_log/`。
  - **2026-11-26 同日再改**：大拇指橫擺 `open_pos`／`grip_target` 改 20（要對準掌心），`grip_mode` each → **any**。
    **網頁夾持「某幾根手指不動」**：.11 log（~/.ros/log python3_138430_*）any 門檻 50 時 9 次都在 0.03 秒內結束、原因「壓力到門檻（middle）」
    ＝右手中指沒碰東西就讀 ≥ 50，any 一根到門檻整隻手凍結。改 **handpackage 加壓力零點**：wait_touch → closing 那一刻記
    `grip.base[side]`（log「壓力零點」、/hand/status grip.base），門檻與 hold 模式都看「讀數 − 零點」。smoke_grip 加情境 18（18 組 61 項全過，
    本機 ROS_DOMAIN_ID=87 跑）。HandClient.holding 也扣零點（錯誤訊息附讀數、零點）。中指為什麼有讀數（感測器偏移或碰到拇指）沒查。
- **手腕往下（傾斜夾取，2026-12-01，使用者要的）**：上禮拜實機分開測（測試區移到位置 + 網頁夾取）：正上方夾有機率失敗（四指只能直彎、
  只有大拇指能側擺），四指往下 30～45° 比較好夾。使用者要主控能控制「手腕往下幾度」。
  - 角度 = 繞手掌左右軸、指尖往下（= 第 7 軸 *wrist1Joint 的方向，URDF 算過它的轉軸剛好是手掌左右軸）。**最後位置要跟著角度改**
    （使用者問的）：掌心點在第 7 軸前 13.6 cm、指尖約 24 cm，停在原處再彎 30° 掌心往下 6.5、指尖往下約 12 cm（45°：9、17）→ 壓進瓶蓋、撞桌。
    做法：掌心仍在瓶蓋正上方，高度 = palm_gap_cm + 照手的外形算的「斜了要多抬」（demo_poses.standoff，手指伸直、離瓶 1 cm，
    減掉 0° 的，0° 維持原本）+ `grasp.tilt_extra_cm`（實測微調，使用者說要多抬多少要測了才知道，先照算的試）。
    算出來：b1 30° +0、45° +1.4；b2 30° +0.9、45° +1.8 cm；手最低處離桌 ≥ 3.1 cm。
  - 手指水平朝向：/arm_ik_target 要整個姿態，用 armpackage ChainIK（關節範圍同 moveit_bridge，`tilt_grasp.load_kinematics`）每 10° 掃，
    挑「最長一段可行範圍的中間」先試（`order_yaws`，`grasp.fingers` 有給就離它近的先），bridge 回 unreachable／joint_limit／collision／
    plan_failed 就換下一個（最多 4 個），exec_failed／canceled 不換。抓取、放置各找一次，同一隻手、角度、目標（四捨五入到 cm）有快取。
  - **找方向太慢 → 改 `find_yaws`（2026-12-01 晚，使用者實機測：夾起來好一點，但一次取放多了 20 幾秒）**：原本 36 個方向一個一個解
    （`feasible_yaws`，留著當對照），.200 跑 ZED＋影像時（load 15～17）45° 抓取一次 15.7 秒、放置 14.6 秒，task_manager 裡再慢
    約 40%（22.6、21.9 秒：兩個 /joint_states 訂閱 120 Hz = 每秒 240 次回呼，閒著也吃 45% CPU、搶 GIL）。
    新做法：「手腕往下 t、手指朝哪都可以」= 手上 (cos t, 0, sin t) 這根軸朝正下方 → 複製一份 ChainIK、工具座標繞 Y 轉 −t（`axis_ik`），
    用現成的 axis 模式一次解出一個到得了的方向（最多 4 個不同的起點），再往兩邊每 10° 用旁邊的解當起點接著解。
    離線 96 種擺法：第一個方向 80 種一樣、10 種是可行範圍分兩段先試另一段（也到得了）、沒有找不到的；快 11 倍（到不了的快 40 倍）。
    .200 同樣負載：抓取 0.8～1.0、放置 0.55～0.7、測試區一點 0.5～0.6 秒，挑到的第一個方向跟原本一樣。
    「斜了要多抬」（0.5～0.9 秒）也有快取（手、角度、藥瓶尺寸）。沒改 armpackage。/joint_states 回呼吃 CPU 的事沒處理（使用者選先做這兩項）。
  - **2026-12-02 使用者選 A、B 先做**（C 角度不行自動減角度／抬高、D 每類藥瓶設定 `grasp.classes`、E 測試區「像抓取一樣」先不做，
    要做時 C、D 有選擇題：先減角度還是先抬高、最低角度、最多抬幾 cm；網頁「手腕往下」跟 yaml 誰優先）。起因：12-01 19:5x .200 log，
    測試區左手 (−30, 29, 13) 45°：終點 7 個方向都解得出，先試 +10／+30／−10 全被 bridge 拒「最後 10 cm 直線靠近途中碰到關節極限」
    （每個 7～9 秒，共 27 秒）。手腕往下 t 時 bridge 的預備點 = 終點沿掌心反方向退 10 cm = 上方 10cos t、往手指方向 10sin t。
    - **A**：`tilt_grasp.choose_yaws`（route = 移動順序：取放 [預抓, 抓取, 抬起] = [1, 0, 2]、放置 [上方, 放下, 上方] = [1, 0, 1]、
      測試區 [0]）照 moveit_bridge 走法模擬（`route_ok`：第一點 = 一般流程的直線靠近 `approach_ok`／`_line_ok`，同 bridge 三種 hold；
      之後微調 ≤ 45°、不行就當一般流程），只送做得到的方向。常數抄 moveit_bridge（PRE_DIST、CART_STEP、MAX_JUMP、HOLD_DIST、
      SMALL_JOINT、IK_ITERS），單元測試比對兩邊數字。log 那 8 次全部對得上（被拒的排除、(−30,29,13) 45° 改挑 +40／−20）。
      都不行時：手在第一點 10 cm 內（bridge 會微調）照只看終點的順序試，不然馬上 MAN-E-002「終點到得了，但最後 10 cm 直線靠近…」。
      右手可及範圍 37 點取放：30° 2 點、45° 4～5 點會被擋（原本各浪費約 25 秒）、45° 1 點改挑別的；本機平均 0.12～0.18、最慢 1 秒。
    - **B**：`find_yaws`（→ `yaw_solutions`）不再退回完整掃描（960 種擺法退回 58 次，.200 上一次 5～20 秒）：先沿抓取點找出整段可行方向，
      再在那段裡檢查其他點（原本三點一起接著解，起點方向預抓不行就走不出去，例 (10, 4) 30° 起點 −114°、三點都行的是 −140～−120°）。
      480 種跟完整掃描比：漏 3（2 個在前 0 表外、1 個 60°）、第一個方向一樣 262／不一樣 63（範圍較窄，挑的都到得了）；平均 64 ms、最慢 0.21 s。
      試過接不上時多用目前姿勢、站姿當起點：只多 7 個一樣、慢 1.7 倍，沒採用。
  - **抓取中心 `grasp.grip_center_cm`（2026-12-02，使用者要的；0° 也一起改）**：手指夾住東西的地方不在掌心點，在
    [往掌心外 4.5, 往大拇指側 1.7, 沿手指 4.2] cm（使用者說不用量、用模型推：URDF 手指關節 + O6 刻度對應 ARC_MAX，
    open_pos 閉到 grip_target 時大拇指尖↔食指中指尖距離 = 瓶子直徑的中點；b1～b4、瓶蓋 Ø3 只差 0.8 以內，一組就好）。
    掌心點對準瓶子時夾的位置偏到手指方向 0° 4.2、30° 1.4、45° 約 0 cm（**可能是 0° 常失敗、45° 好夾的原因**），往大拇指側一直 1.7。
    做法：水平改成抓取中心對準瓶子軸心（tilt_grasp `palm_target`／`grip_shift`，掌心往回退：0° 4.5、30° 2.2、45° 1.7 cm），
    高度仍是掌心高度（palm_gap_cm + 多抬）。挑方向的 IK 工具點換成抓取中心（`grip_tool`，目標高度 + `grip_drop`，跟手指方向無關），
    A 的路線檢查用換回的掌心位置。多抬（`extra_height_m(grip_m=)`）在抓取中心對準的擺法下算、跟「0° 掌心對準」比：
    b1 0°/30°/45° = 0/0.5/1.5、b2 0/1.4/1.5 cm。高度補償照掌心的「前」算（同 bridge）。大拇指側右手 +Y、左手 −Y（THUMB_SIDE，測試比 URDF）。
    `ArmClient.pose_mode()` = 手腕往下或有抓取中心 → 從上方抓／放／測試區都走 /arm_ik_target（0° 也是，原本 0° 走 /arm_move 讓 bridge 挑手指）；
    桌子加厚改小只在手腕往下時。`[0, 0, 0]` = 原本的做法。測試結果、任務回報附「掌心退 前 …、右 …」。
    驗證：單元測試 211（抓取中心落在目標、退多少、多抬、URDF 大拇指側）；假 publisher 測 move_pose 18 種組合抓取中心誤差 0。
    **實機還沒驗**：要比 [0,0,0] 和模型值，0°／30°／45°、手指朝前 (18.9, 28) 跟朝內 (18.9, 12) 兩種位置，看瓶蓋是不是在大拇指和手指中間；
    不管手指朝哪都往同一個桌面方向偏 = 校正問題（11/18 的前 +4、左 −2），不要改 grip_center_cm。
    離線：b1 在桌面 (18.9, 28) 傾 0～45° 手指朝內 40～朝外 30 都可以（先試朝前）；(18.9, 12) 很窄，只有朝內約 90°（0° 時也一樣窄）。
    12-02 實機使用者說停的位置「偏前」= 這個（35～45° 手指朝內、大拇指在靠身體那側 → 掌心往前 1.1～1.7）；到位紀錄馬達讀數反而比模擬後 0.5～1.6。
  - **放下回正（2026-12-02，使用者要的：用抓的角度放，瓶子斜斜的）**：放下角度 = 抓的角度 − `grasp.place_untilt_deg`（15，最低 0），
    網頁控制列「放下回正」→ `/manip/untilt`（執行中也可以改），status `untilt`（S3-05 要對）。移到放置點上方途中轉過去，放下、抬起同角度；
    藥瓶當成從抓取中心直直掛著，掌心高度 + `tilt_grasp.untilt_dz_cm`（45→30 −0.15、45→0 −1.65 cm）；到上方後 detach 再 attach 一個直立的
    sp3_held（瓶底在放置面 + place_gap + lift）。ArmClient tilt_yaws／move_pose／move_tilted 多 `tilt=` 參數（沒給 = self.tilt）。實機還沒測。
  - **放開後回 ready 掃到剛放好的藥瓶（2026-12-02，使用者選兩個都做）**：① 放開後抬到張開手勢的手離瓶頂 `grasp.place_retreat_cm`（3）
    （ArmClient.clear_top_cm，比原本 lift 低才用）② 放好的藥瓶（`<類別>_placed`）放回場景，回 ready 直接轉的路線（_path_hits）才檢查得到，
    會撞就退回 /arm_move（bridge 規劃）。原因：detach 會把藥瓶從 MoveIt 整個拿掉；而且 **open_pos 大拇指橫擺 20 時大拇指尖在掌心下方
    8.8 cm（0°）～6.4（40°），手指伸直的模型只有 4.5～6.2**（URDF 手指關節 + handpackage ARC_MAX、mimic，`tilt_grasp.finger_q`、
    `demo_poses.hand_in_palm(finger_q=)`）。b1 抓 40° 放 25°：抬到掌心離瓶頂 10.1（原本 7.9）；b2～b4 40～45° 幾乎不變；0° 都多抬約 4.7。
  - **串 vision 抓太低（2026-12-02 使用者回報，還沒改）**：z 沒有不一致——vision 桌面 = (80.5 − 119.5)、任務管理 = (81.2 − 120.2)，
    base_link 都是 −39.0 cm，b1 中心兩邊都是 85.8；網頁 vision 顯示離地用 119.5，看起來差 0.7 只是換算。可能原因：① 大拇指（同上）
    照實際手勢，粗的 b1（Ø8.3）大拇指在瓶身範圍內：手離瓶 1 cm 要掌心離瓶頂 40° 5.1（現在 2.2）、0° 9.5（現在 1）→ 模型說會壓在 b1 上，
    但瓶蓋比瓶身細、模型是整支圓柱，要問使用者是不是大拇指壓到 b1、瓶蓋多高多粗。② vision 的位置比假藥瓶前面（前 28～38 vs 25），
    補償 0.14×(前−14.5) 在前 38 補 3.4，前 40 附近只量過一點。請使用者在前 25／38 用測試區「移到藥瓶上方」填 1 量掌心離瓶頂（40° 應為 2.2）。
  - **2026-12-03（使用者回報 12-02 實機）**：
    ① 回 ready「右手沒回、左手動一下」：.200 log 12-02 21:53、21:55、12-03 10:14 都是右手放到 tray_1（手指朝外 40°）後直接轉回 ready
    會掃到剛放好的 b1（`html_sp3_bottle_b1_placed↔rh_thumb_distal`，第 12/68 點）→ 退回 /arm_move 兩隻手一隻一隻：左手本來在 ready、被 bridge
    微調動一下；右手到了 ready 的位置但手指朝外 75°（錄好的 7°），看起來不像 ready。22:0x 放手指朝 −30° 那次沒撞（看放置朝向）。
    改（使用者選「先抬再轉＋只動那隻手」）：直接轉會撞就先原地往上抬（`ready_path.lift_first`，`LIFT_CM` 5／10／15，ChainIK 姿態不變，
    某軸要轉 > 45° 不用）再轉，兩隻手一起、一樣 MoveIt 檢查；都不行才 /arm_move，只移不在 ready 的手（`_away_from_ready`），
    到了再 `_path_go` 轉成錄好的 ready 姿勢。`_path_go` 回傳改成 (原因, 說明)，`_checked_path`／`_lifted` 拆出來。
    離線：那組姿勢直接轉插進加厚藥瓶 1.1 cm、先抬 5 cm 離 +4.0（test_ready_path 加 3 項）；ArmClient.ready 假 MoveIt 6 種情況（scratchpad ready_fix/flow.py）。
    ② 手腕往下鎖 40°（`grasp.tilt_deg` 40），網頁「手腕往下」欄位拿掉（/manip/tilt 還在，ros2 topic pub 可臨時改）。
    ③ 放下回正 `place_untilt_deg` 15 → 20（抓 40° → 放 20°）。
    ④ 測試區停的位置偏右前 = 抓取中心讓掌心往回退（右手手指 −50° 前 +1.1、右 +1.3）。使用者問要用 vision 參數調還是每罐給偏移 →
    偏移是手的形狀、不是每罐不同（b1～b4、瓶蓋差 0.8 內）；一直往同一方向偏是校正問題。使用者選「全部掌心對準」→ `grip_center_cm` [0, 0, 0]
    （任務、測試區一樣；要微調只改這組）。①～④ 實機都還沒測。
  - **2026-12-03 下午（實機 14:43 b1、14:47 b2，dry_run:=vision）**：
    ① b1 回 MAN-E-002：其實已經放好、手張開了，是「放下後抬起」被 bridge 拒（手腕 20°、手指 +0° 在模擬掌心高 105.4 轉不到；
    挑朝向時只檢查上方 → 放下 → 回上方，b1 高，放開後要抬到比上方高 3.4 cm）。改（使用者選）：task_manager `_place_yaws`
    把抬起那點一起檢查（route [1, 0, 2]，那次會挑 −30／−10／20／40），三點都不行照原本挑、放開後只抬回上方；抬起被拒
    （TILT_RETRY 那幾種）只記警告、照常回 ready，result.message 附「放下後抬起沒做到」；exec_failed／取消／急停照常失敗。
    ② b2 放下偏右前（使用者看到「右上」）= 夾住後藥瓶在抓取中心，放下 20° 時在掌心前 2.4、大拇指側 1.7（左手大拇指在右邊）。
    改（使用者選「只在放下時補償」）：新設定 `grasp.place_grip_center_cm` [4.5, 1.7, 4.2]（沒寫 = 跟 grip_center_cm 一樣），
    放下、放開後抬起、挑放置朝向、clear_top、untilt_dz 都用它（ArmClient 各函式 `place=True`）；抓取、測試區維持掌心對準。
    pose_mode 改成抓或放有抓取中心都算。實機還沒測；放下後請量瓶子中心離 tray 標記偏多少再調這組。
    ③ 抓起後的停頓（使用者問）：抬起到了 → 等實機停穩＋讀壓力確認夾住 ~2.5 秒 → 挑放置朝向 1.2～1.6 秒（同一個 tray 第二次有快取 0 秒；
    12-02 以來最久 6.1 秒）→ bridge 找姿勢、路 2～3 秒才開始動 → 手停著約 6～7 秒。log「抬起開始 → 5 放置」3.2～5.8 秒、最久 9.2。
    可以省的：放置朝向在抓取前（或手在動的時候）先算好，省 ~1.5 秒（還沒做）。
  - **2026-12-08（使用者要拍成果影片：手臂太慢；下垂壓到瓶子、停得偏前）**：先把本機拉成 .200 版本（別人 12-02～12-07 改的
    driver depth 1、扭力狀態、handpackage、網頁；本機舊檔備份 `~/backup_local_before_pull_20261208`）。
    ① 速度（使用者：bridge 跟馬達都要調）：卡的是 moveit_bridge 加速度 = MAX_ACC × 速度倍率（速度 30 → 0.3 rad/s²，30° 一趟 2.6 秒）。
    改 moveit_bridge：`ACCEL` 1.5 固定（_timed）、MoveIt 規劃 acceleration scaling 1.0、`MAX_SPEED_CMD` 80（/arm_speed_cmd 超過不理）；
    real_arm_bridge：`MAX_SPEED` 50 → 80，馬達 Profile Velocity = 速度 × `MOTOR_MARGIN` 1.5、最多 `MOTOR_MAX` 120（< Velocity Limit 128）。
    實機是照模擬軌跡跟（50 Hz 送角度），不會比模擬快；馬達上限給餘裕是為了跟得緊。任務管理／網頁速度上限 1～80；grasp.arm_speed 仍 30
    （沒問使用者，拍影片時網頁欄位自己調）。最後 10 cm 直線靠近（SLOW 0.3）、bridge 規劃 2～3 秒沒改。**實機還沒測**。
    ② 位置校正（使用者選）：`grasp.arm_offset_cm` 每隻手 [前, 右, 高] = 實機偏多少（量到的直接填），ArmClient `_offset` 扣掉
    （move、move_pose、tilt_yaws 都用；arm_z_offset_cm 照樣加；auto 兩隻手一樣才交給 bridge）。預設全 0，**等使用者量**
    （測試區「移到藥瓶上方」填 1）。證據：12-08 15:01 第一次抓 b1 閉合到底，重試時影像看到 b1 被推了 5.6 cm（前 37.5 → 31.9）；
    到位紀錄照馬達讀數只低 1～2、往後 0.5 → 偏前是模型固定偏差。注意：場景裡的瓶子位置不變、模擬的手偏移，旁邊瓶子的碰撞檢查會差同樣的量。
    另：12-08 14:59 影像給 b1 前 45～47 時挑朝向算了 23.4／9.0 秒才判定到不了（不可及時慢，還沒處理）。
    ③ 抓取高度改用實際手型（使用者：40° 下手手碰到藥瓶、把瓶子推走，b1 再高 2～3 cm 還夾得到；選「改用實際手型算」）：
    多抬 = max(原本手指伸直跟 0° 比, 張開手勢 open_pos 離瓶子 `grasp.tilt_clear_cm` 0.5 時掌心離瓶頂 − palm_gap)，只在手腕往下時
    （`tilt_grasp.grasp_extra_m`、adapters `_open_hand_pts`）。原因：伸直模型看不到大拇指（橫擺 20，40° 在掌心後下方 6.4 cm），
    b1 原本掌心離瓶頂 1.8 時大拇指、四指根部貼著瓶口邊緣（模型 −0.1～0.3 cm）。40° 掌心離瓶頂 b1 1.8 → 4.7（左手 4.5），b2～b4 不變
    （2.5／2.4／2.0，細瓶模型離 ~1 cm；實機若還會碰，先懷疑停的位置偏移 = arm_offset_cm）。b1 對 clear 很敏感（0.3 → 3.2、1.0 → 6.2）。
    放下高度跟著（_grasp_tilt 存的就是這個多抬）。實機還沒測。
    ④ 手指發給 MoveIt（使用者 16:1x：放完回 ready 沒考慮藥瓶、規劃沒算到靈巧手；選「照實際讀數發」）：16:01／16:02 log 其實有
    `b1_placed`、錄好的路線也因為它不走（`rh_thumb_distal`），退回 /arm_move 由 bridge 規劃。**真正的原因：MoveIt 從來沒收到手指角度**
    （URDF 22 個手指關節，ros2_control 沒有，沒人發 → 一直當伸直 0），open_pos 大拇指在掌心下方 MoveIt 看不到。
    所有 MoveIt 請求都是 is_diff（只帶手臂 7 軸）→ 手指吃 move_group 目前狀態。改：adapters `FingerStates`（task_manager 開）訂
    `/cb_<手>_hand_state`（.200 上 58 Hz，name = thumb_cmc_pitch…、0～255），照 tilt_grasp.finger_q 換成 URDF 手指關節（含被動）發
    `/joint_states`（有變才發、最多 10 Hz，沒變每秒一次）；`hand.publish_finger_states` 可關。moveit_bridge 發給網頁的
    `/ik_viewer/joint_state` 手指改用收到的值（網頁黃色手指會動）。其他訂 /joint_states 的（motionpackage、head_tf、網頁、real_arm_bridge、
    reach_test／demo_replay 錄路徑）都能吃只有手指的訊息（跳過或累積）；ArmClient 錄 ready 路線時不記只有手指的那筆。
    move_group log 沒有「狀態不完整」的警告（waitForCurrentState 看的是最新一筆的時間），所以多發手指不會讓它多等。
    影響：手勢 open_pos 時 MoveIt 的大拇指變低 → 錄好的 ready 路線、bridge 直接轉、最後直線靠近被判會撞的可能變多（本來就是真的會撞）。
    ⑤ 速度（使用者：不是要網頁能填超過 50，是問實機跟隨是不是拖慢）：說明現在本來就是「先算好、模擬跟實機同時動」，實機只落後
    0.1～0.3 秒；模擬播多快是軌跡的速度／加速度，不經模擬直接送馬達也一樣。16:00:49 那次 52.6 秒：真的在動 ~22、停著計算 ~17
    （挑朝向 3.9＋2.7、bridge 規劃 2＋4＋1、ready 路線檢查 2）、等停穩 0.8 × 8、手 ~4。使用者選三項：
    - real_arm_bridge `STILL` 0.3 → 0.15、`SETTLE_TIME` 0.5 → 0.2（停穩 0.8 → ~0.35 秒），`/arm_real_status` 跟隨中改 10 Hz（`STATUS_FOLLOW`；
      停穩可能比 bridge 回報「到了」早，任務管理只認回報之後的狀態，原本每秒一次會多等最多 1 秒）。
    - task_manager `_prefetch_place`：挑完抓取朝向、移到預抓位置之前，另一條執行緒先算放置朝向（`_place_points` 從放置段拆出來），
      放置時 `_join_prefetch` 後直接用快取；ArmClient `_calc_lock`（RLock）包住 tilt_yaws／clear_top_cm／tilt_extra_cm 的計算（重試時不同時用同一個 IK）。
      本機假流程（真 ArmClient 計算＋假移動，scratchpad flow/flow.py）：放置時「算了 0.0 秒」、挑的一樣；重試也過。回 ready 的路線檢查要放開後的關節角，沒辦法先算。
    - moveit_bridge `SLOW` 0.3 → 0.6（最後直線靠近、往後退開）。
    16:26 .200 上有人跑 `timeout 280 python3 -m pytest -q test`（sp3_task_manager），同一段計算從 0.12（本機）變 5.3 秒、load 26 →
    **實機在跑時別在 .200 跑單元測試**（我同步後跑的改成 nice）。實機都還沒測。
  - 程式：`tilt_grasp.py`（tilted_R、extra_height_m、feasible_yaws、order_yaws、load_kinematics）；adapters ArmClient `tilt`、
    `tilt_extra_cm`、`tilt_yaws`、`move_pose`（/arm_ik_mode full → /arm_ik_arm 這隻手 → 0.3 秒後 /arm_ik_target，做完 /arm_ik_arm auto）、
    `move_tilted`；grasp_plan `raised`；task_manager `/manip/tilt`（0～60，**任務執行中不改**：預抓和抓取姿態要一樣）、status `tilt`、
    _pick 傾斜時不交給 bridge 選手（姿態跟手有關）、預抓／抓取／抬起同一個姿態、**夾取那一步桌子上方加厚改成 place_table_margin_cm**（抬起後改回）、
    放置用一樣的角度和多抬（`_grasp_tilt`），手指朝向照放置點重挑；測試區「移到座標（從上方）」「移到藥瓶上方」也套用（藥瓶上方填 1 = 抓取姿勢）。
    網頁控制列「手腕往下」欄位（執行中網頁先擋）。設定檔 `grasp.tilt_deg` 0（= 原本的抓法）、`tilt_extra_cm` 0。package.xml 加 geometry_msgs。
  - 測過：單元測試 168 項（新 test_tilt_grasp.py）；本機假的流程（記錄呼叫的 dry client 跑 _run／_run_test／_tilt_cb）；
    本機私有 domain + 假 moveit_bridge 測 ArmClient 送出順序、位置（含高度補償）、quaternion、collision 換朝向、exec_failed 不換。
    **.200 實機還沒測**。S3-05 狀態欄位多 `tilt`（文件要對）。.200 改前備份 `~/backup_20261201_tilt/`。

- **任務紀錄（2026-12-08，使用者要的：OKR A1-2 Q2-8；文件 `~/Desktop/國科會計畫範例/SP3_文件工具包/docs/okr-sp3-quarterly.md`）**：
  `task_log.py`（純 Python，test_task_log.py）。每個 /manip/pick_place 任務結束（成功／失敗／取消，goal 格式錯也記，task_id 用主控給的原始值）
  寫一筆到 `log.dir`（預設 `~/sp3_task_logs`）的 `tasks_YYYYMMDD.csv`（UTF-8 BOM 給 Excel，巢狀欄位是 JSON 字串）＋`.jsonl`。
  網頁測試區不記。欄位 `task_log.FIELDS`：result、error_code、message、bottle_class、arm_request／arm_used、place_target、retry_count、
  fail_stage（失敗時停在哪個階段）、stage_times（各階段第一次進入的秒數）、bottle_cm、grasp_target_cm、grasp_palm_sim_cm／real_cm
  （到抓取位置時 URDF FK，實機的看不到下垂）、grip_reason、hold_mass／base／total、tilt、place_tilt、speed、dry_run。
  HandClient 多 `last_grip_reason`、`last_hold`。寫不了只記警告。本機全模擬節點（假 action）5 種情況驗過：成功、抓空、抬起沒夾住、
  找不到、task_id 格式錯。12-08 第 1 組測試 14 筆全對（`~/nstc/TEST_Q2.md`）。
  **網頁自動 task_id 改當天流水號**（12-08 使用者同意）：原本 T-年月日-時分，同一分鐘兩個任務會重複。格式 NNNN 只能 4 位不能加秒，
  所以改成流水號（localStorage `sp3_task_seq_YYYYMMDD`，也看 /manip/status 看到的 task_id 取最大 +1）。client_gui 是總計畫 demo，
  預設值固定 T-20261113-0001 沒改，連送要自己改。
  **已知問題（還沒修）**：實機 `hold_base`（夾持壓力零點）會拿到舊值 —— linkerhand SDK 60 Hz 重發 CAN 收到的最後一筆，
  感測器沒回時一直重發舊的，handpackage 用收到時間判斷新鮮度分不出來；`[-72]*5` = 從沒收到（12×6 個 −1）。
  **12-08 已加防呆**（handpackage `_bad_base`、`hand_config.GRIP_BASE_MAX = 500`）：wait_touch 時讀數有負值或某指 > 500 就繼續等，
  等到 GRIP_WAIT_TOUCH_TIMEOUT（2 s）還不合理就結束這隻手，原因「壓力零點不合理，不夾：…」→ 任務端 MAN-E-004（會重試）。smoke_grip 情境 19。
  根本原因（SDK／CAN 壓感有時不更新）還沒查。
  **夾持自動記錄** `src/handpackage/test/record_grip.py`（12-08，使用者「我只負責夾」）：聽 /hand/status，每次夾完記一列 → `~/sp3_task_logs/grip_YYYYMMDD.csv`；
  開著時送 touch on 常駐壓感（看夾完 5 秒的壓力、輕拉會不會掉），結束送 off。藥瓶排程 b1,b2,b4 × 3；打 x 作廢、b2 跳瓶、q 結束。跑任務管理時別開（holding() 會把 touch 關掉）。
  b3 不用（使用者 12-08）。
  **到門檻後往回鬆**（12-08，使用者選的做法 A）：b2 軟、兩手都夾太緊（步長 3 也一樣；停下時拇指 6000 多 = 收太快＋壓感延遲多走幾格）。
  handpackage grip 參數 `relax`（0～`GRIP_RELAX_MAX` 60，預設 0）：壓力到門檻結束時，凍結的軸往 origin 退 relax 格，原因加「，往回鬆 N」；
  動作序列的夾持不鬆。網頁 HandControl「到門檻後鬆」欄位；任務管理 `hand.grip_relax: {b2: 0}`（依藥瓶，值等網頁試出來再填）；
  record_grip.py 多 relax 欄。smoke_grip 情境 20。12-08 左手 b2 三筆標籤可能錯開（記錄裡有一筆 bb1 打錯字），要重測。
  12-08 第 4 組做完（19 次全夾住）。b2 夾太緊：步長 3、relax 5/10/15、扭力 150/50 都沒解決，**使用者決定先不處理**（grip_relax 留 0）；
  可能的後續：b2 改位置控制（收到剛碰到的位置就停）。第 5 組開始（b3 不用，Q2-5 變 3 瓶 × 2）。
  5-1 做完（b1/b2/b4 成功，放下偏外 3～4.5、偏近 2.5～3；取消、急停 OK；抓空 MAN-E-004）。
  5-2 做完：(±10,22)、40°，水平合計平均 1.9，前一致 +1.5；高度量到 18～22 vs 模型 10～13.9（約 +8，量測點待確認）。
  5-3 做完（21:14～21:26）：6 種組合都成功；16 任務成功 6、MAN-E-003 × 7（5 次是抓空後重試時 5 秒看不到藥瓶）、MAN-E-002 × 1（(−40.5,31) 誤認）。
  **改：最後一次抓取失敗也張開手**（_run 的重試迴圈，原本重試用完直接 raise，手握著停在桌上）。
  **`retries.grasp` 1 → 2**（OKR A1-3 重試上限 ≤2；只有 MAN-E-004 抓取失敗才重試，找不到／到不了不重試）。
  S3-03／S3-05 要對：重試次數 2、紀錄欄位與檔案位置。
- **Q2 測試（2026-12-08 起）**：步驟 `~/nstc/TEST_Q2.md`（5 組），結果整理 `~/nstc/TEST_Q2_RESULTS.md`（給文件那邊；測了就更新）。
  第 3 組測試點改用桌上 12 個標記＋左手鏡像，也加成放置點 `R右_前`／`L右_前`（24 個，`place_targets`）。影像原始資料 `~/Desktop/bottle_position_error.xlsx`（只在本機）。
  12-08 第 3 組量完 → `grasp.arm_offset_cm` 右 [−1.6, 0.5, −1.1]、左 [−0.7, −1.6, −0.1]（固定偏移；右手偏差隨前變大，補不到的部分見 TEST_Q2_RESULTS.md Q2-2）。
  使用者：b3 目前移除先不用（影像只測 b1、b2、b4；Q2-5 變 3 瓶 × 2）。

## 馬達 driver `/joint_commands` 訂閱 depth 10 → 1（2026-12-07，使用者同意）

- 原因：arm7 RL 實機測試劇烈抖動。階躍響應（每軸 ±60 刻度）量到「指令 → 馬達開始動」**~270 ms**，七軸都一樣；馬達本身上升 60–90 ms、幾乎不過衝。
  driver 迴圈實際只有 ~37 Hz（timer 20 ms，但一輪讀＋發＋寫 ~27 ms），指令 50 Hz 進來 → 訂閱佇列塞滿 10 則 → 每輪拿到 10 則之前的目標。
  同一測試改用 20 Hz 發 → ~115 ms（證實）。`_command_cb` 只更新最新 goal，depth 1 不影響 MoveIt / real_arm_bridge。
- 改法：`driver_node.py` 一行（depth 10 → 1）。.200 是 symlink install，**不用 colcon build，重開 nstc.launch.py 就生效**。
  改前 .200 與本機 md5 相同（c45e9ef3…，git 乾淨、無他人備份）；備份 .200 `~/backup_20261207_driver_depth/`、本機同名資料夾。
- 還沒處理：depth 1 之後仍有 ~115 ms（預期 ~55 ms）。可能是 timer 20 ms 永遠逾期、讀→發→寫順序、return delay 500 µs（EEPROM，改要使用者決定）。
  量測工具在 `~/isaac_projects/arm7/deploy/step_test.py`（只發 /joint_commands，實機跟隨要關），分析紀錄在 `~/arm_isaac_ws/WORKLOG.md`。

## 開實機跟隨不再往下掉：同步改用「馬達正在撐的指令」（2026-12-09，使用者同意）

- 原因：`real_arm_bridge._enable_cb` 開跟隨時把模擬對齊到**量到的角度**，之後送的指令 = 量到的；但量到的已被重力壓低
  （只有 P 控制的穩態誤差，肩膀約 20～60 刻度）→ 新指令比馬達原本撐的目標低 → **每開一次跟隨手就往下掉一次**（ready、stand、arm7 RL 測試每點前後都會開關）。
- 改法（只改 `armpackage/scripts/real_arm_bridge.py`）：多訂 `/joint_commands`，記每顆馬達最後收到的指令（自己或 rl_reach_node 發的）；
  開跟隨時每隻手 7 顆的「指令 − 量到」都在 `HELD_TOL = 100` 刻度內 → 對齊到那組指令；有一顆超過（driver 重開過）或沒收過指令 → 照舊用量到的。
  「對齊中」那句訊息會寫這次用哪一種、差多少。100 是暫定值，**要實測再調**（使用者）。
- 改前本機與 .200 md5 相同（dff58741…，12-08 16:31）；備份本機 `~/nstc_backup_20261209_bridge/`。只過語法檢查；**12-09 16:13 實機測過**（arm7 REAL_TEST_11）：三次開跟隨都用指令對齊（差 23～42 刻度），開跟隨前後每軸 0～1 刻度、掌心 ≤ 0.5 mm（舊做法 ID 8 會降 41 刻度）。HELD_TOL 100 夠用。
- 拿掉 MoveIt 之後（arm7 RL 常駐）就用不到這個；rl_reach_node 每個新目標也從量到的角度起算，同樣會掉一點，使用者目前沒感覺到、先不改。

## 換新 URDF：頭（三軸脖子＋ZED）＋兩腕 RealSense D435（2026-12-09，使用者同意 A＋B 都做）

- 來源：URDF 負責人給的 `seven_axis_arm_head_urdf_dual_realsense.zip`（桌機 ~/Desktop）。跟原本的比**只有新增**：手臂、手、支架的連桿、關節、網格完全一樣。
  新增連桿 neck_base_link、neck_yaw_Link、neck_pitch_Link、head_Link、ZED 三個座標，兩腕的 realsense_mount_link／realsense_d435_link
  （左手加 left_ 前綴）。新增關節 neckYawJoint／neckPitchJoint／headRollJoint（28／29／30 號，XM430）。D435 是使用者說**已經裝上**的，只當外形和質量（約 85 g）、不當感測器。
- 改法：**檔名、套件名不變**（`seven_axis_arm_urdf/urdf/seven_axis_arm_urdf.urdf`，所有讀它的程式不用改路徑）：
  `package://seven_axis_arm_head_urdf` → `seven_axis_arm_urdf`、robot name 改回 `seven_axis_arm_urdf`（要跟 SRDF 一樣），
  URDF 裡的 ZED 座標改名 `urdf_zed_camera_center`／`urdf_zed_left_camera_frame`／`urdf_zed_right_camera_frame`：
  相機 TF 照舊由 head_tf `neck_tf_publisher` 發（校正過、1 cm 內），同名會讓 zed_* 有兩個 parent。11 個新 STL 放進 meshes/（要 colcon build 才會進 install）。
- SRDF 加 10 組 disable_collisions（681 → 691）：相鄰 8 組＋預設姿勢就碰到 2 組（D435 固定座和手掌重疊約 1 mm，兩個都鎖在第 7 軸）。
  **沒加「永遠不會碰」的配對**，頭和手臂、D435 和其他東西照常檢查。`collisions_updater` 在桌機連兩個方塊都跑不完（卡住），
  改用 FCL 照碰撞網格自己算（scratchpad coll.py）。站姿、ready（頭在基準刻度）時新連桿沒有其他碰撞；D435 在 ready 時比手掌最低處高 4.6 cm。
- 脖子角度：`neck_tf_publisher` 順便把 neckYawJoint／neckPitchJoint／headRollJoint（rad，`neck_model.joint_angles`，同 TF 用的換算）
  發到 `/joint_states`（最多 `joint_states_hz` 10 Hz，0 = 不發；三顆都有刻度就發，超出允許範圍也照發）。
  它只在 bottle_localization（camera_tf:=head）開著時跑；**沒開時 MoveIt、robot_state_publisher 當脖子 0**（頭正、朝前，基準是低頭 29.9°），
  RViz 頭的 TF 會缺。只有脖子的那筆：head_tf 自己（沒有 28/29/30 跳過）、網頁 Interface.js（沒有數字 ID 跳過）、real_arm_bridge、moveit_bridge 都不受影響；
  任務管理錄 ready 路線原本「只有手指的不記」改成「要有手臂關節才記」（adapters `_arm_joint_set`）。
- 網頁 RobotViewer：build_viewer.py 一個連桿可以有多個 `<visual>`（頭有 printed／servo／camera，原本只畫第一個）→ 放 `extra`；
  樣板畫 extra、自碰撞提示（包圍盒）把「D435＋同一隻手的手腕、手掌、手指」和「脖子到頭各段」當相鄰（不然一直誤報）。headless 載入沒有錯誤。
  **頭跟著轉（12-09 使用者：頭動了網頁沒跟著）**：頭部 28/29/30 走 Head_Topic、不在 /joint_commands，藍色的頭原本永遠朝前。
  樣板訂 `/head_tf/status`（neck_tf_publisher 5 Hz，有刻度，超出允許範圍也有），照 `NECK_MOTORS`（build_viewer 從 head_tf/config/neck_head.yaml
  讀 id／sign／zero_tick，`--neck` 可改）換角度，交給動畫迴圈約 0.2 秒轉過去；橘色幽靈有的話也轉。**沒開 vision.launch 時頭停在 0°**。
  坑：動畫迴圈對沒初始化（animCurrent 沒有）的關節直接當成已到，所以第一次收到要先設 0。本機私有 rosbridge＋headless 假狀態測過（基準 → pitch 0.52、821 → 1.88）。
- head_tf 測試的 URDF 改讀 armpackage 這份、`urdf_zed_camera_center`（原本讀 ~/nstc_ws/seven_axis_arm_head_urdf，桌機沒有就跳過 → 現在會真的比）。
  `test_real_config_is_consistent` 本來就失敗（12-05 camera_extrinsics.yaml y 改成 0.0194，反推相機位置跟設計值差 1.9 cm > 1 cm），跟這次無關，沒動。
- 驗過（本機）：check_urdf、SRDF 連桿名都在 URDF、MoveIt demo.launch 載入（You can start planning now）、sp3 單元測試 233、
  head_tf 測試（除了上面那項）、neck_tf_publisher 私有 domain 餵假刻度（基準刻度 → 低頭 29.88°、roll 2.11°）。
- 備份：本機 `~/nstc_backup_20261209_urdf/`（改前 10 檔＋從 .200 拉的 adapters.py、build_viewer.py、RobotViewer.template.html）；.200 `~/backup_20261209_urdf/`（改的 9 檔）。
  12-09 晚推 .200（推前 md5 跟改前一樣，20 檔推完 md5 一致）；要 colcon build 三個套件、重產網頁、重開 nstc.launch.py。
  **12-09 19:51～20:01 實機測過**：build OK、網頁 52 連桿、move_group 載入沒錯誤；/joint_states 有脖子三軸（基準刻度時 pitch 0.523）、
  ZED TF 接得上；Ready 照錄好的路線兩隻手一起走（/execute_trajectory 6.3 秒 SUCCEEDED，沒退回規劃）、測試區左手移到點、Stand 都到位。
  第一次檢查時頭部 29 號在 821（低頭 108°、像沒扭力垂下）→ 超出允許範圍、相機 TF 停發，轉回基準刻度就好（不是程式問題）。
- **12-10 實機跟隨開不了**：「設定檢查沒過：RobotViewer.html 跟目前的樣板或 URDF 不一樣（改了沒重建）」——網頁其實是新的，
  是 `self_check._web_built_from` 比對樣板時只認 URDF_LINKS／URDF_JOINTS／MESH_DATA，沒認 12-09 build_viewer 新加的 `__NECK_MOTORS__`。
  補上（一行），.200 上 `self_check.py config` 六項全過。real_arm_bridge 只在啟動時檢查，要重開它。build_viewer 再加佔位符時 self_check 要一起改。
- 還沒處理：sp3 `arm_shape.points()` 只收 `R`／`rh_`、`L`／`lh_` 開頭的連桿，D435（realsense_*、left_realsense_*）不在任務管理自己的離桌／避障檢查裡
  （MoveIt 有）；D435 在手腕上方，掌心朝下時不是最低點，所以先不改。

## 兩腕 RealSense D435i 加進 launch（2026-12-11，使用者要的）

- 背景：之後 MoveIt 會全換成 RL（arm7，在做）、再之後做 VLA，所以手腕已裝 D435i。12-11 使用者用官方 rs_launch 開兩個 launch，
  同時開系統約 20 Hz（`ros2 topic hz` 量影像，會偏低，要改量 camera_info）。
- 新套件 `src/drivers/wrist_cameras`（ament_python）：`launch/wrist_cameras.launch.py`、`config/wrist_cameras.yaml`、`depth_view` 節點、README。
  不 include rs_launch.py（參數全靠 LaunchConfiguration，兩顆會互相蓋），直接開 `realsense2_camera_node`、參數名照它。
  序號寫 `_序號`（launch 會把純數字字串轉成整數、開頭 0 掉）；第二顆晚 `start_gap_s` 3 秒開（同一個 USB hub）。
  `nstc.launch.py` 加 `wrist_cams:=both|right|left|none`（預設 both）。
- 使用者決定（12-11）：右手 = camera1 = `048122070417`（`right_wrist_cam`）、左手 `844212070196`（`left_wrist_cam`）；
  先不做 VLA，可能拿來辨識 → **畫質最高、深度開**（彩色 1920×1080×30、深度 1280×720×30，對齊關、`align:=true` 可開）；
  位置校正之後再處理（`<name>_link` 還沒接到 URDF 的 `realsense_d435_link`；URDF 那個座標是 CAD 匯出的歪角度，不能直接當相機座標）；
  網頁要看；RL 的事先不管。
- IMU 使用者希望加（如果不吃資源）：IMU 本身很輕，但 AGX kernel 沒開 `CONFIG_HID_SENSOR_HUB`（12-11 再查還是沒有），apt 版讀不到，
  要自己編 librealsense（FORCE_RSUSB_BACKEND，換掉兩顆相機的整個後端）→ 先關，要做另外決定。
- 網頁：web_video_server 轉不了 16UC1；realsense 的 colorizer 會把深度主題整個換成彩色（深度值沒了）→ `depth_view` 另外發
  `/<name>/depth/colorized`（JET、寬 640、10 Hz、0.1～2 m），**只有有人訂時才訂深度**。網頁看用 web_video_server 網址（README），還沒做進網頁。
- 12-11 實機紀錄：預設參數（彩色 1280×720、深度 848×480）開了約 2 小時；15:03 兩顆同時斷線、14 秒後自己接回，cam2 之後 `Right MIPI error` ×2
  （15:02 核心紀錄相機在 `usb 2-3.2`，之後在 `2-1.x`，應是換插孔）。ffmpeg image_transport 外掛的 libx264 錯誤是有人訂 ffmpeg 主題才出現。
- 本機驗過：launch 邏輯（both／單顆／none／align、序號是字串、第二顆 TimerAction 3 秒、錯的 cams 報錯）、上色函式。**.200 還沒 build、沒實測**。
- **12-11 19:2x 第一次實測**（build OK）：19:21:07～19:22:40 單開相機兩顆都起來；19:22:32 開 nstc.launch 時單開的那個還沒關 →
  兩邊搶同一顆（右手 `Device or resource busy`、左手 16 秒斷 3 次），不是硬體問題；19:23:14～19:25:59 nstc.launch 單獨：兩顆一次就起來、沒斷線、
  depth_view 有人看時有開關。**頻率不穩**：`ros2 topic hz` camera_info 每秒 3～30 張跳動（右彩色、左深度平均約 12～13），
  那次 hz 從單開一路量到 nstc.launch，分不出各階段；load 16～18（12 核）。→ 寫了 `test/cam_rate_check.py`（每秒計數、時間戳掉幀、
  realsense CPU%、對照 driver／手），launch 加 `color_profile:=`／`depth_profile:=` 臨時換解析度，請使用者分階段重量。
- **12-11 19:5x 分階段重量**（第一次重量時終端機沒 source ~/nstc/install，.bashrc 只 source ros2_adult → 全部 package not found；
  nstc.launch 改成 wrist_cams:=none 時不找 wrist_cameras）：彩色 1080p 只開相機 → 彩色 ~26、**深度 3 張／秒**（掉 76～78%），CPU 每顆 ~26%；
  1080p＋整套系統更糟（7～18）；**彩色 720p＋整套系統（load 15）四路都 30、掉幀 ≤1%**，手 57 Hz 沒被拖慢（driver 0/30 顆馬達沒上電，沒比到）。
  CPU 低卻掉幀 → 應是同一個 USB hub 頻寬（1080p YUYV 124 MB/s＋深度 55 MB/s，兩顆 ~360 MB/s）。**設定預設改彩色 1280×720**。
  沒測：1080p 只開一顆（分辨頻寬或單顆限制）、兩顆分接不同 USB 埠、手臂動時斷線（馬達上電後再測，使用者）、網頁看。
- **12-11 20:0x 對齊**（720p＋整套系統、align:=true）：六路（含 aligned_depth_to_color）都 29.9、掉幀 ≤1%，每顆 CPU 9% → **57%**，load 14.3、手 57 Hz。
  nstc.launch 加 `wrist_align:=true|false`（空 = 照 yaml）。量測工具 `--align` 多量對齊那路。**使用者 12-11：預設打開對齊**（yaml align_depth.enable: true）。
- 要測：兩顆認對左右手；camera_info 頻率（相機單開／加 nstc.launch／再加 vision.launch）；開跟不開比 load、driver /joint_states、
  實機跟隨、手 60 Hz、YOLO fps；手臂全範圍動時斷線、MIPI error 次數；1080p 撐不住就降 1280×720；網頁彩色、深度看得到。

## 還沒做的

1. task_manager.yaml 調完（見上一節）。`dry_run.fail` 已改回 `''`（2026-11-19）。
2. sp3_task_manager、ros2_task_plan_demo、COMMANDS.md、CLAUDE.md 尚未 commit（2026-11-17 15:08 本機已同步到 .11，由使用者 commit）。
3. 實機跑一次完整取放（流程見 COMMANDS.md「子三任務管理／接實機」）。
4. 使用者的「修改主計畫主控模擬」任務還沒開始（先問清楚要改什麼）。
5. `src/head_tf` 第 4 階段：動態 TF（`neck_tf_publisher`）接到 bottle_localization，程式完成、桌機測過（2026-11-20），
   **等 .11 上實測**（步驟見 head_tf README「動態 TF」一節，要重新 build head_tf、bottle_localization）。
   同一批也加了 `vision.launch.py`、網頁 Vision、nstc.launch.py 關掉 ZED 的 TF。README 建置段已不用 source ros2_adult。
6. ~~取放結果沒有存檔~~ → 2026-12-08 做了任務紀錄（見上面「任務紀錄」）。欄位要等總計畫的格式出來再對（OKR Q2-12）。
   使用者 2026-11-17 列為之後再做的：重試前先退開再辨識、放下後確認藥瓶放好、失敗或取消後的收尾。
9. **重試時看不到藥瓶要先回 ready 再看（2026-12-08 使用者決定，已改，實機待測）**：5-3 抓空重試 5 次只成功 1 次，其餘是重新辨識 5 秒看不到
   （`_run` 重試迴圈：`_back_off` 只張開手、手臂留在原地 → `_pick` 一開始 `vision.locate` 逾時 → MAN-E-003）。
   要的行為：重試先原地看；看不到 → 先往正上方抬離藥瓶、回 ready（`arm.ready`）→ 再看一次；還看不到才 MAN-E-003。
   寫在 TEST_Q2_RESULTS.md「已知問題」。改完要實機再測抓空重試（拿走或放偏藥瓶）。
   **已改**：`task_manager._locate`（retry > 0 且 MAN-E-003 → `_clear_view` → 再 locate 一次）、`_clear_view`（移到 `_last_lift`
   = 抓取那次的抬起點，手腕往下時用 move_tilted 同一手指朝向；抬不起來只警告、照樣 `arm.ready`）。`_last_lift` 在移到抓取位置後記。
   模擬（全 dry_run＋替換 locate/grip）驗過：原地看得到不回 ready、看不到 → 抬離 → ready → 看到、都看不到 MAN-E-003、第一次看不到不回 ready。
7. bottle_localization、med_detect 不是使用者負責的，沒驗證過；URDF 原點對齊是 URDF 負責人的事，不管。
8. **桌緣位置對不上（2026-11-26 發現，還沒決定）**：影像那邊 11/25 實量 base_link 到桌緣 13.4 cm（右肩垂線到桌緣 14.8 − 肩在
   base_link 後 1.375，寫在 web/js/vision_core.js、camera_extrinsics.yaml 的註解），task_manager.yaml `table.edge_from_base_link_cm`
   還是 12.0（11/18 看網頁三軸定的）。差 1.4：假藥瓶、ready pose、workspace 表都是桌面座標，實機手會比尺量的位置近 1.4。
   改成 13.4 的話：ready 點往前 1.4 → 錄的路線失效要重錄；workspace 表要各減 1.4 才代表同一個實際位置；tray（量測座標）不動。
   在決定之前，真瓶子手測時擺在尺量前 10.6（= 設定的前 12）。
