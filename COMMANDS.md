# 啟動指令

只列開啟各個節點和常用工具的指令，參數和原理看各套件的 README。沒特別註明的都在機器人上執行，每個指令開一個終端機。

## 每個新終端機先執行

nstc 已經不靠 ros2_adult，不用再 source 它。`~/.bashrc` 裡如果有自動 source ros2_adult，也不影響（nstc 最後 source，同名套件以 nstc 為準）。

```bash
source /opt/ros/humble/setup.bash
source ~/nstc/install/setup.bash
```

## 系統啟動（nstc.launch.py）

ZED、兩腕 D435i、手臂馬達 driver、motionpackage、雙手、影像處理 4 個節點、rosbridge 9090、web_video_server 8080、手臂 MoveIt + 橋接。
同一時間只能有一個程式開相機和 U2D2，不要再同時開 ros2_adult 的 `camera.launch.py`。

```bash
ros2 launch ~/nstc/launch/nstc.launch.py                 # 全部
ros2 launch ~/nstc/launch/nstc.launch.py hands:=left     # 只接左手（right 同理）
ros2 launch ~/nstc/launch/nstc.launch.py hands:=none     # 不開手
ros2 launch ~/nstc/launch/nstc.launch.py arm:=false      # 不開手臂 MoveIt / 橋接
ros2 launch ~/nstc/launch/nstc.launch.py wrist_cams:=none  # 不開兩腕 D435i（right／left 只開一顆）
ros2 launch ~/nstc/launch/nstc.launch.py wrist_align:=false # D435i 不對齊（預設對齊：/right_wrist_cam/aligned_depth_to_color/image_raw，每顆 CPU ~57%）
```

兩腕 D435i（2026-12-11 加，`src/drivers/wrist_cameras`，細節看它的 README）：右手 `/right_wrist_cam/…`、左手 `/left_wrist_cam/…`。
第一次要先 build：`cd ~/nstc && colcon build --symlink-install --packages-select wrist_cameras 2>&1 | tee ~/build_wrist_cameras.log && source install/setup.bash`
網頁看：`http://<機器 IP>:8080/stream?topic=/right_wrist_cam/color/image_raw&width=960&height=540`、深度看 `/right_wrist_cam/depth/colorized`。

網頁：在桌機用 sftp 掛載 `~/nstc/web/` 直接開 html（IP 自動判斷）。
Motion、ImageProcess、HandControl、HandMotion、HandTouch、RobotViewer。

扭力開關的狀態以 motionpackage 的紀錄為準，各頁面會即時同步（ImageProcess 的頭部扭力按鈕也是）。
這份紀錄是「送過的指令」不是讀馬達：**只重開 motionpackage 時紀錄會歸零**（全部當成關），網頁就可能跟實際不符；
這時在 Motion 頁按一次全身扭力開／關，讓紀錄跟實際一致。

## 藥罐定位（照順序開）

一次開（YOLO + 3D 定位 + 動態 TF）：先開 nstc.launch.py，再

```bash
ros2 launch bottle_localization vision.launch.py
ros2 launch bottle_localization vision.launch.py camera_tf:=static   # 頭部馬達沒開時（固定外參）
ros2 launch bottle_localization vision.launch.py log_level:=debug    # 印出 YOLO 有框卻沒座標的原因
ros2 launch bottle_localization vision.launch.py yolo:=false         # YOLO 另外開
```

監控網頁：導覽列 **Vision**（`web/VisionInterface.html`）。YOLO 畫面、各環節狀態燈、藥罐座標（base_link 與桌面座標並列）、
俯視圖、頭部刻度條、錄製 N 秒座標算平均和標準差並下載 CSV（跟捲尺量的比對用）。只看，不送任何指令。

分開開（照順序）：

```bash
# 1. 系統（ZED 相機、馬達、手等），見上一節
ros2 launch ~/nstc/launch/nstc.launch.py

# 2. YOLO 藥罐偵測（b1～b4），發布 /med_detect/bottles
ros2 run med_detect bottle_detect_v2

# 3. 藥罐 3D 定位，發布 /bottle_detections_3d
#    相機外參預設照頭部馬達刻度即時算（head_tf 動態 TF），頭轉了也準；要 nstc.launch.py 的 driver 在發 /joint_states
ros2 launch bottle_localization bottle_localization.launch.py

# 頭部馬達沒開時：用固定外參（頭轉了就不準）
ros2 launch bottle_localization bottle_localization.launch.py camera_tf:=static
```

## 查看與調整（上面三個在跑的時候）

```bash
# 即時查看輸出的座標
ros2 run bottle_localization bottle_viewer

# 執行中調整桌高與外參（外參是頭在基準刻度時的值：先把頭轉回 28 = 2047、29 = 1708、30 = 2024 再調）
ros2 run bottle_localization bottle_tuner

# 動態 TF 的狀態：valid（有沒有在發 TF）、reasons（為什麼不能用）、ticks、moving（頭在動）
ros2 topic echo /head_tf/status

# YOLO 有框到、卻沒有輸出座標時，印出被跳過的原因（取代上面第 3 步）
ros2 launch bottle_localization bottle_localization.launch.py log_level:=debug
```

看 YOLO 畫面：網頁 Vision，或在桌機的瀏覽器開 `http://172.17.121.11:8080/stream?topic=/med_detect/image`

## 在桌機用 RViz 看

```bash
# 機器人上：把 TF 和標記轉發到桌機
ros2 run bottle_localization rviz_relay

# 桌機上（ROS_DOMAIN_ID 不要設）
source /opt/ros/humble/setup.bash
rviz2 -d ~/nstc_ws/nstc/src/bottle_localization/rviz/bottle_localization.rviz
```

## 手臂（armpackage）

程式已搬進 `src/armpackage`（套件名稱 `armpackage`），說明還在 `~/arm_ws/README.md`。`~/arm_ws/install/setup.bash` 不要跟 nstc 一起 source，兩邊都有 `seven_axis_arm_urdf`、`seven_axis_arm_moveit_config`。

```bash
# 模擬：MoveIt + rosbridge + 網頁橋接。從 SSH 開的要加 rviz:=false
ros2 launch armpackage sim.launch.py

# 接實機：nstc.launch.py 已經包含手臂（等於下一行），不用另外開；arm:=false 不開手臂
ros2 launch ~/nstc/launch/nstc.launch.py
# 主系統用 ros2_adult 的 camera.launch.py 時：先開它（driver_node、motionpackage、rosbridge 9090），再開這個
ros2 launch armpackage sim.launch.py rviz:=false rosbridge:=false real:=true

# 開關實機跟隨（也可以在網頁「IK 目標」面板按「實機跟隨」）
ros2 topic pub --once -w 1 /arm_real_enable std_msgs/msg/Bool "{data: true}"
```

網頁：在桌機的瀏覽器用 sftp 掛載打開 `~/nstc/web/RobotViewer.html`。實機每次停穩會記一行到 `~/.ros/arm_settle_log.csv`。

開跟隨時（2026-12-09 起）real_arm_bridge 會先用「馬達正在撐的指令」對齊，不再往下掉；log「對齊中」那行會寫用了指令還是量到的角度、差幾刻度。

```bash
# 開機自我檢查（只讀）：要在 nstc.launch.py 開之前跑，driver_node 開著會佔住 U2D2
ros2 run armpackage self_check.py
ros2 run armpackage self_check.py config        # 只檢查設定檔，不碰馬達，隨時可以跑

# 順應控制（實驗中）：current_log 要 driver_node 開著；compliance 要 driver_node 關著、馬達扭力關著
ros2 run armpackage current_log.py
ros2 run armpackage compliance.py status
ros2 run armpackage compliance.py apply
ros2 run armpackage compliance.py restore

# 馬達反應延遲（階躍響應）：driver_node 開著、實機跟隨關著，另開 topic_logger 錄 /joint_states /joint_commands（arm7 RL 的工具，2026-12-07）
python3 ~/arm7_rl/step_test.py             # 右手 7 軸各 ±60 刻度，約 40 s；--hz 20 用 20 Hz 發

# 馬達方向校正：driver_node 開著、實機跟隨關著
ros2 run armpackage jog_motor.py check right    # 左手：check left

# 改了 URDF、STL 或網頁樣板（~/nstc/web/RobotViewer.template.html）之後，重新產生網頁
ros2 run armpackage build_viewer.py

# 2026-12-09 換新 URDF（頭＋兩腕 D435）：新 STL 要 build 才會進 install，之後重新產生網頁、重開 nstc.launch.py
cd ~/nstc && colcon build --symlink-install --packages-select seven_axis_arm_urdf seven_axis_arm_moveit_config head_tf 2>&1 | tee ~/build_urdf_20261209.log && source install/setup.bash
ros2 run armpackage build_viewer.py 2>&1 | tee ~/build_viewer_20261209.log
```

## 子三任務管理（sp3_task_manager）

接主控的取放任務 `/manip/pick_place`（型別 `interfaces/action/ExecuteTaskPlan`），說明在 `src/sp3_task_manager/README.md`。
主控模擬器在 `src/drivers/ros2_task_plan_demo`。

### 不接硬體測流程（dry_run）

```bash
# 終端機 1：任務管理，各模組模擬成功
ros2 launch sp3_task_manager task_manager.launch.py dry_run:=true

# 終端機 2：主控模擬器（要有螢幕），按「送出請求」
ros2 run task_plan_demo client_gui
```

想看失敗時的回覆：改 `src/sp3_task_manager/config/task_manager.yaml` 的 `dry_run.fail`
（`detect` 找不到藥瓶、`arm` 手臂到不了、`grip` 沒夾到、`hold` 抬起後沒夾住；`''` 全部成功），重開終端機 1。

只模擬其中幾段、其他接實機：寫在 `task_manager.yaml` 的 `dry_run.modules`（例如 `[vision]`，`[]` = 全部接實機），
或 launch 時用 `dry_run:=` 臨時指定（逗號分隔，以 launch 為準）：

```bash
ros2 launch sp3_task_manager task_manager.launch.py dry_run:=vision       # 假藥瓶（dry_run.bottles：b1 右、b2 左，另兩瓶當障礙物），手臂和手真的動
ros2 launch sp3_task_manager task_manager.launch.py dry_run:=vision,arm   # 只有手真的開合、夾持
```

真的那幾段要的節點一樣要開（見下面「接實機」）。只模擬 vision 時手臂會真的移到假藥瓶的位置，先確定那裡是空的。

### 接實機

```bash
# 1. 系統（含手臂）
ros2 launch ~/nstc/launch/nstc.launch.py
# 2. YOLO 與藥罐定位
ros2 run med_detect bottle_detect_v2
ros2 launch bottle_localization bottle_localization.launch.py
# 3. 打開實機跟隨（沒開的話任務會回 MAN-E-007）
ros2 topic pub --once -w 1 /arm_real_enable std_msgs/msg/Bool "{data: true}"
# 4. 任務管理
ros2 launch sp3_task_manager task_manager.launch.py
```

- 上實機前先填 `task_manager.yaml` 標【待量測】的值（桌子 `table`、放置點 `place_targets`、工作範圍 `workspace`）。
- 任務管理會把桌子和其他藥瓶發到 `/arm_ik_obstacles`（來源 sp3）給 MoveIt 避開，跟網頁加的物體分開、不會互相蓋掉。
  夾住的藥瓶會掛到手上（`/arm_attach`）。armpackage 要用 2026-11-17 之後的版本（.11 上的），舊版不認這些格式。
- 急停或任務中斷時，任務管理會取消 MoveIt 軌跡（`/arm_stop`）並關掉實機跟隨；再跑任務前要重新執行第 3 步。
- 只測 MoveIt、不動實機：`ros2 launch sp3_task_manager task_manager.launch.py real_arm:=false`
  （不看實機跟隨、也不看馬達 driver，馬達可以不上電；可以再加 `dry_run:=hand` 讓手也模擬）。
- 任務第 0 步、第 6 步都回 **ready pose**：`task_manager.yaml` 的 `ready_pose`（桌面座標 左 (−50, 15, 20)、右 (50, 15, 20)，
  掌心朝下）。`via: path`（2026-11-19）：照**錄好的路線**兩隻手同時走（速度 `ready_pose.speed` 50，走的時候實機馬達速度也切到 50、
  走完切回 `grasp.arm_speed`），回站姿倒過來走；
  路線存在 `ready_pose.path_file`（`src/sp3_task_manager/config/ready_path.yaml`）。
  - 錄（網頁按鈕 2026-11-19 確認後拿掉了）：兩隻手在站姿時
    `ros2 topic pub --once -w 1 /manip/test_cmd std_msgs/msg/String "{data: '{\"cmd\": \"record_ready\"}'}"`：
    用原本的方法（`/arm_move` 左手再右手，MoveIt 規劃）舉到 ready，途中的路線存起來，蓋掉舊的。
    實機跟隨沒開時目標自己往上補 0.17×前（同 moveit_bridge 的高度補償），只看模擬時 ready 會比設定的高約 4.8 cm。
  - `ready_pose.mirror: right`：兩隻手都用右手的路線（URDF 左右鏡像，同一組關節角 = 左右相反的姿勢），錄的時候只舉右手。
    2026-11-19 左手自己錄的路線越過桌緣太低（手最低只比桌面高約 4 cm），實機拇指擦到桌角；右手的先舉到掌心高 113 才往前。
  - `ready_pose.adjust_cm`：只改某隻手的路線，不用重錄（掌心平移、姿態不變，逐點逆解）。`edge` 只在經過桌角那段、`end` 一直到 ready。
    現在左手 `edge: [-2, 0, 1]`（往後 2、往上 1）、`end: [0, 0, 1]`：實機左手比右手低約 1 cm，經過桌角時拇指擦到。
    套不上（逆解不到等）時不照路線走，結果會寫原因。
  - 還沒錄、設定檔 ready 的位置改了（要重錄）、路線會撞到（走之前每 1.5° 問 MoveIt）時，自動改回一隻一隻移（`via: move`），
    回站姿改回 moveit_bridge 的 `/arm_stand`；網頁測試結果會寫用了哪一種、為什麼。
  - 手不在站姿也不在 ready（例如放完藥瓶）：先每顆馬達直接轉到 ready，回站姿再接倒過來的路線。
  - 這兩段是任務管理直接交給 MoveIt（`/execute_trajectory`），不經 moveit_bridge；手臂端做好 `/arm_ready` 後可改 `via: arm_ready`。
  - 走之前的碰撞檢查：一開始（路程前 5%）就碰到的物體（例如站姿時左手拇指在桌子的加厚裡）先不算，分開後就算；路程前 20% 還沒分開就不走。
- 放置（2026-11-19 改）：`place_targets` 的「高」是放置面（tray 底面）離地多高，掌心高度依手上藥瓶的高度算，
  放開時瓶底在放置面上方 `grasp.place_gap_cm`（1 cm，實機）。放下那一步桌子上方加厚暫時改成 `grasp.place_table_margin_cm`（0.5），
  抬起後改回（實機跟隨開著時 moveit_bridge 也檢查實機的位置）。
- 放置點（2026-12-08 加）：除了 tray_1／tray_2，桌上貼的標記點也是放置點，名稱 `R右_前`／`L右_前`（例 `R10_8` = 桌面右 10 前 8，`L` 是左手側鏡像），
  共 24 個，見 `task_manager.yaml` 的 `place_targets`。放的手 = 抓的那隻手；`R12_35`／`L12_35` 到不了（測 MAN-E-002 用）。
- 某隻手另外補高度：`grasp.arm_z_offset_cm`（2026-11-19 尺量後兩隻手都是 0；ready 路線另外用 `ready_pose.adjust_cm`）。只看模擬時任務管理每一步移動都自己補 0.17×前（實機跟隨開著時 moveit_bridge 會補），模擬的位置、可及範圍跟開實機跟隨時一樣。

```bash
# 看任務管理送給 MoveIt 的障礙物、手臂每一步的結果（cmd / arm / reason）
ros2 topic echo /arm_ik_obstacles
ros2 topic echo /arm_ik_status
```

### 可及範圍與避障測試（reach_test）

不經任務管理，直接對 moveit_bridge 下移動指令看結果。要先開 moveit_bridge（第 1 步的 nstc.launch.py）；除了 scan，**任務管理不要開**。
先在實機跟隨**關著**時跑（只動模擬，在 RViz／網頁看）；實機跟隨開著時要加 `--real` 才會執行。

scan（量可及範圍，2026-11-19 改）：**任務管理可以開著**，開著時先請它照錄好的路線回 ready，沒開就用 /arm_move 把這隻手移到 ready
（`--start stand` 改回從站姿出發的舊做法）。每一列先回 ready 再往前試；`plan_failed`（到得了、這次沒找到路）先回 ready 再重試，
預設 2 次（`--retry`）。結果分開標：✓ 到了（+ = 重試幾次才到）、✗ 到不了（IK／關節極限）、C 目標會撞到、P 重試後還是找不到路。
最後印出「最近到了／最遠到了／IK 最遠」和可以直接貼進 `task_manager.yaml` 的 `workspace`；每一點存在 `~/reach_test_out/<時間>_scan_<手>/scan.csv`。
最後一點都還到得了會提醒加大 `--beyond`。
只舉測的那隻手（另一隻留在站姿），**測完會回站姿**：手舉著不動馬達會過熱（2026-11-19 右手過熱）。動實機要加 `--real`。

```bash
# 實際極限：每個左右位置從桌緣往前每 2 cm 試一次
ros2 run sp3_task_manager reach_test scan                       # 右手、從上方、掌心離桌 10 cm（b1 頂上 1 cm）
ros2 run sp3_task_manager reach_test scan --arm left
ros2 run sp3_task_manager reach_test scan --up 9                # 矮的藥瓶（b2、b4 約 7.8 cm 高）
ros2 run sp3_task_manager reach_test scan --dir front --fingers 90 --up 6   # 從前方（目前不用）

# 避障（從上方）：沒障礙、旁邊 15 cm、旁邊 7 cm 緊貼、前面加另一側、上方有板子、目標在桌面下，看 PASS / FAIL
ros2 run sp3_task_manager reach_test obstacles --pause          # 每一項停下來讓你看 RViz
ros2 run sp3_task_manager reach_test obstacles --arm left --front 15

# 確定模擬沒問題，再開實機跟隨跑實機（手臂會真的動，旁邊要有人顧急停）
ros2 run sp3_task_manager reach_test point 18.9 12 10 --real              # 移到一點停住，量掌心，Enter 回站姿
ros2 run sp3_task_manager reach_test point 0 10 10 30 20 10 --real       # 好幾點（每三個數一點：右 前 上）
ros2 run sp3_task_manager reach_test obstacles --real --pause --cases 1 2 4
```

```bash
# 影像對手（要先開 bottle_detect_v2、bottle_localization；任務管理不用開）：讀藥瓶位置，掌心停在瓶頂正上方 10 cm
ros2 run sp3_task_manager reach_test bottle --bottle b1 --arm left                     # 先只動模擬
ros2 run sp3_task_manager reach_test bottle --bottle b1 --arm left --real --speed 10   # 實機：量掌心有沒有在瓶子正上方
```
會先印影像算的瓶子位置（桌面座標），跟捲尺量的比 = 影像準不準；掌心對不對準瓶子 = 影像＋手臂一起準不準。

實機時 `obstacles --pause` 會先印出實體物品要擺在哪（桌面座標），擺好按 Enter 手臂才動，動完再停一次讓你量。
掌心點 = 手掌面上、左右置中、離手掌底部（接手腕那端）7 cm；量「右」離機器人中線、「前」離桌緣、「上」離桌面。

測試加的物體用場景來源 `reach_test`，測完會自動清掉；中途 Ctrl+C 也會清。

**不用 RViz 看結果**：`obstacles` 每一項都存一張圖（俯視、正視、側視：桌子、障礙物、目標掌心、手臂外形），
並印出「手離物體最近幾 cm」（含障礙物的餘裕，負的 = 插進去）。圖在 `~/reach_test_out/<時間>_obstacles_<手>/case<N>.png`，
輸出會印路徑。看圖：在 AGX 用 `eog <路徑>`，或拿回桌機 `scp iclab@172.17.121.11:<路徑> .`。

### 成果展示：圍著藥瓶換姿態（pose_demo，2026-11-24）

手離藥瓶表面 `--gap`（預設 2 cm，實機建議 3；用 URDF 的手部外形算掌心停哪），速度 **50**，手指一直朝前，每一步停住記誤差。
**預設 `--parts ring`（繞圈，2026-11-24 晚上）**：正上方 → 傾 30° 繞一圈（外、外前、前、內前、內、內後、後、外後）
→ 傾 45° 再繞一圈 → 往外、往內傾 60° → 回正上方 → 回 ready → 站姿。右 18.9、前 28（b1）、`--gap 3`、實機補償開著：
離線算 20 步到 19 步（17 個不同的點；45° 靠身體那側到不了、略過；往內 60° 自動離到 6.5 cm），手指都剛好朝前。
30° 那圈每步都是連續微調；45° 那圈每步轉比較多，moveit_bridge 會先退開 10 cm 再靠近（錄影用 `--replay` 就是直接轉）。
`--tilts`、`--side-tilts` 改角度；`--finger-test` 最後加手指朝上／朝下的測試（多半到不了，預設不做）。
往身體靠近（前 24 以內）也到得了差不多的步數，但手指轉不到朝前（偏 17～60°），所以維持前 28。
`--parts sides`（下午的版本，只有 4 個不同的到達點）：正上方 → 往外側傾 30°、45° → **測試**：45° 時手指朝上、朝下 → 回正上方
→ 往內側傾 30°、45° → 測試 → 回正上方。
測試步一定送給 moveit_bridge，終端機印它的判斷：✓ 到了／✗ 會撞到桌子（擋下，手臂沒動）／✗ 到不了（關節轉不到）。
終端機每一步一行、最後一張總表，可以直接錄影。
直接對 moveit_bridge 下 `/arm_ik_target`（任意姿態；`/arm_move` 只有 6 種掌心方向），碰撞、實機補償、刻度檢查跟平常一樣。
要先開 nstc.launch.py；**任務管理建議開著**（ready／站姿會照錄好的路線走，沒開就交給 MoveIt 規劃），但不要同時送任務。
不用先按 Ready pose：腳本先規劃（照「手在 ready」算，不是照現在站姿的位置），印出每一步，按 Enter 後才自己舉到 ready 開始。
一開始就會把藥瓶放進場景，規劃失敗、`--plan-only` 時網頁（RobotViewer）也看得到瓶子在哪。

```bash
ros2 run sp3_task_manager pose_demo --at 18.9 28 --plan-only     # 先看規劃：每一步到不到得了（手臂不動）
ros2 run sp3_task_manager pose_demo --at 18.9 28                 # 實機跟隨關著：只動模擬（先印規劃，按 Enter 才動）
ros2 topic pub --once -w 1 /arm_real_enable std_msgs/msg/Bool "{data: true}"
ros2 run sp3_task_manager pose_demo --at 18.9 28 --gap 3 --real  # 實機：第一次離遠一點，沒問題再用 2
ros2 run sp3_task_manager pose_demo --at -18.9 28 --bottle b2    # 左手（右 < 0 自動用左手），尺寸照 b2
ros2 run sp3_task_manager pose_demo --clear                      # 中途停下時場景（藥瓶）會留著，不用了就清掉
ros2 run sp3_task_manager pose_demo --replay ~/reach_test_out/<上次的資料夾> --real   # 錄影：照上次錄好的做
```

**錄影用重播 `--replay`**（2026-11-24）：正常跑一次會多存 `poses.json`（每一步到了的關節角、途中的路線、場景、實機跟隨開關），
跑完最後一行印出要打的指令。重播不經 moveit_bridge、不用規劃：每一步從上一個姿勢**每顆馬達直接轉過去**（直接交給 MoveIt
`/execute_trajectory`，走前用 URDF 外形（含實機往下的位置）＋MoveIt `/check_state_validity` 檢查），會碰到的那段照上次錄到的路線走；
上次被擋下的測試步不送，照上次的結果印。藥瓶位置、手離瓶子都照錄的時候（終端機會印藥瓶要擺哪）。
實機跟隨要跟錄的時候一樣（補償已經算在關節角裡），不一樣會拒絕。`--replay … --plan-only` 只印每一步怎麼走。
手離瓶子 3 cm 錄的大多直接轉；2 cm 比較擠，一半以上照上次的路線（還是不用等規劃）。

- `--at 右 前`：藥瓶中心在桌面座標的位置（右 = 離機器人中線、往左是負的；前 = 離桌緣），立在桌面上，高度不用給。
  尺寸照 `--bottle`（設定檔 `dry_run.bottles`，預設 b1）或 `--size 直徑 高`（cm）。真的瓶子要擺在那個點（場景照這個位置避）。
  不給 `--at` = 用影像找 `--bottle` 那一瓶（要開 vision.launch.py）。
- **藥瓶擺在 右 18.9～25（左手 −18.9～−25）、前 28**：`--gap 2～4`、實機跟隨開不開，手指都剛好朝前、整套跑得完。
  實機跟隨開著時目標會往上補 0.17×前（約 5～6 cm），掌心一高手指就轉不到朝前（前 ≤ 22，或前 26 + `--gap 4`）
  → 自動改成最接近的手指角度，規劃和終端機會寫「手指朝前轉不到，往外偏 14°」，不會整個停掉
  （2026-11-24 前 26 + `--gap 4` 起點到不了、整個停掉，網頁也沒顯示藥瓶 → 改成這樣）。
  往內側傾 45° 離瓶子 2 cm 時手會碰到桌子，自動改離 3 cm（規劃和終端機會寫）。手指朝上／朝下的測試多半是手腕轉不到。
- 每步角度差 30° 以上時 moveit_bridge 不微調，會先退開 10 cm 再直線靠近（規劃的「走法」：退開再靠近）。
- 2 cm 是照模擬算的；實機有幾 cm 的誤差（下垂補償、掌心偏移還沒量清楚），實機上手可能碰到瓶子 → 先 `--gap 3`。
- 場景裡要圍著轉的藥瓶是**方柱**（不是圓柱）：moveit_bridge 規劃前的「掌心在物體裡面」檢查把圓柱當兩端半圓球的膠囊，
  頂端多算約 5 cm，手在瓶頂上方幾 cm 一定被擋（2026-11-24 實機第一步就「會撞到藥瓶」）。規劃也照這個檢查算。
- 其他選項：`--tilts 30 45`、`--no-finger-test`、`--hold 1`（每步停幾秒）、`--speed 50`、`--arm auto|left|right`、
  `--end stand|ready|stay`（預設做完回站姿，手舉太久會過熱）、`--yes`（不用按 Enter）。
  舊的細版本（掌心離瓶頂中心 15 cm、原地換姿態、每 15° 繞一步）：`--parts spin orbit`（擺 右 10～30、前 18～21）。
- 一般步到不了就略過，接著做下一步；執行失敗、取消就停在原地。Ctrl+C = `/arm_stop`（停在原地，不會自己回去）。
- 結果在 `~/reach_test_out/<時間>_pose_demo_<手>/`：`plan.csv`（規劃）、`result.csv`（每一步：結果、bridge 的判斷、
  手離瓶子 `bottle_gap_cm`、誤差）。誤差都是跟「模擬的目標」（實機跟隨開著時 = 目標 + `z_comp_cm`）比：
  `sim_*` = MoveIt 關節角算的掌心（IK、執行準不準）、`real_*` = 馬達讀數算的掌心（馬達有沒有跟上）。
  真正的掌心還會因為機構下垂再低一點，馬達讀數看不到，要用尺量（reach_test point）。
- **實機跟隨中途斷掉**：pose_demo 開始時實機跟隨開著、中途斷了（real_arm_bridge 停了，或 3 秒沒收到 `/arm_real_status`）
  會馬上停（送 `/arm_stop`，模擬也不再動），印 real_arm_bridge 寫的原因（哪一顆馬達沒跟上），那一步記「沒做（實機跟隨中斷）」。
- **實機跟隨中途斷掉、肩膀洩力**（2026-11-24 遇過）：real_arm_bridge 看到實機 2 秒沒跟上就停跟隨（不會關扭力）；
  洩力是馬達自己的保護（過載／過熱，Shutdown = 52，電壓低本身不會關）。電池電量低 → 出力不夠 → 過載很常見。
  關掉 nstc.launch.py 後跑 `ros2 run armpackage self_check.py` 看哪一顆記了什麼錯誤、現在電壓多少；觸發保護的馬達要重新上電。

### 網頁送任務（暫代總計畫主控）

上方控制列：急停、解除急停、**Stand**（手放下）、**Ready pose**（兩隻手移到設定檔 `ready_pose` 的位置）。
Stand、Ready 都會先把桌子、小桌子放進場景再動。錄好路線後兩隻手一起照錄好的路線走（每次一樣）；沒錄時是 MoveIt 一般規劃
（左手再右手、每次路線不一樣），實機要放慢。
右上「測試」：不跑完整流程，**由任務管理執行**（要開著），帶同樣的場景（桌子、小桌子、其他藥瓶）與實機跟隨檢查：
移到座標（桌面 cm 或 base_link m）、移到影像看到的某瓶瓶頂上方。失敗時會把手臂端的原因翻成白話
（IK 到不了／找不到路／目標會撞到），結果也會寫「可及範圍表：範圍內／外」，順便驗證設定檔的可及範圍。
控制列「速度」（Dynamixel 單位 1～80，實機最多 80）：改了按 Enter 或點別處就送出，之後的任務、測試、Stand、Ready 都用它，
旁邊「（目前 N）」是任務管理現在用的值。重開任務管理會回到設定檔 `grasp.arm_speed`（30）。
RobotViewer IK 面板或 reach_test 改的速度，會在下一個任務／測試開始時被這個值蓋回。
「座標」區：要抓的藥瓶中心、最後的掌心目標、左右手掌心（模擬、實機），各列 base_link 與桌面座標。

`web/SP3TaskInterface.html`（導覽列 SP3Task）：送任務（task_id 空白自動產生 T-年月日-當天流水號（0001 起，存在瀏覽器）、timeout_s 預設 150）、看各階段進度與結果、
`/manip/status`、取消、急停／解除急停。要先開 nstc.launch（rosbridge 9090）與任務管理。
任務被拒絕（急停中、正在執行別的任務）時 rosbridge 不會回任何東西，網頁等 5 秒沒 feedback 就顯示「沒有回應」。
別的主控（client_gui）送的任務也看得到進度與結果（看 `/manip/status` 的 feedback、last_message），但不能從網頁取消。

RobotViewer 會把別的來源（sp3、reach_test）發到 `/arm_ik_obstacles` 的障礙物畫成半透明青色（只看，不能拖）。
任務管理每秒重發一次自己的障礙物，網頁晚開也看得到；reach_test 只在測試中發。
要抓的藥瓶畫成亮綠色（`/manip/target`，辨識到時出現、任務結束 10 秒後消失）；手臂模擬（dry_run 有 arm）時只有它，沒有障礙物。改了樣板要重新產生：
`ros2 run armpackage build_viewer.py`。

### 沒有螢幕時用指令送任務、看狀態

```bash
# 送任務（Ctrl+C 會取消）。keys 可用：task_id、bottle_class（必填 b1～b4）、arm（auto/left/right）、place_target、timeout_s
ros2 action send_goal --feedback /manip/pick_place interfaces/action/ExecuteTaskPlan \
  "{subtask: {parameter_keys: [bottle_class, arm, place_target], parameter_values: [b1, auto, tray_1]}}"

# 狀態（IDLE / BUSY / ERROR / ESTOP），1 Hz
ros2 topic echo /manip/status

# 急停／解除（-w 1：等訂閱的節點連上才送；只寫 --once 常常還沒連上就送出，訊息會掉）
ros2 topic pub --once -w 1 /estop std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once -w 1 /estop std_msgs/msg/Bool "{data: false}"
```

```bash
# 任務紀錄（2026-12-08，OKR Q2-8）：每個任務結束寫一筆，成功、失敗、取消都記（網頁測試區不記）
# 位置：.200 的 ~/sp3_task_logs/tasks_YYYYMMDD.csv（Excel 開）、tasks_YYYYMMDD.jsonl（完整資料）；設定檔 log.dir 可改
ls ~/sp3_task_logs/
column -s, -t < ~/sp3_task_logs/tasks_$(date +%Y%m%d).csv | less -S
```

夾持測試自動記錄（手的系統開著時另開終端；在網頁夾，每次夾完自動記一列到 `~/sp3_task_logs/grip_YYYYMMDD.csv`，打 q 結束）：
```bash
python3 ~/nstc/src/handpackage/test/record_grip.py
```

```bash
# 單元測試（不需要 ROS）
cd ~/nstc/src/sp3_task_manager && python3 -m pytest test -q
# 有 pytest 外掛衝突時
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test -q
```

## 其他節點

```bash
# 藥物尺寸辨識
ros2 run med_detect med_detect

# 舊版 YOLO（不分種類，現在用 bottle_detect_v2）
ros2 run med_detect bottle_detect
```

## 外參與桌高校正

工具在 `src/bottle_localization/tools/`，沒有安裝成 ROS 節點，所以直接用 `python3` 執行。詳細步驟見 `src/bottle_localization/README.md` 的「準確度校正流程」。

```bash
cd ~/nstc/src/bottle_localization/tools

# 量相機相對桌面的 roll、pitch 和高度（換桌子時用）。ZED 要開著，畫面下方中間那塊只能有桌面
python3 table_plane.py

# 藥罐放在量好的位置，算出誤差和外參的修正量。藥罐定位要在跑
python3 position_check.py --label b2

# 兩瓶距離檢查：兩罐中間放一把尺，只檢查定位本身準不準。藥罐定位要在跑
python3 pair_check.py --labels b2 b3 --length <尺的全長 cm>
```

重新量外參時才用（例如換手臂、相機位置改變）：

```bash
# ZED IMU 的 roll、pitch，平均 5 秒（只當參考，角度以 table_plane.py 為準）
python3 zed_imu_average.py

# 從 ZED 的 3D 模型讀出鏡頭玻璃到螺絲孔的距離 a
python3 zed_stl_front.py

# 由量到的值算出 camera_extrinsics.yaml 要填的數字（任何電腦都能跑）
python3 extrinsics_calc.py --dx <cm> --dy <cm> --dz <cm> --pitch <度> --roll <度> --a <m>
```

## 頭部座標校正（head_tf）

用頭部馬達刻度（28 轉頭、29 低頭、30 歪頭）算相機外參，頭轉了藥罐定位才不會偏。
動態 TF 由上面「藥罐定位」第 3 步的 bottle_localization launch 開（`camera_tf:=head`，預設），不用另外開。
超出允許範圍（轉頭 ±15°、低頭 20°～48°）或 `/joint_states` 停了就不發 TF，藥罐定位會暫停輸出。
這一節是重新收資料、驗證模型用的。詳細說明見 `src/head_tf/README.md` 的「新平台」。

基準刻度和允許範圍在 `src/head_tf/config/neck_head.yaml`（目前基準 28 = 2047、29 = 1708、30 = 2024）。
**重新校正 camera_extrinsics.yaml 時，要把校正當時的刻度一起改進 neck_head.yaml 的 `reference_ticks`。**

```bash
# 第一次或改了程式：在桌機把套件同步到 .11，再到 .11 上建置
rsync -av --exclude __pycache__ --exclude .pytest_cache ~/nstc_ws/nstc/src/head_tf iclab@172.17.121.11:~/nstc/src/
cd ~/nstc && colcon build --symlink-install --packages-select head_tf bottle_localization && source install/setup.bash

# 檢查 TF：要查得到，不能出現 "two or more unconnected trees"
ros2 run tf2_ros tf2_echo world zed_left_camera_optical_frame

# 收集資料：頭會自動轉 17 個姿勢（轉頭 ±15°、低頭 20°～48°），約 2 分鐘，30 號不轉。
# nstc.launch.py 和 bottle_detect_v2 要開著；任務管理不要開、網頁的頭部拉條不要動。
# 頭先轉到基準刻度，桌上放 2～4 個藥罐，過程中不要動機器人、桌子和瓶子。Ctrl+C 可以隨時停，頭會轉回原位
ros2 run head_tf head_sweep neck_01

# 網頁開著時工具會說有其他程式在發 /Head_Topic；確定沒人會動頭再加 --force
ros2 run head_tf head_sweep neck_01 --force

# 自己轉頭、按 Enter 記錄（工具不發頭部指令）
ros2 run head_tf head_sweep neck_02 --manual

# 傳回桌機（在桌機上）
mkdir -p ~/nstc_ws/head_sweeps && scp -r iclab@172.17.121.11:~/head_sweeps/neck_01 ~/nstc_ws/head_sweeps/

# 驗證頭部模型（在桌機上）：每個姿勢的藥罐位置、IMU、桌面高度和基準姿勢差多少
cd ~/nstc_ws/nstc/src/head_tf
env -u PYTHONPATH ~/nstc_ws/nstc/foundationpose_trial/.venv/bin/python tools/check_neck_model.py \
    ~/nstc_ws/head_sweeps/neck_01

# 檢查 neck_head.yaml：印出基準姿勢、相機裝在頭上的位置和 URDF 設計值的差、允許範圍四個角的相機姿態
cd ~/nstc/src/head_tf && python3 -m head_tf.neck_model
```

## FoundationPose 試驗（實驗用，不影響上面的系統）

桌機上的指令都在 `~/nstc_ws/nstc/foundationpose_trial` 執行。第一次在新電腦上用，要先照該資料夾 README.md 的「建立工具用的 Python 環境」和「階段 2」建好環境。

### 即時看效果

```bash
# 第一次要先把工具傳到機器人（在桌機上）
ssh iclab@172.17.121.10 mkdir -p fp_bags
scp tools/fp_stream_server.py tools/fp_record.py iclab@172.17.121.10:~/fp_bags/

# 機器人上（藥罐定位的三個要先開）
python3 ~/fp_bags/fp_stream_server.py

# 桌機上
tools/fp_run.sh python tools/fp_live_view.py

# 沒有機器人時，用錄好的資料重播（兩個都在桌機上）
tools/fp_run.sh python tools/fp_stream_server.py --replay data/robot_inverted_01
tools/fp_run.sh python tools/fp_live_view.py --server 127.0.0.1
```

### 錄資料與離線分析

```bash
# 1. 錄 bag（機器人上，藥罐定位的三個要先開）
#    名稱要含 upright、inverted 或 tilted，彙總時用來判斷瓶蓋應該朝哪邊
cd ~/fp_bags && python3 fp_record.py robot_upright_02 --seconds 20

# 2. 傳回桌機
scp -r iclab@172.17.121.10:~/fp_bags/robot_upright_02 bags/

# 3. 匯出成 FoundationPose 的格式
env -u PYTHONPATH .venv/bin/python tools/export_rosbag.py bags/robot_upright_02 --out data

# 4. 跑 FoundationPose，每個類別一次，輸出姿態和疊圖影片 overlay.mp4
for l in b1 b2 b3 b4; do
    tools/fp_run.sh python tools/run_fp_scene.py --scene data/robot_upright_02/$l \
        --mesh meshes/shaped/$l.obj --out outputs/robot_upright_02_${l}_shaped
done

# 5. 彙總傾角、中心高度、瓶蓋方向
tools/fp_run.sh python tools/summarize_runs.py robot_upright_02

# 6. 和現有定位（/bottle_detections_3d）比較位置、頻率、延遲
env -u PYTHONPATH .venv/bin/python tools/compare_localizer.py robot_upright_02
```

### 其他

```bash
# 改了 config/bottle_shapes.yaml（藥罐尺寸）之後，重新產生 mesh
env -u PYTHONPATH .venv/bin/python tools/make_shaped_meshes.py

# 跑測試
env -u PYTHONPATH .venv/bin/python -m pytest tests/ -q
```

桌機的 `~/.bashrc` 會載入 ROS，它的 `PYTHONPATH` 會讓這些工具出錯，所以指令前要加 `env -u PYTHONPATH`；`tools/fp_run.sh` 已經處理好了。
`tools/` 裡沒列在這裡的是開發和驗證用的工具，用法見 README.md。

## 改了程式之後重新建置

```bash
# nstc 自己有 nstc_msgs，不用 source ros2_adult
source /opt/ros/humble/setup.bash
cd ~/nstc
colcon build --symlink-install
source install/setup.bash

# 只建改到的套件，例如任務管理
colcon build --symlink-install --packages-select sp3_task_manager
```
