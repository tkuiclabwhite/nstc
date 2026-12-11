# wrist_cameras：兩腕 RealSense D435i

兩隻手腕各一顆 D435i（2026-12-11 裝上）。這個套件只有 launch、設定檔和一個網頁看深度用的小節點，
驅動是 apt 裝的 `ros-humble-realsense2-camera`（4.56.4，沒有 CUDA）。

## 開

`nstc.launch.py` 已經包含（`wrist_cams:=both|right|left|none`，預設 both）。單獨開：

```bash
ros2 launch wrist_cameras wrist_cameras.launch.py               # 兩顆
ros2 launch wrist_cameras wrist_cameras.launch.py cams:=right   # 只開右手
ros2 launch wrist_cameras wrist_cameras.launch.py align:=false  # 不對齊（預設對齊，每顆 CPU ~57% → ~9%）
ros2 launch wrist_cameras wrist_cameras.launch.py color_profile:=1280,720,30   # 臨時換解析度（深度 depth_profile:=848,480,30）
ros2 launch wrist_cameras wrist_cameras.launch.py config_file:=$HOME/nstc/src/drivers/wrist_cameras/config/wrist_cameras.yaml  # 改設定不用 build
```

建置：`cd ~/nstc && colcon build --symlink-install --packages-select wrist_cameras`

## 設定 `config/wrist_cameras.yaml`

| 項目 | 現在 | 說明 |
|---|---|---|
| 右手 | `048122070417` → `right_wrist_cam` | 使用者 12-11：右手是 camera1 |
| 左手 | `844212070196` → `left_wrist_cam` | |
| 彩色 | 1280×720×30 | 1920×1080 兩顆一起開掉幀嚴重（深度剩 3 張／秒），720 是兩顆都穩定 30 的最高（12-11 實測） |
| 深度 | 1280×720×30 | 最高 |
| 對齊 | **開**（12-11 使用者） | `align:=false`（nstc.launch.py 用 `wrist_align:=false`）關；開了四路照樣 30，每顆 CPU 9% → 57% |
| IMU | 關 | AGX kernel 沒有 HID sensor，apt 版讀不到（要自己編 librealsense RSUSB） |
| 第二顆晚開 | 3 秒 | 同一個 USB hub，同時開比較容易失敗 |

## 主題（右手；左手把 right 換 left）

| 主題 | 內容 |
|---|---|
| `/right_wrist_cam/color/image_raw` | 彩色 rgb8 |
| `/right_wrist_cam/depth/image_rect_raw` | 深度 16UC1（mm） |
| `/right_wrist_cam/depth/colorized` | 深度上色（`depth_view`，給網頁；寬 640、最多 10 Hz、0.1～2 m，**有人看才算**） |
| `/right_wrist_cam/aligned_depth_to_color/image_raw` | 對齊到彩色的深度（預設有；`align:=false` 時沒有） |
| `/right_wrist_cam/color/camera_info` | 量頻率用這個（量大張影像 `ros2 topic hz` 會偏低） |

座標：`right_wrist_cam_link` → 各鏡頭 optical frame（realsense 自己發）。**還沒接到 URDF**（`realsense_d435_link`），
要等位置校正。

## 網頁看

web_video_server（nstc.launch.py 的 8080）直接開網址（`192.168.1.200` 換成機器的 IP）：

```
http://192.168.1.200:8080/stream?topic=/right_wrist_cam/color/image_raw&width=960&height=540&quality=70
http://192.168.1.200:8080/stream?topic=/right_wrist_cam/depth/colorized
```

`http://192.168.1.200:8080/` 會列出所有影像主題。1080p 原尺寸串流會讓 web_video_server 每張壓一次 JPEG，很吃 CPU，
看畫面用 `width`／`height` 縮小。16 位元深度圖 web_video_server 顯示不了，所以看 `depth/colorized`。

## 量頻率

`test/cam_rate_check.py`（只讀）：每秒記 4 個 camera_info 收到幾張、相機時間戳掉幀、realsense 節點各自 CPU%、load，
對照 driver `/joint_states` 和兩隻手 `/cb_*_hand_state`。結果存 `~/sp3_task_logs/cam_rate_<tag>_<時間>.csv`。

```bash
python3 ~/nstc/src/drivers/wrist_cameras/test/cam_rate_check.py --secs 60 --tag cam_only 2>&1 | tee ~/cam_rate_cam_only.log
```

12-11 實測（各 60 秒，每秒張數中位數；深度都是 1280×720）：

| 情況 | 右彩色 | 右深度 | 左彩色 | 左深度 | realsense CPU | load |
|---|---|---|---|---|---|---|
| 彩色 1080p，只開相機 | 25.6（掉 26%） | 3.0（掉 78%） | 26.6 | 3.0（掉 76%） | 各 ~26% | 0.4 |
| 彩色 1080p，整套系統 | 7.0（掉 61%） | 12.4 | 17.9 | 17.4 | 各 7～10% | 11.7 |
| 彩色 720p，整套系統 | 30.0（0%） | 30.0（0%） | 30.0 | 30.0（1%） | 各 ~9% | 15.6 |
| 彩色 720p＋對齊，整套系統 | 29.9 | 29.9（對齊後也 29.9） | 29.9 | 29.9（對齊後 29.9，1%） | **各 ~57%** | 14.3 |

手的 /cb_*_hand_state 三種都 57 Hz（沒被拖慢）。driver 那次 0/30 顆馬達（沒上電），沒比到。

**同一時間只能有一個程式開相機**：兩個 launch 都開會搶同一顆（`Device or resource busy`、一直斷線重連）。

## 已知

- `[Encoder]: cannot open codec libx264` 洗版：image_transport 的 ffmpeg 外掛，**只有有人訂 `…/ffmpeg` 主題時**才出現（rqt_image_view 選到它），不影響原始影像。
- `Hardware Notification: Right MIPI error`：12-11 15:03 換插孔前後出現過，之後沒再看到。
