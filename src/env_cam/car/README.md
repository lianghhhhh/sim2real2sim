# env_cam/car — 【車上】要跑的程式（ROS 2 package `env_cam_car`）

在車上電腦的 `s2r_real` 容器裡編譯、執行（`real/scripts/sim2real2sim.sh` 的預設編譯清單已經包含它）。

## 車上在做什麼

車上負責**定位與控制**。環境相機只是多了一個量測來源：

```
樹莓派 ×8 ──UDP 框──> env_cam_bridge ──> /env_cam_0..7/car_bbox ──┐
                         ^                                      ├─> 融合 (car_loc_multicam 的節點, 沒改)
                         │                IMU / 輪速 / LiDAR ────┘      │
樹莓派 ×8 <──UDP 位置──── └──────────────── /fusion_loc/odom <──────────┘──> MPC / Nav2
```

1. **`env_cam_bridge`**：收 8 台樹莓派送來的框（UDP 47800），發成 `/env_cam_i/car_bbox`。
   格式跟 Isaac 上的 `multicam_detector` 一模一樣，所以融合程式完全不知道框是從樹莓派來的。
   它同時把 `/fusion_loc/odom` 以 20 Hz 回送給每台樹莓派，讓樹莓派知道車大概在畫面哪裡（ROI）。
2. **融合**：照舊用 `collect_all` / `sensor_mpc` / `nav_mpc` 開，只是要多給
   `detector:=false cameras_file:=... car_model_file:=...`（不要在車上跑 YOLO，改讀實體相機的設定檔）。
3. **兩個小工具**，只有架設和校正時用：
   * `env_cam_capture_pose`：車停在地上的標記點上時，量它在 LiDAR 地圖裡的位置
   * `env_cam_record`：錄 LiDAR 位置 + 車框，給主電腦自動標注 YOLO、檢查車型用

**車上不需要**：YOLO、OpenCV 相機程式，也不用知道樹莓派的 IP（bridge 從收到的封包自己學）。

## 檔案

| 檔案 | 做什麼 |
|---|---|
| `env_cam_car/bridge_node.py` | `ros2 launch env_cam_car bridge.launch.py`。每 5 秒印每台的「每秒幾則、偵測率、**年齡**」：年齡 = 收到時間 - 曝光時刻，正常 50–200 ms，也是對時有沒有壞的檢查 |
| `env_cam_car/capture_pose.py` | `ros2 run env_cam_car env_cam_capture_pose --out ...`，互動式輸入標記點編號 |
| `env_cam_car/record_node.py` | `ros2 run env_cam_car env_cam_record --out ... --ref /fusion_loc/odom` |
| `env_cam_car/udp_protocol.py` | UDP 訊息格式。**跟 `pi/env_cam_pi/udp_protocol.py` 必須一模一樣**（有測試檢查） |
| `launch/bridge.launch.py` | 預設只收 `src/env_cam/config/env_cameras_real.yaml` 裡有的相機名字 |
| `setup/car_time.sh` | 一次性設定：車的時鐘只聽主電腦（chrony）。`sudo -E bash src/env_cam/car/setup/car_time.sh <主電腦 IP>`（車沒外網又還沒裝 chrony：在主電腦 `pis.sh net-shell car` 開的 shell 裡跑） |

讀的共用設定檔：`src/env_cam/config/env_cameras_real.yaml`、`car_model_real.yaml`（主電腦校正完用 `pis.sh car-sync` 或 git 同步過來）。
