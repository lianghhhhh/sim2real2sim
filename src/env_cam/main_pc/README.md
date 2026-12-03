# env_cam/main_pc — 【主電腦】的腳本與校正工具（不是 ROS package）

主電腦在**執行時**只做一件事：當時間基準（PTP 給樹莓派、chrony 給車）。
其他都是**架設時**用的：管理 8 台樹莓派、校正、訓練 YOLO。

## 主電腦在做什麼

| 什麼時候 | 做什麼 | 用哪個 |
|---|---|---|
| 一直（開機自動） | PTP 主時鐘 → 8 台樹莓派；chrony server → 車 | `setup/main_pc_time.sh` 裝好的 systemd 服務 |
| 每次用 / 架設 | 一次操作 8 台樹莓派（透過 ssh）：安裝、部署、**start / switch / stop**、看狀態、檢查對時、收照片 | `setup/pis.sh`（設定在 `setup/pis.conf`） |
| 校正 | 棋盤格 → 內參；點地上的標記點 → 外參；標記點對到 LiDAR 地圖 | `tools/calib_intrinsics.py`、`tools/click_markers.py`、`tools/calib_extrinsics.py`、`tools/markers_to_map.py` |
| 訓練 YOLO | 錄下來的照片 + LiDAR 位置 → 自動標注 → 訓練集 → 訓練 | `tools/autolabel.py`、`tools/make_yolo_dataset.py`、`tools/run.sh yolo ...` |
| 設備到之前 | 在 Isaac 上演練：8 個假樹莓派 + bridge | `tools/sim_pis.sh` |

校正的結果寫進 `src/env_cam/config/`，再用 `pis.sh deploy`（→ 樹莓派）和 `pis.sh car-sync`（→ 車）送出去。

## 怎麼執行

在 repo 根目錄：

```bash
src/env_cam/main_pc/setup/pis.sh help
src/env_cam/main_pc/tools/run.sh calib_intrinsics.py --help      # tools 透過 docker (主電腦的 Python 沒有 OpenCV)
python3 src/env_cam/main_pc/tools/click_markers.py ...           # 這支只要 numpy + PyYAML, 直接跑
```

| 檔案 | 做什麼 |
|---|---|
| `setup/main_pc_time.sh` | 一次性設定 PTP grandmaster + chrony server |
| `setup/pis.sh`, `setup/pis.conf` | 8 台樹莓派的 IP（和帳號）、車的 IP、模型路徑；`ping / setup / deploy / start / switch / stop / status / logs / sync / snap / fetch-snaps / fetch-records / car-sync / net-shell`。樹莓派是共用的，用完一定要 `pis.sh stop` |
| `tools/calib_intrinsics.py` | 棋盤格 → `fx fy cx cy fisheye_k` |
| `tools/click_markers.py` | 瀏覽器裡點每張照片上的標記點 |
| `tools/markers_to_map.py` | 捲尺量的標記點座標 → LiDAR 地圖座標 |
| `tools/calib_extrinsics.py` | 標記點 → `rvec tvec`，用融合同一份 `camera_model.py` 檢查 |
| `tools/autolabel.py` | LiDAR 位置 + 外參 + 車型 → YOLO 標注 |
| `tools/make_yolo_dataset.py` | 照樹莓派執行時的 ROI 縮放做訓練集（import 樹莓派的 `roi.py`，保證一樣） |
| `tools/run.sh` | 用 sim2real2sim 的 docker image 跑上面的工具，或 `yolo` 訓練 |
| `tools/sim_pis.sh` | Isaac 演練 |
| `tools/net_proxy.py` | 區網沒外網時，讓樹莓派 / 車借主電腦的網路（`pis.sh setup` 自動用；`pis.sh net-shell car` 手動用），只透過 ssh 通道、不留設定 |
| `tools/envcam_yaml.py`, `tools/markers_io.py` | 讀寫設定檔 / 標記點 CSV 的共用小模組 |
