# env_cam — 實體天花板環境相機（8 台樹莓派 + GS 相機）

完整步驟見 repo 根目錄的 `report_env_camera_setup_2026-12-02.md`。

| 資料夾 | 在哪跑 | 做什麼 |
|---|---|---|
| `pi/` | 樹莓派（不用 ROS、不用 docker） | 拍照 → ROI → YOLO → 用 UDP 把框送到車上；主電腦 `pis.sh deploy` 送過去，不用 clone |
| `car/` | 車上電腦（ROS package `env_cam_car`） | `env_cam_bridge` 收 UDP → `/env_cam_i/car_bbox`，交給原本的融合；回送 odom 給樹莓派做 ROI 預測 |
| `main_pc/` | 主電腦 | 時間基準（PTP / chrony）、`setup/pis.sh` 一次操作 8 台、校正與 YOLO 訓練工具 |
| `config/` | 共用 | 相機內外參 `env_cameras_real.yaml`、車型 `car_model_real.yaml` |
| `test/` | 主電腦（docker） | 離線測試 |

`pi/`、`main_pc/`、`config/`、`test/` 有 `COLCON_IGNORE`，colcon 只會編 `car/`。
