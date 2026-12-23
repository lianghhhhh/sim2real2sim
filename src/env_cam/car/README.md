# env_cam/car — 【車上】要跑的程式（ROS 2 package `env_cam_car`）

在車上電腦的 `s2r_real` 容器裡編譯、執行（`real/scripts/sim2real2sim.sh` 的預設編譯清單已經包含它）。

```bash
cd /s2r && colcon build --symlink-install --packages-select env_cam_car && source install/setup.bash
```

## 車上在做什麼

車上負責**定位與控制**。環境相機只是多了一個量測來源：

```
樹莓派 ×8 ──UDP 框──> env_cam_bridge ──> /env_cam_0..7/car_bbox ──┐
                         ^                                      ├─> 融合 (car_loc_multicam 的節點, 沒改)
                         │                IMU / 輪速 / LiDAR ────┘      │
樹莓派 ×8 <──UDP 位置──── └──────────────── /fusion_loc/odom <──────────┘──> MPC / Nav2
```

1. **`env_cam_bridge`**：收 8 台樹莓派送來的框（UDP 47800），發成 `/env_cam_i/car_bbox`。
   樹莓派報的名字是 `cam0`–`cam7`，topic 照 `env_cameras_real.yaml` 的 `detection_topic`（`cam0` → `/env_cam_0/car_bbox`，跟 Isaac 一樣），`header.frame_id` 是 `cam0` 這種實體名字。
   格式跟 Isaac 上的 `multicam_detector` 一模一樣，所以融合程式完全不知道框是從樹莓派來的。
   它同時把 `/fusion_loc/odom` 以 20 Hz 回送給每台樹莓派，讓樹莓派知道車大概在畫面哪裡（ROI）。
2. **融合**：照舊用 `collect_all` / `sensor_mpc` / `nav_mpc` 開，只是要多給
   `detector:=false cameras_file:=... car_model_file:=...`（不要在車上跑 YOLO，改讀實體相機的設定檔）。
3. **兩個小工具**，只有架設和校正時用：
   * `env_cam_capture_pose`：車停在地上的標記點上時，量它在 LiDAR 地圖裡的位置
   * `env_cam_record`：錄 LiDAR 位置 + 車框，給主電腦自動標注 YOLO、檢查車型用

**車上不需要**：YOLO、OpenCV 相機程式，也不用知道樹莓派的 IP（bridge 從收到的封包自己學）。

## 怎麼用

下面的 `$REAL`（實體車的定位參數）和 `$ENVCAM`（讀實體相機設定檔）在報告第 6.2 節和第 10.1 節有完整內容：

```bash
ENVCAM="detector:=false cameras_file:=/s2r/src/env_cam/config/env_cameras_real.yaml \
  car_model_file:=/s2r/src/env_cam/config/car_model_real.yaml"
```

### `env_cam_bridge`：平常一定要開

```bash
ros2 launch env_cam_car bridge.launch.py                                  # terminal 1
ros2 launch bringup_pkg collect_all.launch.py $REAL $ENVCAM camera:=false # terminal 2: 融合 (或 sensor_mpc / nav_mpc 加 $ENVCAM)
```

| launch 參數 | 預設 | 說明 |
|---|---|---|
| `cameras_file` | `src/env_cam/config/env_cameras_real.yaml`（找得到的話） | 只收這個檔案裡的相機名字，topic 照它的 `detection_topic`。空字串 = 任何名字都收、topic = `/<名字>/car_bbox` |
| `odom_topic` | `/fusion_loc/odom` | 回送給樹莓派做 ROI 的位置。只開方法六（`multicam_loc`）時給 `/multicam_loc/odom` |
| `odom_rate` | 20.0 | 回送的頻率（Hz） |
| `det_port` | 47800 | 收框的 UDP port（樹莓派那邊是 `--bridge 車的IP[:port]`） |
| `use_sim_time` | false | Isaac 演練（`sim_pis.sh`）時是 true |

節點參數另外還有 `status_period`（5 s，印狀態的間隔）、`peer_timeout`（5 s，這麼久沒收到框就不再回送位置給那台）。

**看 log**：每 5 秒印一行結論（✔ / ✘）加一張每台一行的表，例如：

```
✔ 8/8 台正常 | 延遲 58~63 ms | 看到車: cam0 cam2 cam6 | 沒收到融合位置 (/fusion_loc/odom; 融合沒開時正常) -> 樹莓派只看整張 | 外參未校正
     相機  收到  看到車  延遲   YOLO   看哪裡
  ✔  cam0  20/s  100%    59 ms  31 ms  整張
  ✔  cam1  20/s  0%      58 ms  31 ms  整張
```

* **收到** = 每秒收到幾張（= 樹莓派的 fps）。**看到車** = 有框的比例，車不在那台畫面裡時 0% 是正常的。
* **延遲** = 拍照那一刻到車上收到（樹莓派蓋的曝光時刻 vs 車的時鐘），正常 50–200 ms。負的 = 樹莓派的時鐘比車快；> 0.5 s = 融合的倒帶補不回來。兩種都是對時壞了（主電腦 `pis.sh sync`）。
* **看哪裡** = 整張 / ROI（只看車附近）。ROI 要外參校正過 + 有融合位置回送。
* 有問題時那一行是 ✘、整段改用 WARN，最後列出「問題:」。
* 「沒收到過」= 那台沒送到這裡：`pis.conf` 的 `BRIDGE`、防火牆、樹莓派有沒有 `start detect`。「斷線 N 秒」= 本來有，後來停了。
* 「不認得的相機名字」= `pis.conf` 的名字跟 `env_cameras_real.yaml` 不一樣（見 [../README.md](../README.md)）。
* 啟動時「外參還沒校正」的警告 = 那台的外參還是 Isaac 的範本，融合用它的框會算錯，樹莓派也不會做 ROI。

### `env_cam_capture_pose`：量標記點的地圖座標（報告第 6.2 節）

```bash
# terminal 1: 只開不含相機的定位
ros2 launch bringup_pkg collect_all.launch.py $REAL camera:=false multicam:=false multicam_only:=false collector:=false
# terminal 2: 車停好一個點, 輸入那個點的編號, Enter; 空白 Enter 結束
ros2 run env_cam_car env_cam_capture_pose --out /s2r/car_run_data/env_cam/markers_car.csv
```

| 參數 | 預設 | 說明 |
|---|---|---|
| `--out` | （必填） | 輸出 CSV（`id,x,y,yaw_deg,n,std_mm`），已經有就接在後面 |
| `--topic` | `/fusion_loc/odom` | 位置的來源 |
| `--sec` | 3.0 | 每個點收幾秒取平均 |
| `--max-std-mm` | 5.0 | 抖動超過這個就不寫入（車在動或定位不穩），再量一次 |

「車停在點上」= 標記點在四個輪子著地點的正中間，車頭朝捲尺座標的 +x。輸出交給主電腦的 `markers_to_map.py`。

### `env_cam_record`：錄位置 + 車框（報告第 9.1、10.3 節）

```bash
# 錄 YOLO 訓練資料時 (樹莓派同時 pis.sh start record): 參考位置用不含相機的融合
ros2 run env_cam_car env_cam_record --out /s2r/car_run_data/env_cam/rec_01.jsonl --ref /fusion_loc/odom
# 量精度時: 參考 = LiDAR, 比較 = 只用相機的方法六
ros2 run env_cam_car env_cam_record --out /s2r/car_run_data/env_cam/static_01.jsonl \
    --ref /lidar_loc/odom --est /multicam_loc/odom
```

| 參數 | 預設 | 說明 |
|---|---|---|
| `--out` | （必填） | 輸出 jsonl：`k=gt`（參考）、`k=est`（比較）、`k=bbox`（框，`cam` = `cam0`…） |
| `--ref` | `/fusion_loc/odom` | 參考位置。**錄訓練資料時要用不含相機的融合**（`multicam:=false`），不然是自己驗自己 |
| `--est` | 空 | 要比較的估計，空 = 不錄 |
| `--cams` | 8 | 錄 `/env_cam_0..N-1/car_bbox` |
| `--cam-names` | 空 | 逗號分隔的 topic 前綴，給了就取代 `--cams`（例如 `env_cam_0,env_cam_3`） |
| `--dur` | 0 | 錄幾秒（牆上時鐘）；0 = 直到 Ctrl-C |

輸出給主電腦的 `autolabel.py`（自動標注）和 `car_loc_multicam/scripts/fit_car_model.py`（檢查車型，要給 `--cameras src/env_cam/config/env_cameras_real.yaml`）。

### `setup/car_time.sh`：車的時鐘只聽主電腦（一次性）

在車的主機上（不是容器裡）跑。車沒外網時，從主電腦開一個借網路的 shell 再跑（chrony 要 apt 裝）：

```bash
$S/pis.sh net-shell car                                             # 【主電腦】, 會登入車上
sudo -E bash ~/sim2real2sim/src/env_cam/car/setup/car_time.sh 192.168.76.2   # 主電腦的 IP; -E 才會帶著 proxy
```

裝 chrony（會順便移除 `systemd-timesyncd`），把網路上的 NTP 來源註解掉，只留主電腦，並把 `maxdistance` 放寬到 16 s（跟樹莓派一樣；Windows 回報的誤差上限可能到好幾秒，預設 3 s 會被拒用，`chronyc sources` 顯示 `^?`）。已經有車上的 chrony 也能直接重跑，車有沒有外網都可以。
結束時印 `chronyc tracking`：Reference ID 要是主電腦，System time 在幾 ms 以內。原本的設定備份在 `/etc/chrony/chrony.conf.env_cam_backup`。
之後在主電腦 `$S/pis.sh sync` 的表裡 `car` 那一行要是 ✔（< 5 ms）。

**Wi-Fi 省電要關掉**（不然 ping 會在 5–100 ms 之間跳，chrony 對不準），用 NetworkManager 設成永久（`iw ... set power_save off` 重開機或重連就失效）：

```bash
sudo nmcli connection modify <Wi-Fi 連線名字> 802-11-wireless.powersave 2     # 2 = 關; 名字: nmcli con show --active
sudo nmcli connection up <Wi-Fi 連線名字>                                      # 重連一次 (ssh 會斷幾秒)
iw dev <網卡, 例如 wlo1> get power_save                                        # Power save: off
```

## 檔案

| 檔案 | 做什麼 |
|---|---|
| `env_cam_car/bridge_node.py` | `env_cam_bridge`（見上面） |
| `env_cam_car/capture_pose.py` | `env_cam_capture_pose` |
| `env_cam_car/record_node.py` | `env_cam_record` |
| `env_cam_car/udp_protocol.py` | UDP 訊息格式。**跟 `pi/env_cam_pi/udp_protocol.py` 必須一模一樣**（有測試檢查） |
| `launch/bridge.launch.py` | 預設只收 `src/env_cam/config/env_cameras_real.yaml` 裡有的相機名字 |
| `setup/car_time.sh` | 一次性的對時設定 |

讀的共用設定檔：`src/env_cam/config/env_cameras_real.yaml`、`car_model_real.yaml`（主電腦校正完用 `pis.sh car-sync` 或 git 同步過來）。
