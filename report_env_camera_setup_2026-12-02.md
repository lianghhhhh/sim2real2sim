# 實體環境相機架設步驟：從拿到樹莓派與相機，到定位與導航跑起來

> 2026-12-02 · 程式碼在 [src/env_cam/](src/env_cam/)，依「在哪台機器上跑」分成 `pi/`、`car/`、`main_pc/` 三個資料夾
> **2026-12-15 更新**：相機名字定為 `cam0`–`cam7`、相機倒裝（`--rotate 180`）、8 台一起看（`pis.sh view`）、訓練與車型匯出的指令修正。改了什麼見**第 14 節**；每支程式的全部參數見各資料夾的 README
> **2026-12-21 更新**：對時改成「主電腦（Windows，192.168.76.2）當 NTP 伺服器，樹莓派和車都用 chrony 跟它對」，樹莓派不跑 PTP、`start` / `stop` 不用 sudo；YOLO 換成 `real_car_v2_320.onnx`；`pis.sh sync` 和車上 bridge 的 log 改成表格。改了什麼見**第 15 節**。下面提到 PTP 的地方是舊做法（`pis.conf` 的 `PI_PTP=on` 還能用）
> 前一份規劃：[report_env_camera_plan_2026-10-28.md](report_env_camera_plan_2026-10-28.md)
> 多相機定位本身（融合的原理）：[src/car_loc_multicam/README.md](src/car_loc_multicam/README.md)

---

## 0. 先看懂：三台機器各做什麼

### 0.1 整體流程

```
【樹莓派 ×8】 src/env_cam/pi           【車上電腦】 src/env_cam/car              【主電腦】 src/env_cam/main_pc
 每台只管自己那一顆相機                   定位 + 控制 (跟現在一樣)                    執行時只當時間基準
┌───────────────────────────┐          ┌──────────────────────────────┐         ┌─────────────────────┐
│ ① 拍照                     │          │ env_cam_bridge               │         │ NTP 伺服器 ──→ 樹莓派 │
│ ② 蓋時戳 = 曝光那一刻       │ UDP 框    │  收框 → /env_cam_i/car_bbox ─┐│         │ (chrony)  ──→ 車     │
│ ③ ROI: 車大概在畫面哪裡     │ ───────→ │                             ││         ├─────────────────────┤
│ ④ YOLO → 車的框 (像素)      │          │ 融合 (car_loc_multicam, 沒改) ←┘│         │ 架設時:              │
│ ⑤ 把框送給車               │ UDP 位置  │  + IMU + 輪速 + LiDAR         │         │  pis.sh 管 8 台樹莓派 │
│                           │ ←─────── │  → /fusion_loc/odom → MPC/Nav2 │         │  校正工具、訓練 YOLO  │
└───────────────────────────┘          └──────────────────────────────┘         └─────────────────────┘
            ↑                                         ↑                                    │
            └──────────── config/ 共用設定 (相機內外參、車型)：主電腦校正後送到兩邊 ──────────────┘
```

**分工的原則**：樹莓派只回答「車在**我的畫面**哪裡」（像素）；車上電腦把 8 台的答案和 IMU、輪速、LiDAR 合起來，回答「車在**地圖**哪裡」（公尺）。
所以樹莓派不需要 ROS、地圖、IMU，車上不需要 YOLO 和相機程式。

### 0.2 一幀影像從拍到用上的過程

| 時間 | 在哪 | 發生什麼 |
|---|---|---|
| t = 0 | 樹莓派 | 相機曝光。時戳記的就是這一刻（系統時鐘，chrony 跟主電腦差 < 0.1 ms） |
| +50–70 ms | 樹莓派 | YOLO 算完（Pi 5 CPU，320 模型 31 ms；2026-12-21 實測拍照到車上收到 58–68 ms），送出 UDP：`{相機名字, 曝光時刻, 框}`，約 200 bytes |
| +幾 ms | 車上 | bridge 收到，發 `/env_cam_i/car_bbox`，時戳還是**曝光時刻**（不是收到的時間） |
| 同時 | 車上 | 融合發現這是 ~0.1 s 前的量測：倒帶到那一刻、用框修正位置，再用 IMU / 輪速重新推回現在（倒帶重放，上限 0.4 s） |
| 每 50 ms | 車上 → 樹莓派 | bridge 把最新的融合位置回送給每台樹莓派，下一幀的 ROI 就用它 |

所以 YOLO 慢一點**不影響精度**，只要總延遲 < 0.4 s。真正重要的是**時戳準**，這就是為什麼要對時（chrony；舊做法是 PTP）。

### 0.3 【樹莓派】`src/env_cam/pi/`：拍照 + YOLO

| | |
|---|---|
| **做什麼** | 每一幀：① 拍照（1456×1088、固定 3 ms 短曝光，車在動不會糊；相機倒裝時 `--rotate 180` 先轉正）② 蓋曝光時刻 ③ ROI：用車上回送的位置 + 這台的內外參 + 車型，算出車在畫面哪裡，以它為中心裁一塊縮成模型的輸入大小（實體車：預測框 × 8 的視窗縮成 320×320，車約 40 px；Isaac 演練：× 18、512×512、車約 28 px）。還沒收到位置、或相機還沒校正時看整張 ④ YOLO ⑤ UDP 送框。**沒看到車也送一則空的**（融合靠它知道相機還活著） |
| **另外** | 預覽網頁 `http://<樹莓派 IP>:8080/`：即時畫面 + ROI（黃）/ 預測框（藍）/ YOLO 框（綠）+ 對焦數值；「存一張全解析度 PNG」給校正用。只在有人看時才壓 JPEG，幾個人一起看也只壓一次；`/stream.mjpg?scale=0.25&fps=2&focus=0` 給主電腦的 8 格總覽用 |
| **輸入** | 相機影像；車上回送的融合位置（UDP 47801）；`config/` 的內外參與車型；YOLO 模型 |
| **輸出** | UDP 框 → 車上 47800 |
| **不做** | 定位、ROS、IMU、地圖；也不知道其他 7 台 |
| **怎麼跑** | **每次手動啟動，用完停止**（樹莓派跟別人共用，不開機自動跑）：`~/env_cam/env_cam.sh start <模式>` / `stop`，或在主電腦用 `pis.sh start / stop` 一次操作 8 台。三種模式：`preview`（只開相機 + 網頁）、`detect`（平常）、`record`（detect + 每秒存 2 張照片，訓練 YOLO 用） |
| **對時** | 用樹莓派本來的 chrony（已經設成跟主電腦 192.168.76.2 對），不動它；`start` / `status` 印一行對時結果。（舊做法 `PI_PTP=on`：程式跑的時候暫停系統對時、跑 `ptp4l` + `phc2sys`，`stop` 時還原） |
| **需要裝什麼** | 不需要 docker、ROS、torch。只要 Pi OS 的 apt 套件（picamera2、OpenCV、numpy、PyYAML、linuxptp，大多已內建）+ 你自己的 venv 裡的 onnxruntime + 我的程式資料夾。全部在 `~/env_cam`，移除只要 `rm -rf ~/env_cam` |

主程式是 `pi/env_cam_pi/pi_main.py`。ROI 的程式（`roi.py`）是從 Isaac 上用的 `car_loc_multicam/detector_node.py` 搬過來的，規則完全一樣（有測試逐框比對）。
YOLO 只用 onnxruntime（`yolo_ort.py`），樹莓派不用裝 torch。檔案清單見 [src/env_cam/pi/README.md](src/env_cam/pi/README.md)。

#### 跟別人共用樹莓派和相機時要注意

| | |
|---|---|
| **裝了什麼** | `~/env_cam`（你的家目錄）＋ apt 補裝的套件（只是裝著，不會自己跑） |
| **不會改的** | 主機名稱、開機服務、別人的設定 |
| **跑的時候暫時改的** | 沒有（`PI_PTP=off`）。`PI_PTP=on` 時：系統對時服務暫停、改由 PTP 對時，`stop` 會開回來 |
| **相機一次只能一個程式用** | `start` 會先檢查，被別人佔著就不啟動（會列出是誰）。**用完一定要 `stop`**，相機才會還給別人 |
| **需要 sudo** | 不用（`PI_PTP=off`）。`PI_PTP=on` 時對時要：你的帳號 sudo 要密碼的話，`pis.sh start` 沒辦法替你打密碼，改用 `pis.sh start-tty`（一台一台問），或自己 ssh 進去跑 |
| **最重要：相機不能被動到** | 內參綁著**鏡頭的對焦和光圈**，外參綁著**相機裝的位置和角度**。別人轉了鏡頭、搬了相機、或把樹莓派換了位置，對應的校正就要重做（第 4 / 7 節）。最好在鏡頭和支架上貼「請勿調整」 |
| **名字跟著位置走** | `cam0` 是「裝在某個位置的那顆相機」。如果樹莓派之間互換位置，`pis.conf` 裡的 IP 要跟著換，或重做外參 |

### 0.4 【車上】`src/env_cam/car/`（ROS package `env_cam_car`）：收框 → 融合

| | |
|---|---|
| **做什麼** | `env_cam_bridge`：收 8 台的 UDP 框，發成 `/env_cam_0..7/car_bbox`（`cam0` → `/env_cam_0/car_bbox`，照 `env_cameras_real.yaml` 的 `detection_topic`；`frame_id` = `cam0`）。格式跟 Isaac 上的 `multicam_detector` **一模一樣**，所以融合程式完全不用改。同時把 `/fusion_loc/odom` 以 20 Hz 回送給每台送過框的樹莓派 |
| **融合** | 照舊用 `collect_all` / `sensor_mpc` / `nav_mpc` 開，多給 `detector:=false`（車上不跑 YOLO）和 `cameras_file:=` / `car_model_file:=`（讀實體相機的設定檔） |
| **輸入** | UDP 框（47800）；IMU、輪速、LiDAR（跟現在一樣） |
| **輸出** | `/env_cam_i/car_bbox`、`/fusion_loc/odom`、UDP 位置回送 |
| **監看** | bridge 每 5 秒印一行結論 + 每台一行的表：收到幾張/s、看到車的比例、**延遲**、YOLO、看整張還是 ROI。延遲 = 收到的時間 - 曝光時刻，正常 50–200 ms。負的或 > 0.5 s 代表對時壞了 |
| **架設時的兩個小工具** | `env_cam_capture_pose`（車停在標記點上，量它在地圖的位置）、`env_cam_record`（錄 LiDAR 位置 + 車框，給主電腦自動標注 / 檢查車型） |
| **對時** | chrony 只聽主電腦（`car/setup/car_time.sh` 設一次） |

bridge 不用設定樹莓派的 IP：它從收到的封包學會每台的位址。檔案清單見 [src/env_cam/car/README.md](src/env_cam/car/README.md)。

### 0.5 【主電腦】`src/env_cam/main_pc/`：時間基準 + 架設工具

| 什麼時候 | 做什麼 |
|---|---|
| **一直**（開機自動） | NTP 伺服器（Windows 的 W32Time）：樹莓派（有線，< 0.1 ms）和車（Wi-Fi，ms 等級）都用 chrony 跟它對。第 2.3 節設一次 |
| 每次用 / 架設 | `setup/pis.sh`：透過 ssh 一次操作 8 台樹莓派（安裝、部署、**start / switch / stop**、看狀態、檢查對時、收照片），設定在 `setup/pis.conf` |
| 跑的時候（想看畫面時） | `pis.sh view`：產生 8 格總覽網頁，瀏覽器直接連每台樹莓派的預覽串流（不經過車） |
| 校正 | `tools/`：棋盤格 → 內參；點地上的標記點 → 外參；標記點對到 LiDAR 地圖 |
| 訓練 YOLO | `tools/`：自動標注 → 訓練集 → `run.sh yolo ...` |
| 設備到之前 | `tools/sim_pis.sh`：在 Isaac 上開 8 個假樹莓派演練 |

**定位執行時，主電腦只需要開機、不要睡眠**（當時間基準），不用跑任何 ROS 程式。檔案清單見 [src/env_cam/main_pc/README.md](src/env_cam/main_pc/README.md)。

### 0.6 共用設定 `src/env_cam/config/` 與兩邊之間的約定

| 檔案 | 誰寫 | 誰讀 | 怎麼同步 |
|---|---|---|---|
| `env_cameras_real.yaml`（8 台的內外參） | 主電腦的校正工具 | 樹莓派（算 ROI）、車上（融合的視線量測、bridge 認相機名字） | `pis.sh deploy` → 樹莓派；`pis.sh car-sync` 或 git → 車 |
| `car_model_real.yaml`（車的 3D 外形） | 你（從 USD 匯出） | 樹莓派（算 ROI）、車上（融合） | 同上 |

**兩邊一定要對得上的三件事**：

1. **相機名字**：`cam0` ~ `cam7`，位置跟 Isaac 的 `env_cam_0` ~ `env_cam_7` 一一對應（2026-12-15 定案，對照表見 `src/env_cam/README.md`）。`pis.conf`、`env_cameras_real.yaml` 用同一組名字；框的 topic 沿用 Isaac 的 `/env_cam_i/car_bbox`（yaml 的 `detection_topic`）。
2. **UDP 訊息格式**：`udp_protocol.py` 在 `pi/` 和 `car/` 各有一份，**內容必須一模一樣**。改了一份要複製到另一份，測試會檢查。
3. **時鐘**：樹莓派和車都用 chrony 對到主電腦（`pis.sh sync` 檢查）。

### 0.7 原本的程式改了什麼

* `src/bringup_pkg/launch/collect_all.launch.py`：新增三個參數 `detector`（預設 `true`）、`cameras_file`、`car_model_file`（預設空字串 = Isaac 的設定）。
  **不給這三個參數時，行為跟以前完全一樣**。`sensor_mpc.launch.py` / `nav_mpc.launch.py` 在命令列給這三個參數也會傳下去。
* `real/scripts/sim2real2sim.sh`：預設的編譯清單多了 `env_cam_car`。
* 其他都是新檔案，放在 `src/env_cam/`。只有 `car/` 是 ROS package，其他資料夾都有 `COLCON_IGNORE`。

### 0.8 下面的步驟在哪台機器上做

每個指令區塊開頭都會標 **【主電腦】**、**【車上】**（`s2r_real` 容器裡）或 **【樹莓派】**。
主電腦的指令都在 repo 根目錄 `~/sim2real2sim` 執行，並先設好：

```bash
S=src/env_cam/main_pc/setup          # pis.sh 所在
T=src/env_cam/main_pc/tools          # 校正工具所在; 用 $T/run.sh 在 docker 裡跑 (主電腦的 Python 沒有 OpenCV)
```

| 步驟 | 主要在哪 |
|---|---|
| 1 設備到之前 | 主電腦（Isaac 演練） |
| 2 網路（路由器設固定 IP）與對時 | Wi-Fi 路由器管理頁、主電腦、車上 |
| 3 樹莓派安裝 | 主電腦（`pis.sh` 透過 ssh 操作樹莓派），或 ssh 進樹莓派 |
| 4 內參 | 樹莓派拍照、主電腦算 |
| 5 裝上天花板 | 現場 + 預覽網頁 |
| 6 標記點 → 地圖座標 | 車上量、主電腦算 |
| 7 外參 | 樹莓派拍照、主電腦算 |
| 8 車型 | 主電腦（Isaac） |
| 9 訓練 YOLO | 車上 + 樹莓派一起錄、主電腦標注與訓練 |
| 10 整合與驗證 | 車上看結果 |
| 11 導航 | 車上 |

資料（照片、錄影、標注）一律放在 `car_run_data/env_cam/`（在 .gitignore 裡，大檔不會進 git）。
`src/env_cam/config/` 的兩個設定檔**要進 git**。

---

## 1. 設備到之前

### 1.1 commit，讓車上拉得到

車上電腦用它自己那份 repo（`pis.conf` 的 `CAR_REPO`），所以要先 commit、push，再到車上 `git pull`。
車接上我們的路由器之後就沒有外網，那時改在主電腦用 `pis.sh net-shell car` 開的 shell 裡 `git pull`（第 2.2 節）。

### 1.2 在 Isaac 上演練整條流程（建議做）

`$T/sim_pis.sh` 會開 8 個「假樹莓派」：影像改從 Isaac 的 `/env_cam_i/rgb` 拿，其他部分（ROI、YOLO、UDP、bridge、融合 `detector:=false`）都是實體會跑的同一份程式。
跟原本的 `multicam_detector` 比一次，數字應該差不多。

**【主電腦】** ros2_node 容器裡（run_car.sh 那個），Isaac 開有 8 台相機的 stage 並按 Play：

```bash
cd /workspaces && colcon build --symlink-install --packages-select env_cam_car bringup_pkg && source install/setup.bash

# (a) 對照組: 原本的偵測節點
ros2 launch car_loc_multicam multicam_loc.launch.py evaluate:=true

# (b) 實體流程。terminal 1: 8 個假樹莓派 + bridge
ODOM=/multicam_loc/odom src/env_cam/main_pc/tools/sim_pis.sh
#              terminal 2: 融合, 不開偵測節點
ros2 launch car_loc_multicam multicam_loc.launch.py evaluate:=true detector:=false
```

* 每台假樹莓派的預覽網頁：`http://localhost:8080` ~ `8087`。
* 8 個程序同時跑 YOLO 太重的話，用 `N=4` 先跑 4 台。

> **這一步我沒有在 Isaac 上跑過。** 我驗證過的是：同一張影像，新的 ROI 程式跟 `detector_node` 給出一模一樣的框；
> 用假的 8 路影像跑 `sim_pis.sh` 時，8 個程序 + bridge 全部接得起來（見第 13 節）。

### 1.3 準備材料

| 項目 | 規格 / 說明 |
|---|---|
| microSD ×8 | 32 GB 以上，A1/A2 等級 |
| 棋盤格 | A3 印 10×7 格（**內角點 9×6**）、每格 4 cm，貼在平的硬板上。用游標卡尺量實際格寬 |
| 地面標記點 | 膠帶貼十字 + 編號紙，每 1–1.5 m 一個，鋪滿場地，大約 30–50 個 |
| 量測 | 雷射測距儀 + 長捲尺 |
| 車的停車記號 | 第 6 節用：量好車的軸距 L、輪距 T |

### 1.4 規劃 IP，填 `pis.conf`

> **實際使用的設定（2026-12-21）**：樹莓派 `cam0`–`cam7` = 192.168.76.10–17，車（`BRIDGE`）192.168.76.111，**主電腦 192.168.76.2**（原本 .100），見 `pis.conf`。
> 這一節和第 2 節的 192.168.1.x 是當初的範例規劃，照做時把網段換成 192.168.76.x（例如 `car_time.sh 192.168.76.2`）。

先決定每台機器的 IP（下面是預設的規劃），設備到了之後照**第 2.1 節**在 Wi-Fi 路由器上把這些 IP 綁死。
IP 跟這裡不一樣的話，改 [src/env_cam/main_pc/setup/pis.conf](src/env_cam/main_pc/setup/pis.conf)：

```
cam0 192.168.1.100      # ... 一直到 cam7; 第三欄可以寫那台的帳號 (共用的樹莓派帳號可能不一樣)
PI_USER=pi                   # 你在樹莓派上的帳號
BRIDGE=192.168.1.50          # 車上電腦 (樹莓派把框送到這裡)
CAR_USER=kros
CAR_REPO=/home/kros/sim2real2sim
MAIN_PC=192.168.1.10
PI_PTP=off                   # 2026-12-21 起: 樹莓派用本來的 chrony, 不跑 PTP (第 2.3 節)
PI_IFACE=eth0
PI_EXTRA_ARGS=--fps 10 --exposure-us 3000
MODEL=src/car_loc_camera/resource/best.onnx
```

---

## 2. 網路與對時

### 2.1 網路：Wi-Fi 路由器（還沒有 LTE）+ 每台機器固定 IP

#### 先看懂這個接法

```
學校 / 實驗室 Wi-Fi  )))  主電腦 Wi-Fi 網卡 wlp8s0      ← 只有主電腦能上外網 (走這裡)
                         主電腦 有線網卡 enp7s0 ──┐
                                                  ├── PoE+ 交換器 ──── 8 台樹莓派 (PoE 供電)
              Wi-Fi 路由器 LAN 埠 ────────────────┘
              Wi-Fi 路由器 WAN 埠: 空著 (以後有 SIM 卡, 再把 LTE 路由器接到這裡)
              Wi-Fi 路由器 5 GHz  )))  車
```

* **Wi-Fi 路由器**只負責「發 IP、讓主電腦 / 樹莓派 / 車在同一個網段 192.168.1.x」，沒有接外網。
* **執行時完全不用外網**：對時（主電腦 → 樹莓派 / 車）、樹莓派送框給車、融合、導航，全部在這個區網裡。
* **只有主電腦有外網**（它的 Wi-Fi 連學校網路）。樹莓派和車偶爾要上網（第一次安裝、`git pull`），就**透過 ssh 借主電腦的網路**，見第 2.2 節。

**為什麼要固定 IP**：`pis.conf`、樹莓派送框的目的地（`BRIDGE`）、車對時的主電腦位址都是寫死的 IP。
所以要在路由器上做「**DHCP 保留**」（也叫 位址保留 / 靜態 DHCP / 手動指定 IP）：路由器認每張網卡的 MAC 位址，永遠發同一個 IP 給它。
機器本身不用改網路設定，**對共用的樹莓派最不侵入**。

| 機器 | 怎麼連 | IP |
|---|---|---|
| Wi-Fi 路由器自己 | — | 192.168.1.1 |
| 主電腦 | 有線 `enp7s0` → PoE 交換器 | 192.168.1.10 |
| 車上電腦 | Wi-Fi（我們的路由器） | 192.168.1.50 |
| cam0 ~ cam7 | 有線 → PoE 交換器 | 192.168.1.100 ~ 107 |
| 其他（手機、筆電…） | 隨便 | 路由器自動發 192.168.1.150 ~ 199 |

> **主電腦只有一個有線網孔**（`enp7s0`，現在插學校網路、固定 IP 140.116.82.227）。照這個接法，它要改插交換器，
> 所以**這段期間別人連不到 140.116.82.227**；要換回去見步驟 2 最後。
> 之後加一張 Intel i210 網卡就不用換來換去：`enp7s0` 留給學校網路，i210 接交換器（PTP 也會比較準，第 2.3 節）。

#### 步驟 1：主電腦的 Wi-Fi 先連上學校網路

**【主電腦】**（現在有線還插著學校網路沒關係）：

```bash
nmcli device wifi list                               # 看得到學校的 Wi-Fi 名稱 = 無線網卡能用
nmcli device wifi connect "<學校 Wi-Fi 名稱>" --ask    # 或直接用右上角的網路選單連
```

要網頁登入的 Wi-Fi 就開瀏覽器登入。之後步驟 2 拔掉有線，靠的就是這條。

#### 步驟 2：主電腦的有線網卡改成「區網專用」

**【主電腦】** 先建一個新的有線設定（名字叫 `envcam-lan`），原本學校的設定 `netplan-enp7s0` 留著不動：

```bash
sudo nmcli con add type ethernet ifname enp7s0 con-name envcam-lan \
    ipv4.method auto ipv4.never-default yes ipv4.ignore-auto-dns yes ipv4.dhcp-timeout 15 \
    ipv6.method disabled connection.autoconnect yes connection.autoconnect-priority 10
```

* `ipv4.method auto`：IP 跟路由器要（步驟 6 會把它綁成 192.168.1.10）。
* `ipv4.never-default yes`：**最重要**。路由器沒接外網，但它還是會說「上網走我這裡」；
  Linux 預設有線優先，就會把上網的流量全送進這台沒外網的路由器 → 主電腦整台不能上網。這一行讓有線只管 192.168.1.x，上網照樣走 Wi-Fi。
* `ignore-auto-dns`：DNS 也不要用路由器的（它查不到東西）。

然後把主電腦的網路線**從牆上的網孔拔下來，插到 PoE 交換器**，再：

```bash
sudo nmcli con up envcam-lan
ip -br addr show enp7s0     # 要有 192.168.1.x (還沒做保留, 所以先是隨便一個, 例如 .15x)
ip route | grep default     # 只能有一條, 而且是 dev wlp8s0
ping -c 3 8.8.8.8           # 外網還是通的 (走 Wi-Fi)
```

> 學校 Wi-Fi 拿到的 IP（`ip -br addr show wlp8s0`）如果剛好也是 192.168.1.x，兩邊會打架。
> 那就把我們這邊全部改成 192.168.50.x：路由器 LAN（步驟 4）、`pis.conf`、第 2.3 節兩個指令的 IP 和網段，一起改。

**要換回學校的有線網路時**：網路線插回牆上，`sudo nmcli con up netplan-enp7s0`。
（下次開機它會先試 `envcam-lan`，15 秒拿不到 IP 就換回學校的設定。不想等就 `sudo nmcli con modify envcam-lan connection.autoconnect no`。）

#### 步驟 3：進 Wi-Fi 路由器的管理頁、選對模式

1. 路由器接上電源，**WAN 埠空著**；LAN 埠用網路線接 PoE 交換器。樹莓派**先不要接**（步驟 5 要一台一台接，才分得出誰是誰）。
2. 找路由器的位址：

   ```bash
   nmcli -f DHCP4 device show enp7s0 | grep -i routers     # routers = 192.168.x.1 就是它
   ```

   看不到的話，看**路由器底部的貼紙**（也寫了預設的管理密碼）。TP-Link 也可以開 `http://tplinkwifi.net`，ASUS 開 `http://router.asus.com`。
3. 瀏覽器開 `http://<那個位址>`。第一次進去會跑「設定精靈」，會要你設新的管理密碼（記下來）。
   * 精靈說「**偵測不到網路 / WAN 沒接**」→ 選「略過」「稍後設定」「手動設定」，**不用管它**，我們本來就沒接外網。
   * 問你**工作模式**時選「**無線路由器 / Router 模式**」。**不要**選 AP（存取點）、中繼（Repeater）、橋接（Bridge）模式：那些模式路由器不發 IP。
   * 問 WAN 連線類型就留「動態 IP（DHCP）」。

#### 步驟 4：設定網段 192.168.1.x 和 DHCP 範圍

各家選單名字不同，大概在這些地方（找不到就搜尋「<路由器型號> DHCP 保留」）：

| 品牌 | LAN 網段 | DHCP 範圍 / 保留 |
|---|---|---|
| TP-Link | 進階 → 網路 → LAN | 進階 → 網路 → DHCP 伺服器（位址保留 / Address Reservation） |
| ASUS | 進階設定 → 區域網路 → LAN IP | 進階設定 → 區域網路 → DHCP 伺服器（手動指定 IP 的 DHCP 清單） |
| 其他 | LAN 設定 / 區域網路設定 | DHCP 伺服器 / 靜態 DHCP / IP 與 MAC 綁定 |

1. **LAN IP** 設成 `192.168.1.1`、子網路遮罩 `255.255.255.0`。存檔後路由器會重開；
   主電腦跑 `sudo nmcli con up envcam-lan` 重新拿 IP，再開 `http://192.168.1.1` 回到管理頁。
2. **DHCP 伺服器**：開啟；起始 `192.168.1.150`、結束 `192.168.1.199`。
   這樣路由器自動發的 IP 永遠不會撞到我們保留的 .10 / .50 / .100–107。
   （少數路由器規定保留的 IP 必須在範圍內：那就把範圍設成 `192.168.1.10`–`192.168.1.199`，保留一樣有效。）

#### 步驟 5：查每台機器的 MAC 位址

MAC 長得像 `d8:3a:dd:12:34:56`。**要查「連到這個區網的那張網卡」的 MAC**：

| 機器 | 用哪張網卡 | 怎麼查 |
|---|---|---|
| 主電腦 | 有線 `enp7s0`（不是 Wi-Fi） | `ip -br link show enp7s0` 第三欄 |
| 車上電腦 | **Wi-Fi 網卡**（`wlan0` 或 `wlp...`） | 在車上 `ip -br link` |
| 樹莓派 | **有線 `eth0`**（不是 wlan0） | 見下面 |

**車**：車的 Wi-Fi 先連上我們路由器的 5 GHz（名稱、密碼在步驟 8 設，或先用貼紙上預設的）。
車上會顯示「沒有網際網路」，正常，不用管。

> **車上 Wi-Fi 的 MAC 不能是隨機的**，不然每次連線 MAC 都不一樣、保留就失效。Ubuntu 預設不會隨機，但確認一下：
>
> ```bash
> # 【車上】連上我們的 Wi-Fi 之後
> nmcli -f 802-11-wireless.cloned-mac-address con show "<Wi-Fi 名稱>"
> # 顯示 -- 或 permanent 就沒問題; 顯示 random / stable 的話:
> sudo nmcli con modify "<Wi-Fi 名稱>" 802-11-wireless.cloned-mac-address permanent
> ```

**樹莓派：一台一台接，順便貼名字。** 名字（cam0~7）跟著「天花板上的那個位置」走（外參是那個位置量的），所以：

1. 決定這台要裝在哪個位置 → 它就是 `camN`，**在樹莓派外殼上貼標籤**。
2. 只把這一台接上 PoE 交換器（接上就開機），等 1 分鐘。
3. 路由器管理頁的「**用戶端清單 / 已連線裝置 / Client List**」會多出一台（名稱通常是 `raspberrypi` 或它的 hostname），記下它的 **MAC** 和目前的 IP。
   Raspberry Pi 的 MAC 常見開頭：`d8:3a:dd`、`2c:cf:67`、`dc:a6:32`、`e4:5f:01`。
4. 想再確認：`ssh 你的帳號@目前的IP 'cat /sys/class/net/eth0/address; hostname'`。
5. 下一台，重複。

樹莓派如果**同時**連著別的 Wi-Fi（wlan0，可能是共用的人設的），不用動它；我們只用有線 eth0 的 IP（PTP 也走有線）。

把結果填進一張表（留著，樹莓派換位置時用得到）：

```
cam0  d8:3a:dd:xx:xx:xx  -> 192.168.1.100
cam1  ...                -> 192.168.1.101
...
主電腦      xx:xx:... (enp7s0) -> 192.168.1.10
車          xx:xx:... (Wi-Fi)  -> 192.168.1.50
```

#### 步驟 6：在路由器上加保留

DHCP 保留頁面每一筆填：**MAC 位址**、**IP 位址**（有「名稱 / 描述」欄就填 cam0 之類的）。
總共 10 筆：主電腦、車、8 台樹莓派。存檔（有的路由器要按「套用 / Apply」才生效）。

#### 步驟 7：讓每台機器換成新 IP

保留要等機器**下次跟路由器要 IP** 才生效：

| 機器 | 做法 |
|---|---|
| 主電腦 | `sudo nmcli con up envcam-lan` |
| 車 | Wi-Fi 關掉再打開 |
| 樹莓派 | 從 PoE 交換器拔掉網路線再插回去（=重開機）。有人在用的話就等他用完，或 `ssh ... sudo reboot` |

或者直接重開 Wi-Fi 路由器，大部分機器會自己重新要 IP。

#### 步驟 8：路由器的 Wi-Fi 設定（給車用）

| 設定 | 建議值 | 為什麼 |
|---|---|---|
| 頻段 | 車連 **5 GHz**；2.4 / 5 GHz 用**不同的 Wi-Fi 名稱**（關掉 Smart Connect / 頻段導向） | 5 GHz 延遲低、干擾少；分開名稱才能確定車在 5 GHz |
| 5 GHz 頻道 | 固定 **36 / 40 / 44 / 48** 其中一個，不要「自動」 | 52–144 是 DFS 頻道，偵測到雷達會停 1 分鐘換頻道，那 1 分鐘車就收不到框 |
| 車連哪個網路 | **主網路**，不要連「訪客網路 / Guest」 | 訪客網路會隔離裝置，車收不到樹莓派的 UDP |
| AP 隔離 / 無線隔離 | **關** | 同上 |
| 加密 | WPA2-PSK (AES) 或 WPA2/WPA3 | 車上的網卡一定支援 |

改了 Wi-Fi 名稱或密碼，車要重新連一次。

（選用）【車上】關掉 Wi-Fi 省電模式，延遲比較穩：`sudo iw dev <Wi-Fi 網卡> set power_save off`（重開機會恢復）。

#### 步驟 9：檢查

**【主電腦】**

```bash
ip -br addr show enp7s0                   # 192.168.1.10
ip route | grep default                   # 只有一條, dev wlp8s0
ping -c 3 192.168.1.50                    # 車
src/env_cam/main_pc/setup/pis.sh ping     # 8 台樹莓派都要 OK
ping -c 3 8.8.8.8                         # 主電腦的外網 (走 Wi-Fi)
```

**【車上】** `ip -br addr` 的 Wi-Fi 網卡要是 192.168.1.50；`ping -c 3 192.168.1.10`。

全部對了，第 1.4 節的 `pis.conf` 就不用改。哪台 IP 不一樣：先看路由器的保留那筆 MAC 有沒有打錯，再看那台有沒有重新要 IP（步驟 7）。

### 2.2 樹莓派和車要上網的時候：借主電腦的網路

樹莓派和車只連著我們的路由器，**沒有外網**。只有這幾件事要用網路，其他（`deploy`、`start`、`stop`、對時、跑定位）都不用：

| 什麼事 | 誰 | 怎麼做 |
|---|---|---|
| 第一次安裝（apt 補套件、pip 裝 onnxruntime） | 樹莓派 | **什麼都不用做**：`pis.sh setup` 發現樹莓派連不到外網，會自動借主電腦的網路 |
| `git pull`、裝 chrony（第 2.3 節） | 車 | `pis.sh net-shell car` 開一個可以上網的 shell，在裡面做 |
| 其他偶爾要上網的事 | 某台樹莓派 | `pis.sh net-shell cam0` |

**【主電腦】** 車上的例子：

```bash
src/env_cam/main_pc/setup/pis.sh net-shell car
# ---- 下面是在車上的 shell 裡 (提示字元變成車的) ----
cd ~/sim2real2sim && git pull
sudo -E bash src/env_cam/car/setup/car_time.sh 192.168.1.10     # sudo 要加 -E 才會帶著網路設定
exit
```

**原理**：主電腦開一個只給自己用的 proxy（`src/env_cam/main_pc/tools/net_proxy.py`），用 ssh 通道接到樹莓派 / 車上，
在那個 shell 裡 apt / pip / git 都經過主電腦出去。**`exit` 之後通道就關了，樹莓派 / 車上不留任何設定**。
這個方式不能用在 `docker pull`；車上的 docker image 已經有了，真的要 pull 就讓車的 Wi-Fi 暫時連學校網路。

**以後有 SIM 卡**：LTE 路由器的 LAN 埠接到 Wi-Fi 路由器的 WAN 埠就好，其他設定都不用改；那時樹莓派和車也能直接上網，`pis.sh setup` 會自動不借主電腦。

### 2.3 對時

> **2026-12-21 起的做法**：主電腦（Windows，192.168.76.2）當 NTP 伺服器，樹莓派和車都用 chrony 跟它對。
> 原本寫的 PTP（`main_pc_time.sh`）要 Linux 主電腦；主電腦是 Windows、指令在 WSL 裡跑時用不了（WSL 的網路是 NAT，樹莓派收不到 PTP）。
> 精度夠：樹莓派和車之間一定隔一段 Wi-Fi，誤差主要卡在那裡（約 1–5 ms，車速 1 m/s 時 5 mm），有線那段用 PTP 或 chrony 差別不大。
> 實測（2026-12-21）：樹莓派跟主電腦差 < 0.1 ms，車差 < 0.1 ms，bridge 延遲 58–68 ms。

**【主電腦，Windows】** 開 NTP 伺服器（系統管理員身分的 PowerShell，做一次）：

```powershell
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpServer /v Enabled /t REG_DWORD /d 1 /f
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\Config /v AnnounceFlags /t REG_DWORD /d 5 /f
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\Config /v LocalClockDispersion /t REG_DWORD /d 0 /f
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpClient /v SpecialPollInterval /t REG_DWORD /d 1024 /f
sc.exe config w32time start= auto
Restart-Service w32time
w32tm /config /update
New-NetFirewallRule -DisplayName "NTP server (env_cam)" -Direction Inbound -Protocol UDP -LocalPort 123 -Action Allow -Profile Any
```

* `AnnounceFlags 5`：宣告自己是可靠的時間來源，沒外網也照樣回答。
* `SpecialPollInterval 1024`：Windows 預設一週才跟網路對一次，宣稱的誤差會累積到好幾秒，chrony（上限 3 s）就不用它。
* 防火牆：區網那張網卡被歸成「公用」網路，要開 UDP 123 進來。
* 確認：`w32tm /query /status` 的 Root Dispersion 遠小於 1 s。

**【樹莓派】** 不用做：它們本來的 chrony 已經設成 `server 192.168.76.2`。`pis.conf` 的 `PI_PTP=off`（`deploy` 會寫進每台的 `env_cam.conf`），`start` 時只檢查、不動系統。

**【車上】**（主機上執行，不是容器裡）。車沒外網，chrony 要 apt 裝，所以從主電腦開借網路的 shell：

```bash
$S/pis.sh net-shell car                                                       # 【主電腦】會登入車上
sudo -E bash ~/sim2real2sim/src/env_cam/car/setup/car_time.sh 192.168.76.2    # -E: 帶著網路設定
sudo nmcli connection modify <Wi-Fi 連線名字> 802-11-wireless.powersave 2       # Wi-Fi 省電關掉 (永久)
sudo nmcli connection up <Wi-Fi 連線名字>
```

Wi-Fi 省電不關的話 ping 會在 5–100 ms 之間跳，chrony 對不準；`iw ... set power_save off` 重連就失效，要用 `nmcli` 設。

**【主電腦】** 檢查（主電腦要能免密碼 ssh 到車：`ssh-copy-id <CAR_USER>@192.168.76.111`）：

```bash
$S/pis.sh sync
```

印一張表：每台（加上車）跟主電腦差多少、合不合格（樹莓派 < 1 ms、車 < 5 ms），有問題時下面寫原因。欄位說明見 [src/env_cam/main_pc/README.md](src/env_cam/main_pc/README.md) 第 7 節。
最後的確認在第 10 節：車上 bridge 的延遲 50–200 ms。

**舊做法（Linux 主電腦 + PTP）**：主電腦 `sudo bash src/env_cam/main_pc/setup/main_pc_time.sh <網卡> 192.168.76.0/24`（PTP grandmaster + chrony server），`pis.conf` 改 `PI_PTP=on` + `deploy`；車上 `car_time.sh <主電腦 IP>`。
網卡沒有 PTP 硬體時戳時用軟體時戳（約 10–50 µs）。`start` / `stop` 要 sudo。

### 2.4 車上容器編譯 `env_cam_car`

**【車上】** 容器要編譯 `env_cam_car`：把現有的 `s2r_real` shell 全部關掉（容器才會重建，新的編譯清單才會生效），再執行 `real/scripts/sim2real2sim.sh`。
或者在容器裡直接編譯：

```bash
colcon build --symlink-install --packages-select env_cam_car bringup_pkg && source install/setup.bash
```

---

## 3. 樹莓派安裝（先弄好一台，再做其他 7 台）

樹莓派是共用的，所以這一節**只在你的家目錄裝東西，不改系統設定、不裝開機服務**。也不需要 docker。

### 3.1 前提

* 每台樹莓派上有你的帳號，而且主電腦可以**用 ssh 金鑰登入**（不用打密碼）：

  ```bash
  # 【主電腦】 (沒有金鑰就先 ssh-keygen -t ed25519)
  ssh-copy-id pi@192.168.76.10
  ```

* 你的帳號可以 `sudo`（對時要用）。要不要打密碼都可以，差別見第 0.3 節。
* 樹莓派跑的是 **64-bit 的 Raspberry Pi OS**（`uname -m` 要是 `aarch64`）。如果是新的、還沒有系統的樹莓派，就用 Raspberry Pi Imager 燒 Raspberry Pi OS Lite (64-bit)，進階設定裡設好帳號和 SSH 公鑰。
* 相機和 PoE HAT 已經裝好。還沒裝的話：PoE+ HAT 裝上 Pi 5；相機排線 **22 pin 那一端接 Pi 5 的 CAM/DISP 0**、15 pin 那一端接相機；拆掉鏡頭防塵蓋，鎖上 CS 鏡頭；網路線接 PoE 交換器的 PoE 埠。

### 3.2 安裝 + 部署

**【主電腦】**（`pis.sh` 透過 ssh 操作樹莓派）：

```bash
$S/pis.sh ping                    # cam0 要 OK
$S/pis.sh setup cam0         # 把 pi/setup/pi_install.sh 送過去跑: 補裝缺的套件、建 ~/env_cam 與 venv
$S/pis.sh deploy cam0        # 程式 + 共用設定 + 模型 + env_cam.sh + env_cam.conf -> ~/env_cam
```

`pi_install.sh` 最後會列出相機，**要看得到 imx296**。看不到的話，重插排線（方向、有沒有插到底）。
它也會告訴你 sudo 要不要密碼。

部署之後樹莓派上的樣子（全部在你的家目錄）：

```
~/env_cam/env_cam.sh        ← src/env_cam/pi/setup/env_cam.sh  (每次 start / stop 用這支)
~/env_cam/env_cam.conf      ← pis.sh deploy 依 pis.conf 產生 (名字、車的 IP、fps、曝光)
~/env_cam/env_cam_pi/       ← src/env_cam/pi/env_cam_pi        (樹莓派的程式)
~/env_cam/config/           ← src/env_cam/config               (內外參、車型)
~/env_cam/src/car_loc_multicam, car_loc_camera                (相機與車型的幾何模型, 沿用原本的)
~/env_cam/models/model.onnx ← pis.conf 的 MODEL
~/env_cam/venv/  logs/  run/  records/  snaps/  ptp4l.conf
```

### 3.3 第一次啟動、檢查

**【主電腦】**

```bash
$S/pis.sh start preview cam0    # 先檢查相機沒人用 -> 印對時結果 -> 開相機 + 預覽網頁
$S/pis.sh status cam0           # 在跑: preview; 對時 OK: 跟 192.168.76.2 差 +0.0xx ms
$S/pis.sh sync cam0             # 對時檢查表: 跟主電腦差 < 1 ms 是 ✔
```

瀏覽器開 `http://192.168.76.10:8080/`，要看得到畫面。8 台都開了之後可以用 `$S/pis.sh view` 一次看全部（第 5 節）。

`PI_PTP=on`（舊做法）而且 sudo 要密碼的話，`pis.sh start` 會失敗並提示你。這時改成：

```bash
$S/pis.sh start-tty preview cam0     # 【主電腦】一台一台問密碼
# 或自己 ssh 進去:
ssh pi@192.168.76.10
~/env_cam/env_cam.sh start preview        # 【樹莓派】
```

### 3.4 量 YOLO 在 Pi 5 上的速度

**【主電腦】**

```bash
$S/pis.sh switch detect cam0
$S/pis.sh logs cam0          # 看「推論 xx ms」, Ctrl-C 離開 (程式繼續跑)
```

這時車上的 bridge 還沒開，框送出去沒人收，沒關係。
`pis.conf` 的 `--fps` 設成「1000 / 推論 ms」再打八折，然後 `$S/pis.sh deploy` + `$S/pis.sh switch detect`。**每台 8–10 Hz 就夠了**。
現在的 `real_car_v2_320.onnx` 推論約 31 ms，`pis.conf` 設 `--fps 20`，8 台都跑得到 20 張/s（2026-12-21 實測；v1_320 是 29 ms）。
太慢（< 5 Hz）的話，先試著把模型匯出成 NCNN；再不行就要考慮 AI HAT+。

### 3.5 用完

**【主電腦】**

```bash
$S/pis.sh stop cam0          # 程式停掉 (相機還給別人); PI_PTP=on 時還會停 PTP、系統的對時服務開回來
```

### 3.6 其他 7 台

**【主電腦】**

```bash
for n in cam1 cam2 cam3 cam4 cam5 cam6 cam7; do $S/pis.sh setup $n; done
$S/pis.sh deploy
$S/pis.sh start preview           # 8 台同時; 每台印一行對時結果
$S/pis.sh status
```

---

## 4. 內參（每顆相機一次，**裝上天花板之前**做）

先決定光圈和對焦，再校正。**之後不能再轉鏡頭**，轉了就要重做內參和外參。

> **相機倒裝在天花板（畫面上下顛倒）的話：先在 `pis.conf` 的 `PI_EXTRA_ARGS` 加 `--rotate 180`，`deploy` 之後才拍內參照片。**
> 樹莓派一拿到影像就轉 180 度，之後的預覽、存照、錄影、ROI、YOLO 全部用轉正的畫面，所以 YOLO 不用重新訓練，外參也可以照樣用 Isaac 的範本當初始值。
> 如果內參已經在沒轉的照片上校正過：fx、fy、k1–k4 不變，改成 `cx = 1456 − cx`、`cy = 1088 − cy` 就好（不用重拍）。

**【主電腦】** 開預覽：

```bash
$S/pis.sh start preview cam0       # 已經在跑的話用 switch preview
```

**【樹莓派的預覽網頁】** `http://192.168.76.10:8080/`（cam1 是 .11，依此類推）

1. 光圈轉到中間（f/2.8–f/4）。
2. 對焦：對著約 3 m 外的東西，轉對焦環讓左上角的 `focus` 數字最大。2.8 mm 鏡頭的景深很深，對在 3 m 時從 0.5 m 到無限遠都清楚。
3. 對焦和光圈的螺絲**鎖緊**。
4. 拿棋盤格在相機前 0.5–1.5 m，每換一個位置 / 角度就按一次「存一張全解析度 PNG」，拍 20–30 張。
   * **四個角落和四個邊都要有**，板子要傾斜，整塊板子都要在畫面裡、不能糊。

**【主電腦】** 照片也存在樹莓派上，拉回來、校正、寫進 `config/env_cameras_real.yaml`：

```bash
$S/pis.sh fetch-snaps car_run_data/env_cam/intrinsics cam0
$T/run.sh calib_intrinsics.py --name cam0 --board 9x6 --square 0.040 \
    car_run_data/env_cam/intrinsics/cam0 --write
$S/pis.sh clear-snaps cam0
$S/pis.sh stop cam0                 # 這台今天不用了就停掉
```

**合格標準**：

* 重投影 RMS < 0.5 px
* 「畫面 4x4 區塊」那張表全是 `#`
* `cam0_undistorted.jpg`（右半邊是去畸變後的畫面）裡的直線是直的

8 顆都做完後，把 `src/env_cam/config/env_cameras_real.yaml` commit 起來。

---

## 5. 裝上天花板（現場 + 預覽網頁）

1. **位置照 Isaac 的配置**：四個角和四個邊的中點 (±4.73, ±3.19)、(±4.73, 0)、(0, ±3.19)，高 2.75 m，往場地中央斜拍（光軸往下約 17°）。
   實際裝的位置不一樣也沒關係，外參校正會量出真正的位置。
   **相機倒裝**（鏡頭朝下、畫面上下顛倒）：`pis.conf` 的 `PI_EXTRA_ARGS` 要有 `--rotate 180`，而且要在第 4 節拍內參**之前**就加（見第 4 節開頭）。
2. 用預覽網頁對準：相鄰相機的畫面要重疊 20–30%，場地的每一個地方至少 2 台看得到。
   **8 台一起看**：
   ```bash
   $S/pis.sh view                       # 預設每格 0.25 倍、2 fps; 對準時想看清楚可以 view 0.5 4
   xdg-open car_run_data/env_cam/pis_view.html
   ```
   每格是那台的即時畫面，點一下開那台的完整預覽頁。畫面方向要跟正著裝時一樣（遠處的牆在上面、靠近相機的地板在下面）；反過來 = 忘了 `--rotate 180`。
3. 支架鎖死。**相機動了就要重做外參**。
4. 如果畫面亮度一幀一幀跳（燈管閃爍）：`pis.conf` 改成 `--exposure-us 8333`，然後在**【主電腦】**跑 `$S/pis.sh deploy` 和 `$S/pis.sh switch preview`。

---

## 6. 世界座標：地上的標記點 → LiDAR 地圖座標

融合、Nav2、MPC 用的是 **LiDAR 地圖（`lab.yaml`）的 map 座標**，相機的外參必須跟它同一個座標系。
做法：先用捲尺量所有標記點，再讓車停在其中幾個點上，用 LiDAR 量它們在地圖的位置，兩者對起來。

### 6.1 貼標記點、用捲尺量座標（現場）

自己定一個「捲尺座標」（例如原點在牆角，x 沿著長邊的牆），寫成 `car_run_data/env_cam/markers_tape.csv`（格式見 `src/env_cam/config/markers_tape_example.csv`）。
**每台相機的畫面裡至少 8 個點**，分散在畫面的四個角落和中間。

### 6.2 車停在 4 個以上的點上，量 LiDAR 位置

「車停在點上」的意思：**標記點在四個輪子著地點的正中間**（= base_link），車頭朝捲尺座標的 +x。
在地上 (±L/2, ±T/2) 的位置用膠帶貼四個小記號，讓四個輪子各壓住一個。選 4 個以上、分散在場地四角的點。

**【車上】** terminal 1：只開「不含相機」的定位（LiDAR + IMU + 輪速）。`$REAL` 是實體車的參數組，後面還會一直用：

```bash
REAL="use_sim_time:=false imu_topic:=/imu/data joint_states_topic:=/wheel_feedback \
  gravity_mode:=complementary yaw_source:=gyro fusion_sigma_acc:=0.35 \
  map_path:=/s2r/src/car_loc_lidar/maps/lab.yaml \
  lidar_lock_see_through:=0.0 lidar_lock_residual:=0.06 lidar_lock_inlier:=0.80 fusion_lidar_sigma_max:=0.012"

ros2 launch bringup_pkg collect_all.launch.py $REAL camera:=false multicam:=false multicam_only:=false collector:=false
```

**【車上】** terminal 2：車停好一個點，就輸入那個點的編號：

```bash
ros2 run env_cam_car env_cam_capture_pose --out /s2r/car_run_data/env_cam/markers_car.csv
```

### 6.3 轉成地圖座標

**【主電腦】** 先把車上的 `markers_car.csv` 複製到主電腦的 `car_run_data/env_cam/`：

```bash
$T/run.sh markers_to_map.py --tape car_run_data/env_cam/markers_tape.csv \
    --car car_run_data/env_cam/markers_car.csv -o car_run_data/env_cam/markers_map.csv
```

**要看的數字**：

* 每點殘差 < 2 cm
* 「最佳比例」偏離 1 不超過 0.3%（超過代表捲尺量的有系統誤差）
* 「車頭 - 旋轉」每一點都差不多

---

## 7. 外參（相機裝好、標記點量好之後）

**【主電腦】**

```bash
$S/pis.sh start preview                             # 已經在跑就不用 (detect 也能存照片)
$S/pis.sh snap car_run_data/env_cam/extrinsics       # 每台存一張全解析度 PNG (場地上不要有人和車)
python3 $T/click_markers.py car_run_data/env_cam/extrinsics/*.png \
    --out car_run_data/env_cam/clicks --markers car_run_data/env_cam/markers_map.csv \
    --cameras src/env_cam/config/env_cameras_real.yaml
# 瀏覽器開 http://localhost:8765/ : 上面選相機, 左鍵點十字中心 -> 輸入編號 (放大 2-3x 再點)
#   灰色點 = 用目前 yaml 的外參預測的位置 (一開始是 Isaac 的範本), 幫你認編號
$T/run.sh calib_extrinsics.py --clicks car_run_data/env_cam/clicks \
    --markers car_run_data/env_cam/markers_map.csv --write
```

**合格標準**：

* 每台重投影 RMS < 2 px
* 相機位置的 z 大約 2.75 m
* `car_run_data/env_cam/clicks/camN_check.jpg` 裡，青色的 0.5 m 格線要貼著地面

這個檢查用的是融合同一份 `camera_model.py`，所以這裡對了，車上的融合就一定對得上。

**【主電腦】** 送到兩邊，再 commit：

```bash
$S/pis.sh deploy        # -> 樹莓派 (ROI 要用)
$S/pis.sh car-sync      # -> 車上 (融合要用); 或在車上 git pull
$S/pis.sh stop          # 今天不用了就停掉
```

---

## 8. 車型

`src/env_cam/config/car_model_real.yaml` **現在是 Isaac 的車型原封不動抄過來的**，實體車要重新匯出。

**【主電腦，Isaac】**

1. 開 `kros_car_real.usd`，手臂擺成實體車開車時的姿勢，按 Play 幾秒。
2. **先改匯出腳本的參數**：`src/car_loc_multicam/scripts/export_from_usd.py` 第 41 行的 `SCRIPT_EDITOR_ARGS` 預設帶 `--exclude grap,mesh_3`，會把夾爪和 LiDAR 圓盤排除，這是給 Isaac 的 YOLO 用的。
   **實體車的 YOLO 框包含夾爪、手臂和車頂黑板子**，所以暫時改成：
   ```python
   SCRIPT_EDITOR_ARGS = ['--out', '/tmp/car_loc_multicam_export_real']          # 不排除任何零件
   # LiDAR 圓盤如果被黑板子擋住、框不含它, 改成: [..., '--exclude', 'mesh_3']
   ```
   匯出完改回原本那行（Isaac 的流程還在用）。黑板子必須在 `kros_car_real.usd` 裡，沒有的話外形會比框小。
3. 打開 Physics 的 "Update to USD"，在 Script Editor 跑 `export_from_usd.py`（步驟見 [car_loc_multicam README](src/car_loc_multicam/README.md)「校正 / 換場景時要重做的事」）。
4. 把 `/tmp/car_loc_multicam_export_real/car_model.yaml` 複製成 `src/env_cam/config/car_model_real.yaml`，保留檔頭的說明，`points_shift` 先設 0。
5. `$S/pis.sh deploy` + `$S/pis.sh car-sync`。
6. （外參做好、錄過一段之後）用實際的框檢查車型對不對：
   ```bash
   $T/run.sh python3 src/car_loc_multicam/scripts/fit_car_model.py car_run_data/env_cam/rec_01.jsonl \
       src/env_cam/config/car_model_real.yaml --cameras src/env_cam/config/env_cameras_real.yaml
   ```
   `rec_01.jsonl` 是第 9.1 節 `env_cam_record` 錄的（框的相機名字是 `cam0`…，所以 `--cameras` 一定要給實體的設定檔）。它會印每台每個邊的偏差和建議的 `points_shift` / `edge_bias_px`。

---

## 9. 錄資料 → 自動標注 → 訓練實景 YOLO

`best.onnx` 是用 Isaac 的畫面訓練的，實景**一定要重新訓練**。

> 2026-12-10：已經有第一版實體車模型（用 Roboflow 手動標注、Stretch 512x512 訓練）。2026-12-11 起 `pis.conf` 的 `MODEL` 指向它的 320 版 `src/env_cam/models/real_car_v1_320.onnx`，
> 錄影上偵測率 ~100%（見第 13 節）。這一節的自動標注流程留給之後：模型在某些位置 / 光線（例如天花板的視角）認不好時，用它補資料重新訓練。
> 相機倒裝、加了 `--rotate 180` 之後畫面是轉正的，所以**倒裝本身不需要重新訓練**。
> 2026-12-17：裝上天花板後用 `pis.sh start record`（`--record-when all --record-hz 0.5`）錄了兩段，挑 600 張（每台 75 張，優先放 v1 認不好的：信心低、漏抓、誤判、場地上有人）手動標注，跟 v1 的 300 張一起訓練出 `real_car_v2_320.onnx`（Roboflow `real_car.v2i`，512 訓練、匯出 320 end-to-end）。2026-12-21 起 `pis.conf` 用它，說明見 `src/env_cam/README.md` 的 `models/`。這一節的自動標注流程還是留給之後（要先有外參）。
不用手動一張一張框：外參和車型準了之後，把車的 3D 外形用 LiDAR 的位置投影到照片上，就是標注。

### 9.1 錄（車上 + 樹莓派同時）

**【車上】** terminal 1：不含相機的定位

```bash
ros2 launch bringup_pkg collect_all.launch.py $REAL camera:=false multicam:=false multicam_only:=false collector:=false
```

**【車上】** terminal 2：bridge（讓樹莓派拿得到位置做 ROI）

```bash
ros2 launch env_cam_car bridge.launch.py
```

**【車上】** terminal 3：錄 LiDAR 位置

```bash
ros2 run env_cam_car env_cam_record --out /s2r/car_run_data/env_cam/rec_01.jsonl --ref /fusion_loc/odom
```

**【主電腦】** 樹莓派切到錄影模式：

```bash
$S/pis.sh start record          # 已經在跑的話: $S/pis.sh switch record
```

用鍵盤遙控把車開遍整個場地 10–15 分鐘：每個角落、靠近 / 遠離每台相機、各種車頭方向、原地轉，速度 < 0.5 m/s。

**【主電腦】** 錄完之後：

```bash
$S/pis.sh stop
$S/pis.sh fetch-records car_run_data/env_cam/records
# 把車上的 rec_01.jsonl 複製到主電腦的 car_run_data/env_cam/
$S/pis.sh clear-records
```

### 9.2 自動標注、人工檢查

**【主電腦】**

```bash
$T/run.sh autolabel.py --frames car_run_data/env_cam/records \
    --poses car_run_data/env_cam/rec_01.jsonl --out car_run_data/env_cam/autolabel
```

* 「沒有位姿」很多：照片（PTP）和車上（chrony）的時間對不起來。
* **翻一遍 `autolabel/review/`**：框要貼著車。整批往同一邊偏 = 外參或時間差；個別歪掉的，到 `autolabel/labels/` 刪掉那張的 .txt。

### 9.3 做訓練集、訓練、匯出

**【主電腦】**

```bash
$T/run.sh make_yolo_dataset.py car_run_data/env_cam/autolabel --out car_run_data/env_cam/yolo_ds
$T/run.sh yolo detect train model=yolo26n.pt data=car_run_data/env_cam/yolo_ds/data.yaml \
    imgsz=320 epochs=150 batch=32 scale=0.3 mosaic=0.5 project=car_run_data/env_cam/yolo_runs name=real02
$T/run.sh yolo export model=car_run_data/env_cam/yolo_runs/real02/weights/best.pt format=onnx imgsz=320 end2end=False
```

* 訓練集用的是**跟樹莓派執行時一模一樣的 ROI 縮放**（直接 import 樹莓派的 `roi.py`）。`make_yolo_dataset.py` 的預設值就是 `pis.conf` 的實體參數（畫布 320、`--roi-scale 8`、`--roi-min 320`，車在畫布裡約 40 px）；改了 `pis.conf` 的 ROI 參數或模型大小，這裡要給一樣的值（測試 `test_real_config_names` 會檢查兩邊一致）。
* 訓練和匯出的 `imgsz` 都是 320，跟畫布一樣大。
* 匯出要 `end2end=False`（一般輸出，程式自己做 NMS）：320 的 end-to-end 匯出在離線測試偵測率掉到 91–99%，一般輸出是 100%（2026-12-11）。`real_car_v1_320.onnx` 就是這樣匯出的。
* 想把 Roboflow 的手動標注（`real_car.v1i`）一起用：轉成 `images/` + `labels/` 的資料夾，跟 `autolabel` 一起當 `make_yolo_dataset.py` 的輸入。

部署：模型複製到 `src/env_cam/models/real_car_v2_320.onnx`（`car_run_data` 不在 git 裡），`pis.conf` 改成 `MODEL=src/env_cam/models/real_car_v2_320.onnx`，然後 `$S/pis.sh deploy` + `$S/pis.sh switch detect`。

---

## 10. 整合與驗證

### 10.1 開起來

**【車上】** terminal 1：

```bash
ros2 launch env_cam_car bridge.launch.py
```

**【車上】** terminal 2：所有定位一起跑，記 CSV。`$ENVCAM` 讓融合不開偵測節點、改讀實體設定檔，後面導航也用它：

```bash
ENVCAM="detector:=false cameras_file:=/s2r/src/env_cam/config/env_cameras_real.yaml \
  car_model_file:=/s2r/src/env_cam/config/car_model_real.yaml"
ros2 launch bringup_pkg collect_all.launch.py $REAL $ENVCAM camera:=false \
    output_dir:=/s2r/car_run_data csv_filename:=real_envcam_01.csv
```

**【主電腦】**

```bash
$S/pis.sh start detect          # 已經在跑的話: $S/pis.sh switch detect
```

### 10.2 看什麼

| 在哪 | 正常的樣子 | 不正常時 |
|---|---|---|
| 【車上】bridge 每 5 s 的 log | 第一行 ✔；每台 20/s（= `--fps`），**延遲 50–200 ms**；校正後「看哪裡」大多是 ROI | 那一行 ✘：延遲是負的或 > 0.5 s → 對時（`pis.sh sync`）；「沒收到過」/「斷線」→ 第 12 節 |
| 【主電腦】`$S/pis.sh logs camN`（樹莓派的輸出） | `roi` 佔大多數，「位置延遲」< 100 ms | 一直「沒收到融合位置」→ bridge 沒開 |
| 【車上】融合的 log | 閘門擋掉的框 < 5% | 擋很多：外參、車型或時間有問題 |
| Foxglove `/fusion_loc/markers` | 綠色視線都交在車上 | 某台一直是紅的 → 那台外參錯了 |

### 10.3 量精度、調車型

車停在場地 8–10 個不同的位置，每個位置停 5 秒。

**【車上】**

```bash
ros2 run env_cam_car env_cam_record --out /s2r/car_run_data/env_cam/static_01.jsonl \
    --ref /lidar_loc/odom --est /multicam_loc/odom
```

**【主電腦】**

```bash
$T/run.sh python3 src/car_loc_multicam/scripts/fit_car_model.py \
    car_run_data/env_cam/static_01.jsonl src/env_cam/config/car_model_real.yaml \
    --cameras src/env_cam/config/env_cameras_real.yaml      # 不給會讀 Isaac 的相機 (名字 env_cam_N, 對不上 cam0..)
```

它會印每台每個邊的偏差、建議的 `edge_bias_px`，以及多相機反推的位置跟 LiDAR 比（LiDAR 本身有 1–2 cm 的誤差）。
車停著時固定偏向某個方向的話，調 `car_model_real.yaml` 的 `points_shift`。

### 10.4 延遲

車用固定速度直線來回開幾趟，比較 CSV 裡 `mc_`（只用相機）跟 `lid_` 的位置：

* 去程和回程，相機都落後 LiDAR → 延遲沒補到，`bbox_extra_delay` ≈ 落後距離 / 速度。
* 去程和回程偏向同一個方向 → 是固定偏移（車型），不要用 `bbox_extra_delay` 去補。

---

## 11. 接上導航

**【車上】** terminal 1：

```bash
ros2 launch env_cam_car bridge.launch.py
```

**【車上】** terminal 2（sensor_mpc / nav_mpc 的輪速參數名字是 `wheel_feedback_topic`，不是 `joint_states_topic`）：

```bash
ros2 launch nav_mpc_pkg nav_mpc.launch.py use_sim_time:=false \
    imu_topic:=/imu/data wheel_feedback_topic:=/wheel_feedback \
    gravity_mode:=complementary yaw_source:=gyro fusion_sigma_acc:=0.35 \
    map_path:=/s2r/src/car_loc_lidar/maps/lab.yaml \
    lidar_lock_see_through:=0.0 lidar_lock_residual:=0.06 lidar_lock_inlier:=0.80 fusion_lidar_sigma_max:=0.012 \
    multicam:=true $ENVCAM gt_topic:=/none
```

其他參數（目標、MPC 設定）跟 `nav_lab_12` 那次一樣。

### 每次使用的順序

**開始**

1. **【主電腦】** 開機、不要睡眠。NTP 伺服器（W32Time）是 Windows 的服務，會自動起來。
2. **【主電腦】** `$S/pis.sh ping`：8 台都在。
3. **【主電腦】** `$S/pis.sh start detect`：每台先檢查相機有沒有人用、印一行對時結果，然後開始。
4. **【主電腦】** `$S/pis.sh status`：8 台都在跑 detect、「對時 OK」；`$S/pis.sh sync`：樹莓派和車都是 ✔。想看畫面：`$S/pis.sh view`，瀏覽器開 `car_run_data/env_cam/pis_view.html`。
5. **【車上】** 開機 → 進 `s2r_real` 容器 → bridge → 定位 / 導航。
6. **【車上】** 看 bridge 的 log：第一行是 ✔、8 台都有，延遲 50–200 ms。

**結束（一定要做，樹莓派是共用的）**

1. **【車上】** 停掉導航 / 定位 / bridge（Ctrl-C）。
2. **【主電腦】** `$S/pis.sh stop`：程式停掉（相機還給別人）。
3. **【主電腦】** `$S/pis.sh status`：8 台都「沒在跑」。

不用主電腦的話，也可以每台 ssh 進去手動跑：

```bash
ssh pi@192.168.76.10
~/env_cam/env_cam.sh start detect      # 開始 (會問 sudo 密碼的話照打)
~/env_cam/env_cam.sh status
exit                                   # 程式繼續跑 (nohup)
# ... 用完 ...
ssh -t pi@192.168.76.10 '~/env_cam/env_cam.sh stop'
```

---

## 12. 疑難排解

| 症狀 | 問題在哪台 | 處理 |
|---|---|---|
| `pis.sh ping` 某台不通 / IP 不對 | 路由器 / 那台機器 | 路由器「用戶端清單」看它現在拿到什麼 IP；保留那筆的 MAC 有沒有打錯（要是 eth0 的）；那台有沒有重新要 IP（第 2.1 節步驟 7） |
| 車的 IP 一直變 | 車 | Wi-Fi MAC 是隨機的（第 2.1 節步驟 5 的 `cloned-mac-address`）；或車連到別的 Wi-Fi（學校的、訪客網路） |
| 主電腦接上交換器之後不能上網 | 主電腦 | `ip route \| grep default` 有走 enp7s0 的那條 → `envcam-lan` 沒設 `never-default`（第 2.1 節步驟 2）；Wi-Fi 沒連上或要網頁登入 |
| `pis.sh setup` 說「主電腦自己也連不到外網」 | 主電腦 | 同上：先讓主電腦 `ping 8.8.8.8` 通 |
| 車 / 樹莓派 `git pull`、`apt` 連不到 | 車 / 樹莓派 | 它們本來就沒外網：在 `pis.sh net-shell car`（或 `net-shell 名字`）裡做；`sudo` 要加 `-E` |
| `pi_install.sh` 最後看不到相機 | 樹莓派 | 排線方向或沒插到底（Pi 5 用 22 pin 那一端）。重開機再試 `rpicam-hello --list-cameras` |
| 預覽網頁打不開 | 樹莓派 | `$S/pis.sh status`：沒在跑就 `start`；有在跑就 `$S/pis.sh logs` 看錯誤（還沒 deploy？yaml 寫壞了？） |
| `start` 說「相機正在被別的程式使用」 | 樹莓派 | 別人在用相機（會列出使用者和程式）。請對方關掉，或改時間 |
| `start` / `stop` 說需要 sudo 密碼 | 樹莓派 | 只有 `PI_PTP=on` 才要 sudo：`pis.conf` 改 `PI_PTP=off` + `deploy`；或用 `pis.sh start-tty` / `stop-tty` |
| `pis.sh sync` 有 ✘「連不到 192.168.76.2」 | 主電腦 | Windows 的 NTP 伺服器沒開或防火牆擋 UDP 123（第 2.3 節）；`w32tm /query /status` |
| `pis.sh sync` 的「最壞情況」好幾秒、樹莓派不用主電腦 | 主電腦 | W32Time 太久沒對時、宣稱的誤差累積（chrony 超過 3 s 就不用）：`SpecialPollInterval` 改 1024、`LocalClockDispersion` 0（第 2.3 節） |
| 樹莓派 `start` 印「!! 對時差太多」/「chrony 還沒對上」 | 樹莓派 / 主電腦 | 主電腦關機或睡眠了？`pis.sh sync` 看；剛對上的話等 1 分鐘 |
| 車 ping 一下 5 ms 一下 100 ms | 車 | Wi-Fi 省電：`nmcli connection modify <連線> 802-11-wireless.powersave 2`（`car/README.md`） |
| `start` 說「90 s 還沒對上」 | 主電腦 / 網路 | 主電腦的 `env-cam-ptp4l-gm` 有沒有開？`pis.sh sync` 看 offset。程式還是會開，但時戳可能不準 |
| 忘了 `stop` 就走了 | 樹莓派 | 程式和 PTP 會一直跑、系統對時一直暫停。下次 `pis.sh stop` 就會全部還原 |
| ptp4l 一直 LISTENING（`env_cam.sh sync`） | 主電腦 / 網路 | 主電腦的 `env-cam-ptp4l-gm` 有沒有開？防火牆（`sudo ufw allow 319:320/udp`）？ |
| 時鐘差 37 s | 主電腦 + 樹莓派 | 一邊硬體時戳、一邊軟體時戳。換成都用硬體時戳的網卡 |
| bridge「還沒有任何樹莓派送框過來」 | 樹莓派 → 車 | `pis.conf` 的 BRIDGE IP 對嗎（改了要 deploy + switch）？樹莓派有 `start detect` 嗎？【車上】`sudo tcpdump -n udp port 47800` 看有沒有封包 |
| bridge「不認得的相機名字」/ `pis.sh deploy` 說名字不在 `env_cameras_real.yaml` 裡 | 設定檔 | `pis.conf` 第一欄跟 yaml 的 `name` 要一樣（`cam0`–`cam7`）。改好後 `deploy` + `switch` |
| 預覽畫面上下顛倒 | 樹莓派 | 相機倒裝但 `PI_EXTRA_ARGS` 沒有 `--rotate 180`。加上之後**內參要用轉正後的照片重做**，或照第 4 節開頭換算 cx、cy |
| `pis.sh view` 的格子一直是黑的 /「連不到」 | 主電腦 / 樹莓派 | 那台沒在跑（`pis.sh status`）；主電腦不在 192.168.76.x 網段上（`envcam-lan` 沒接上） |
| `fit_car_model.py` 什麼都對不上 | 主電腦 | 沒給 `--cameras src/env_cam/config/env_cameras_real.yaml`，讀到 Isaac 的相機（名字 `env_cam_N`） |
| bridge 延遲 > 0.5 s 或負的（那一行 ✘） | 車 / 樹莓派 | `pis.sh sync` 看哪台沒對上（車上 chrony 沒對到主電腦？）；或樹莓派 YOLO 太慢（降 `--fps`） |
| 樹莓派一直「沒收到融合位置」 | 車 | bridge 沒開，或融合沒在發 `/fusion_loc/odom` |
| 偵測率低（車明明在畫面裡） | 樹莓派 | 模型還是 Isaac 的 → 第 9 節；畫面太暗 → 看預覽網頁 |
| 融合把某台的框都擋掉 | 設定檔 | 那台的外參錯了（相機被撞過？）→ 重做第 7 節 |
| 慢速轉彎時差 3–4 cm | 融合 | Isaac 上就有、原因還沒找到（car_loc_multicam README「已知的限制」），不是這次的程式造成的 |

---

## 13. 我驗證了什麼、沒驗證什麼

### 已驗證（2026-12-02，全部在 docker 裡；照新的 pi / car / main_pc 結構重跑過）

| 項目 | 結果 |
|---|---|
| 離線測試 `src/env_cam/test/test_env_cam_real.py`（12 項，Humble 容器） | 全部通過 |
| 樹莓派的 ROI 程式 vs 原本的 `detector_node`：40 個場景 | 框完全一樣（差 < 0.001 px） |
| 樹莓派的 onnxruntime YOLO vs ultralytics | 中心差 < 1 px、信心差 < 0.02 |
| 兩份 `udp_protocol.py`（pi / car） | 內容相同 |
| 車上的 bridge：UDP 框 → topic、位置 → UDP 回送 | 通過 |
| 共用樹莓派的操作：照 `deploy` 的結構放一份「假樹莓派」（`~/env_cam`），用假的 sudo / ptp4l / phc2sys / systemctl 跑 `env_cam.sh start → status → start（被拒）→ switch → stop` | 系統對時暫停、等 PTP 鎖定後才開程式；換模式時 PTP 不斷；`stop` 後程式與 PTP 都停掉、對時服務還原、沒有殘留程序；找得到設定檔和模型，框有送出 |
| `sim_pis.sh`：8 個樹莓派程式 + bridge，假的 8 路影像 + 假的融合位置，40 s | 每台 188 則全部送到；收到位置後全部改用 ROI；年齡 20–30 ms；框的中位誤差 1.4 px |
| 車上的 package 在 Jazzy（kros-car-new:mpc）編譯；colcon 只找到 `env_cam_car` | 通過；bridge 自動讀到 `src/env_cam/config` 的相機名字 |
| `collect_all detector:=false cameras_file:=...` / 經過 `sensor_mpc` | 沒有偵測節點；融合讀到 `src/env_cam/config/env_cameras_real.yaml` |
| 內參、外參、標記點、自動標注、訓練集的工具（合成資料 + 完整命令列） | 見各測試；外參的相機位置誤差 < 2 cm |

* **沒外網時借主電腦的網路**（2026-12-03）：做了一個連不到外網的假樹莓派（docker 隔離網路 + sshd），`pis.sh setup` 自動走 ssh 通道 + `net_proxy.py` 完成 apt 和 pip（onnxruntime）安裝；`pis.sh net-shell car` 裡 https 通；結束後主電腦沒有殘留的 proxy，假樹莓派上也沒有留下 proxy 設定。

### 2026-12-10 在實機驗證（cam5，Pi 5；用 `test_real_yolo/pi_camera.py`、`pi_video.py`、`bench_pi.py`，不是 env_cam.sh）

| 項目 | 結果 |
|---|---|
| 實體車模型 `src/env_cam/models/real_car_v1_512.onnx`（YOLO26n 512，Roboflow Stretch 512x512 訓練） | 跟 `yolo_ort.py` 相容（輸入輸出跟舊模型一樣）；ONNX 與 PyTorch 輸出一致 |
| Stretch 訓練 vs env_cam 的 letterbox / ROI 畫布（主電腦，錄影 299 幀） | 三種都認得 298–299/299，conf 0.94，框邊差 1–2 px → **不用改程式，也不用重新訓練** |
| Pi 5 推論速度（樹莓派閒著） | 4 執行緒 72–75 ms，3 → 78，2 → 100，1 → 175；`--fps 10` 跟得上，曝光到出結果約 100 ms |
| 樹莓派上有別人的程式（cam5 的 `skeleton-edge-node.service`，開機自動跑、佔 ~2.3 核、還開著相機） | 4 執行緒 + spinning 變成 266 ms；2 執行緒 133 ms。`yolo_ort.py` 改成預設不 spinning，`env_cam.sh start` 會警告吃 CPU 的程式 |
| picamera2 設定（`queue=False`、`FrameDurationLimits`、固定曝光 + 自動增益、`RGB888`） | 跟 `sources.py` 一樣的設定在實機開得起來，畫面顏色正確；暗的時候增益會到 15.7（雜訊多） |
| `SensorTimestamp` 的時鐘 | 拿 CLOCK_BOOTTIME 減它得到 ~100 ms（= 推論 75 + ~25），跟 BOOTTIME 一致 |
| `pipewire` / `wireplumber` 開著 `/dev/media*` | 不會擋住 picamera2；`env_cam.sh` 的相機檢查改成不算它們 |
| 實體車模型的框 | 包住整台車：夾爪、手臂、車頂的黑板子都在框裡 → 車型匯出時不要排除夾爪（見 `car_model_real.yaml` 檔頭） |
| **2026-12-11：改用 320 輸入**（同一個 `best.pt` 匯出 `real_car_v1_320.onnx`，不重新訓練） | 實體車在原圖約 92×73 px，縮到 320 整張還有約 20 px。錄影離線：偵測到 100%，中心跟 512 差 1–3 px。Pi 5（4 執行緒）推論 29 ms（p95 35），`--fps 24` 跑到 23.5 fps，曝光到出結果 52 ms（512 是 10 fps、100 ms），溫度到約 60 °C |
| 320 用一般輸出（程式做 NMS），不用 end-to-end | 320 的 end-to-end 匯出在離線測試偵測率掉到 91–99%，一般輸出 100%；`yolo_ort.py` 兩種都吃，NMS 約 0.2 ms |
| 實體車的 ROI 參數 | 原本的 `--roi-scale 18 --roi-min 512` 是照 Isaac 的車（~28 px）訂的；實體車 92 px × 18 比整張圖還大，等於整張外面補灰，車只剩 ~18 px（中心誤差 p95 7.7 px）。改成 `--roi-scale 8 --roi-min 320`：車約 40 px，中位數 0.9 px、p95 1.6 px（預測偏半台車也一樣）。寫在 `pis.conf` 的 `PI_EXTRA_ARGS`，`pi_main` 的預設值不動（`sim_pis.sh` 還在用） |
| 程式修改 | `pi_main --imgsz` 預設 0 = 照模型（之前預設 512，換 320 模型會直接報錯）；相機的 `calib.status` 還是 `template_from_isaac` 時 `pi_main` 不做 ROI（不然視窗開在錯的地方，偵測會掉到每秒一次），`env_cam_bridge` 會警告融合用的外參是假的 |

### 2026-12-15 重新全部測過（docker；樹莓派這天連不到，沒有實機）

| 項目 | 結果 |
|---|---|
| 離線測試 `src/env_cam/test/test_env_cam_real.py`（14 項，新增 `test_real_config_names`、`test_bridge_udp_real_names`） | 全部通過 |
| 實體設定的一致性（`test_real_config_names`） | `env_cameras_real.yaml` 是 `cam0`–`cam7`，位置和角度跟 Isaac 的 `env_cam_0`–`7` 一樣，topic 都是 `/env_cam_i/car_bbox`；`pis.conf` 的名字都在 yaml 裡；`make_yolo_dataset.py` 的預設 ROI 參數 = `pis.conf` 的 |
| **整條流程**（實體名字）：錄好的行車影片當 `cam0` → `pi_main --rotate 180`（`real_car_v1_320.onnx`、`--roi-scale 8 --roi-min 320`、15 fps、同時錄影 + 開預覽）→ UDP → bridge（讀 `env_cameras_real.yaml`）→ `/env_cam_0/car_bbox` | 送出 150 則、topic 收到 150 則、150 則都有框、`frame_id` = `cam0`；bridge 顯示 `cam0: 15.0/s 偵測 100%`；錄了 19 張 `cam0_<秒>_<奈秒>.jpg`；總覽用的串流（0.25 倍）是 364×272；`status.json` 允許跨網域 |
| `--rotate 180` | 合成影像：存下來的照片確實轉了 180 度；主電腦上 `cv2.flip` 每幀 0.09 ms（numpy 反向切片要 4.3 ms，所以用 OpenCV）。320 模型在轉過的行車影片上也是 100% 偵測（只測了前 40 幀） |
| 預覽多人共用壓縮 | 3 個總覽格 + 1 個完整頁同時看：壓了 15 次 JPEG（不共用要 24 次）；大小、fps 照參數。每幀成本（主電腦）：總覽格 1.4 ms、完整頁（含對焦值）2.9 ms |
| `pis.sh view` | 產生 8 格的 `pis_view.html`，每格指向 `http://192.168.76.1x:8080/stream.mjpg?scale=0.25&fps=2&focus=0` |
| `pis.sh deploy` 的名字檢查 | 名字不在 yaml 裡 → 停下來並列出 yaml 裡有的名字；名字對 → 通過，繼續 ssh |
| 車上的 package 在 Jazzy（`kros-car-new:mpc`）編譯 | 通過；`env_cam_bridge` / `env_cam_capture_pose` / `env_cam_record` + `bridge.launch.py` 都在 |
| 所有 shell 腳本 `bash -n` | 通過（`pis.sh`、`main_pc_time.sh`、`run.sh`、`sim_pis.sh`、`env_cam.sh`、`pi_install.sh`、`car_time.sh`） |
| `fit_car_model.py --help`、`make_yolo_dataset.py --help` 在 `run.sh` 的容器裡 | 跑得起來；訓練集預設 320 / 8 / 320 |

### 沒驗證（拿到設備才能確定）

* **2026-12-15 的修改都還沒在實機上跑**：`--rotate 180` 在 Pi 5 上的耗時（估計 1–2 ms/幀）、8 台同時開總覽頁時 YOLO 的推論時間有沒有變（估計總覽格佔不到一個核心的 2%）。

* 第 2.1 節的路由器設定是通用步驟，**沒有在你的路由器上做過**，選單名稱可能不一樣；`envcam-lan` 的 nmcli 指令也還沒在主電腦上實際跑（會改網路設定，留給你做）。
* ~~Pi 5 CPU 跑 YOLO26n（512）的速度~~：2026-12-10 實測 72–75 ms；2026-12-11 改 320 是 29 ms（見上表）。
* 320 + `--fps 20` 長時間跑（10 分鐘以上）會不會過熱降頻；320 模型 2 執行緒的速度。
* 320 在畫面角落、最遠處、光線變化下的偵測率（目前只有一段錄影、一台相機的角度）。
* **`SensorTimestamp` 代表曝光的哪一刻**：程式假設是「曝光結束」。曝光 3 ms 時猜錯也只差 1.5 ms。
* ~~picamera2 的實際行為~~：2026-12-10 用同樣的設定在實機跑過（見上表）；`env_cam_pi.pi_main` 本身還沒在實機跑。
* 樹莓派和主電腦的網卡有沒有 PTP 硬體時戳。
* `pi_install.sh` / `env_cam.sh` 還沒在真的 Pi 上跑過（PTP、sudo、`fuser` 檢查相機都是模擬的），第一台請盯著輸出看。
* 相機被佔用的檢查：看別的使用者的程序需要 sudo；不能 sudo 時可能看不到，那時程式本身開相機會失敗（`pis.sh logs` 看得到）。
* Isaac 上的整條演練（第 1.2 節）我沒有跑。
* 自動標注的準度取決於 LiDAR 定位（1–2 cm）和兩邊的對時，review 那一步不能省。

---

## 14. 2026-12-15 改了什麼

### 程式

| 檔案 | 修改 |
|---|---|
| `src/env_cam/config/env_cameras_real.yaml` | 相機名字 `env_cam_0`–`7` → **`cam0`–`cam7`**（= `pis.conf` 的名字，位置跟 Isaac 一一對應），每台加 `detection_topic: /env_cam_i/car_bbox`（topic 跟 Isaac 一樣，融合、`calibrate_env_pkg`、`record_bbox.py` 都不用改）。內外參還是 Isaac 的範本 |
| `src/env_cam/pi/env_cam_pi/pi_main.py` | 新增 `--rotate 0\|180`：相機倒裝時拿到影像就轉 180 度（`cv2.flip`），預覽、存照、錄影、ROI、YOLO 全部用轉正的畫面 |
| `src/env_cam/pi/env_cam_pi/preview.py` | 串流可以帶參數 `/stream.mjpg?scale=&fps=&focus=0`；同一種串流每幀只壓一次 JPEG（多人看不會加倍）；`status.json` 允許跨網域讀取 |
| `src/env_cam/main_pc/tools/pis_view.py`（新） | 產生 8 格總覽網頁 |
| `src/env_cam/main_pc/setup/pis.sh` | 新增 `view [scale [fps]]`；`deploy` 先檢查名字都在 `env_cameras_real.yaml` 裡（`PIS_FORCE=1` 硬部署）；`snap` 可以指定名字 |
| `src/env_cam/main_pc/tools/make_yolo_dataset.py` | 預設值從 Isaac 的（畫布 512、ROI 18 / 512）改成實體的（**320、8 / 320**），跟 `pis.conf` 一致；抽出 `build_parser()` 給測試用 |
| `src/env_cam/test/test_env_cam_real.py` | 新增 `test_real_config_names`（名字、topic、`pis.conf`、訓練集預設值一致）、`test_bridge_udp_real_names`（`cam5` → `/env_cam_5/car_bbox`）；Isaac 的訓練集測試改成明確給 Isaac 的參數。共 14 項 |
| 程式註解、`udp_protocol.py`（兩份一起改，仍然相同）、`record_node.py`、`calib_intrinsics.py`、`click_markers.py`、`autolabel.py`、`envcam_yaml.py`、`run.sh`、`sources.py`、`env_cam.sh`、`pi_install.sh` | 範例裡的實體相機名字 `env_cam_0` → `cam0`（只改說明文字，沒改行為） |
| `src/env_cam/README.md`、`pi/README.md`、`car/README.md`、`main_pc/README.md` | 重寫：從零到跑起來的順序、相機名字與位置對照、`config/` 和 `models/` 說明、每支程式的用法與全部參數、測試怎麼跑 |

`pis.conf` 沒有改（名字 `cam0`–`cam7` 和 192.168.76.x 是你改的）。

### 這份報告

| 章節 | 修改 |
|---|---|
| 開頭 | 加 2026-12-15 更新說明 |
| §0.3–0.6 | ROI 的描述改成實體車的參數（320、× 8、車約 40 px）；`--rotate 180`；預覽串流參數；bridge 的 topic / `frame_id`；主電腦多了 `pis.sh view`；相機名字約定（`cam0`–`cam7` ↔ `env_cam_0`–`7`） |
| §1.4 | 註明實際用的 IP 是 192.168.76.x（車 .111、主電腦 .100），第 2 節的 192.168.1.x 是範例 |
| §3、§4、§11 | 指令範例的名字改成 `cam0`，IP 改成 192.168.76.10；§3.4 註明現在 320 模型 `--fps 20` |
| §4 開頭 | 相機倒裝：先加 `--rotate 180` 再拍內參；已經用沒轉的照片做好的換算方法 |
| §5 | 倒裝的提醒；用 `pis.sh view` 對準 8 台 |
| §8 | `export_from_usd.py` 在 Script Editor 預設排除夾爪，實體車要暫時改 `SCRIPT_EDITOR_ARGS`；加用 `fit_car_model.py`（帶 `--cameras`）檢查車型 |
| §9 開頭 | 現在的模型是 `real_car_v1_320.onnx`；倒裝不用重新訓練 |
| §9.3 | 訓練與匯出改成 `imgsz=320`、匯出 `end2end=False`；訓練集預設值 = `pis.conf`；新模型放 `src/env_cam/models/`；Roboflow 標注怎麼一起用 |
| §10.3 | `fit_car_model.py` 加 `--cameras src/env_cam/config/env_cameras_real.yaml` |
| §12 | 新增 4 種狀況：名字對不上、畫面上下顛倒、總覽頁連不到、`fit_car_model.py` 對不上 |
| §13 | 新增「2026-12-15 重新全部測過」；沒驗證的清單加上這次的修改 |
| §14 | 這一節 |

---

## 15. 2026-12-21 改了什麼

### 對時：改成 chrony，主電腦（Windows）當 NTP 伺服器

| 檔案 | 修改 |
|---|---|
| `src/env_cam/main_pc/setup/pis.conf` | `MAIN_PC=192.168.76.2`；新增 `PI_PTP=off`；車的帳號 `scream`；`MODEL` → `real_car_v2_320.onnx` |
| `src/env_cam/main_pc/setup/pis.sh` | `deploy` 照 `PI_PTP` 寫 `env_cam.conf`（原本寫死 `PTP=on`）；`sync` 在 chrony 模式改成一張表（新的 `tools/chrony_report.py`），不再拿 WSL 的時鐘跟樹莓派比（WSL 跟 Windows 會差到 1 s）；`start` 在 chrony 模式不印「等 PTP 對上」 |
| `src/env_cam/main_pc/tools/chrony_report.py`（新） | 把每台的 `chronyc -c tracking / sources` 整理成表：跟主電腦差、合格標準、最近 8 次有回、上次收到、多久對一次、最壞情況；有問題時寫原因 |
| `src/env_cam/pi/setup/env_cam.sh` | `PTP=off` 時：`start` / `status` / `sync` 印「對時 OK: 跟 192.168.76.2 差 +0.014 ms (用系統的 chrony, 不跑 PTP)」（原本是「PTP=off, 不對時」，看起來像沒對時）；差 1–10 ms「對時普通」、> 10 ms 或沒對上「!!」 |
| `src/env_cam/car/env_cam_car/bridge_node.py` | 每 5 秒的 log 改成一行結論（✔ / ✘、幾台正常、延遲範圍、看到車的相機、有沒有收到融合位置、外參有沒有校正）+ 每台一行的表（收到、看到車、延遲、YOLO、看整張還是 ROI）；「年齡」改叫「延遲」；有問題時整段用 WARN 並列出原因；啟動時印一次欄位說明；外參警告改寫 |

### 模型

| 檔案 | 修改 |
|---|---|
| `src/env_cam/models/real_car_v2_320.onnx`（新） | 2026-12-17 訓練（`real_car.v2i`：v1 的 300 張 + 天花板 600 張）。離線（天花板 180 張人工標注）整張召回 98.7%、ROI 100%；v1_320 的誤判（人、頭）沒了；Pi 5 實測 31 ms、8 台各 20 張/s |

### 文件

`src/env_cam/README.md`（新增「對時」一節、`models/`、IP、實機驗證）、`main_pc/README.md`（`pis.conf` 項目、`pis.sh` 指令、第 7 節對時重寫、WSL 開總覽頁）、`pi/README.md`（`PTP=off` 的行為）、`car/README.md`（新的 log 格式、`car_time.sh 192.168.76.2`、Wi-Fi 省電）、這份報告（開頭、§0、§1.4、§2.3 重寫、§3、§9、§11、§12、這一節）。

### 實機驗證（2026-12-21）

* `pis.sh deploy / start detect / stop`：8 台，`PI_PTP=off`，不用 sudo。
* 對時：`pis.sh sync` 樹莓派跟主電腦差 < 0.1 ms（8/8 都有回）、車 < 0.1 ms。
* 車上 bridge：8 台各 20 張/s、延遲 58–68 ms、YOLO 31 ms。新的 log 格式、`chrony_report.py`、`env_cam.sh` 的對時摘要用假資料 / 在樹莓派上跑過；bridge 的新 log 還沒在車上跑過。
