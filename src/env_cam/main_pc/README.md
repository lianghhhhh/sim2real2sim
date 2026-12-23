# env_cam/main_pc — 【主電腦】的腳本與校正工具（不是 ROS package）

主電腦在**執行時**只做一件事：當時間基準（Windows 的 NTP 伺服器；樹莓派和車都用 chrony 跟它對，見第 7 節）。
其他都是**架設時**用的：管理 8 台樹莓派、看畫面、校正、訓練 YOLO。

## 主電腦在做什麼

| 什麼時候 | 做什麼 | 用哪個 |
|---|---|---|
| 一直（開機自動） | NTP 伺服器 → 8 台樹莓派、車（都用 chrony） | Windows 的 W32Time（第 7 節設一次）。Linux 主電腦 + PTP 的話是 `setup/main_pc_time.sh` |
| 每次用 / 架設 | 一次操作 8 台樹莓派（透過 ssh）：安裝、部署、**start / switch / stop**、看狀態、檢查對時、收照片 | `setup/pis.sh`（設定在 `setup/pis.conf`） |
| 跑的時候 | 8 台的畫面一起看（瀏覽器，直接連樹莓派，不經過車） | `setup/pis.sh view` → `tools/pis_view.py` |
| 校正 | 棋盤格 → 內參；捲尺 + 車量標記點 → 地圖座標；點照片上的標記點 → 外參 | `tools/calib_import.py`（現在用的）；舊流程 `tools/calib_intrinsics.py`、`tools/markers_to_map.py`、`tools/click_markers.py`、`tools/calib_extrinsics.py` |
| 訓練 YOLO | 錄下來的照片 + LiDAR 位置 → 自動標注 → 訓練集 → 訓練 → 匯出 | `tools/autolabel.py`、`tools/make_yolo_dataset.py`、`tools/run.sh yolo ...` |
| 設備到之前 | 在 Isaac 上演練：8 個假樹莓派 + bridge | `tools/sim_pis.sh` |

校正的結果寫進 `src/env_cam/config/`，再用 `pis.sh deploy`（→ 樹莓派）和 `pis.sh car-sync`（→ 車）送出去。

下面的指令都在 **repo 根目錄**執行，並用這兩個縮寫（跟報告一樣）：

```bash
S=src/env_cam/main_pc/setup
T=src/env_cam/main_pc/tools
```

## `setup/pis.conf`：設定

| 項目 | 現在的值 | 說明 |
|---|---|---|
| `cam0 192.168.76.10` … `cam7 192.168.76.17` | | 每行 `名字 IP [帳號]`。名字 = 相機位置（= `config/env_cameras_real.yaml` 的 name），見 [../README.md](../README.md) |
| `PI_USER` | `pi` | 樹莓派的帳號（每行第三欄可以個別指定） |
| `BRIDGE` / `CAR_USER` / `CAR_REPO` | `192.168.76.111` / `scream` / `/home/scream/sim2real2sim` | 車的 IP（樹莓派把框送到這裡）、帳號、車上 repo 的位置（`car-sync` 用） |
| `MAIN_PC` | `192.168.76.2` | 主電腦 = 時間基準（`pis.sh sync` 檢查大家是不是對它） |
| `PI_PTP` | `off` | `off`：樹莓派用系統本來的 chrony 對主電腦，不跑 PTP，`start` / `stop` 不用 sudo。`on`：`start` 時暫停系統對時、跑 `ptp4l` 跟主電腦對（要 Linux 主電腦跑 `main_pc_time.sh`、要 sudo） |
| `PI_IFACE` | `eth0` | 樹莓派接交換器的網卡（`PI_PTP=on` 才用到） |
| `PI_EXTRA_ARGS` | `--fps 20 --exposure-us 3000 --roi-scale 8 --roi-min 320 --rotate 180` | 每台 `pi_main` 都加的參數，全部參數見 [../pi/README.md](../pi/README.md)。`--rotate 180` = 相機倒裝 |
| `MODEL` | `src/env_cam/models/real_car_v2_320.onnx` | 部署到樹莓派的 YOLO 模型（說明見 [../README.md](../README.md) 的 `models/`） |

改了之後要 `$S/pis.sh deploy` + `$S/pis.sh switch <模式>` 才會生效。

## `setup/pis.sh`：一次操作 8 台樹莓派

沒給名字 = `pis.conf` 裡全部；給名字（例如 `cam0 cam3`）只做那幾台。

| 指令 | 說明 |
|---|---|
| `ping` | 哪幾台連得到 |
| `setup [名字...]` | 第一次：把 `pi/setup/pi_install.sh` 送過去跑（只裝到 `~/env_cam`，不改系統設定）。樹莓派沒外網的話，自動用 ssh 通道借主電腦的網路 |
| `deploy [名字...]` | 程式（`pi/`）+ 共用設定（`config/`）+ 模型 + `env_cam.sh` + `env_cam.conf` → `~/env_cam`。**先檢查名字都在 `env_cameras_real.yaml` 裡**，不一致就停（`PIS_FORCE=1` 硬部署）。正在跑的要 `switch` 一次才會用新的 |
| `start <模式> [名字...]` | 模式 `preview`（只開相機 + 預覽）、`detect`（平常）、`record`（detect + 存照片）。8 台同時進行；每台印一行對時結果（`PI_PTP=on` 時改成等 PTP 對上，最多 90 s） |
| `start-tty <模式> [名字...]` | `PI_PTP=on` 又要 sudo 密碼時：一台一台問密碼 |
| `switch <模式> [名字...]` | 換模式（只重開程式） |
| `stop [名字...]` / `stop-tty` | 程式停掉、相機還給別人（`PI_PTP=on` 時還會停 PTP、把系統對時服務開回來）。**用完一定要做**（樹莓派是共用的） |
| `status [名字...]` | 在跑嗎、什麼模式、對時結果、最新狀態 |
| `logs 名字` | 看那台 `pi_main` 的輸出（Ctrl-C 離開，程式繼續跑） |
| `sync [名字...]` | 對時檢查：每台（沒給名字時加上車）跟主電腦差多少、合不合格，整理成一張表（`tools/chrony_report.py`），見第 7 節。`PI_PTP=on` 時是 PTP offset + 時鐘差 |
| `view [scale [fps]]` | 產生 8 格總覽網頁 `car_run_data/env_cam/pis_view.html`（預設 0.25 倍、2 fps），見下面 |
| `snap [資料夾 [名字...]]` | 每台存一張全解析度 PNG 下載回來（外參用；要在跑的狀態）。預設 `car_run_data/env_cam/snaps` |
| `fetch-snaps [資料夾 [名字...]]` / `clear-snaps` | 預覽網頁存的照片（內參棋盤格）拉回來，每台一個子資料夾 / 清掉樹莓派上的 |
| `fetch-records [資料夾]` / `clear-records` | 錄的 JPEG 拉回來（預設 `car_run_data/env_cam/records`）/ 清掉樹莓派上的 |
| `car-sync` | `config/` 送到車上的 repo（或在車上 `git pull`） |
| `run '指令' [名字...]` | 每台都跑一個指令，例如 `$S/pis.sh run 'vcgencmd measure_temp'` |
| `ssh 名字` | ssh 進去 |
| `net-shell 名字\|car` | 開一個「可以上網」的 shell（借主電腦的網路）：車上 `git pull`、`apt` 用。`sudo` 要加 `-E` 才會帶著 proxy |

環境變數：`PIS_CONF=其他設定檔`、`PIS_SSH_OPTS="-i 金鑰"`、`PIS_FORCE=1`。

## 8 台一起看：`pis.sh view`

```bash
$S/pis.sh start preview            # 任何模式都有預覽; 已經在跑就不用
$S/pis.sh view                     # 或 view 0.5 4 (大一點、快一點)
xdg-open car_run_data/env_cam/pis_view.html                                   # Linux
explorer.exe "$(wslpath -w car_run_data/env_cam/pis_view.html)"              # Windows + WSL (WSL 裡沒有瀏覽器, xdg-open 會失敗)
```

每格是那台的即時畫面（黃 = ROI、藍 = 預測框、綠 = YOLO），下面是 fps、模式、推論時間、框數、曝光、增益、有沒有收到融合位置。點畫面開那台的完整預覽頁（對焦用）。沒在跑的那台每 3 秒重試。
主電腦要在樹莓派的網段上（192.168.76.x）。對 YOLO 的影響見 [../README.md](../README.md)「看畫面時對 YOLO 的影響」。

## 校正與訓練工具（`tools/`）

主電腦本身的 Python 沒有 OpenCV，所以用 `$T/run.sh` 在 docker 裡跑（`registry.../sim2real2sim:v3`，有 GPU 就用）：

```bash
$T/run.sh <tools 裡的 .py> 參數...     # 例如 $T/run.sh calib_intrinsics.py --help
$T/run.sh yolo ...                     # ultralytics 的 yolo 指令
$T/run.sh python3 任意.py ...          # 容器裡的 python
```

`run.sh` 要在 repo 裡面執行（整個 repo 掛在容器的 `/repo`，相對路徑照常用）。環境變數：`ENV_CAM_TOOLS_IMAGE` 換 image；`ENV_CAM_TOOLS_MOUNTS="/data/x"` 把 repo 外的資料夾用同樣的路徑掛進去。

每一步的完整操作、要看的數字和合格標準在報告 `report_env_camera_setup_2026-12-02.md`，這裡列指令和參數。

### 1. 內參：`calib_intrinsics.py`（報告第 4 節，裝上天花板之前）

```bash
$S/pis.sh start preview cam0                          # 預覽網頁對焦、按「存一張全解析度 PNG」拍 20–30 張棋盤格
$S/pis.sh fetch-snaps car_run_data/env_cam/intrinsics cam0
$T/run.sh calib_intrinsics.py --name cam0 --board 9x6 --square 0.040 car_run_data/env_cam/intrinsics/cam0 --write
$S/pis.sh clear-snaps cam0
```

| 參數 | 說明 |
|---|---|
| `images` | 影像檔或資料夾 |
| `--name` | 相機名字（`cam0`…），寫進 yaml 的哪一台 |
| `--board` | 棋盤格的**內角點**數（格子數 − 1），例如 10×7 格給 `9x6` |
| `--square` | 一格邊長（m） |
| `--cameras` | 要寫的 yaml，預設 `config/env_cameras_real.yaml` |
| `--write` | 寫進去（不給就只印結果） |
| `--out-dir` | 去畸變預覽圖存哪（預設 = 照片的資料夾） |

輸出魚眼 k1–k4 模型（`camera_model.py` 只支援針孔與魚眼），cx、cy 會 +0.5（連續像素慣例）。合格：重投影 RMS < 0.5 px、「4x4 區塊」表全是 `#`、`cam0_undistorted.jpg` 裡直線是直的。
**倒裝的相機要先加 `--rotate 180` 再拍。**

### 2. 標記點 → 地圖座標：`markers_to_map.py`（報告第 6 節）

1. 地上貼標記點、用捲尺量，寫成 `car_run_data/env_cam/markers_tape.csv`（格式 `id,x,y[,z]`，見 `config/markers_tape_example.csv`）。每台畫面裡至少 8 個點。
2. 車停在 4 個以上的點上，車上用 `env_cam_capture_pose` 量地圖位置（見 [../car/README.md](../car/README.md)），把 `markers_car.csv` 複製回來。
3. 轉換：

```bash
$T/run.sh markers_to_map.py --tape car_run_data/env_cam/markers_tape.csv \
    --car car_run_data/env_cam/markers_car.csv -o car_run_data/env_cam/markers_map.csv
```

| 參數 | 說明 |
|---|---|
| `--tape` | 捲尺座標的標記點 CSV；省略 = 直接把 `--car` 的點當標記點（每個點都要停過車） |
| `--car` | `env_cam_capture_pose` 的輸出（至少 2 點，建議 4 點以上、分散四角） |
| `-o` / `--out` | 輸出：地圖座標的標記點 CSV |

合格：每點殘差 < 2 cm、最佳比例偏離 1 不超過 0.3%、「車頭 − 旋轉」每點差不多。

### 3. 外參：`calib_import.py`（2026-12-21 起，從 `config/calibration/` 匯入）

正式的內外參由 camcalib 走一圈產生，放在 `config/calibration/`（`current.json` 指目前版本）。它的世界座標是**骨架區中心的地面、+X 朝窗戶**，不是 LiDAR 地圖，所以要量一次兩者的關係：

```bash
# 【車上】只開 LiDAR + IMU + 輪速的定位 (報告 §6.2 的 $REAL ... multicam:=false), 然後
ros2 run env_cam_car env_cam_capture_pose --out /s2r/car_run_data/env_cam/markers_car.csv
#   車依序停在 config/markers_world_parking.csv 的 0~4 號點 (點在四輪中心、車頭朝窗戶), 每停好一點輸入編號
# 【主電腦】markers_car.csv 複製到 car_run_data/env_cam/ 之後 (只要 numpy + PyYAML, 不用 docker):
python3 $T/calib_import.py --world src/env_cam/config/markers_world_parking.csv \
    --car car_run_data/env_cam/markers_car.csv            # 先看數字
python3 $T/calib_import.py --world src/env_cam/config/markers_world_parking.csv \
    --car car_run_data/env_cam/markers_car.csv --write
$S/pis.sh deploy && $S/pis.sh car-sync
```

| 參數 | 說明 |
|---|---|
| `--world` / `--car` | 點的校正座標 / 車停上去時量到的地圖位置（編號要對上；至少 2 點，建議 4 點以上分散四角） |
| `--map-from-world X Y YAW_DEG` | 不量點、直接給「校正座標的原點與 +X」在地圖裡的位姿 |
| （都不給） | 照校正座標寫，`calib.status: template_world_frame`（樹莓派不做 ROI、bridge 警告、融合不能用） |
| `--calib` / `--cameras` | 預設 `config/calibration`、`config/env_cameras_real.yaml` |
| `--write` | 寫進去（沒給只印出來） |

合格：每點殘差 < 2 cm、比例偏離 1 不超過 0.3%、「車頭 − 旋轉」每點差不多（車頭沿外圈膠帶時約 +1.8°）。
`calibration/` 換版（相機被動過、重走一圈）就用同一份 `markers_car.csv` 重跑 `--write`（地圖沒重建就不用重停車）。**地圖重建了就要重停車**。

### 3b. 舊流程：`click_markers.py` + `calib_extrinsics.py`（報告第 7 節；沒有 `calibration/` 時才用）

```bash
$S/pis.sh snap car_run_data/env_cam/extrinsics                 # 場地上不要有人和車
python3 $T/click_markers.py car_run_data/env_cam/extrinsics/*.png --out car_run_data/env_cam/clicks \
    --markers car_run_data/env_cam/markers_map.csv              # 瀏覽器開 http://localhost:8765/
$T/run.sh calib_extrinsics.py --clicks car_run_data/env_cam/clicks \
    --markers car_run_data/env_cam/markers_map.csv --write
$S/pis.sh deploy && $S/pis.sh car-sync
```

`click_markers.py`（只要 numpy + PyYAML，可以不用 docker）：左鍵點標記點中心 → 輸入編號；點在已標過的點上 = 改編號（清空 = 刪掉）；滾輪縮放；每點一下自動存檔。

| 參數 | 說明 |
|---|---|
| `images` | 照片（檔名 `cam0_<秒>_<奈秒>.png` 時相機名字從檔名來） |
| `--out` | 存 `<相機>.json` 的資料夾，預設 `car_run_data/env_cam/clicks` |
| `--cam` | 只有一張、檔名不是 `camN_...` 時指定相機 |
| `--markers` | 標記點 CSV：給了就用目前的外參把每個點的預測位置畫成灰點，幫你認編號 |
| `--cameras` | 畫預測點用的 yaml（給了 `--markers` 時預設 `config/env_cameras_real.yaml`） |
| `--port` | 網頁的 port，預設 8765 |

`calib_extrinsics.py`：

| 參數 | 說明 |
|---|---|
| `--clicks` | `click_markers.py` 的資料夾（或一個 json） |
| `--markers` | 地圖座標的標記點 CSV |
| `--cameras` | 要寫的 yaml，預設 `config/env_cameras_real.yaml`（內參要先做好） |
| `--names` | 只做這幾台（逗號分隔） |
| `--ransac-px` | RANSAC 門檻（px），預設 8，擋掉點錯的 |
| `--min-points` | 至少幾個點，預設 6 |
| `--write` | 寫進去 |

合格：每台重投影 RMS < 2 px、相機高度約 2.75 m、`clicks/camN_check.jpg` 的青色 0.5 m 格線貼著地面。

### 3c. 車型：`car_model_real.py`（2026-12-23 起取代報告 §8 的 Isaac 匯出）

USD 裡手臂是往前伸的（Play 之後 arm_1 60 / arm_2 180 度）、筆電是平放的，跟實體車不一樣。這支讀 `kros_car.usd`（**不改它**），
把手臂轉到實體車的姿勢、加上斜靠的筆電，取凸包寫成 `config/car_model_real.yaml`。需要 pxr（主電腦和 `run.sh` 的 image 都沒有）：

```bash
python3 -m venv /tmp/usdenv && /tmp/usdenv/bin/pip install usd-core numpy
/tmp/usdenv/bin/python src/env_cam/main_pc/tools/car_model_real.py                 # 只印範圍
/tmp/usdenv/bin/python src/env_cam/main_pc/tools/car_model_real.py --write         # 預設: --arm1 90 --arm2 0 --laptop=-0.2136,0.1084,26
python3 src/car_loc_multicam/scripts/fit_car_model.py car_run_data/static_02.jsonl \
    src/env_cam/config/car_model_real.yaml --cameras src/env_cam/config/env_cameras_real.yaml   # 檢查: 每邊平均偏差要在 ±3 px 內
$S/pis.sh deploy && $S/pis.sh car-sync
```

`--laptop X,Z,PITCH` = 筆電**後下緣**在 base_link 的 x、z（m；base_link 原點在後輪軸和前輪軸中間、離地 0.042 m）和傾角（度）。
手臂姿勢或筆電擺法改了就要重跑；只差幾度、幾公分也會讓框的上緣差 5–10 px。

### 4. 錄 → 自動標注：`autolabel.py`（報告第 9.1–9.2 節）

車上開不含相機的定位 + bridge + `env_cam_record`，主電腦 `$S/pis.sh start record`，遙控車開遍場地 10–15 分鐘，然後：

```bash
$S/pis.sh stop && $S/pis.sh fetch-records car_run_data/env_cam/records
# 車上的 rec_01.jsonl 複製到 car_run_data/env_cam/
$T/run.sh autolabel.py --frames car_run_data/env_cam/records \
    --poses car_run_data/env_cam/rec_01.jsonl --out car_run_data/env_cam/autolabel
```

| 參數 | 預設 | 說明 |
|---|---|---|
| `--frames` | （必填） | 樹莓派錄的 JPEG 資料夾（可以多個） |
| `--poses` | （必填） | `env_cam_record` 的 jsonl（可以多個） |
| `--pose-key` | gt | 用 jsonl 裡哪一種位姿 |
| `--cameras` / `--car-model` | `config/` 的實體檔 | 外參與車型 |
| `--out` | （必填） | 輸出 `images/`、`labels/`（YOLO 格式）、`review/`（疊圖）、`index.csv` |
| `--max-gap` | 0.1 | 照片前後最近的位姿超過這麼久（s）就不標 |
| `--time-offset` | 0 | 加在照片時戳上（s），兩邊時鐘有固定差時用 |
| `--min-visible` | 0.4 | 框在畫面內的比例低於這個就不用這張 |
| `--neg-keep` | 0.3 | 沒有車的照片留多少比例當負樣本 |
| `--review-every` | 20 | 每幾張正樣本存一張疊圖 |
| `--copy` | | 複製照片（預設用 hard link） |

**一定要翻 `autolabel/review/`**：框要貼著車。整批往同一邊偏 = 外參或時間差（`--time-offset`）；個別歪掉的，到 `labels/` 刪掉那張的 `.txt`。「沒有位姿」很多 = 照片和車上的時鐘對不起來。

### 5. 訓練集 → 訓練 → 匯出：`make_yolo_dataset.py`（報告第 9.3 節）

```bash
$T/run.sh make_yolo_dataset.py car_run_data/env_cam/autolabel --out car_run_data/env_cam/yolo_ds
$T/run.sh yolo detect train model=yolo26n.pt data=car_run_data/env_cam/yolo_ds/data.yaml \
    imgsz=320 epochs=150 batch=32 scale=0.3 mosaic=0.5 project=car_run_data/env_cam/yolo_runs name=real02
$T/run.sh yolo export model=car_run_data/env_cam/yolo_runs/real02/weights/best.pt format=onnx imgsz=320 end2end=False
cp car_run_data/env_cam/yolo_runs/real02/weights/best.onnx src/env_cam/models/real_car_v2_320.onnx
# pis.conf: MODEL=src/env_cam/models/real_car_v2_320.onnx, 然後 $S/pis.sh deploy && $S/pis.sh switch detect
```

訓練集用**跟樹莓派執行時一模一樣的 ROI 畫布**（import 樹莓派的 `roi.py`）。預設值 = `pis.conf` 的實體參數；改了那邊的 ROI 參數或模型大小，這裡要給一樣的值（測試會檢查兩邊一致）。匯出要 `end2end=False`（320 的 end-to-end 匯出偵測率會掉）。

| 參數 | 預設 | 說明 |
|---|---|---|
| `inputs` | | 有 `images/` + `labels/` 的資料夾（autolabel 的輸出，或任何 YOLO 格式的標注），可以多個 |
| `--out` | （必填） | 輸出 `train/`、`val/`、`data.yaml` |
| `--imgsz` | 320 | 畫布大小 = 模型輸入（Isaac 512） |
| `--roi-scale` / `--roi-min` | 8 / 320 | 跟 `pis.conf` 一樣（Isaac 18 / 512） |
| `--canvases` | 3 | 每張有車的照片做幾張 ROI 畫布（視窗大小、中心隨機偏，模擬預測不準） |
| `--full` | 1 | 每張再放幾張整張的（預測還沒有時跑整張） |
| `--neg-canvases` | 1 | 沒有車的照片做幾張隨機畫布 |
| `--jitter` / `--scale-jitter` | 0.15 / 0.25 | 視窗中心偏移（倍邊長）/ 視窗大小倍率的範圍 1± |
| `--min-visible` | 0.5 | 車在畫布裡被切掉太多就丟掉 |
| `--val-frac` / `--block` | 0.15 / 30 | 驗證集比例；照時間切，每台每 30 s 一整塊分 |

### 6. Isaac 演練：`sim_pis.sh`（報告第 1.2 節）

在 ros2_node 容器裡，Isaac 開著有 8 台相機的 stage（例如 `kros_car_new.usd`）並按了 Play：

```bash
colcon build --symlink-install --packages-select env_cam_car bringup_pkg && source install/setup.bash
src/env_cam/main_pc/tools/sim_pis.sh                                 # 8 個假樹莓派 + bridge, Ctrl-C 全關
ros2 launch bringup_pkg collect_all.launch.py detector:=false         # 另一個 terminal
```

用的是 Isaac 的相機設定（名字 `env_cam_0`…）、車型和模型，跟實體一樣的 ROI / YOLO / UDP / bridge 程式。預覽網頁 `http://localhost:8080`–`8087`。
環境變數：`N`（台數，預設 8）、`FPS`（15）、`BACKEND`（auto）、`ODOM`（`/fusion_loc/odom`）、`USE_SIM_TIME`（true）、`CAMS` / `CAR` / `MODEL`（換設定檔、車型、模型）。

### 7. 對時（一次性，報告第 2.3 節）

**現在的做法（2026-12-21 起）**：主電腦（Windows，192.168.76.2）用內建的 W32Time 當 NTP 伺服器；8 台樹莓派本來的 chrony 已經設成對它，車上用 `car/setup/car_time.sh` 設成對它。為什麼不用 PTP 見 [../README.md](../README.md) 的「對時」。

主電腦開 NTP 伺服器（**系統管理員**身分的 PowerShell，做一次）：

```powershell
# 開 NTP 伺服器, 宣告自己是可靠的來源 (沒外網也照樣回答)
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpServer /v Enabled /t REG_DWORD /d 1 /f
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\Config /v AnnounceFlags /t REG_DWORD /d 5 /f
reg add HKLM\SYSTEM\CurrentControlSet\Services\W32Time\Config /v LocalClockDispersion /t REG_DWORD /d 0 /f
# 不跟網路對時, 只用自己的時鐘當基準 (一定要做)。主電腦跟網路對時時, W32Time 會「直接跳」時鐘:
# 2026-12-21 實測 12:18:34 跳 +1.8 s (跳完比所有網路伺服器都快 1.8 s), 12:35:22 又跳 -1.86 s。
# 每跳一次, 8 台樹莓派和車各自在不同時間跟上, 約 30 秒內彼此差到 1.6 s (車速 0.5 m/s = 0.8 m), 融合會錯。
# 不跳的時候 (只用自己的時鐘): 樹莓派之間 ~0.1 ms, 車 ~0.2 ms; 最壞情況 ±1-2 ms
w32tm /config /syncfromflags:NO /update
sc.exe config w32time start= auto
Restart-Service w32time
# 防火牆: 區網的 UDP 123 進來 (那張網卡是「公用」網路也要開)
New-NetFirewallRule -DisplayName "NTP server (env_cam)" -Direction Inbound -Protocol UDP -LocalPort 123 -Action Allow -Profile Any
```

確認：`w32tm /query /status`（Source 要是 `Local CMOS Clock`，Root Dispersion 0；如果是 `time.windows.com` 就是還在跟網路對時）；然後在 WSL：

主電腦的時間跟真實時間差太多、想校正一次時（**不要在錄資料或跑融合時做**，校正那一下時鐘會跳）：`w32tm /config /syncfromflags:MANUAL /manualpeerlist:time.windows.com /update; w32tm /resync`，校正完再設回 `/syncfromflags:NO`。
另外車上和樹莓派的 chrony 都把 `maxdistance` 放寬到 16 s（`car_time.sh` / `pinode_host.conf`），主電腦回報的誤差上限偶爾變大也不會被拒用。

```bash
$S/pis.sh sync
```

```
對時檢查: 每台的時鐘跟主電腦 (192.168.76.2) 差多少
      結果  跟主電腦差  合格標準  最近 8 次有回  上次收到  多久對一次  最壞情況
cam0  ✔     +0.000 ms   < 1 ms    8/8            8 秒前    每 16 秒    ±12 ms
...
car   ✔     +0.036 ms   < 5 ms    8/8            3 秒前    每 8 秒     ±13 ms

✔ 全部 9 台都對上主電腦了。
```

* **跟主電腦差**：這台的時鐘 − 主電腦（chrony 的估計），融合要的就是這個小。樹莓派（有線）< 1 ms、車（Wi-Fi）< 5 ms 算合格。
* **最近 8 次有回**：8/8 = 網路穩。**最壞情況**：chrony 保證的誤差上限，很保守，實際看「跟主電腦差」。
* 有問題時表格下面直接寫原因：連不到（ssh）、連不到主電腦的 NTP（伺服器沒開 / 防火牆）、收得到但不採用（主電腦回報的誤差太大，超過 `maxdistance`）、差太多、**主電腦的時鐘剛跳過**（最近一次量到的差 > 20 ms，chrony 還沒跟上）、掉封包、沒有 chrony。最壞情況超過 12 s 時會多印一行「注意」。
* 表上全部 ✔ 只代表「這一刻」沒問題。主電腦還在跟網路對時的話，它隨時可能跳，跳的那 30 秒車上 bridge 的「延遲」會變負的或 > 500 ms（會印 WARN）。
* `sync` 不再拿「這台電腦的時鐘」跟樹莓派比：指令在 WSL 裡跑，WSL 的時鐘跟 Windows（真正的基準）會差到 1 s，比出來沒有意義。

最後的確認是車上 bridge 的「延遲」（正常 50–200 ms，見 [../car/README.md](../car/README.md)）。

**Linux 主電腦 + PTP（舊做法，保留）**：

```bash
sudo bash src/env_cam/main_pc/setup/main_pc_time.sh enp7s0 192.168.76.0/24     # 接交換器的網卡, 區網網段
```

裝 PTP grandmaster（`ptp4l`）+ chrony server（給車），開機自動跑；然後 `pis.conf` 改 `PI_PTP=on`、`deploy`。網卡沒有 PTP 硬體時戳會用軟體時戳，約 10–50 µs。Windows + WSL 的主電腦用不了（WSL 的網路是 NAT，樹莓派收不到 PTP）。

## 檔案

| 檔案 | 做什麼 |
|---|---|
| `setup/main_pc_time.sh` | 一次性設定 PTP grandmaster + chrony server（Linux 主電腦、`PI_PTP=on` 時用；現在沒用） |
| `setup/pis.sh`, `setup/pis.conf` | 一次操作 8 台樹莓派（見上面） |
| `tools/pis_view.py` | `pis.sh view` 產生的 8 格總覽網頁 |
| `tools/chrony_report.py` | `pis.sh sync`（chrony 模式）把每台的 `chronyc` 輸出整理成一張表 |
| `tools/calib_intrinsics.py` | 棋盤格 → `fx fy cx cy fisheye_k` |
| `tools/markers_to_map.py` | 捲尺量的標記點座標 → LiDAR 地圖座標 |
| `tools/click_markers.py` | 瀏覽器裡點每張照片上的標記點 |
| `tools/calib_import.py` | `config/calibration/`（camcalib 的正式內外參）→ 換到地圖座標 → `env_cameras_real.yaml` |
| `tools/car_model_real.py` | `kros_car.usd` 的外形 + 實體車的手臂姿勢 + 斜靠的筆電 → `config/car_model_real.yaml`（只讀 USD、不用 Isaac；要 `pip install usd-core`） |
| `tools/calib_extrinsics.py` | 標記點 → `rvec tvec`，用融合同一份 `camera_model.py` 檢查 |
| `tools/autolabel.py` | LiDAR 位置 + 外參 + 車型 → YOLO 標注 |
| `tools/make_yolo_dataset.py` | 照樹莓派執行時的 ROI 縮放做訓練集 |
| `tools/run.sh` | 用 sim2real2sim 的 docker image 跑上面的工具，或 `yolo` 訓練 |
| `tools/sim_pis.sh` | Isaac 演練 |
| `tools/net_proxy.py` | 區網沒外網時，讓樹莓派 / 車借主電腦的網路（`pis.sh setup` / `net-shell` 自動開，只聽 127.0.0.1、只透過 ssh 通道、不留設定）。手動：`python3 net_proxy.py --port 47880` |
| `tools/envcam_yaml.py`, `tools/markers_io.py` | 讀寫設定檔 / 標記點 CSV 的共用小模組（寫 yaml 時整個檔案重新產生，註解只留檔頭） |
