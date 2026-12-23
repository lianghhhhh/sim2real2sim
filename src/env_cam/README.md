# env_cam — 實體天花板環境相機（8 台樹莓派 + GS 相機）

8 台裝在天花板的樹莓派各自拍照、跑 YOLO，把車的框用 UDP 送到車上，車上的融合（`car_loc_multicam` 的節點，沒改）把它當成另一個定位量測。
完整的架設步驟（網路、對時、校正、訓練、驗證、出問題怎麼查）見 repo 根目錄的 `report_env_camera_setup_2026-12-02.md`；每支程式的用法和參數見各資料夾的 README。

| 資料夾 | 在哪跑 | 做什麼 | 用法 |
|---|---|---|---|
| `pi/` | 樹莓派（不用 ROS、不用 docker） | 拍照 → ROI → YOLO → 用 UDP 把框送到車上；主電腦 `pis.sh deploy` 送過去，不用 clone | [pi/README.md](pi/README.md) |
| `car/` | 車上電腦（ROS package `env_cam_car`） | `env_cam_bridge` 收 UDP → `/env_cam_i/car_bbox`，交給融合；回送位置給樹莓派做 ROI；量標記點、錄資料的工具 | [car/README.md](car/README.md) |
| `main_pc/` | 主電腦 | 時間基準（Windows 的 NTP 伺服器，見下面「對時」）、`setup/pis.sh` 一次操作 8 台、8 格總覽網頁、校正與 YOLO 訓練工具 | [main_pc/README.md](main_pc/README.md) |
| `config/` | 共用 | 相機內外參、車型、標記點範例（見下面） | |
| `models/` | 共用 | 實體車的 YOLO 模型（見下面） | |
| `test/` | 主電腦（docker） | 離線測試（見下面） | |

`pi/`、`main_pc/`、`config/`、`test/` 有 `COLCON_IGNORE`，colcon 只會編 `car/`。

## 從零到跑起來的順序

`S=src/env_cam/main_pc/setup`、`T=src/env_cam/main_pc/tools`，在 repo 根目錄執行。括號是報告的章節。

| # | 做什麼 | 在哪 | 主要指令 |
|---|---|---|---|
| 1 | 網路、固定 IP（§2.1） | 路由器 / 主電腦 | 見報告；IP 已經填在 `pis.conf` |
| 2 | 對時（§2.3，見下面「對時」） | 主電腦、車 | 主電腦開 Windows NTP 伺服器；車上（`$S/pis.sh net-shell car` 裡）`sudo -E bash src/env_cam/car/setup/car_time.sh 192.168.76.2`；檢查 `$S/pis.sh sync` |
| 3 | 樹莓派安裝、部署（§3） | 主電腦 | `$S/pis.sh setup` → `$S/pis.sh deploy` → `$S/pis.sh start preview` |
| 4 | 量 YOLO 速度（§3.4） | 主電腦 | `$S/pis.sh switch detect cam0` → `$S/pis.sh logs cam0` |
| 5 | **內參（§4，裝上天花板之前）** | 主電腦 + 預覽網頁 | 倒裝的話先在 `pis.conf` 加 `--rotate 180` 並 deploy；`calib_intrinsics.py` |
| 6 | 裝上天花板（§5） | 現場 | `$S/pis.sh view` 看 8 台的畫面對準 |
| 7 | 標記點 → 地圖座標（§6） | 現場 + 車 + 主電腦 | 車上 `env_cam_capture_pose`；`markers_to_map.py` |
| 8 | 外參（§7；2026-12-21 起改用 `config/calibration/`） | 主電腦 + 車 | 車停 `markers_world_parking.csv` 的點、`env_cam_capture_pose` → `calib_import.py --world --car --write` → `deploy` + `car-sync` |
| 9 | 車型（§8；2026-12-23 起不用 Isaac） | 主電腦 | `main_pc/tools/car_model_real.py --write`（USD 的外形 + 實體車的手臂姿勢 + 斜靠的筆電）→ `fit_car_model.py` 檢查 → `deploy` + `car-sync` |
| 10 | 錄 → 自動標注 → 訓練 YOLO（§9） | 車 + 主電腦 | `env_cam_record` + `pis.sh start record` → `autolabel.py` → `make_yolo_dataset.py` → `yolo train / export` |
| 11 | 整合與驗證（§10） | 車 + 主電腦 | 車上 `bridge.launch.py` + `collect_all ... $ENVCAM`；`$S/pis.sh start detect` |
| — | 每次用完 | 主電腦 | **`$S/pis.sh stop`**（樹莓派和相機是共用的） |

## 對時（2026-12-21 起）

融合要的是「樹莓派蓋的曝光時刻」和「車上的時鐘」對得上。現在的做法：**主電腦當 NTP 伺服器，樹莓派和車都用 chrony 跟它對**。

| 機器 | 怎麼對 | 設定 |
|---|---|---|
| 主電腦 192.168.76.2（Windows） | Windows 內建的 W32Time 開 NTP 伺服器 | 一次性，報告 §2.3 |
| 8 台樹莓派 | 系統本來的 chrony（已經設成 `server 192.168.76.2`）。**不跑 PTP、不改系統、`start` / `stop` 不用 sudo** | `pis.conf` 的 `PI_PTP=off` |
| 車 192.168.76.111 | chrony，只聽主電腦 | `car/setup/car_time.sh 192.168.76.2`（一次性） |

檢查：主電腦 `$S/pis.sh sync` 印一張表，樹莓派跟主電腦差 < 1 ms、車 < 5 ms 就合格；最後看車上 bridge 的「延遲」，正常 50–200 ms。
不管哪種做法，樹莓派和車之間都隔一段 Wi-Fi，誤差主要卡在那裡（約 1–5 ms，車速 1 m/s 時是 5 mm）；所以有線那段用 PTP（µs）或 chrony（約 0.1 ms）差別不大。
主電腦是 Windows、指令在 WSL 裡跑時，`main_pc_time.sh`（Linux 的 PTP grandmaster + chrony server）用不了（WSL 的網路是 NAT）；之後換成 Linux 主電腦想用 PTP 時，跑它、再把 `PI_PTP` 改成 `on`。
**用車的時候主電腦要開著、不要睡眠**：它關了，樹莓派和車的時鐘會慢慢飄開。

## 相機名字與位置（2026-12-15 定案）

實體相機叫 `cam0`–`cam7`，**位置跟 Isaac 的 `env_cam_0`–`env_cam_7` 一一對應**。
框的 topic 沿用 Isaac 的 `/env_cam_i/car_bbox`，所以融合、`calibrate_env_pkg`、`record_bbox.py` 這些訂閱固定 topic 的程式都不用改。

| 實體名字 | Isaac 相機 | 位置 x, y（m，高 2.75 m） | IP（`pis.conf`） | 框的 topic |
|---|---|---|---|---|
| `cam0` | `env_cam_0` | +4.73, 0 | 192.168.76.10 | `/env_cam_0/car_bbox` |
| `cam1` | `env_cam_1` | +4.73, +3.19 | 192.168.76.11 | `/env_cam_1/car_bbox` |
| `cam2` | `env_cam_2` | 0, +3.19 | 192.168.76.12 | `/env_cam_2/car_bbox` |
| `cam3` | `env_cam_3` | −4.73, +3.19 | 192.168.76.13 | `/env_cam_3/car_bbox` |
| `cam4` | `env_cam_4` | −4.73, 0 | 192.168.76.14 | `/env_cam_4/car_bbox` |
| `cam5` | `env_cam_5` | −4.73, −3.19 | 192.168.76.15 | `/env_cam_5/car_bbox` |
| `cam6` | `env_cam_6` | 0, −3.19 | 192.168.76.16 | `/env_cam_6/car_bbox` |
| `cam7` | `env_cam_7` | +4.73, −3.19 | 192.168.76.17 | `/env_cam_7/car_bbox` |

車（bridge）192.168.76.111，主電腦 192.168.76.2（2026-12-21 起，原本是 .100）。

這個名字用在這些地方，**要一致**：

* `main_pc/setup/pis.conf` 的第一欄：決定樹莓派送框時報的相機名字（`env_cam.conf` 的 `NAME`）。
* `config/env_cameras_real.yaml` 的 `name`：樹莓派用它找自己的內外參（ROI）；車上的 bridge 只收這裡有的名字，並照 `detection_topic` 發 topic。
* 錄影和校正照片的檔名（`cam0_<秒>_<奈秒>.jpg`）：自動標注和校正工具靠檔名認相機。
* `env_cam_record` 錄的框（`cam` 欄位 = `cam0`）：`fit_car_model.py` 要給 `--cameras src/env_cam/config/env_cameras_real.yaml`。

名字對不上的話，bridge 會把框當成不認得的相機丟掉，融合就收不到。`pis.sh deploy` 會先檢查，不一致就停下來；`test/test_env_cam_real.py` 的 `test_real_config_names` 也會檢查。
樹莓派換了位置，就要把 `pis.conf` 的 IP 對調，不是改名字：名字代表的是位置，外參是在那個位置量的。

## `config/`：共用設定

改了之後用 `$S/pis.sh deploy`（→ 樹莓派）和 `$S/pis.sh car-sync`（→ 車）送出去，再 commit。

| 檔案 | 內容 | 誰寫 | 誰讀 |
|---|---|---|---|
| `env_cameras_real.yaml` | 8 台的 `name`、`detection_topic`、內參（`fx fy cx cy fisheye_k`）、外參（`rvec tvec`，OpenCV solvePnP：p_cam = R(rvec)·p_world + tvec）、`calib`（校正紀錄）。世界座標 = LiDAR 地圖（`lab.yaml`）的 map 座標 | `calib_import.py`（從 `calibration/` 匯入；舊流程是 `calib_intrinsics.py`、`calib_extrinsics.py`）（數字可以手改，註解只留檔頭） | 樹莓派（ROI）、車上（bridge、融合）、自動標注 |
| `car_model_real.yaml` | 車的 3D 外形（base_link 座標的凸包點）、`base_z`、`edge_bias_px`、`points_shift` | `main_pc/tools/car_model_real.py`（**別手改**；手臂姿勢 / 筆電擺法改了就重跑） | 樹莓派（ROI）、車上（融合）、自動標注 |
| `markers_tape_example.csv` | 標記點捲尺座標的格式範例（`id,x,y[,z]`） | | 參考用 |
| `markers_world_parking.csv` | 車停的 5 個點（中心 + 外圈膠帶四角）在校正座標的位置，算「校正座標 → 地圖」用 | `calib_import.py --world` |  |
| `calibration/` | 正式的內外參（camcalib），見裡面的 README | 做校正的人 | `calib_import.py` |

**現在的狀態（2026-12-23）**：

* `env_cameras_real.yaml` 的內外參是正式校正 `config/calibration/` 版本 `20261221-144807`（`main_pc/tools/calib_import.py` 寫的，預測誤差 1.44 mm），已經換到 LiDAR 地圖（`a395`）座標。
  `map_from_world` 先用車停 `config/markers_world_parking.csv` 的 5 個點量（殘差 2–4 cm），2026-12-23 再用 run03 + `static_02`（相機 vs LiDAR）修到 `(0.0682, 0.0036, -0.3497°)`：
  `calib_import.py --map-from-world 0.0682 0.0036 -0.3497 --write`。
* `car_model_real.yaml` 2026-12-23 起是 `main_pc/tools/car_model_real.py` 產生的實體車車型（手臂收在車頭 arm_1 90 / arm_2 0 度、筆電後下緣在後輪中心後 7 cm 離地 15 cm、斜靠 26 度、不排除任何零件）。
  對錄到的框：每邊誤差 9.3 → 4.7 px、只用相機反推位置 RMS 5.7 → 3.45 cm（`static_01` 驗證 7.6 → 4.7 cm）。傾角沒量（資料上 25–28 度一樣好）。
* `config/calibration/` 是 8 台相機內外參的正本（別人的 camcalib 工具寫的，**不要手動改**，見 [config/calibration/README.md](config/calibration/README.md)）。它換版（`current.json` 的 `version` 變了）就重跑 `calib_import.py`。

## `models/`：YOLO 模型

| 檔案 | 說明 |
|---|---|
| `real_car_v2_320.onnx` | **現在用的**（`pis.conf` 的 `MODEL`）。YOLO26n，2026-12-17 用 Roboflow `real_car.v2i` 訓練：v1 的 300 張 + 天花板 8 台錄的 600 張（`car_run_data/env_cam/roboflow_600`），Stretch 512×512、512 訓練，匯出成 320、end-to-end 輸出（`[1,300,6]`，`yolo_ort.py` 兩種輸出都吃）。離線（天花板 180 張人工標注、原圖、照樹莓派的前處理）：整張召回 98.7%、ROI 召回 100% / 誤判 1 張；v1_320 把人當成車的誤判沒了，靠牆、斜角的車抓得到。偶爾同一台車出兩個幾乎重疊的框，融合每台只取一個，不影響。Pi 5 實測 31 ms，`--fps 20`。搭配 `--roi-scale 8 --roi-min 320` |
| `real_car_v1_320.onnx` | 上一版。YOLO26n，2026-12-09 用 Roboflow `real_car.v1i` 手動標注訓練（Stretch 512×512），匯出成 320 輸入、一般輸出（`end2end=False`，程式做 NMS）。Pi 5 推論約 29 ms |
| `real_car_v1_512.onnx` | 同一個 `best.pt` 匯出成 512（end-to-end 輸出）。推論約 73 ms，要用的話 `--fps 10`、拿掉 ROI 參數 |

框包住整台車（夾爪、手臂、車頂黑板子），所以車型匯出時不能排除它們。
重新訓練的流程見 [main_pc/README.md](main_pc/README.md) 第 5 步；新模型放這裡、改 `pis.conf` 的 `MODEL`。Isaac 演練用的模型是 `src/car_loc_camera/resource/best.onnx`。

## `test/`：離線測試

```bash
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v $PWD:/ws -w /ws sim2real2sim:combined \
    python3 -m pytest -q -p no:cacheprovider src/env_cam/test/test_env_cam_real.py      # 在 repo 根目錄
```

不需要相機、樹莓派、Isaac（需要 ROS 的會在沒有 ROS 時跳過）。14 項，檢查：UDP 格式與兩份 `udp_protocol.py` 相同、時戳換算、ROI 跟 Isaac 的 `detector_node` 逐框一樣、onnxruntime 跟 ultralytics 結果一樣、內參 / 外參 / 標記點工具（合成資料）、自動標注 + 訓練集、bridge（Isaac 名字與實體名字 `cam5` → `/env_cam_5/car_bbox`）、`pi_main` 整支跑一遍，以及**實體設定的一致性**（名字、topic、`pis.conf` 的名字、`make_yolo_dataset.py` 的預設 ROI 參數 = `pis.conf` 的）。

## 2026-12-15 的修改

| 修改 | 檔案 | 說明 |
|---|---|---|
| 相機名字改成 `cam0`–`cam7`，`detection_topic` 維持 `/env_cam_i/car_bbox` | `config/env_cameras_real.yaml` | 見上面。程式註解和報告裡的指令範例也都改成 `camN` |
| **相機倒裝**：`--rotate 180` | `pi/env_cam_pi/pi_main.py` | 拿到影像就先轉 180 度（`cv2.flip`，主電腦上 0.09 ms/幀，Pi 上還沒量），之後預覽、存照、錄影、ROI、YOLO 都用轉正的畫面 → **YOLO 不用重新訓練**。加在 `pis.conf` 的 `PI_EXTRA_ARGS`，**要在拍內參照片之前加**。內參已經用沒轉的照片做好的話：fx、fy、k1–k4 不變，`cx = 1456 − cx`、`cy = 1088 − cy` |
| **預覽串流可調、多人共用壓縮** | `pi/env_cam_pi/preview.py` | `/stream.mjpg?scale=0.25&fps=2&focus=0`；同一種串流每幀只壓一次 JPEG；`status.json` 允許跨網域讀取 |
| **8 台一起看**：`pis.sh view` | `main_pc/setup/pis.sh`、`main_pc/tools/pis_view.py` | 產生 `car_run_data/env_cam/pis_view.html`，8 格即時畫面 + 每台狀態。影像直接從樹莓派到主電腦，不經過車 |
| `deploy` 先檢查名字 | `main_pc/setup/pis.sh` | 名字不在 `env_cameras_real.yaml` 裡就停（`PIS_FORCE=1` 硬部署） |
| `snap` 可以指定名字 | `main_pc/setup/pis.sh` | `pis.sh snap [資料夾 [名字...]]` |
| **訓練集預設值改成實體參數** | `main_pc/tools/make_yolo_dataset.py` | 原本是 Isaac 的（畫布 512、ROI 18 倍），做出來的訓練集跟樹莓派執行時的畫布不一樣。改成 320 / 8 / 320，跟 `pis.conf` 一致 |
| 報告的訓練 / 匯出指令 | 報告 §9.3 | 改成 `imgsz=320`、匯出 `end2end=False`、模型放 `src/env_cam/models/` |
| 報告的車型匯出 | 報告 §8 | `export_from_usd.py` 在 Script Editor 預設排除夾爪，實體車要改參數；加上用 `fit_car_model.py` 檢查車型 |
| 報告的 `fit_car_model.py` 指令 | 報告 §8、§10.3 | 加 `--cameras src/env_cam/config/env_cameras_real.yaml`（不給會讀 Isaac 的相機，名字對不上） |
| 報告的 IP | 報告 §1.4 | 註明實際用的是 192.168.76.x |
| README | 每個資料夾 | 每支程式的用法、全部參數 |
| 測試 | `test/test_env_cam_real.py` | 新增 `test_real_config_names`、`test_bridge_udp_real_names`，共 14 項全部通過 |

### 看畫面時對 YOLO 的影響

預覽只在有人看的時候才壓 JPEG。在主電腦上量到：總覽格（0.25 倍、2 fps、不算對焦值）每幀 1.4 ms，等於每秒 3 ms；單台的完整預覽頁（0.5 倍、4 fps、算對焦值）每幀 2.9 ms，每秒 12 ms。Pi 5 大約慢 3–5 倍，總覽格還是佔不到一個核心的 2%。
平常用總覽頁看就好，只有對焦時才開單台完整頁。想確認的話，開著總覽頁看 `pis.sh logs camN` 的「推論 xx ms」有沒有變。

不建議用 Foxglove 看原始畫面：影像要先變成 ROS topic，如果經過車上的 bridge，8 路影像會吃掉車的 Wi-Fi，而那條 Wi-Fi 也在控制迴圈裡。

## 還沒在實機上驗證的

2026-12-21 已在實機驗證：8 台 `pis.sh deploy / start detect / stop`（`PI_PTP=off`，不用 sudo）、chrony 對時（樹莓派跟主電腦差 < 0.1 ms、車 < 0.1 ms）、車上 bridge 收到 8 台各 20 張/s、延遲 58–68 ms、YOLO 31 ms。

* 320 模型配 `--fps 20` 連續跑 10 分鐘以上會不會過熱降頻。
* `SensorTimestamp` 代表曝光的哪一刻（程式假設是曝光結束）。
* PTP 模式（`PI_PTP=on`）在實機上；Isaac 上的整條演練（`sim_pis.sh`）。
* 外參、ROI、融合（還沒校正外參）。
* 完整清單在報告第 13 節。
