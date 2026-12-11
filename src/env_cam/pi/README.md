# env_cam/pi — 【樹莓派】要跑的程式（不是 ROS package，不需要 docker）

每台樹莓派只負責**自己那一顆相機**，只做「看到車在畫面哪裡」，不做定位。不需要 ROS，也不需要 docker。

**樹莓派和相機是跟別人共用的**，所以：

* 不裝開機自動啟動的服務，**每次要用就 `start`，用完 `stop`**。
* 不改系統設定：只裝到你的 `~/env_cam`。對時只在你的程式跑的時候暫時接管，`stop` 時還原。

## 樹莓派上需要什麼

| 東西 | 從哪來 | 裝在哪 |
|---|---|---|
| picamera2、OpenCV、numpy、PyYAML | Raspberry Pi OS 的 apt 套件（通常已經內建，缺的 `pi_install.sh` 會補） | 系統 |
| linuxptp（`ptp4l`、`phc2sys`） | apt | 系統（只是裝著，沒有在跑） |
| onnxruntime | pip，裝在自己的 venv | `~/env_cam/venv` |
| 這個資料夾的 `env_cam_pi/` | 主電腦 `pis.sh deploy` | `~/env_cam/env_cam_pi` |
| 相機 / 車型的幾何模型（`car_loc_multicam`、`car_loc_camera` 的 Python 檔，沿用原本的） | 同上 | `~/env_cam/src/` |
| 共用設定（內外參、車型）、YOLO 模型、`env_cam.sh`、`env_cam.conf` | 同上 | `~/env_cam/` |

不需要：docker、ROS、torch、ultralytics。移除只要 `rm -rf ~/env_cam`。

## 樹莓派在做什麼（每一幀）

```
GS 相機 ──> 1. 拍照 (1456x1088, 固定 3 ms 短曝光)
            2. 蓋時戳: 曝光那一刻, 用 PTP 對過的時鐘 (跟主電腦差 µs)
            3. 決定看哪裡 (ROI): 用車上回送的「車大概在哪」+ 這台相機的內外參 + 車型,
               算出車在畫面的位置, 裁一塊 (預測框 x roi-scale) 縮成模型的輸入大小。
               實體車: real_car_v1_320.onnx, 視窗約 720 px 縮成 320x320, 車約 40 px
               (Isaac 演練: 512x512, 車約 28 px)。還沒有位置、或相機還沒校正時看整張
            4. YOLO (onnxruntime, Pi 5 的 CPU; 320 約 30 ms, 512 約 73 ms) -> 車的框 (像素)
            5. UDP 送給車上: {相機名字, 曝光時刻, 框}    約 200 bytes; 沒看到車也送空的
```

跑的時候一直開著**預覽網頁**（`http://<樹莓派 IP>:8080/`）：即時畫面 + ROI / 框的疊圖 + 對焦數值。
「存一張全解析度 PNG」是給主電腦做內外參校正用的。

## 怎麼用：`~/env_cam/env_cam.sh`

```bash
~/env_cam/env_cam.sh start preview   # 只開相機 + 預覽網頁 (對焦、拍校正照片)
~/env_cam/env_cam.sh start detect    # 平常: 1-5 步
~/env_cam/env_cam.sh start record    # detect + 每秒存 2 張照片 (訓練 YOLO)
~/env_cam/env_cam.sh switch detect   # 換模式 (對時不斷)
~/env_cam/env_cam.sh status          # 在跑嗎? 什麼模式? PTP offset?
~/env_cam/env_cam.sh logs            # 看輸出 (Ctrl-C 離開, 程式繼續跑)
~/env_cam/env_cam.sh stop            # 用完一定要: 程式停掉 (相機還給別人), PTP 停掉, 系統對時服務開回來
```

`start` 做三件事：

1. 檢查相機有沒有被別人的程式佔著。有的話會列出是誰，然後不啟動。
2. 對時（要 sudo）：暫停系統的 `systemd-timesyncd` / `chrony`，在背景跑 `ptp4l` + `phc2sys` 跟主電腦對時，等它對上（最多 90 s）。
3. 在背景跑 `env_cam_pi.pi_main`（`nohup`：ssh 斷線也會繼續跑）。輸出寫在 `~/env_cam/logs/pi_main.log`。

主電腦的 `pis.sh start / switch / stop / status` 只是幫你 ssh 進 8 台跑這支。

設定檔 `~/env_cam/env_cam.conf` 是 `pis.sh deploy` 依照主電腦的 `pis.conf` 產生的：`NAME`、`BRIDGE`（車的 IP）、`EXTRA_ARGS`（fps、曝光）、`IFACE`、`PTP`。

## 檔案

| 檔案 | 做什麼 |
|---|---|
| `env_cam_pi/pi_main.py` | 主程式，`python3 -m env_cam_pi.pi_main --help` |
| `env_cam_pi/sources.py` | 影像來源：`picamera2`（實際）、`opencv:0` / `video:` / `dir:`（測試）、`ros:/topic`（Isaac 演練） |
| `env_cam_pi/roi.py` | 第 3 步。從 `car_loc_multicam/detector_node.py` 搬過來的，規則一樣（有測試逐框比對） |
| `env_cam_pi/yolo_ort.py` | 第 4 步。只用 onnxruntime，結果跟 ultralytics 一樣 |
| `env_cam_pi/preview.py` | 預覽網頁 |
| `env_cam_pi/common.py` | 時戳換算（`SensorTimestamp` → 系統時鐘）、找幾何模型與設定檔 |
| `env_cam_pi/udp_protocol.py` | UDP 訊息格式。**跟 `car/env_cam_car/udp_protocol.py` 必須一模一樣** |
| `setup/pi_install.sh` | 安裝（一台一次）：補裝缺的套件、建 `~/env_cam` 與 venv、產生 PTP 設定檔。**不改系統設定** |
| `setup/env_cam.sh` | 每次的 start / stop（部署成 `~/env_cam/env_cam.sh`） |
