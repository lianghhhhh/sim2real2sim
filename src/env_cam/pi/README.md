# env_cam/pi — 【樹莓派】要跑的程式（不是 ROS package，不需要 docker）

每台樹莓派只負責**自己那一顆相機**，只做「看到車在畫面哪裡」，不做定位。不需要 ROS，也不需要 docker。

**樹莓派和相機是跟別人共用的**，所以：

* 不裝開機自動啟動的服務，**每次要用就 `start`，用完 `stop`**。
* 不改系統設定：只裝到你的 `~/env_cam`。對時用樹莓派本來的 chrony（已經設成跟主電腦 192.168.76.2 對），不動它（`PTP=off`，現在用的）；`PTP=on` 時才會在程式跑的時候暫時接管，`stop` 時還原。

## 樹莓派上需要什麼

| 東西 | 從哪來 | 裝在哪 |
|---|---|---|
| picamera2、OpenCV、numpy、PyYAML | Raspberry Pi OS 的 apt 套件（通常已經內建，缺的 `pi_install.sh` 會補） | 系統 |
| linuxptp（`ptp4l`、`phc2sys`） | apt | 系統（只是裝著，`PTP=on` 才會用） |
| onnxruntime | pip，裝在自己的 venv | `~/env_cam/venv` |
| 這個資料夾的 `env_cam_pi/` | 主電腦 `pis.sh deploy` | `~/env_cam/env_cam_pi` |
| 相機 / 車型的幾何模型（`car_loc_multicam`、`car_loc_camera` 的 Python 檔，沿用原本的） | 同上 | `~/env_cam/src/` |
| 共用設定（內外參、車型）、YOLO 模型、`env_cam.sh`、`env_cam.conf` | 同上 | `~/env_cam/` |

不需要：docker、ROS、torch、ultralytics。移除只要 `rm -rf ~/env_cam`。

## 樹莓派在做什麼（每一幀）

```
GS 相機 ──> 1. 拍照 (1456x1088, 固定 3 ms 短曝光)
            2. 蓋時戳: 曝光那一刻, 用對過時的系統時鐘 (chrony 跟主電腦差 < 0.1 ms)
            3. 決定看哪裡 (ROI): 用車上回送的「車大概在哪」+ 這台相機的內外參 + 車型,
               算出車在畫面的位置, 裁一塊 (預測框 x roi-scale) 縮成模型的輸入大小。
               實體車: real_car_v2_320.onnx, 視窗約 720 px 縮成 320x320, 車約 40 px
               (Isaac 演練: 512x512, 車約 28 px)。還沒有位置、或相機還沒校正時看整張
            4. YOLO (onnxruntime, Pi 5 的 CPU; 320 約 30 ms, 512 約 73 ms) -> 車的框 (像素)
            5. UDP 送給車上: {相機名字, 曝光時刻, 框}    約 200 bytes; 沒看到車也送空的
```

相機倒裝在天花板時加 `--rotate 180`（寫在主電腦 `pis.conf` 的 `PI_EXTRA_ARGS`）：第 1 步拍完就先轉 180 度，後面每一步、預覽、存照、錄影都用轉正的畫面。**內參要在加了它之後拍的照片上校正。**

跑的時候一直開著**預覽網頁**（`http://<樹莓派 IP>:8080/`）：即時畫面 + ROI / 框的疊圖 + 對焦數值。
「存一張全解析度 PNG」是給主電腦做內外參校正用的。

| 網址 | 內容 |
|---|---|
| `/` | 完整預覽頁：0.5 倍、4 fps、左上角有對焦值（對焦時用） |
| `/stream.mjpg?scale=0.25&fps=2&focus=0` | 只要串流。`scale` 0.1–1（預設 0.5）、`fps` 0.2–10（預設 4）、`focus=0` 不算對焦值。主電腦的 8 格總覽（`pis.sh view`）用這個 |
| `/snap.png` | 存一張全解析度、沒有疊圖的 PNG（同時存在 `~/env_cam/snaps/`） |
| `/status.json` | fps、模式、推論時間、框數、曝光、增益、有沒有收到融合位置 |

沒有人看的時候不壓 JPEG；同一種串流（同樣的 `scale`、`focus`）每幀只壓一次，幾個人一起看也不會加倍。

## 怎麼用：`~/env_cam/env_cam.sh`

```bash
~/env_cam/env_cam.sh start preview   # 只開相機 + 預覽網頁 (對焦、拍校正照片)
~/env_cam/env_cam.sh start detect    # 平常: 1-5 步
~/env_cam/env_cam.sh start record    # detect + 每秒存 2 張照片 (訓練 YOLO)
~/env_cam/env_cam.sh switch detect   # 換模式 (只重開程式)
~/env_cam/env_cam.sh status          # 在跑嗎? 什麼模式? 對時 OK 嗎?
~/env_cam/env_cam.sh logs            # 看輸出 (Ctrl-C 離開, 程式繼續跑)
~/env_cam/env_cam.sh stop            # 用完一定要: 程式停掉 (相機還給別人); PTP=on 時還會停 PTP、系統對時服務開回來
```

`start` 做三件事：

1. 檢查相機有沒有被別人的程式佔著。有的話會列出是誰，然後不啟動。
2. 對時：
   * `PTP=off`（現在用的）：不動系統，只檢查樹莓派本來的 chrony 對上了沒有，印一行，例如
     `[env_cam cam0] 對時 OK: 跟 192.168.76.2 差 +0.014 ms (用系統的 chrony, 不跑 PTP)`。
     差 1–10 ms 印「對時普通」，> 10 ms 或沒對上任何伺服器印 `!!`（程式照樣開）。不用 sudo。
   * `PTP=on`（要 sudo）：暫停系統的 `systemd-timesyncd` / `chrony`，在背景跑 `ptp4l` + `phc2sys` 跟主電腦對時，等它對上（最多 90 s）。
3. 在背景跑 `env_cam_pi.pi_main`（`nohup`：ssh 斷線也會繼續跑）。輸出寫在 `~/env_cam/logs/pi_main.log`。

主電腦的 `pis.sh start / switch / stop / status` 只是幫你 ssh 進 8 台跑這支。

設定檔 `~/env_cam/env_cam.conf` 是 `pis.sh deploy` 依照主電腦的 `pis.conf` 產生的：`NAME`（`cam0`–`cam7`，要跟 `env_cameras_real.yaml` 的 name 一樣，見 [../README.md](../README.md)）、`BRIDGE`（車的 IP）、`EXTRA_ARGS`（fps、曝光、ROI、`--rotate`）、`IFACE`、`PTP`（= `pis.conf` 的 `PI_PTP`）。
**不要手改它**，下次 `deploy` 會被蓋掉；要改參數就改主電腦的 `pis.conf`，再 `pis.sh deploy` + `pis.sh switch <模式>`。

| `env_cam.sh` 子指令 | 說明 |
|---|---|
| `start preview\|detect\|record` | 檢查相機 → 對時 → 背景開程式。`preview` 不跑 YOLO；`record` 另外存照片到 `~/env_cam/records/` |
| `switch <模式>` | 只重開程式，對時不動（改了參數、換了模型也用它） |
| `stop` | 程式停掉（相機還給別人）；`PTP=on` 時還會停 PTP、把暫停的系統對時服務開回來。**用完一定要做** |
| `status` | 在跑嗎、什麼模式、對時結果（同上面那一行）、最新一行狀態 |
| `logs` | `tail -f ~/env_cam/logs/pi_main.log`（Ctrl-C 離開，程式繼續跑） |
| `sync` | `PTP=off`：對時結果 + `chronyc sources`（要有 `^* 192.168.76.2`）。`PTP=on`：`ptp4l` / `phc2sys` 的最後幾行，offset 要在 ±幾千 ns、`s2` = 已鎖定 |

`start` 時如果有別的程式吃掉很多 CPU，會印警告：YOLO 會變慢，`pis.conf` 的 `PI_EXTRA_ARGS` 加 `--threads 2`。

樹莓派上的資料夾：`~/env_cam/logs/`（`pi_main.log`；`PTP=on` 時還有 `ptp4l.log`、`phc2sys.log`）、`snaps/`（預覽網頁存的 PNG）、`records/`（錄影的 JPEG）、`run/`（PID 與狀態）。

## `pi_main` 的參數

平常由 `env_cam.sh` 帶好參數：`--name`、`--model`、`--cameras`、`--car-model`、`--snap-dir`，加上模式的參數（`--no-detect` / `--bridge` / `--record`），再加上 `pis.conf` 的 `PI_EXTRA_ARGS`。
現在的 `PI_EXTRA_ARGS` 是 `--fps 20 --exposure-us 3000 --roi-scale 8 --roi-min 320`；相機倒裝到天花板之後加 `--rotate 180`。

| 參數 | 預設 | 說明 |
|---|---|---|
| `--name` | （必填） | 相機名字，要跟 `env_cameras_real.yaml` 的 name 一樣（`cam0`…） |
| `--model` | Isaac 的 `best.onnx` | YOLO 模型（`.onnx`，或 NCNN 資料夾）。實體用 `pis.conf` 的 `MODEL`（部署成 `~/env_cam/models/model.onnx`） |
| `--imgsz` | 0 | 0 = 照模型的輸入大小（320 / 512），換模型不用改 |
| `--threads` | 4 | onnxruntime 的執行緒。樹莓派閒著時 4 最快（320 約 29 ms、512 約 73 ms）；有別人的程式佔 CPU 時改 2 |
| `--spin` | 關 | onnxruntime 執行緒空轉等工作。有別的程式時會慢很多，所以預設關 |
| `--conf` / `--class-id` | 0.25 / −1 | 信心門檻 / 只要某一類（−1 = 全部） |
| `--backend` | auto | `ort`（onnxruntime）、`ultralytics`、`blob`（測試用：最大的白色區塊當車，不用模型） |
| `--no-detect` | | 只開相機 + 預覽，不跑 YOLO（對焦、拍校正照片） |
| `--source` | picamera2 | 影像來源，見下面「測試」 |
| `--fps` | 10 | 相機幀率 = 處理頻率。設成 YOLO 跟得上的值（1000 / 推論 ms 再打八折），不然影像會排隊變舊 |
| `--width` / `--height` | 1456 / 1088 | IMX296 全畫面 |
| `--rotate` | 0 | `180` = 相機倒裝：拿到影像就轉 180 度。**內參要在加了它之後拍的照片上校正** |
| `--exposure-us` | 3000 | 固定曝光（µs），0 = 自動。燈管閃爍（亮度一幀一幀跳）時改 8333 |
| `--gain` | 0 | 類比增益，0 = 自動（曝光固定時由增益補亮度） |
| `--exposure-frac` | −0.5 | `SensorTimestamp` 加幾倍曝光時間才是曝光中點（假設時戳 = 曝光結束，實機還沒驗證；猜錯 3 ms 曝光只差 1.5 ms） |
| `--bridge` | 空 | 車的 `IP[:port]`，空 = 不送框 |
| `--odom-port` | 47801 | 收車上回送位置的 port |
| `--no-roi` | | 不做 ROI，每張都跑整張 |
| `--roi-scale` / `--roi-min` | 18 / 512 | ROI 視窗 = 預測框 × roi-scale（至少 roi-min px）。預設是 Isaac 的車；實體車用 8 / 320（車在畫布裡約 40 px） |
| `--roi-timeout` | 0.5 | 收到的位置超過這麼久就不做 ROI |
| `--full-frame-period` | 1.0 | ROI 裡找不到車、或預測車不在這台畫面裡時，每隔幾秒看一次整張 |
| `--forward-deg` | 0 | 外推位置時速度方向的修正（度），一般不用 |
| `--record` | 空 | 存全解析度 JPEG 到這個資料夾（訓練 YOLO） |
| `--record-hz` | 2.0 | 每秒存幾張 |
| `--record-when` | car | `car` = 只存看得到車的（另外隨機留 5% 沒車的）；`all` = 全部 |
| `--record-min-free-gb` | 1.0 | 磁碟剩這麼少就暫停錄影 |
| `--preview-port` | 8080 | 預覽網頁的 port，0 = 不開 |
| `--snap-dir` | `env_cam_pi/../snaps` | 預覽網頁存 PNG 的地方 |
| `--status-period` | 5.0 | 每幾秒印一行狀態 |
| `--max-frames` | 0 | 測試用：處理這麼多幀就結束 |

**相機還沒校正時**（`env_cameras_real.yaml` 的 `calib.status: template_from_isaac`），`pi_main` 自動不做 ROI，每張都跑整張，不然視窗會開在錯的地方。

**每 5 秒的狀態行**：`fps | 曝光 | 偵測率 (roi / 整張 / 略過) | 推論 ms | 位置延遲 ms`。
「沒收到融合位置」= 車上 bridge 沒開或送不到；「位置延遲」負的或 > 1 s = 對時壞了。

## 測試（不用相機 / 不用車）

在樹莓派上自己跑（先 `cd ~/env_cam`，用 venv 的 python）：

```bash
cd ~/env_cam
PYTHONPATH=$PWD:$PWD/src/car_loc_multicam:$PWD/src/car_loc_camera venv/bin/python -m env_cam_pi.pi_main \
    --name cam0 --model models/model.onnx --no-detect          # 只看相機, 瀏覽器開 http://<IP>:8080/
```

在主電腦（docker 裡，repo 根目錄）：

```bash
cd src/env_cam/pi
python3 -m env_cam_pi.pi_main --name cam0 --source opencv:0 --bridge 127.0.0.1      # 筆電鏡頭
python3 -m env_cam_pi.pi_main --name cam0 --source video:drive.mkv --model ../models/real_car_v2_320.onnx \
    --roi-scale 8 --roi-min 320                                                       # 錄好的影片
python3 -m env_cam_pi.pi_main --name cam0 --source dir:照片資料夾 --backend blob      # 一資料夾照片, 不用模型
```

| `--source` | 說明 |
|---|---|
| `picamera2` | 樹莓派 + GS 相機（實際用的） |
| `opencv:0` | USB webcam / 筆電鏡頭（時戳 = 收到的時刻，只能測流程） |
| `video:檔案` | 影片檔，照 `--fps` 播 |
| `dir:資料夾` | 一資料夾影像，檔名是 `cam0_<秒>_<奈秒>.jpg` 時用裡面的時戳 |
| `ros:/topic` | ROS 影像（Isaac 演練，見主電腦的 `tools/sim_pis.sh`） |

## 檔案

| 檔案 | 做什麼 |
|---|---|
| `env_cam_pi/pi_main.py` | 主程式，`python3 -m env_cam_pi.pi_main --help` |
| `env_cam_pi/sources.py` | 影像來源：`picamera2`（實際）、`opencv:0` / `video:` / `dir:`（測試）、`ros:/topic`（Isaac 演練） |
| `env_cam_pi/roi.py` | 第 3 步。從 `car_loc_multicam/detector_node.py` 搬過來的，規則一樣（有測試逐框比對） |
| `env_cam_pi/yolo_ort.py` | 第 4 步。只用 onnxruntime，結果跟 ultralytics 一樣 |
| `env_cam_pi/preview.py` | 預覽網頁（串流可調大小 / fps，多人共用同一份壓縮） |
| `env_cam_pi/common.py` | 時戳換算（`SensorTimestamp` → 系統時鐘）、找幾何模型與設定檔 |
| `env_cam_pi/udp_protocol.py` | UDP 訊息格式。**跟 `car/env_cam_car/udp_protocol.py` 必須一模一樣** |
| `setup/pi_install.sh` | 安裝（一台一次）：補裝缺的套件、建 `~/env_cam` 與 venv、產生 PTP 設定檔（`PTP=on` 才用）。**不改系統設定** |
| `setup/env_cam.sh` | 每次的 start / stop（部署成 `~/env_cam/env_cam.sh`） |
