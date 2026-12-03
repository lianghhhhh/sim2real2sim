# 環境相機定位架設方案

2026-10-28（同日修訂：改用官方彩色相機、沿用 YOLO 只給位置、硬體觸發做法已查證）

**結論：每個定位點用一台 Raspberry Pi 5 + 一顆官方 Global Shutter Camera（彩色，Sony IMX296，CS 鏡頭 2.8–4 mm），PoE 供電、PTP 對時。相機沿用現有的 YOLO 車框偵測，只負責給「車在哪」；yaw 由融合節點從 IMU、輪速、LiDAR 得到。車上不需要加任何標記。先買 2 套驗證，再依場地決定總數。**

---

## 1. 建議方案

| 項目 | 選擇 | 理由 |
| --- | --- | --- |
| 相機 | Raspberry Pi 官方 Global Shutter Camera（IMX296，1456×1088，60 fps，彩色） | 全域快門：車速實測達 3.74 m/s，捲簾快門會拍歪。彩色：現有 YOLO 是用彩色影像訓練的 |
| 運算 | Raspberry Pi 5（4 GB）+ 主動散熱；YOLO 太慢時加 AI HAT+ | 網卡支援 PTP 硬體時戳；Pi 4B 只有軟體時戳 |
| 鏡頭 | CS-mount 2.8–4 mm 低畸變，需涵蓋 1/2.9" | 官方 6 mm 只有約 45°，太窄；不用魚眼 |
| 供電／網路 | PoE+ HAT + PoE+ 交換器 | 一條網路線解決電與資料，天花板不用拉電 |
| 對時 | linuxptp（`ptp4l` + `phc2sys`），主電腦當 grandmaster | µs 等級；車速 3.7 m/s 時 1 ms ≈ 3.7 mm |
| 相機量什麼 | 沿用 `car_loc_camera` 的 YOLO 車框中心 → 單應性 → (x, y) | 車頂被 LiDAR、IMU 佔滿，沒有地方貼 AprilTag |
| yaw 從哪來 | 融合節點（IMU 陀螺儀 + 輪速 + LiDAR） | `car_loc_fusion` 本來就不吃相機的 yaw（`camera_use_yaw: false`） |
| 輸出 | 每台 Pi 發自己的 pose（時戳 = 曝光時刻）給 `car_loc_fusion` | 融合節點本來就吃多來源、非同步、帶延遲的量測 |

## 2. 系統架構

```
[天花板]  Pi 5 + GS 相機  ×N ──PoE+──┐
          板上: libcamera → YOLO 車框 → 單應性 → (x, y, t_exposure)
                                      │
                               PoE+ 交換器 ──── 主電腦
                                      │         ├ PTP grandmaster
                                      │         └ car_loc_fusion (EKF + 倒帶重放)
[車上]    IMU / 輪速 / LiDAR ── Wi-Fi ─┘  (chrony 對時, ms 等級)
```

- 偵測在 Pi 上做 → 網路只傳位置，不傳影像（9 顆原始影像約 3.6 Gbps，1G 會塞爆）。
- YOLO 在 Pi 上算多久**不影響精度**：時戳蓋的是曝光時刻，處理時間不進 `delay`（見 `camera_ground.yaml` 的說明）。只要總延遲小於融合的 `rewind_horizon`（現為 0.4 s），倒帶重放就補得回來。
- 車走 Wi-Fi，PTP 在 Wi-Fi 上效果差，車上時鐘只能靠 chrony（約 1–5 ms → 0.4–2 cm）。這是整個系統時間基準最弱的一環。

### YOLO 在 Pi 上算 vs 傳影像回電腦算

Pi 5 CPU 跑 YOLO nano：640 輸入約 85–94 ms／張（官方表 ONNX 324 ms），換成 512 輸入估計每秒 5–15 張；加 AI HAT+ 可到 60–80 fps 以上。

| | Pi 上算 | 傳影像回電腦算（建議先用這個） |
| --- | --- | --- |
| 算力 | CPU 每秒 5–15 張；不夠就每台加 AI HAT+ | 電腦的 GPU（跑 Isaac 那台），十幾路都輕鬆 |
| 換模型 | 每次重新訓練都要部署到 N 台 Pi | 只換電腦上那一份 |
| 收集訓練資料 | 要另外想辦法錄 | 影像本來就送到電腦上，直接錄下來標注 |
| 網路 | 幾乎不用頻寬 | 縮到 728×544 再壓 JPEG，每顆約 15 Mbps，12 顆約 200 Mbps，1G 網路就夠 |
| 時間對齊 | 時戳在 Pi 上蓋 | 一樣在 Pi 上蓋（曝光時刻），傳輸多慢都不影響 |

## 3. 相機選項比較

| 選項 | 快門 | 時戳／同步 | 線長 | 結論 |
| --- | --- | --- | --- | --- |
| Webcam（C920 等） | 捲簾 | 收到才蓋時戳，USB+MJPEG 延遲會抖，無法同步 | USB 約 5 m | ❌ 只適合概念驗證 |
| 監控 IP cam（海康、大華） | 捲簾 | H.264/RTSP 延遲 150–500 ms 且飄 | PoE 100 m | ❌ 不適合定位 |
| 工業 GigE（Basler ace 2、FLIR Blackfly S、Hikrobot） | 全域 | PTP、硬體觸發，最成熟 | PoE 100 m | ✅ 效果最好，但單價高，影像要回傳主電腦 |
| **Pi 5 + 官方 GS 相機** | 全域 | PTP（Pi 5）、libcamera 軟體同步、可硬體觸發（需改板） | PoE 100 m | ✅ **建議**：便宜、可在 Pi 上直接算 |
| Pi 5 + InnoMaker IMX296 | 全域 | 同上，硬體觸發不用改板 | PoE 100 m | ✅ 確定要做硬體觸發時的替代 |
| Pi + Camera Module 3 / HQ | 捲簾 | — | — | ❌ |

## 4. 同步方式（建議先做 A）

| 等級 | 做法 | 精度 | 工作量 |
| --- | --- | --- | --- |
| **A. 只同步時鐘** | 各 Pi 跑 PTP，相機自由拍，每幀用 libcamera `SensorTimestamp`（曝光開始）換算成 PTP 時間 | 時鐘 µs 級；幀不對齊但時戳準 | 低 |
| B. libcamera 軟體同步 | `rpicam-vid --sync server` / `--sync client`，跨 Pi 對齊幀 | 幀對齊 | 低 |
| C. 硬體觸發 | 每台 Pi 依 PTP 時間打 GPIO 脈衝給相機的 XTR 腳 | 幀對齊到數十 µs | 高（官方相機要改板，見下） |

為什麼 A 就夠：融合節點需要的是**每幀時戳準**，不是同時拍。車在地面上，一顆相機看到就能定位；同時拍只有多相機三角定位才需要。

注意：`SensorTimestamp` 是 Pi 開機後的單調時鐘，要換算到 PTP 校正過的系統時鐘；代表曝光中點要再加半個曝光時間。

**C 的做法（官方文件已查證）**：

- 觸發腳是板子上標 **XTR** 的點；要**拆掉板上 SMD 電阻 R11**，不拆不會進入外部觸發模式。
- XTR 是 **1.8 V 輸入**；Pi GPIO 是 3.3 V，要分壓：串 1.5 kΩ、再 1.8 kΩ 接地（3.3 × 1.8/3.3 ≈ 1.8 V）。
- 曝光時間 = 低電位脈衝寬度 + 14.26 µs；幀率由脈衝頻率決定。多顆相機可以接同一個脈衝。
- 開啟：`echo 1 | sudo tee /sys/module/imx296/parameters/trigger_mode`

第一批先不做 C，不用改板。

## 5. 架設規則

- **盡量朝下**，傾角最好 ≤ 30–40°。斜拍時解析度隨距離下降、容易被遮，車高造成的框中心偏移也變大；斜拍的話校正平面要做在車身高度（現行設定的 `z_ref`），不是地板。
- 相鄰相機畫面**重疊 20–30%**，交接不斷、也方便對齊座標系。
- 支架要剛性；鏡頭對焦／光圈螺絲鎖死。相機一動就要重新校正。
- 避開窗戶、燈具直射、反光地板。60 Hz 電源下日光燈／便宜 LED 會 120 Hz 閃，短快門會有條紋。

裝在 3 m 高、朝正下方（IMX296，3.45 µm，1456 px 寬；車約 42 × 28 cm）：

| 鏡頭焦距 | 水平視角 | 地面涵蓋寬 | 解析度 | 車在畫面中 |
| --- | --- | --- | --- | --- |
| 4 mm | 64° | 3.7 m | 2.6 mm/px | 162 × 108 px |
| 2.8 mm | 83° | 5.3 m | 3.7 mm/px | 114 × 76 px |
| 2.1 mm | 99° | 7.0 m | 4.9 mm/px | 86 × 57 px |

公式：涵蓋寬 = 2 × 高度 × tan(視角/2)。例：場地 10 × 8 m、2.8 mm 鏡頭，扣重疊每顆有效約 4 × 3 m → 約 **9 顆**。

YOLO 輸入是 512×512。整張 1456 px 縮到 512，車只剩約三分之一大小；在濾波器預測位置附近裁一塊 ROI 再送進 YOLO，可以保住解析度，也比較快。

## 6. 每套採購清單

| 項目 | 數量 | 備註 |
| --- | --- | --- |
| Raspberry Pi 5（4 GB） | 1 | |
| 主動散熱 | 1 | 持續影像處理會熱 |
| PoE+ HAT（Pi 5 相容） | 1 | |
| 官方 Global Shutter Camera | 1 | 彩色；要免改板的硬體觸發改買 InnoMaker |
| CS-mount 2.8–4 mm 鏡頭 | 1 | 涵蓋 1/2.9" |
| **15 → 22 pin 相機排線** | 1 | Pi 5 是 22 pin 小座，相機附 15 pin，容易漏 |
| microSD / NVMe | 1 | |
| 剛性支架 | 1 | |
| AI HAT+（選配） | 1 | 只在 Pi 5 CPU 跑 YOLO 太慢時才買；要把模型轉成 Hailo 格式 |

整套另需：PoE+ 交換器（總功率夠 N 台 Pi 5）、主電腦（網卡支援 PTP 硬體時戳，`ethtool -T` 確認）。

## 7. 要跟老師先決定的事

- [ ] 預算與相機總數上限
- [ ] 實景 YOLO 重新標注的人力：現有模型是用模擬影像訓練的，實景要拍、要標、要重新訓練
- [ ] YOLO 在 Pi 上跑（可能要加 AI HAT+），還是影像傳回主電腦算（要處理頻寬）
- [ ] 相機是否也要給 yaw（要的話見附錄）
- [ ] 同步做到 A（只對時）就好，還是之後要做 C（硬體觸發）
- [ ] 場地是否已有動作捕捉（OptiTrack / Vicon）可當 ground truth
- [ ] 設備是長期架設還是每次拆裝（拆裝就每次重校正）

## 8. 明天現場要確認

- [ ] 場地長寬、**天花板高度**、柱子與障礙物位置（帶雷射測距儀）
- [ ] 天花板結構：輕鋼架／水泥／桁架？能否鑽孔或夾具固定？需不需要升降梯？
- [ ] 天花板既有物：燈、灑水頭、冷氣出風口、橫樑
- [ ] 插座、網路孔位置；主電腦放哪；到各相機點的佈線距離
- [ ] 能否接自己的 PoE 交換器、網路限制（VLAN、IP）
- [ ] **地板能否貼膠帶標記點**（實體沒有 Isaac 的 GT，單應性要靠量過座標的地面標記來校正）
- [ ] 燈光種類、白天／晚上差異、窗戶陽光、地板反光（手機慢動作拍燈看閃爍）
- [ ] 人員走動與隱私考量
- [ ] 每面牆和天花板拍照 + 全景，手繪平面圖標尺寸

帶：雷射測距儀、捲尺、印好的棋盤格、筆電 + webcam（站梯子拍一張，看車在畫面裡有幾 px）。

## 9. 驗證步驟（先買 2 套）

1. 兩台 Pi 跑 PTP，確認 `ptp4l` offset 收斂到 µs 級。
2. 兩顆相機拍同一個 LED 閃爍／旋轉物，比對兩邊時戳差。
3. 量 Pi 5 CPU 跑 `best.onnx`（512×512）的 fps，再試 ROI 裁切；不夠再評估 AI HAT+。
4. 拍實景影像，標注後重新訓練 YOLO。
5. 地面貼標記點，擬合每顆相機的單應性；量這套硬體的 `delay`、定位誤差和 `body_offset`。
6. 依結果決定是否升級到 B／C，再依場地擴充數量。
7. Isaac 裡先模擬配置：相機 `horizontalAperture` 5.02 mm、`verticalAperture` 3.75 mm、`focalLength` 填鏡頭焦距；在新 stage 參考 `kros_car.usd`，不改原檔。

## 未確認事項

- Pi 5 CPU 跑現有 YOLO 的實際 fps，要實測。
- 各品項價格未詢價。

## 附錄：如果之後要相機也量 yaw

| 做法 | 車上要加什麼 | 注意 |
| --- | --- | --- |
| 小 tag | 車頂角落或保險桿上平面，貼幾張 6–8 cm 的 AprilTag | 不用在車中心，看到任一張就有位姿；tag 小，要 4 mm 鏡頭或裝低一點才夠 25–30 px；位置要低於 LiDAR 掃描面 |
| LED 標記 | 車頭 2 顆、車尾 1 顆小 LED，接車上電源 | 最不佔位置；短曝光下只剩亮點，好偵測。用可見光 LED：官方相機有 IR 濾鏡，拆掉不可逆、保固失效 |

## Sources

- [Raspberry Pi Global Shutter Camera 官方文件（外部觸發、R11、1.8 V）](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- [Raspberry Pi Camera 文件（IR 濾鏡）](https://www.raspberrypi.com/documentation/accessories/camera.html)
- [Raspberry Pi Global Shutter Camera 發表文](https://www.raspberrypi.com/news/new-raspberry-pi-global-shutter-camera/)
- [InnoMaker IMX296 GS 模組（外部觸發）](https://www.carrefouruae.com/mafuae/en/miscellaneous/innomaker-gs-camera-module-with-imx296-color-sensor-support-global-shutter-external-trigger-158mpixel-up-to-60fps-1456x1088-pixels-compatible-with-raspberry-pi-global-shutter-camera/p/3233002379155)
- [Canonical：How to synchronize two Raspberry Pi 5s using LinuxPTP](https://canonical-industrial-documentation.readthedocs-hosted.com/en/latest/iot-communication-protocols/how-to/rpi5-ptp-time-sync)
- [IETF 郵件：Rpi5 and hardware PTP](https://mailarchive.ietf.org/arch/msg/l4s-discuss/0_vtoK0rMDapNUxcptmrYyD2Y9A/)
- [Austin's Nerdy Things：Pi PTP 教學](https://austinsnerdythings.com/?p=9724)
- [Raspberry Pi 文件 PR #4049：rpicam-apps 相機同步](https://github.com/raspberrypi/documentation/pull/4049/files)
- [libcamera：camera sync 演算法 patch](https://patchwork.libcamera.org/patch/22687/)
- [Ultralytics：Raspberry Pi 指南與 benchmark](https://docs.ultralytics.com/guides/raspberry-pi)
- [Ultralytics 社群：Pi 5 跑 YOLO11n NCNN](https://community.ultralytics.com/t/raspberry-pi-5-crash-when-running-yolov11n-ncnn/1525)
- [raspberry.tips：AI HAT+（Hailo-8L / Hailo-8）benchmark](https://raspberry.tips/en/raspberrypi-tutorials/raspberry-pi-ai-hat-plus-ai-acceleration)
