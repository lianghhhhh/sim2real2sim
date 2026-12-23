# `calibration/`：A395 8 台相機的內參與外參

實機相機參數的**唯一正本**，骨架系統與小車專案讀同一份。由 `calib` 指令寫入（操作見 [`docs/calibration_runbook.md`](../docs/calibration_runbook.md)），**不要手動改**。
模擬的參數不放這裡（`tmp/calib_sim_store/`）。

```
calibration/
  current.json                       目前使用的外參版本（從這裡開始讀；做完第一次外參才有）
  extrinsics/<版本>/cam_XX.json      每台完整參數：內參 + 外參 ← 一般只需要這個
                    summary.json     這一版的品質、來源、上一版
  intrinsics/<相機序號>/<時間>.json  只有內參（外參是單位矩陣，不能拿來定位）
  focus/<相機序號>/<時間>.json       對焦紀錄
  focus_check/<時間>.json            8 台一次的對焦檢查（`calib focus --check`；第一次的當基準）
  history.jsonl                      每次發布一行
  nodes.yaml                         各台 Pi 的 IP（現場改過才有；不進 git）
```

- **版控**：除了 `nodes.yaml` 都進 git。每次校正完 commit。
- **舊版本不刪、不改**：實驗紀錄只記版本編號，重建時回來這裡找參數。

## 怎麼讀（Python，只需要 numpy 與 opencv）

```python
import json
from pathlib import Path

import cv2
import numpy as np


def load_cameras(root):
    """目前版本的所有相機：{camera_id: (K, D, R, t)}。"""
    root = Path(root)
    current = json.loads((root / "current.json").read_text(encoding="utf-8"))
    cams = {}
    for cid, info in current["cameras"].items():
        d = json.loads((root / info["file"]).read_text(encoding="utf-8"))
        assert d["distortion_model"] == "equidistant"
        E = np.array(d["extrinsic_matrix"], float)
        cams[int(cid)] = (np.array(d["camera_matrix"], float), np.array(d["distortion"], float), E[:3, :3], E[:3, 3])
    return cams


def world_to_pixel(cam, points):
    """世界座標 (N, 3) m → OpenCV 像素 (N, 2)。只能給在相機前方的點。"""
    K, D, R, t = cam
    uv, _ = cv2.fisheye.projectPoints(np.asarray(points, float).reshape(-1, 1, 3), cv2.Rodrigues(R)[0], t, K, D)
    return uv.reshape(-1, 2) - 0.5


def pixel_to_ray(cam, uv):
    """OpenCV 像素 (N, 2) → 視線的起點（相機中心）與單位方向（世界座標）。"""
    K, D, R, t = cam
    xy = cv2.fisheye.undistortPoints(np.asarray(uv, float).reshape(-1, 1, 2) + 0.5, K, D).reshape(-1, 2)
    d = np.c_[xy, np.ones(len(xy))] @ R
    return -R.T @ t, d / np.linalg.norm(d, axis=1, keepdims=True)
```

像素落在地面（或已知高度 z 的平面）的位置：`center + (z - center[2]) / ray[2] * ray`。
`car_tracker` 也可以直接用自己的 `camera_model.load_camera_json()`，它讀同一個格式。

## 使用前要知道

| 項目 | 內容 |
|---|---|
| 鏡頭模型 | **等距魚眼**（`equidistant`），`distortion` 是 `cv2.fisheye` 的 k1～k4。**不能**用 `cv2.projectPoints`，也不能把 `K[R\|t]` 直接乘在原始像素上 |
| 像素座標 | 影像左緣 = 0、第一個像素的中心 = 0.5。OpenCV 的像素中心是整數，所以 **OpenCV 像素 = 本檔像素 − 0.5**（上面的範例已處理；`car_tracker.camera_model` 沒有處理，餵進去的像素要先 + 0.5） |
| 外參方向 | `extrinsic_matrix` 是 world → camera：`x_cam = R @ X_world + t`；相機位置 = `-R.T @ t` |
| 世界座標 | 右手、單位 m；原點 = 5×5 m 骨架區中心的地面，+X 朝窗戶端、+Z 朝上 |
| 畫面方向 | 相機倒掛，Pi 節點輸出時已轉正 180 度，參數對應轉正後的影像。**不經過 `pinode` 自己取像時，要先轉 180 度** |
| 影像大小 | 1456×1088。影像縮放 s 倍時，K 的前兩列（fx、fy、cx、cy）都乘 s，`distortion` 不變 |

**換成小車自己的座標系**：在地面量出小車原點在本座標系的位置 `(x0, y0)` 與 +X 的方向角 `yaw`，
令 `Rz` = 繞 Z 軸轉 `yaw` 的矩陣、`p0 = (x0, y0, 0)`，則 `X_car = Rz.T @ (X_world - p0)`；外參改成 `R_car = R @ Rz`、`t_car = R @ p0 + t`。

**世界座標相對房間約歪 1.8°（2026-12-17，已知、未修正）**：+X 方向由原點板子的擺放決定，而地上放板子的小框相對 5×5 m 外圈膠帶貼歪了。
在本座標系中，外圈膠帶與相機排列的「朝窗戶」方向是 **+1.8°**（從上往下看逆時針；2.5 m 外約差 8 cm）。

- 外參檔**沒有**修正這個角度。相機之間的相對位置不受影響，骨架目前直接使用、不修正。
- 小車要和外圈膠帶對齊時，用上面的換算，`yaw = np.radians(1.83)`、`p0 = (0, 0, 0)`（原點不變）。已經自己量過小車座標系的 `yaw` 就不要再加一次。
- **目前版本 `20261221-144807` 仍適用**：相機排列算出 1.83°（`20261221-095637` 是 1.81°、更早的測試版 1.82°），原點和 `20261221-095637` 差不到 1 mm；外圈膠帶沒有重新量。
- 數值來自版本 `20261216-combined-test`：外圈膠帶四邊平均 1.83°（1.75～1.99°）、兩面側牆的相機排列 1.82°，精度約 ±0.1°。兩者都是人工量測與安裝的結果，沒有直接量過牆面。
- 換版後要重新確認（板子每次擺放約差 0.1°；小框重貼就完全不同）。用相機排列粗估：

```python
cams = load_cameras("calibration")
C = {c: -R.T @ t for c, (K, D, R, t) in cams.items()}
yaw_deg = np.mean([np.degrees(np.arctan2(*(C[b] - C[a])[[1, 0]])) for a, b in ((5, 7), (3, 1))])   # 兩面側牆：門端 → 窗戶端
```

**版本**（預測誤差是估計值、不是實測）：相機動過就要換版，**資料要配錄影當時的版本**。

| 版本 | 適用的資料 | 預測 | 說明 |
|---|---|---|---|
| `20261221-144807` | 2026-12-21 14:24 以後（目前版本） | 1.44 mm | 8 台重走一圈 |
| `20261221-134109` | 不要用 | 1.85 mm | 發布前 cam3 已移動約 1.8 px，cam3 是移動前的位置 |
| `20261221-095637` | 2026-12-21 上午（到 10:09 確認沒有移動） | 1.48 mm | 第一版正式外參；之後 cam7 被動過（約 2.6°） |
| `20261216-combined-test` | 只供測試 | — | 已被取代 |

**什麼時候會換版**：重新走一圈、單台補走、監控發現相機被碰到而更新。長時間執行的程式要偵測 `current.json` 的 `version` 改變後重讀。

所有欄位的定義見 [`docs/data_format.md`](../docs/data_format.md) 第 3 節與 3.1。
