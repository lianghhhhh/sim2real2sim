#!/bin/bash
# 【樹莓派】安裝 (一台做一次)。樹莓派與相機跟別人共用, 所以這支**不改任何系統設定**:
#   * 不改主機名稱、不關系統的對時服務、不裝開機自動啟動的服務、不佔住相機
#   * 只在你的家目錄建 ~/env_cam (程式、venv、log、照片都在裡面), 另外 apt 補裝缺的套件
#   * 移除: rm -rf ~/env_cam   (apt 裝的套件留著不影響別人; 要移就 sudo apt remove linuxptp)
#
# 用你自己的帳號跑 (不要 sudo; 需要時它自己會叫 sudo 裝套件):
#     bash pi_install.sh
# 通常不用自己登入跑: 主電腦上 `src/env_cam/main_pc/setup/pis.sh setup env_cam_0` 會送過來執行,
# 然後 `pis.sh deploy` 把程式碼、設定檔、模型、env_cam.sh 放進 ~/env_cam。
#
# 之後每次要用: ~/env_cam/env_cam.sh start detect   用完: ~/env_cam/env_cam.sh stop
#
# 樹莓派沒有外網時 (區網的路由器沒接外網): pis.sh setup 會用 ssh 通道借主電腦的網路,
# 並設 ENV_CAM_PROXY=http://127.0.0.1:<port> (apt / pip 走它) 和 ENV_CAM_NOW=<主電腦的時間>。
set -euo pipefail
ROOT="${ENV_CAM_ROOT:-$HOME/env_cam}"
IFACE="${IFACE:-eth0}"

[ "$(id -u)" = 0 ] && { echo "請用你自己的帳號跑, 不要 sudo (程式要裝在你的家目錄)"; exit 1; }
. /etc/os-release
echo "== $(hostname): $PRETTY_NAME $(uname -m), 使用者 $(whoami), 裝到 $ROOT"
[ "$(uname -m)" = aarch64 ] || echo "!! 不是 64-bit (aarch64), onnxruntime 可能裝不起來"

APT_OPTS=()
if [ -n "${ENV_CAM_PROXY:-}" ]; then
    echo "== 借主電腦的網路: $ENV_CAM_PROXY"
    export http_proxy="$ENV_CAM_PROXY" https_proxy="$ENV_CAM_PROXY"
    APT_OPTS=(-o "Acquire::http::Proxy=$ENV_CAM_PROXY" -o "Acquire::https::Proxy=$ENV_CAM_PROXY"
              -o Acquire::http::Pipeline-Depth=0 -o Acquire::Check-Date=false)
fi
# 沒外網 -> 樹莓派的時鐘可能停在上次關機 (沒電池), https 憑證會被判成「還沒生效」。差太多就對主電腦的時間
if [ -n "${ENV_CAM_NOW:-}" ]; then
    d=$(( $(date +%s) - ENV_CAM_NOW )); d=${d#-}
    if [ "$d" -gt 60 ]; then
        echo "== 時鐘跟主電腦差 ${d} s, 先對到主電腦的時間 (sudo date)"
        sudo date -s "@$ENV_CAM_NOW" >/dev/null
    fi
fi

# ---- 1. 系統套件: 只補缺的 (Raspberry Pi OS 通常已經有 picamera2 / numpy) -----------------
need=()
python3 -c 'import picamera2' 2>/dev/null || need+=(python3-picamera2)
python3 -c 'import cv2'       2>/dev/null || need+=(python3-opencv)
python3 -c 'import numpy'     2>/dev/null || need+=(python3-numpy)
python3 -c 'import yaml'      2>/dev/null || need+=(python3-yaml)
python3 -c 'import venv'      2>/dev/null || need+=(python3-venv)
command -v ptp4l  >/dev/null || need+=(linuxptp)
command -v ethtool >/dev/null || need+=(ethtool)
command -v fuser  >/dev/null || need+=(psmisc)
command -v rsync  >/dev/null || need+=(rsync)
if [ ${#need[@]} -gt 0 ]; then
    echo "== 要用 apt 補裝: ${need[*]} (需要 sudo)"
    sudo apt-get "${APT_OPTS[@]}" update -qq
    sudo apt-get "${APT_OPTS[@]}" install -y -qq --no-install-recommends "${need[@]}"
else
    echo "== 系統套件都有了"
fi

# ---- 2. 自己的 venv: 只多裝 onnxruntime (不用 torch); 看得到系統的 picamera2 / cv2 -------------
mkdir -p "$ROOT"/{src,config,models,records,snaps,logs,run}
if [ ! -x "$ROOT/venv/bin/python" ]; then
    python3 -m venv --system-site-packages "$ROOT/venv"
fi
"$ROOT/venv/bin/pip" install -q --upgrade pip
"$ROOT/venv/bin/pip" install -q onnxruntime
"$ROOT/venv/bin/python" -c "import picamera2, cv2, numpy, yaml, onnxruntime; print('== python 套件 OK, onnxruntime', onnxruntime.__version__)"

# ---- 3. PTP 設定檔 (放在 ~/env_cam, 不寫 /etc); env_cam.sh start 時才會用到 -----------------
HW=software
if ethtool -T "$IFACE" 2>/dev/null | grep -q 'hardware-transmit'; then HW=hardware; fi
PTPVER=$(ptp4l -v 2>/dev/null | head -1 | cut -d. -f1)
ROLE=slaveOnly; [ "${PTPVER:-3}" -ge 4 ] 2>/dev/null && ROLE=clientOnly
cat > "$ROOT/ptp4l.conf" <<EOF
# env_cam: 樹莓派只當 PTP client, 主電腦是 grandmaster。env_cam.sh start 時才跑, stop 就停。
[global]
$ROLE              1
time_stamping          $HW
network_transport      UDPv4
step_threshold         0.5
EOF
echo "== PTP: $IFACE 用 $HW 時戳 (ptp4l $(ptp4l -v 2>/dev/null | head -1))"
[ "$HW" = software ] && echo "   網卡沒有硬體時戳, 用軟體時戳 (精度 ~幾十 µs, 對這個用途還是夠)"

# ---- 4. 檢查 -----------------------------------------------------------------------------
echo "== 相機:"
(rpicam-hello --list-cameras 2>&1 || libcamera-hello --list-cameras 2>&1 || echo "   (沒有 rpicam-hello, 跳過)") | sed 's/^/   /' | head -8
if sudo -n true 2>/dev/null; then
    echo "== sudo: 不用密碼 (pis.sh 可以一次啟動 8 台)"
else
    echo "== sudo: 要密碼。start / stop 時會問 (對時要 sudo); pis.sh start 會一台一台問"
fi
echo "完成。主電腦上: src/env_cam/main_pc/setup/pis.sh deploy   之後 ~/env_cam/env_cam.sh start preview"
