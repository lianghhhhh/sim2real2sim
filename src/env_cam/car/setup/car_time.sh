#!/bin/bash
# 【車上】時間只聽主電腦 (chrony client)。樹莓派的框是 PTP 時間 (= 主電腦的時鐘),
# 車上的 IMU / 輪速 / LiDAR 是車上的時鐘, 兩個要對到同一個基準, 融合才對得起來。
#
#     sudo bash src/env_cam/car/setup/car_time.sh 192.168.1.10        # 主電腦的 IP
#
# Wi-Fi 上 chrony 通常 1~5 ms (車速 1 m/s = 1~5 mm)。重跑沒關係 (會先刪掉上次加的那段)。
set -euo pipefail
MAIN_PC="${1:?用法: sudo bash car_time.sh <主電腦 IP>}"
[ "$(id -u)" = 0 ] || { echo "要用 sudo 跑"; exit 1; }

# Ubuntu 上裝 chrony 會自動移除 systemd-timesyncd。已經裝了就不用網路;
# 沒裝又沒外網: 主電腦 `pis.sh net-shell car` 開的 shell 裡用 sudo -E 跑這支 (會帶著 proxy)
if ! command -v chronyd >/dev/null; then
    A=(); [ -n "${http_proxy:-}" ] && A=(-o "Acquire::http::Proxy=$http_proxy" -o "Acquire::https::Proxy=$http_proxy" -o Acquire::http::Pipeline-Depth=0)
    apt-get "${A[@]}" update -qq && apt-get "${A[@]}" install -y -qq chrony >/dev/null
fi
CONF=/etc/chrony/chrony.conf
cp -n "$CONF" "$CONF.env_cam_backup" || true
# 網路上的 pool / server 註解掉: 只能有一個基準, 不然車跟樹莓派會各對各的
sed -i -E 's/^(pool|server) /#env_cam# \1 /' "$CONF"
sed -i '/# >>> env_cam/,/# <<< env_cam/d' "$CONF"
cat >> "$CONF" <<EOF
# >>> env_cam (setup/car_time.sh)
server $MAIN_PC iburst prefer minpoll 2 maxpoll 4
makestep 0.1 3
# Windows (W32Time) 跟網路對時後回報的 root dispersion 會到好幾秒, 超過預設 maxdistance 3 秒
# 車就不採用主電腦 (sources 顯示 ^?)。跟樹莓派 (pinode_host.conf) 一樣放寬到 16 秒
maxdistance 16.0
# <<< env_cam
EOF
systemctl restart chrony
echo "等 10 秒同步 ..."; sleep 10
chronyc sources
chronyc tracking | grep -E 'Reference|System time|Last offset|RMS offset'
echo "Reference ID 要是 $MAIN_PC; System time 要在幾 ms 以內。還原: cp $CONF.env_cam_backup $CONF"
