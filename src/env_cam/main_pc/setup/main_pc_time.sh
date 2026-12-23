#!/bin/bash
# 【主電腦】整個系統的時間基準:
#   * PTP grandmaster (ptp4l) -> 8 台樹莓派 (有線, µs 等級)
#   * chrony server           -> 車上電腦 (Wi-Fi, ms 等級)
#   * 主電腦自己的系統時鐘由 chrony 對網路時間 (主電腦連得到外網時, 例如它的 Wi-Fi 連學校網路); 沒網路也照樣當基準 (local stratum 10)
#
#     sudo bash src/env_cam/main_pc/setup/main_pc_time.sh <接交換器的網卡> <區網網段>
#     sudo bash src/env_cam/main_pc/setup/main_pc_time.sh enp5s0 192.168.1.0/24
#
# 網卡名字: `ip -br addr` 看哪一張的 IP 在 192.168.1.x。重跑沒關係。
set -euo pipefail
NIC="${1:?用法: sudo bash main_pc_time.sh <網卡> <網段, 例如 192.168.1.0/24>}"
SUBNET="${2:?要給區網網段, 例如 192.168.1.0/24}"
[ "$(id -u)" = 0 ] || { echo "要用 sudo 跑"; exit 1; }

apt-get install -y -qq linuxptp chrony ethtool >/dev/null

HW=software
if ethtool -T "$NIC" | grep -q 'hardware-transmit'; then HW=hardware; fi
echo "== $NIC: $HW timestamping"
ethtool -T "$NIC" | sed 's/^/   /' | head -20
[ "$HW" = software ] && echo "!! 這張網卡沒有 PTP 硬體時戳。可以用 (軟體時戳 ~10-50 µs), 要更準就加一張 Intel i210 之類的網卡"

mkdir -p /etc/linuxptp
cat > /etc/linuxptp/env-cam-gm.conf <<EOF
# env_cam: 主電腦當 grandmaster (priority1 最小 = 最優先; 樹莓派都設成只能當 client)
[global]
priority1              10
priority2              10
time_stamping          $HW
network_transport      UDPv4
logSyncInterval        -2
summary_interval       4
EOF

cat > /etc/systemd/system/env-cam-ptp4l-gm.service <<EOF
[Unit]
Description=env_cam PTP grandmaster on $NIC
After=network-online.target chrony.service
Wants=network-online.target

[Service]
ExecStart=/usr/sbin/ptp4l -i $NIC -f /etc/linuxptp/env-cam-gm.conf -m
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

if [ "$HW" = hardware ]; then
    # 系統時鐘 (chrony 管) -> 網卡的 PTP 時鐘; -rr: 系統時鐘也是時間來源
    cat > /etc/systemd/system/env-cam-phc2sys-gm.service <<EOF
[Unit]
Description=env_cam: 系統時鐘 -> $NIC 的 PTP 時鐘
After=env-cam-ptp4l-gm.service
Requires=env-cam-ptp4l-gm.service

[Service]
ExecStart=/usr/sbin/phc2sys -a -rr -m -u 8
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
    systemctl daemon-reload
    systemctl enable --now env-cam-phc2sys-gm >/dev/null
else
    rm -f /etc/systemd/system/env-cam-phc2sys-gm.service
fi
systemctl daemon-reload
systemctl enable env-cam-ptp4l-gm >/dev/null
systemctl restart env-cam-ptp4l-gm
[ "$HW" = hardware ] && systemctl restart env-cam-phc2sys-gm

# chrony server 給車用
CONF=/etc/chrony/chrony.conf
sed -i '/# >>> env_cam/,/# <<< env_cam/d' "$CONF"
cat >> "$CONF" <<EOF
# >>> env_cam (setup/main_pc_time.sh)
allow $SUBNET
local stratum 10
# <<< env_cam
EOF
systemctl restart chrony
sleep 2
echo
echo "== ptp4l:"; journalctl -u env-cam-ptp4l-gm -n 3 --no-pager -o cat | sed 's/^/   /'
echo "== chrony:"; chronyc tracking | grep -E 'Reference|Stratum|System time' | sed 's/^/   /'
echo "完成。防火牆有開的話要放行 UDP 319/320 (PTP) 與 123 (chrony): sudo ufw allow 319:320/udp; sudo ufw allow 123/udp"
