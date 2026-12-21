#!/bin/bash
# 【主電腦】一次操作 8 台樹莓派 (透過 ssh)。設定在同一個資料夾的 pis.conf (或 PIS_CONF=...)。
# 樹莓派與相機跟別人共用: 沒有開機自動啟動, 每次用 start 開、用完 stop (stop 會把相機還回去、
# 把系統的對時服務開回來)。這支只是幫你 ssh 進每台跑 ~/env_cam/env_cam.sh; 也可以自己 ssh 進去跑。
#
#   pis.sh ping                          哪幾台連得到
#   pis.sh setup [名字...]               第一次: 把 pi_install.sh 送過去跑 (只裝到 ~/env_cam, 不改系統設定)
#                                        樹莓派沒有外網的話, 自動借主電腦的網路 (ssh 通道, 用完就沒了)
#   pis.sh deploy [名字...]              程式 (pi/) + 共用設定 (config/) + 模型 + env_cam.conf -> ~/env_cam
#   pis.sh start <模式> [名字...]         開始: 模式 preview (只開相機+預覽網頁) | detect (平常) | record (錄訓練資料)
#   pis.sh switch <模式> [名字...]        換模式 (對時不斷)
#   pis.sh stop [名字...]                 全部停掉, 相機與系統對時服務還原 —— 用完一定要做
#   pis.sh status [名字...]               在跑嗎? 什麼模式? PTP offset? 最新狀態
#   pis.sh logs 名字                      看那台的輸出 (Ctrl-C 離開, 程式繼續跑)
#   pis.sh sync [名字...]                 對時檢查: 每台 (+ 車) 跟主電腦差多少、合不合格 (chrony 模式整理成一張表)
#   pis.sh snap [資料夾 [名字...]]        每台存一張全解析度 PNG 下載回來 (外參用; 要在跑的狀態)
#   pis.sh view [scale [fps]]             產生 8 格總覽網頁 (每台的預覽串流 + 狀態), 用瀏覽器開; 預設 0.25 倍、2 fps
#   pis.sh fetch-snaps [資料夾 [名字...]]  預覽網頁存的照片 (內參棋盤格) 拉回來, 每台一個子資料夾
#   pis.sh clear-snaps [名字...]
#   pis.sh fetch-records [資料夾]         把每台錄的 JPEG 拉回來
#   pis.sh clear-records [名字...]
#   pis.sh car-sync                       共用設定 config/ (相機內外參、車型) 送到車上的 repo
#   pis.sh run '指令' [名字...]            每台都跑一個指令
#   pis.sh ssh 名字
#   pis.sh net-shell 名字|car             開一個「可以上網」的 shell (借主電腦的網路): 車上 git pull / apt 用
# 沒給名字 = pis.conf 裡全部。
#
# start / stop 要用 sudo (對時)。你的帳號 sudo 要密碼的話, pis.sh 沒辦法替你輸入 —— 會印出哪幾台失敗,
# 那幾台用 `pis.sh start-tty <模式> 名字` (一台一台問密碼) 或自己 ssh 進去 `~/env_cam/env_cam.sh start <模式>`。
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENVC="$(cd "$HERE/../.." && pwd)"             # src/env_cam
SRC="$(cd "$ENVC/.." && pwd)"                 # src
REPO="$(cd "$SRC/.." && pwd)"
CONF="${PIS_CONF:-$HERE/pis.conf}"
RDIR=env_cam                                   # 樹莓派上: ~/env_cam
RSH="~/$RDIR/env_cam.sh"

declare -A IP USR
NAMES=()
PI_USER=pi; BRIDGE=; CAR_USER=; CAR_REPO=; MAIN_PC=; MODEL=src/car_loc_camera/resource/best.onnx
PI_EXTRA_ARGS=; PI_IFACE=eth0; PI_PTP=on
while read -r line; do
    line="${line%%#*}"
    read -r a b c _ <<< "$line"
    [[ -z "${a:-}" ]] && continue
    if [[ "$a" == *=* ]]; then
        k="${line%%=*}"; k="${k// /}"; v="${line#*=}"; v="${v%"${v##*[! ]}"}"
        case "$k" in PI_USER|BRIDGE|CAR_USER|CAR_REPO|MAIN_PC|MODEL|PI_EXTRA_ARGS|PI_IFACE|PI_PTP) printf -v "$k" '%s' "$v";; esac
    else
        IP[$a]="$b"; USR[$a]="${c:-}"; NAMES+=("$a")
    fi
done < "$CONF"

SSH_OPTS=(-o ConnectTimeout=4 -o StrictHostKeyChecking=accept-new ${PIS_SSH_OPTS:-})   # PIS_SSH_OPTS="-i 金鑰" 之類
cmd="${1:-help}"; shift || true

targets() {  # 參數裡的名字, 沒有就全部
    if [ $# -gt 0 ]; then
        for n in "$@"; do [ -n "${IP[$n]:-}" ] || { echo "pis.conf 裡沒有 $n" >&2; exit 1; }; done
        echo "$@"
    else
        echo "${NAMES[@]}"
    fi
}
dest() { echo "${USR[$1]:-$PI_USER}@${IP[$1]}"; }
on() { local n=$1; shift; ssh "${SSH_OPTS[@]}" -o BatchMode=yes "$(dest "$n")" "$@"; }
each() {  # each 'cmd' names... (平行跑, 輸出前面加名字)
    local c=$1; shift
    for n in $(targets "$@"); do
        ( on "$n" "$c" 2>&1 | sed "s/^/[$n] /" ) &
    done
    wait
}
sudo_failed() {  # sudo_failed 指令 log: 列出 log 裡「sudo 要密碼而失敗」的那幾台, 有才印
    local bad
    bad=$(grep -F '需要 sudo 密碼' "$2" | sed -nE 's/^\[([^]]+)\].*/\1/p' | sort -u | tr '\n' ' ')
    [ -n "$bad" ] && echo "!! 這幾台 sudo 要密碼而失敗: ${bad}-> pis.sh $1 ${bad% }"
    return 0
}
# ---- 借主電腦的網路: 主電腦開 net_proxy.py (只聽 127.0.0.1), ssh -R 接到遠端的 127.0.0.1:RPORT ----
PROXY_PID=
proxy_up() {
    [ -n "$PROXY_PID" ] && return 0
    LPORT=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')
    python3 "$ENVC/main_pc/tools/net_proxy.py" --port "$LPORT" >/dev/null 2>&1 &
    PROXY_PID=$!
    trap '[ -n "$PROXY_PID" ] && kill $PROXY_PID 2>/dev/null' EXIT
    sleep 0.5
    curl -s -m 8 -o /dev/null -x "http://127.0.0.1:$LPORT" https://pypi.org/simple/ || \
        echo "!! 主電腦自己也連不到外網 (pypi.org)。先確認主電腦的 Wi-Fi 有連上: ping 8.8.8.8"
}
tunnel_opts() {  # 設好 RPORT 與 TUN (ssh 參數)。遠端 port 隨機, 避免跟共用樹莓派上別人的撞到
    RPORT=$(( 40000 + RANDOM % 9000 ))
    TUN=(-o ExitOnForwardFailure=yes -R "$RPORT:127.0.0.1:$LPORT")
}
# 只送 HEAD: /simple/ 是 PyPI 全部套件的清單 (幾十 MB), 整頁下載 6 s 內抓不完, 有外網也會被當成沒有
remote_online() { on "$1" 'curl -sfI -m 6 -o /dev/null https://pypi.org/simple/pip/' 2>/dev/null; }

check_mode() { case "$1" in preview|detect|record) ;; *) echo "模式只有 preview | detect | record"; exit 1;; esac; }

case "$cmd" in
ping)
    for n in "${NAMES[@]}"; do
        if ping -c1 -W1 "${IP[$n]}" >/dev/null 2>&1; then echo "$n ${IP[$n]} OK"; else echo "$n ${IP[$n]} 連不到"; fi
    done ;;
setup)
    for n in $(targets "$@"); do
        echo "===== $n ($(dest "$n"))"
        scp "${SSH_OPTS[@]}" "$ENVC/pi/setup/pi_install.sh" "$(dest "$n"):/tmp/env_cam_install.sh" || continue
        if remote_online "$n"; then
            ssh -t "${SSH_OPTS[@]}" "$(dest "$n")" "IFACE=$PI_IFACE bash /tmp/env_cam_install.sh"
        else
            echo "($n 沒有外網 -> 借主電腦的網路安裝)"
            proxy_up; tunnel_opts
            ssh -t "${SSH_OPTS[@]}" "${TUN[@]}" "$(dest "$n")" \
                "IFACE=$PI_IFACE ENV_CAM_PROXY=http://127.0.0.1:$RPORT ENV_CAM_NOW=$(date +%s) bash /tmp/env_cam_install.sh"
        fi
    done ;;
deploy)
    [ -f "$REPO/$MODEL" ] || { echo "找不到模型 $REPO/$MODEL (pis.conf 的 MODEL)"; exit 1; }
    # pis.conf 的名字 = 樹莓派送框時的相機名字, 必須跟 env_cameras_real.yaml 的 name 一樣:
    # 不一樣的話樹莓派不做 ROI、車上 bridge 把框當成不認得的相機丟掉、融合收不到、自動標注對不上。
    yaml_names=$(sed -nE 's/^ *- *name: *([^ #]+).*/\1/p' "$ENVC/config/env_cameras_real.yaml")
    bad=()
    for n in $(targets "$@"); do grep -qxF "$n" <<< "$yaml_names" || bad+=("$n"); done
    if [ ${#bad[@]} -gt 0 ]; then
        echo "!! pis.conf 的名字 ${bad[*]} 不在 config/env_cameras_real.yaml 裡 (那裡有: $(echo $yaml_names))"
        echo "   pis.conf 的第一欄要跟 env_cameras_real.yaml 的 name 一樣 (cam0..cam7)"
        [ "${PIS_FORCE:-}" = 1 ] || { echo "   (確定要照樣部署: PIS_FORCE=1 pis.sh deploy)"; exit 1; }
    fi
    for n in $(targets "$@"); do
        (
        R="$(dest "$n")"; RS=(-e "ssh ${SSH_OPTS[*]}")
        on "$n" "mkdir -p $RDIR/src/car_loc_multicam $RDIR/src/car_loc_camera $RDIR/models $RDIR/config" &&
        rsync -a --delete "${RS[@]}" --exclude __pycache__ --exclude '*.pyc' \
            "$ENVC/pi/env_cam_pi/" "$R:$RDIR/env_cam_pi/" &&
        rsync -a "${RS[@]}" --exclude COLCON_IGNORE "$ENVC/config/" "$R:$RDIR/config/" &&
        rsync -a --delete "${RS[@]}" --exclude __pycache__ \
            "$SRC/car_loc_multicam/car_loc_multicam" "$R:$RDIR/src/car_loc_multicam/" &&
        rsync -a --delete "${RS[@]}" --exclude __pycache__ \
            "$SRC/car_loc_camera/car_loc_camera" "$R:$RDIR/src/car_loc_camera/" &&
        rsync -a "${RS[@]}" "$REPO/$MODEL" "$R:$RDIR/models/model.onnx" &&
        rsync -a "${RS[@]}" "$ENVC/pi/setup/env_cam.sh" "$R:$RDIR/env_cam.sh" &&
        on "$n" "cat > $RDIR/env_cam.conf" <<EOF &&
# 由主電腦的 pis.sh deploy 產生 (依 pis.conf), 手改會被下次 deploy 蓋掉
NAME=$n
BRIDGE=$BRIDGE
EXTRA_ARGS="$PI_EXTRA_ARGS"
IFACE=$PI_IFACE
PTP=$PI_PTP
EOF
        echo "[$n] 部署完成 ($(basename "$MODEL"))。正在跑的話要 switch 一次才會用新的程式 / 設定" \
            || echo "[$n] 部署失敗"
        ) &
    done
    wait ;;
start)
    m="${1:?start preview|detect|record [名字...]}"; shift; check_mode "$m"
    [ "$PI_PTP" = on ] && echo "(每台要等 PTP 對上, 最多 90 s; 8 台同時進行)"
    out=$(mktemp); each "$RSH start $m" "$@" | tee "$out"
    sudo_failed "start-tty $m" "$out"; rm -f "$out" ;;
start-tty)
    m="${1:?start-tty preview|detect|record [名字...]}"; shift; check_mode "$m"
    for n in $(targets "$@"); do echo "===== $n"; ssh -t "${SSH_OPTS[@]}" "$(dest "$n")" "$RSH start $m"; done ;;
switch)
    m="${1:?switch preview|detect|record [名字...]}"; shift; check_mode "$m"
    each "$RSH switch $m" "$@" ;;
stop)
    out=$(mktemp); each "$RSH stop" "$@" | tee "$out"
    sudo_failed stop-tty "$out"; rm -f "$out" ;;
stop-tty)
    for n in $(targets "$@"); do echo "===== $n"; ssh -t "${SSH_OPTS[@]}" "$(dest "$n")" "$RSH stop"; done ;;
status)
    each "$RSH status" "$@" ;;
logs)
    n="${1:?logs 名字}"; ssh -t "${SSH_OPTS[@]}" "$(dest "$n")" "$RSH logs" ;;
sync)
    if [ "$PI_PTP" != on ]; then
        # chrony 模式: 每台 (+ 車) 收 chronyc 的 CSV 輸出, 整理成一張表
        tmp=$(mktemp -d)
        for n in $(targets "$@"); do
            ( on "$n" 'chronyc -n -c tracking; chronyc -n -c sources' > "$tmp/$n.txt" 2>&1 ) &
        done
        if [ $# -eq 0 ] && [ -n "$CAR_USER" ] && [ -n "$BRIDGE" ]; then
            ( ssh "${SSH_OPTS[@]}" -o BatchMode=yes "$CAR_USER@$BRIDGE" 'chronyc -n -c tracking; chronyc -n -c sources' \
                > "$tmp/car.txt" 2>&1 ) &
        fi
        wait
        python3 "$ENVC/main_pc/tools/chrony_report.py" --ref "$MAIN_PC" "$tmp"
        rm -rf "$tmp"
        exit 0
    fi
    each "$RSH sync 2>/dev/null | grep -E 'offset' | tail -1" "$@"
    echo "offset (ns) 要在 ±幾千以內、s2 = 已鎖定; 沒有輸出 = 那台沒在跑 (start) 或主電腦的 ptp4l 沒開"
    # 直接比時鐘, 只抓大錯: 例如「PTP 對上了但差 37 s」(TAI/UTC 弄錯) 或根本沒在對時。
    # ssh 建連線要 0.1~0.3 s, 所以這個數字只準到 ±(ssh 時間)。精確的看上面的 offset 與車上 bridge 的「年齡」。
    echo "--- 跟這台電腦的時鐘差 (只抓 > 0.5 s 的大錯; 主電腦上跑才有意義):"
    for n in $(targets "$@"); do
        t0=$(date +%s%N); r=$(on "$n" 'date +%s%N' 2>/dev/null); t1=$(date +%s%N)
        if [ -n "$r" ]; then
            d=$(( (r - t1) / 1000000 )); w=$(( (t1 - t0) / 1000000 ))
            flag=""; [ "${d#-}" -gt $(( w + 500 )) ] && flag="  <- 時鐘差很多, 對時壞了"
            echo "[$n] 遠端 - 本機 ≈ $d ms (誤差 ±$w ms)$flag"
        else echo "[$n] 連不到"; fi
    done
    if [ -n "$CAR_USER" ] && [ -n "$BRIDGE" ]; then
        echo "--- 車上 chrony:"
        ssh "${SSH_OPTS[@]}" -o BatchMode=yes "$CAR_USER@$BRIDGE" "chronyc tracking | grep -E 'Reference|System time|Last offset'" 2>&1 | sed 's/^/[car] /'
    fi ;;
snap)
    d="${1:-$REPO/car_run_data/env_cam/snaps}"; shift || true; mkdir -p "$d"
    for n in $(targets "$@"); do
        f="$d/$(curl -s -m 10 -OJ --output-dir "$d" -w '%{filename_effective}' "http://${IP[$n]}:8080/snap.png" 2>/dev/null | xargs -r basename)"
        if [ -s "$f" ]; then echo "$n -> $f"; else echo "$n 失敗 (有 start 嗎? pis.sh status)"; fi
    done ;;
view)
    python3 "$ENVC/main_pc/tools/pis_view.py" --conf "$CONF" \
        --out "$REPO/car_run_data/env_cam/pis_view.html" --scale "${1:-0.25}" --fps "${2:-2}" ;;
fetch-snaps)
    d="${1:-$REPO/car_run_data/env_cam/intrinsics}"; shift || true
    for n in $(targets "$@"); do
        mkdir -p "$d/$n"
        rsync -a -e "ssh ${SSH_OPTS[*]}" "$(dest "$n"):$RDIR/snaps/" "$d/$n/" && \
            echo "[$n] $(ls "$d/$n" | wc -l) 張 -> $d/$n"
    done ;;
clear-snaps)
    each "rm -f $RDIR/snaps/*.png && echo 清掉了" "$@" ;;
fetch-records)
    d="${1:-$REPO/car_run_data/env_cam/records}"; mkdir -p "$d"
    for n in "${NAMES[@]}"; do
        ( rsync -a -e "ssh ${SSH_OPTS[*]}" "$(dest "$n"):$RDIR/records/" "$d/" && echo "[$n] OK" ) &
    done
    wait
    echo "$(ls "$d" | wc -l) 張在 $d" ;;
clear-records)
    each "rm -f $RDIR/records/*.jpg && echo 清掉了" "$@" ;;
car-sync)
    [ -n "$CAR_USER" ] && [ -n "$CAR_REPO" ] || { echo "pis.conf 要有 CAR_USER / CAR_REPO"; exit 1; }
    rsync -av -e "ssh ${SSH_OPTS[*]}" --exclude COLCON_IGNORE "$ENVC/config/" "$CAR_USER@$BRIDGE:$CAR_REPO/src/env_cam/config/" ;;
run)
    c="${1:?run '指令' [名字...]}"; shift; each "$c" "$@" ;;
ssh)
    n="${1:?ssh 名字}"; exec ssh "$(dest "$n")" ;;
net-shell)
    n="${1:?net-shell 名字|car}"
    if [ "$n" = car ]; then
        [ -n "$CAR_USER" ] && [ -n "$BRIDGE" ] || { echo "pis.conf 要有 CAR_USER / BRIDGE"; exit 1; }
        D="$CAR_USER@$BRIDGE"
    else
        [ -n "${IP[$n]:-}" ] || { echo "pis.conf 裡沒有 $n"; exit 1; }
        D="$(dest "$n")"
    fi
    proxy_up; tunnel_opts
    P="http://127.0.0.1:$RPORT"
    echo "== $D: 這個 shell 裡可以上網 (經過主電腦)。sudo 要加 -E 才會帶著 proxy, 例如 sudo -E apt-get install ..."
    echo "   用完 exit。docker pull 不會經過這裡。"
    ssh -t "${SSH_OPTS[@]}" "${TUN[@]}" "$D" \
        "export http_proxy=$P https_proxy=$P HTTP_PROXY=$P HTTPS_PROXY=$P; exec bash -i" ;;
*)
    sed -n '2,28p' "$0" ;;
esac
