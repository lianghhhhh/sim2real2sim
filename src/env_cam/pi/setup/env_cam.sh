#!/bin/bash
# 【樹莓派】每次要用的時候手動啟動、用完停止 (樹莓派與相機跟別人共用, 不開機自動跑)。
# 部署到 ~/env_cam/env_cam.sh (主電腦 pis.sh deploy 放的)。
#
#   ~/env_cam/env_cam.sh start preview     只開相機 + 預覽網頁 :8080 (對焦、拍校正照片)
#   ~/env_cam/env_cam.sh start detect      平常: YOLO + 送框給車
#   ~/env_cam/env_cam.sh start record      detect + 每秒存 2 張照片 (訓練 YOLO)
#   ~/env_cam/env_cam.sh switch detect     換模式 (只重開程式, 對時不斷)
#   ~/env_cam/env_cam.sh stop              全部停掉, 系統的對時服務還原, 相機還給別人
#   ~/env_cam/env_cam.sh status            在跑嗎? 什麼模式? 對時狀況? 最新一行狀態
#   ~/env_cam/env_cam.sh logs              看程式輸出 (Ctrl-C 離開, 程式繼續跑)
#   ~/env_cam/env_cam.sh sync              看對時的詳細輸出 (PTP 或 chrony)
#
# start 做的事:
#   1. 檢查相機有沒有被別人的程式佔著
#   2. 對時:
#      PTP=off (現在用的): 不動系統, 用這台本來的 chrony (已經設成跟主電腦對), 只檢查它對上了沒有。不用 sudo。
#      PTP=on: (要 sudo) 暫停系統的 systemd-timesyncd / chrony, 背景跑 ptp4l + phc2sys 跟主電腦對時,
#      等到對上 (最多 90 s)。stop 時把暫停的服務開回來。
#   3. 背景跑 env_cam_pi.pi_main (nohup, ssh 斷了也繼續跑), 輸出在 ~/env_cam/logs/pi_main.log
#
# 設定在 ~/env_cam/env_cam.conf (pis.sh deploy 依主電腦的 pis.conf 產生):
#   NAME=cam0  BRIDGE=192.168.1.50  EXTRA_ARGS="--fps 20 --exposure-us 3000 --roi-scale 8 --roi-min 320"  IFACE=eth0  PTP=on
# PTP=off: 不跑 PTP, 時戳的準度 = 系統本來的對時 (chrony 跟主電腦對, 有線約 0.1 ms, 夠用)。
set -u
ROOT="${ENV_CAM_ROOT:-$HOME/env_cam}"
CONF="$ROOT/env_cam.conf"
NAME=; BRIDGE=; EXTRA_ARGS=; IFACE=eth0; PTP=on
# shellcheck disable=SC1090
[ -f "$CONF" ] && . "$CONF"
RUN="$ROOT/run"; LOG="$ROOT/logs"
mkdir -p "$RUN" "$LOG"

say() { echo "[env_cam${NAME:+ $NAME}] $*"; }
alive() { [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null; }
# 給 root 程序用: 普通使用者 kill -0 不到 root 的程序, 看 /proc 就好
alive_any() { [ -f "$1" ] && [ -d "/proc/$(cat "$1")" ]; }
SUDO_OK=
need_sudo() {
    [ -n "$SUDO_OK" ] && return 0
    if sudo -n true 2>/dev/null; then SUDO_OK=1; return 0; fi
    if [ -t 0 ]; then sudo -v && SUDO_OK=1 && return 0; fi
    say "對時需要 sudo 密碼, 但這裡沒有終端機可以問。用 ssh -t 連進來再跑, 或在 env_cam.conf 設 PTP=off"
    return 1
}

mode_args() {
    case "$1" in
        preview) echo "--no-detect $EXTRA_ARGS" ;;
        detect)  echo "--bridge $BRIDGE $EXTRA_ARGS" ;;
        record)  echo "--bridge $BRIDGE --record $ROOT/records $EXTRA_ARGS" ;;
        *) return 1 ;;
    esac
}

camera_busy() {
    # 誰開著相機的裝置 (libcamera 用 /dev/media* 與 /dev/video*)。看別的使用者的程序要 sudo。
    local devs pids
    devs=$(ls /dev/media* /dev/video* 2>/dev/null)
    [ -z "$devs" ] && return 1
    if sudo -n true 2>/dev/null; then pids=$(sudo fuser $devs 2>/dev/null)
    else pids=$(fuser $devs 2>/dev/null); fi
    pids=$(echo "$pids" | tr -s ' ' '\n' | grep -E '^[0-9]+$' | sort -u)
    local busy=0 comm unit
    for p in $pids; do
        comm=$(ps -o comm= -p "$p" 2>/dev/null)
        # 桌面的影音服務: 開著 /dev/media* 但不會擋住 picamera2 (2026-12-10 在 cam5 上它們開著,
        # 相機照樣開得起來)。不算佔用。
        case "$comm" in pipewire|pipewire-pulse|wireplumber) continue ;; esac
        busy=1
        unit=$(grep -o '[^/]*\.service' "/proc/$p/cgroup" 2>/dev/null | head -1)
        echo "   PID $p  使用者 $(ps -o user= -p "$p" 2>/dev/null)  $(ps -o args= -p "$p" 2>/dev/null | cut -c1-80)"
        case "$unit" in
            ""|user@*|session-*) ;;
            *) echo "     (系統服務 $unit: 對方同意的話 sudo systemctl stop $unit, 用完 sudo systemctl start $unit)" ;;
        esac
    done
    [ "$busy" = 1 ]
}

cpu_hogs() {
    # 別的程式吃很多 CPU 時 YOLO 會慢 (onnxruntime 4 執行緒會跟它互搶): 只警告, 不擋。
    # %CPU 是那支程式從開始到現在的平均。
    ps -eo pid,user,pcpu,args --sort=-pcpu 2>/dev/null | awk -v me=$$ \
        'NR > 1 && $1 != me && $3 >= 50 { printf "   PID %s  %s  %s%%  ", $1, $2, $3; for (i = 4; i <= NF && i < 8; i++) printf "%s ", $i; print "" }'
}

# 系統 chrony 對時的一行摘要 (PTP=off 時用)。回傳 0 = 對上了 (< 1 ms)
chrony_check() {
    local c
    c=$(chronyc -n -c tracking 2>/dev/null) || { say "!! 對時: 這台沒有 chrony 在跑 —— 時戳只有系統時鐘的準度, 融合可能對不上"; return 1; }
    # CSV: 2 = 對的伺服器, 5 = System time (秒, 負 = 本機比較快), 14 = Leap status
    echo "$c" | awk -F, -v who="[env_cam${NAME:+ $NAME}]" '{
        ms = -$5 * 1000; a = (ms < 0 ? -ms : ms)
        if ($14 == "Not synchronised" || $2 == "" || $2 == "0.0.0.0") {
            printf "%s !! 對時: chrony 還沒對上任何伺服器 (chronyc sources 看看) —— 時戳可能不準, 程式照樣開\n", who; exit 1 }
        if (a < 1)       printf "%s 對時 OK: 跟 %s 差 %+.3f ms (用系統的 chrony, 不跑 PTP)\n", who, $2, ms
        else if (a < 10) printf "%s 對時普通: 跟 %s 差 %+.1f ms (要 < 1 ms; 剛對上的話等 1 分鐘會好)\n", who, $2, ms
        else           { printf "%s !! 對時差太多: 跟 %s 差 %+.0f ms —— 融合會對不上 (主電腦 pis.sh sync 看)\n", who, $2, ms; exit 1 }
    }'
}

ptp_start() {
    [ "$PTP" = on ] || { chrony_check; return 0; }
    if alive_any "$RUN/ptp4l.pid"; then say "PTP 已經在跑"; return 0; fi
    need_sudo || return 1
    # 暫停系統的對時服務 (會跟 PTP 搶時鐘), 記下來 stop 時還原
    : > "$RUN/paused_services"
    for s in systemd-timesyncd chrony chronyd ntp ntpsec; do
        if systemctl is-active --quiet "$s" 2>/dev/null; then
            sudo systemctl stop "$s" && echo "$s" >> "$RUN/paused_services" && say "暫停 $s (stop 時會開回來)"
        fi
    done
    sudo bash -c "nohup ptp4l -i '$IFACE' -f '$ROOT/ptp4l.conf' -m > '$LOG/ptp4l.log' 2>&1 & echo \$! > '$RUN/ptp4l.pid'"
    if grep -q 'time_stamping *hardware' "$ROOT/ptp4l.conf"; then
        sudo bash -c "nohup phc2sys -a -r -m > '$LOG/phc2sys.log' 2>&1 & echo \$! > '$RUN/phc2sys.pid'"
        local f="$LOG/phc2sys.log"
    else
        local f="$LOG/ptp4l.log"            # 軟體時戳: ptp4l 直接調系統時鐘, 看它的 offset
    fi
    say "等 PTP 對上主電腦 (最多 90 s) ..."
    local i off
    for ((i = 0; i < 90; i++)); do
        sleep 1
        # 「... offset  -123 s2 ...」: s2 = 已鎖定; 只看最後一行
        off=$(grep -E 'offset +-?[0-9]+ s2' "$f" 2>/dev/null | tail -1 | sed -E 's/.*offset +(-?[0-9]+) s2.*/\1/')
        if [ -n "$off" ] && [ "${off#-}" -lt 100000 ]; then
            say "對上了 (offset ${off} ns, ${i} s)"
            return 0
        fi
        if ! alive_any "$RUN/ptp4l.pid"; then say "ptp4l 結束了, 看 $LOG/ptp4l.log"; return 1; fi
    done
    say "!! 90 s 還沒對上 (主電腦的 PTP 有開嗎? 看 env_cam.sh sync)。程式照樣開, 但時戳可能不準"
    return 0
}

ptp_stop() {
    local had=
    for p in phc2sys ptp4l; do
        if alive_any "$RUN/$p.pid"; then
            need_sudo || return 1
            sudo kill "$(cat "$RUN/$p.pid")" 2>/dev/null; had=1
        fi
        rm -f "$RUN/$p.pid"
    done
    if [ -s "$RUN/paused_services" ]; then
        need_sudo || return 1
        while read -r s; do
            sudo systemctl start "$s" && say "$s 開回來了"
        done < "$RUN/paused_services"
    fi
    rm -f "$RUN/paused_services"
    [ -n "$had" ] && say "PTP 停了"
    return 0
}

app_start() {
    local mode=$1 args
    args=$(mode_args "$mode") || { say "模式只有 preview | detect | record"; return 1; }
    [ -z "$NAME" ] && { say "env_cam.conf 沒有 NAME (主電腦跑過 pis.sh deploy 了嗎?)"; return 1; }
    if [ "$mode" != preview ] && [ -z "$BRIDGE" ]; then say "env_cam.conf 沒有 BRIDGE (車的 IP)"; return 1; fi
    if alive "$RUN/pi_main.pid"; then say "已經在跑 ($(cat "$RUN/mode" 2>/dev/null)), 要換模式用 switch"; return 1; fi
    if camera_busy > "$RUN/busy.txt"; then
        say "!! 相機正在被別的程式使用, 先請對方關掉:"; cat "$RUN/busy.txt"; return 1
    fi
    if [ "$mode" != preview ] && cpu_hogs > "$RUN/cpu.txt" && [ -s "$RUN/cpu.txt" ]; then
        say "注意: 有別的程式在吃 CPU, YOLO 會變慢。pis.conf 的 PI_EXTRA_ARGS 加 --threads 2 會好一點:"
        cat "$RUN/cpu.txt"
    fi
    local model="$ROOT/models/model.onnx"
    [ "$mode" != preview ] && [ ! -f "$model" ] && { say "沒有 $model (主電腦 pis.sh deploy)"; return 1; }
    echo "$mode" > "$RUN/mode"
    echo "===== $(date '+%F %T') start $mode" >> "$LOG/pi_main.log"
    # shellcheck disable=SC2086
    # cd 要獨立一行: 寫成 `cd && nohup python &` 的話 & 會套到整串, $! 變成子 shell 不是 python,
    # stop 就殺不到程式 (2026-12-02 模擬時踩到)。nohup 會 exec, 所以 $! 就是 python 本身。
    ( cd "$ROOT" || exit 1
      PYTHONPATH="$ROOT:$ROOT/src/car_loc_multicam:$ROOT/src/car_loc_camera" \
      ENV_CAM_SRC="$ROOT/src" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
      nohup "$ROOT/venv/bin/python" -u -m env_cam_pi.pi_main \
        --name "$NAME" --model "$model" \
        --cameras "$ROOT/config/env_cameras_real.yaml" --car-model "$ROOT/config/car_model_real.yaml" \
        --snap-dir "$ROOT/snaps" $args >> "$LOG/pi_main.log" 2>&1 < /dev/null &
      echo $! > "$RUN/pi_main.pid" )
    sleep 4
    if alive "$RUN/pi_main.pid"; then
        say "$mode 模式開始 (PID $(cat "$RUN/pi_main.pid")), 預覽網頁 http://$(hostname -I | awk '{print $1}'):8080/"
        tail -n 3 "$LOG/pi_main.log" | sed 's/^/   /'
    else
        say "!! 程式沒有起來, 最後的輸出:"; tail -n 15 "$LOG/pi_main.log" | sed 's/^/   /'; return 1
    fi
}

app_stop() {
    if alive "$RUN/pi_main.pid"; then
        local p; p=$(cat "$RUN/pi_main.pid")
        kill -TERM "$p" 2>/dev/null
        for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$p" 2>/dev/null || break; sleep 0.5; done
        kill -0 "$p" 2>/dev/null && kill -KILL "$p" 2>/dev/null
        say "程式停了 (相機已釋放)"
    fi
    rm -f "$RUN/pi_main.pid" "$RUN/mode"
}

cmd="${1:-status}"; shift || true
case "$cmd" in
start)
    m="${1:-detect}"
    mode_args "$m" >/dev/null || { say "模式只有 preview | detect | record"; exit 1; }
    ptp_start || exit 1
    app_start "$m" ;;
switch)
    m="${1:?switch preview|detect|record}"
    app_stop; app_start "$m" ;;
stop)
    app_stop; ptp_stop ;;
status)
    if alive "$RUN/pi_main.pid"; then say "在跑: $(cat "$RUN/mode" 2>/dev/null) 模式, PID $(cat "$RUN/pi_main.pid")"
    else say "沒在跑"; fi
    if alive_any "$RUN/ptp4l.pid"; then
        f="$LOG/phc2sys.log"; [ -f "$f" ] || f="$LOG/ptp4l.log"
        say "PTP 在跑: $(grep -E 'offset' "$f" 2>/dev/null | tail -1)"
    elif [ "$PTP" = on ]; then say "PTP 沒在跑 (start 時才會開)"
    else chrony_check; fi
    [ -s "$RUN/paused_services" ] && say "暫停中的系統服務: $(tr '\n' ' ' < "$RUN/paused_services")"
    l=$(grep -E 'fps|結束|Error|錯誤|!!' "$LOG/pi_main.log" 2>/dev/null | tail -1); [ -n "$l" ] && say "最新: $l"
    exit 0 ;;
logs)
    tail -n 30 -f "$LOG/pi_main.log" ;;
sync)
    if [ "$PTP" = on ]; then
        tail -n 5 "$LOG/ptp4l.log" 2>/dev/null; tail -n 5 "$LOG/phc2sys.log" 2>/dev/null
        echo "phc2sys (或軟體時戳時的 ptp4l) 的 offset 要在 ±幾千 ns 以內, s2 = 已鎖定"
    else
        chrony_check; chronyc -n sources 2>/dev/null
    fi ;;
*)
    sed -n '2,24p' "$0" ;;
esac
