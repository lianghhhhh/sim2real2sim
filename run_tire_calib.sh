#!/bin/bash
# ═════════════════════════════════════════════════════════════════════════════
#  自訂輪胎摩擦 (scripts/isaac_tire_friction.py) 自動校正: μ 與 lat_ratio 一起校
#
#    1. 量 real 一次 (或 --real-csv 直接用實體車 / 之前量好的資料)
#    2. 迴圈:  Isaac 開 USD -> 自訂摩擦設成目前的 (μ, lat_ratio) -> Play
#              -> friction_test.launch.py 量一輪 sim
#              -> scripts/tire_calib_step.py 比對 sim 與 real, 算下一組 (μ, lat_ratio)
#              -> 修正量小於容許誤差就停
#    3. 結果寫到 car_run_data/<run>/calibrated_tire.json, 另外產生一份跟
#       scripts/isaac_change_tire.py 同格式的 calibrated_tire_snippet.py (GUI 裡直接貼上)
#
#  跟舊的 run_car.sh 差在哪:
#    * 只有自訂摩擦 (PhysX 地面材質那條路不要了)。sim 與 real 預設是**同一個 USD**,
#      差別只在自訂摩擦的參數 (sim-to-sim 驗證時 real 的參數就是「藏起來的真值」)
#    * 兩個參數一起校: lat_ratio 看自旋的「車體轉速 / 輪速」(跟 μ 無關), μ 看自旋的
#      輪子扭矩 (扣掉 lat_ratio 的影響)。見 scripts/tire_calib_step.py 檔頭
#    * 預設 USD 是 kros_car_mpc_sensor.usd (MPC 用的房間, 有牆 = 有 /scan, 8 台環境相機;
#      car_loc_lidar/maps/room.yaml 就是這間)
#    * sim 每一輪預設只跑 B1 自旋 (校正只用得到它), 時間省一半; real 多跑 B3 直行
#      (量馬達損耗, 實體車的扭矩要扣掉它; 模擬的損耗 ~0)
#
#  Isaac 端用 load_isaac_usd.py 的工作佇列模式 (沒改它): 每一輪重新開 USD、跑一次
#  isaac_tire_friction.py、設 mu / lat_ratio / front_share、Play。每輪都是乾淨的 stage,
#  不會碰到「Play 中加東西之後 Stop→Play 自訂摩擦失效」那個問題。
#
#  車子吃 joint_command_isaac, friction_test.launch.py 會一起開 actuator_model。
#  每一輪的 CSV / log / 比對 JSON / history.json 都在 car_run_data/<run 名稱>/。
# ═════════════════════════════════════════════════════════════════════════════
set -e

# ─────────────────────────────────────────────────────────────
# 預設值 (都可以用參數覆蓋, 見下方 usage)
# ─────────────────────────────────────────────────────────────
ISAAC_SIM_PATH="${ISAAC_SIM_PATH:-/home/liang/isaac-sim/isaac-sim.streaming.sh}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USD_PATH="$REPO_DIR/kros_car_mpc_sensor.usd"
REAL_USD_PATH=""            # 空 = 跟 USD_PATH 一樣
TIRE_SCRIPT="$REPO_DIR/scripts/isaac_tire_friction.py"

# ---- 自訂摩擦參數 ----
SIM_MU=0.6                 # sim 第 0 輪 (scripts/isaac_change_tire.py 目前的值)
SIM_LAT=1.17
REAL_MU=0.35                 # sim-to-sim 驗證: real 的真值 (--real-csv 時沒有用)
REAL_LAT=1.0               #   1.17 = 實體車 T_eff 0.59 ~ 0.60 對應的值
FRONT_SHARE=""              # 前輪載重比例, sim 與 real 一樣 (不校正); 空 = 依 USD 重心
REAL_CSV=""                 # 實體車 / 之前量好的 real CSV (同目錄要有 *_imu.csv)

# ---- 量測 ----
SPIN_WHEEL_SPEED=6.0        # 自旋輪速 rad/s, real 與 sim 必須一樣。報「馬達飽和」就調低
SIM_BLOCKS="[1]"            # sim 每一輪跑的 block (校正只用 B1)
REAL_BLOCKS="[1,3]"         # real 跑的 block (B3 量馬達損耗; 實體車一定要有)
STATE_SOURCE="sensor"       # sensor = 融合定位 + IMU (接近真車) | gt = Isaac /odom
MULTICAM="true"             # false = 不開多相機偵測 (省 GPU; fusion 只剩 LiDAR)

# ---- 校正迴圈 ----
MAX_ITER=6
MAX_RETRY=1
TOL_MU=0.05                 # μ 收斂容許誤差 (相對)
TOL_LAT=0.03                # lat_ratio 收斂容許誤差 (絕對)
GAIN=1.0
RUN_NAME="tire_calib_$(date +%Y%m%d_%H%M%S)"
SKIP_ISAAC_LAUNCH=0
PYTHON="${PYTHON:-python3}"  # 跑分析的 python (要有 numpy / pandas / scipy)

# ---- ROS 2 container (同 run_car.sh / run_isaac_mpc.sh) ----
CONTAINER_NAME="ros2_node"
DOCKER_IMAGE="registry.screamtrumpet.csie.ncku.edu.tw/liang/sim2real2sim:v3"
DOCKER_NETWORK="compose_my_bridge_network"

# ---- Isaac ----
READY_PATTERN="Isaac Sim Full Streaming App is loaded"
LOAD_TIMEOUT=180
JOB_TIMEOUT=300
SIM_LOG="/tmp/isaac_tire_calib_$$.log"
PYTHON_SCRIPT_PATH="$REPO_DIR/load_isaac_usd.py"
export ISAAC_FLAG_DIR="${ISAAC_FLAG_DIR:-/tmp}"
READY_FLAG="$ISAAC_FLAG_DIR/isaac_ready_flag"
STOP_FLAG="$ISAAC_FLAG_DIR/isaac_stop_flag"
JOB_FILE="$ISAAC_FLAG_DIR/isaac_job.json"

usage() {
    cat <<EOF
用法: $0 [選項]

場景
  --usd PATH              sim 的 USD                  (預設 $USD_PATH)
  --real-usd PATH         real 的 USD                 (預設 跟 --usd 一樣)

自訂摩擦
  --sim-mu MU             sim 第 0 輪的 μ             (預設 $SIM_MU)
  --sim-lat K             sim 第 0 輪的 lat_ratio     (預設 $SIM_LAT)
  --real-mu MU            sim-to-sim: real 的 μ 真值  (預設 $REAL_MU)
  --real-lat K            sim-to-sim: real 的 lat 真值 (預設 $REAL_LAT)
  --front-share F         前輪載重比例, 兩邊一樣      (預設 依 USD 重心)
  --real-csv CSV          用這份 real 資料, 不量 real (實體車: friction_test.launch.py 收的,
                          同目錄要有 *_imu.csv; 輪速設定要跟這裡一樣)

量測
  --spin-wheel-speed W    自旋輪速 rad/s; 報馬達飽和時調低 (預設 $SPIN_WHEEL_SPEED)
  --sim-blocks LIST       sim 每輪跑的 block          (預設 $SIM_BLOCKS)
  --real-blocks LIST      real 跑的 block             (預設 $REAL_BLOCKS)
  --state-source S        sensor | gt                 (預設 $STATE_SOURCE)
  --no-multicam           不開多相機偵測 (fusion 只用 LiDAR, 省 GPU)

校正
  --max-iter N            最多量幾輪 sim              (預設 $MAX_ITER)
  --tol-mu T              μ 容許誤差 (相對)           (預設 $TOL_MU)
  --tol-lat T             lat_ratio 容許誤差          (預設 $TOL_LAT)
  --gain G                更新步長                    (預設 $GAIN)
  --run-name NAME         輸出到 car_run_data/NAME/   (預設 tire_calib_<時間>)

其他
  -n, --container NAME    ROS 2 container             (預設 $CONTAINER_NAME)
  --skip-isaac-launch     Isaac 已經用 load_isaac_usd.py 開著了, 不要再開

範例
  $0                                          # sim-to-sim: real (μ $REAL_MU, lat $REAL_LAT), sim 從 ($SIM_MU, $SIM_LAT) 開始
  $0 --real-mu 1.0 --real-lat 0.8
  $0 --real-csv car_run_data/real_friction.csv   # 實體車資料
EOF
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --usd)              USD_PATH="$2"; shift 2 ;;
        --real-usd)         REAL_USD_PATH="$2"; shift 2 ;;
        --sim-mu)           SIM_MU="$2"; shift 2 ;;
        --sim-lat)          SIM_LAT="$2"; shift 2 ;;
        --real-mu)          REAL_MU="$2"; shift 2 ;;
        --real-lat)         REAL_LAT="$2"; shift 2 ;;
        --front-share)      FRONT_SHARE="$2"; shift 2 ;;
        --real-csv)         REAL_CSV="$2"; shift 2 ;;
        --spin-wheel-speed) SPIN_WHEEL_SPEED="$2"; shift 2 ;;
        --sim-blocks)       SIM_BLOCKS="$2"; shift 2 ;;
        --real-blocks)      REAL_BLOCKS="$2"; shift 2 ;;
        --state-source)     STATE_SOURCE="$2"; shift 2 ;;
        --no-multicam)      MULTICAM="false"; shift ;;
        --max-iter)         MAX_ITER="$2"; shift 2 ;;
        --tol-mu)           TOL_MU="$2"; shift 2 ;;
        --tol-lat)          TOL_LAT="$2"; shift 2 ;;
        --gain)             GAIN="$2"; shift 2 ;;
        --run-name)         RUN_NAME="$2"; shift 2 ;;
        -n|--container)     CONTAINER_NAME="$2"; shift 2 ;;
        --skip-isaac-launch) SKIP_ISAAC_LAUNCH=1; shift ;;
        -h|--help)          usage ;;
        *)  echo "未知參數: $1"; usage ;;
    esac
done
[[ -z "$REAL_USD_PATH" ]] && REAL_USD_PATH="$USD_PATH"

# ─────────────────────────────────────────────────────────────
# 檢查
# ─────────────────────────────────────────────────────────────
[[ -f "$TIRE_SCRIPT" ]] || { echo "錯誤：找不到 $TIRE_SCRIPT"; exit 1; }
[[ -f "$USD_PATH" ]] || { echo "錯誤：找不到 USD $USD_PATH"; exit 1; }
if [[ -n "$REAL_CSV" ]]; then
    [[ -f "$REAL_CSV" ]] || { echo "錯誤：找不到 $REAL_CSV"; exit 1; }
else
    [[ -f "$REAL_USD_PATH" ]] || { echo "錯誤：找不到 USD $REAL_USD_PATH"; exit 1; }
fi
[[ "$STATE_SOURCE" == "sensor" || "$STATE_SOURCE" == "gt" ]] || { echo "錯誤：--state-source 只能是 sensor 或 gt"; exit 1; }
for b in "$SIM_BLOCKS" "$REAL_BLOCKS"; do
    [[ "$b" =~ ^\[[0-9,\ ]+\]$ ]] || { echo "錯誤：block 清單格式是 [1,3] (收到 $b)"; exit 1; }
    [[ "$b" == *1* ]] || { echo "錯誤：block 清單一定要有 1 (校正只用 B1 自旋), 收到 $b"; exit 1; }
done
"$PYTHON" -c "import numpy, pandas, scipy" 2>/dev/null || {
    echo "錯誤：$PYTHON 沒有 numpy / pandas / scipy (分析要用)。用 PYTHON=/path/to/python3 $0 指定。"
    exit 1
}

HOST_RUN_DIR="$REPO_DIR/car_run_data/$RUN_NAME"
CONT_RUN_DIR="/workspaces/car_run_data/$RUN_NAME"
HISTORY="$HOST_RUN_DIR/history.json"
if [[ -e "$HISTORY" ]]; then
    echo "錯誤：$HOST_RUN_DIR 已經有 history.json (換一個 --run-name, 不要混到舊的)"; exit 1
fi
mkdir -p "$HOST_RUN_DIR"

"$PYTHON" - "$HOST_RUN_DIR/run_config.json" <<PY
import json, sys
fs, rc = "$FRONT_SHARE", "$REAL_CSV"
cfg = {"usd": "$USD_PATH", "real_usd": None if rc else "$REAL_USD_PATH", "real_csv": rc or None,
       "tire_script": "$TIRE_SCRIPT",
       "sim_init": {"mu": float("$SIM_MU"), "lat_ratio": float("$SIM_LAT")},
       "real_truth": None if rc else {"mu": float("$REAL_MU"), "lat_ratio": float("$REAL_LAT")},
       "front_share": float(fs) if fs else None,
       "spin_wheel_speed": float("$SPIN_WHEEL_SPEED"),
       "sim_blocks": "$SIM_BLOCKS", "real_blocks": "$REAL_BLOCKS",
       "state_source": "$STATE_SOURCE", "multicam": "$MULTICAM" == "true",
       "tol_mu": float("$TOL_MU"), "tol_lat": float("$TOL_LAT"), "gain": float("$GAIN"),
       "max_iter": int("$MAX_ITER")}
json.dump(cfg, open(sys.argv[1], "w"), indent=2, ensure_ascii=False)
PY
echo "輸出目錄: $HOST_RUN_DIR"


# ─────────────────────────────────────────────────────────────
# ROS 2 container: 有人開著 (run_isaac_mpc.sh) 就沿用, 沒有就背景起一個, 結束時關掉
# ─────────────────────────────────────────────────────────────
container_running() {
    docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"
}

STARTED_CONTAINER=0
if ! container_running; then
    echo "找不到執行中的 container「$CONTAINER_NAME」，自動以背景模式啟動..."
    docker network inspect "$DOCKER_NETWORK" >/dev/null 2>&1 || docker network create "$DOCKER_NETWORK"
    docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
    docker run -d --rm \
        --name "$CONTAINER_NAME" \
        --gpus all \
        --network "$DOCKER_NETWORK" \
        -v "$REPO_DIR/src/:/workspaces/src" \
        -v "$REPO_DIR/scripts/:/workspaces/scripts" \
        -v "$REPO_DIR/car_run_data/:/workspaces/car_run_data" \
        -v "$REPO_DIR/model/:/workspaces/model" \
        -v "$REPO_DIR/../cameracalibration:/cameracalibration" \
        --shm-size=2048m \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-82}" \
        -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
        "$DOCKER_IMAGE" \
        sleep infinity >/dev/null
    STARTED_CONTAINER=1
    trap 'if (( STARTED_CONTAINER )); then docker stop "$CONTAINER_NAME" >/dev/null 2>&1 || true; fi' EXIT
    echo "container「$CONTAINER_NAME」已啟動（腳本結束時會自動關閉）。"
else
    echo "沿用已在執行中的 container「$CONTAINER_NAME」。"
fi


# ─────────────────────────────────────────────────────────────
# Isaac Sim (load_isaac_usd.py 工作佇列模式)
# ─────────────────────────────────────────────────────────────
SIM_PID=""
if (( ! SKIP_ISAAC_LAUNCH )); then
    if [[ -z "${ISAAC_ALLOW_MULTIPLE:-}" ]] && pgrep -f -- "--exec .*load_isaac_usd.py" >/dev/null; then
        echo "錯誤：已經有 Isaac Sim 在跑 load_isaac_usd.py:"
        pgrep -fa -- "--exec .*load_isaac_usd.py" | sed 's/^/    /'
        echo "      先關掉它；或加 --skip-isaac-launch 沿用。"
        exit 1
    fi
    rm -f "$READY_FLAG" "$STOP_FLAG" "$JOB_FILE"
    echo "啟動 Isaac Sim (log: $SIM_LOG)..."
    env -u ISAAC_USD_LIST "$ISAAC_SIM_PATH" --exec "$PYTHON_SCRIPT_PATH" > "$SIM_LOG" 2>&1 &
    SIM_PID=$!
    echo "等待 Isaac Sim 載入中（最多等 ${LOAD_TIMEOUT} 秒）..."
    elapsed=0
    until grep -qF "$READY_PATTERN" "$SIM_LOG" 2>/dev/null; do
        if ! kill -0 "$SIM_PID" 2>/dev/null; then
            echo "錯誤：Isaac Sim process 提前結束，請檢查 log：$SIM_LOG"; exit 1
        fi
        if (( elapsed >= LOAD_TIMEOUT )); then
            echo "錯誤：等待 Isaac Sim 載入超過 ${LOAD_TIMEOUT} 秒，中止。log：$SIM_LOG"
            kill "$SIM_PID" 2>/dev/null || true; exit 1
        fi
        sleep 2; elapsed=$((elapsed + 2))
    done
    echo "Isaac Sim 已就緒。"
fi

JOB_ID=0
# isaac_run <usd> <mu> <lat>: 開 USD -> 自訂摩擦 -> Play。成功後 REPLY_MU = 實際生效的 μ
isaac_run() {
    local usd="$1" mu="$2" lat="$3"
    JOB_ID=$((JOB_ID + 1))
    rm -f "$READY_FLAG"
    "$PYTHON" - "$JOB_FILE" "$JOB_ID" "$usd" "$TIRE_SCRIPT" "$mu" "$lat" "$FRONT_SHARE" <<'PY'
import json, os, sys
path, jid, usd, script, mu, lat, fs = sys.argv[1:8]
job = {"id": int(jid), "action": "run", "usd": usd,
       "tire": {"script": script, "mu": float(mu), "lat_ratio": float(lat),
                "front_share": float(fs) if fs else None}}
with open(path + ".tmp", "w") as f:
    json.dump(job, f)
os.replace(path + ".tmp", path)
PY
    local waited=0
    while true; do
        if [[ -f "$READY_FLAG" ]]; then
            local reply
            reply=$("$PYTHON" - "$READY_FLAG" "$JOB_ID" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
if r.get("id") != int(sys.argv[2]):
    print("STALE")
elif not r.get("ok"):
    print("ERROR " + str(r.get("error")))
else:
    print(f"OK {r.get('tire_mu')}")
PY
)
            case "$reply" in
                OK*)    read -r _ REPLY_MU <<< "$reply"; rm -f "$READY_FLAG"; break ;;
                ERROR*) echo "錯誤：Isaac 工作失敗: ${reply#ERROR }"; rm -f "$READY_FLAG"; return 1 ;;
            esac
        fi
        if [[ -n "$SIM_PID" ]] && ! kill -0 "$SIM_PID" 2>/dev/null; then
            echo "錯誤：Isaac Sim process 結束了，log：$SIM_LOG"; return 1
        fi
        if (( waited >= JOB_TIMEOUT )); then
            echo "錯誤：Isaac 工作 $JOB_ID 超過 ${JOB_TIMEOUT} 秒沒回應"
            echo "      (Isaac 有沒有用 load_isaac_usd.py 的工作佇列模式開著? ISAAC_FLAG_DIR=$ISAAC_FLAG_DIR)"
            return 1
        fi
        sleep 1; waited=$((waited + 1))
    done
    if ! [[ "$REPLY_MU" =~ ^[0-9.eE+-]+$ ]]; then
        echo "錯誤：Isaac 沒有回報自訂摩擦的 μ (load_isaac_usd.py 是舊版? 看 $SIM_LOG)"; return 1
    fi
    # Isaac 是這支腳本開的話, log 裡有 isaac_tire_friction 實際生效的參數 (含 lat_ratio)
    [[ -n "$SIM_PID" ]] && { grep -a "自訂輪胎摩擦:" "$SIM_LOG" | tail -1 | sed 's/^/  Isaac: /' || true; }
    return 0
}

isaac_stop() {
    touch "$STOP_FLAG"
    local waited=0
    while [[ -f "$STOP_FLAG" ]] && (( waited < 30 )); do sleep 1; waited=$((waited + 1)); done
    sleep 2
}

# measure <csv 檔名> <blocks>: 在目前 Play 的場景跑一次 friction_test.launch.py
measure() {
    local csv="$1" blocks="$2"
    local log="$HOST_RUN_DIR/${csv%.csv}.log"
    echo "開始收集資料 ($HOST_RUN_DIR/$csv, blocks $blocks)..."
    {
        docker exec "$CONTAINER_NAME" bash -ic "
            r
            ros2 launch bringup_pkg friction_test.launch.py \
                state_source:=${STATE_SOURCE} \
                multicam:=${MULTICAM} \
                spin_wheel_speed:=${SPIN_WHEEL_SPEED} \
                blocks:='${blocks}' \
                csv_filename:=${csv} \
                output_dir:=${CONT_RUN_DIR}
        " || echo "警告：測試腳本以非 0 結束"
    } 2>&1 | tee "$log"
    local lines=0
    [[ -f "$HOST_RUN_DIR/$csv" ]] && lines=$(wc -l < "$HOST_RUN_DIR/$csv")
    if (( lines < 200 )); then
        echo "錯誤：$csv 只有 $lines 列 (測試腳本可能在開始前就放棄了, 看 $log)"
        return 1
    fi
}


# ═════════════════════════════════════════════════════════════
# 第一階段：Real
# ═════════════════════════════════════════════════════════════
REAL_DATA="$HOST_RUN_DIR/real_data.csv"
if [[ -n "$REAL_CSV" ]]; then
    echo -e "\n=== Real: 沿用 $REAL_CSV ==="
    cp "$REAL_CSV" "$REAL_DATA"
    cp "${REAL_CSV%.csv}_imu.csv" "$HOST_RUN_DIR/real_data_imu.csv" 2>/dev/null \
        || echo "警告：找不到 ${REAL_CSV%.csv}_imu.csv, 分析會退回位姿 (轉速比準度差很多)"
else
    echo -e "\n=== Real: $REAL_USD_PATH, 自訂摩擦 μ $REAL_MU, lat_ratio $REAL_LAT (真值) ==="
    isaac_run "$REAL_USD_PATH" "$REAL_MU" "$REAL_LAT" || exit 1
    if ! measure real_data.csv "$REAL_BLOCKS"; then
        isaac_stop; echo "錯誤：real 量測失敗"; exit 1
    fi
    isaac_stop
fi


# ═════════════════════════════════════════════════════════════
# 第二階段：Sim 校正迴圈
# ═════════════════════════════════════════════════════════════
CUR_MU="$SIM_MU"
CUR_LAT="$SIM_LAT"
ITER=0
RETRY=0
STATUS=""
MAX_ROUNDS=$(( MAX_ITER * (MAX_RETRY + 1) ))
ROUND=0
FS_ARG=()
[[ -n "$FRONT_SHARE" ]] && FS_ARG=(--front-share "$FRONT_SHARE")

while (( ROUND < MAX_ROUNDS )); do
    ROUND=$((ROUND + 1))
    CSV="sim_iter${ITER}.csv"
    (( RETRY > 0 )) && CSV="sim_iter${ITER}_retry${RETRY}.csv"
    echo -e "\n=== Sim 第 ${ITER} 輪$( (( RETRY > 0 )) && echo " (重量 $RETRY)"): μ $CUR_MU, lat_ratio $CUR_LAT ==="

    if ! isaac_run "$USD_PATH" "$CUR_MU" "$CUR_LAT"; then
        STATUS="failed"; break
    fi
    CUR_MU="$REPLY_MU"
    if ! measure "$CSV" "$SIM_BLOCKS"; then
        isaac_stop
        if (( RETRY < MAX_RETRY )); then RETRY=$((RETRY + 1)); continue; fi
        echo "錯誤：同一組值連續量測失敗，中止校正。"; STATUS="failed"; break
    fi
    isaac_stop

    # 分析的完整輸出另存一份 (不用 tee /dev/stderr: 整支腳本的輸出被導到檔案時,
    # /dev/stderr 會從檔頭重新打開, 把前面的 log 蓋掉)
    STEP_LOG="$HOST_RUN_DIR/${CSV%.csv}_step.log"
    "$PYTHON" "$REPO_DIR/scripts/tire_calib_step.py" \
        --real "$REAL_DATA" --sim "$HOST_RUN_DIR/$CSV" \
        --mu "$CUR_MU" --lat "$CUR_LAT" "${FS_ARG[@]}" \
        --iter "$ITER" --max-iter "$MAX_ITER" --max-retry "$MAX_RETRY" \
        --history "$HISTORY" --gain "$GAIN" --tol-mu "$TOL_MU" --tol-lat "$TOL_LAT" \
        2>&1 | tee "$STEP_LOG" || true
    STEP_OUT=$(grep '^STATUS=' "$STEP_LOG" | tail -1 || true)
    if [[ -z "$STEP_OUT" ]]; then
        echo "錯誤：tire_calib_step.py 沒有輸出結果，中止。"; STATUS="failed"; break
    fi
    eval "$STEP_OUT"      # -> STATUS NEXT_MU NEXT_LAT

    case "$STATUS" in
        continue)  CUR_MU="$NEXT_MU"; CUR_LAT="$NEXT_LAT"; ITER=$((ITER + 1)); RETRY=0 ;;
        retry)     RETRY=$((RETRY + 1)) ;;
        converged|max_iter) CUR_MU="$NEXT_MU"; CUR_LAT="$NEXT_LAT"; break ;;
        *)         break ;;
    esac
done


# ═════════════════════════════════════════════════════════════
# 收尾
# ═════════════════════════════════════════════════════════════
echo -e "\n══════════════════════════════════════════════════════════════════"
"$PYTHON" - "$HISTORY" <<'PY'
import json, os, sys
if not os.path.exists(sys.argv[1]):
    print("(沒有任何一輪完成比對)"); sys.exit()
h = json.load(open(sys.argv[1]))
print(f"{'輪':>3} {'μ':>7} {'lat':>7} {'扭矩比':>7} {'轉速比':>7}  {'估計 μ':>14} {'估計 lat':>14}  狀態")
for it in h["iterations"]:
    f, e = it.get("features") or {}, it.get("estimate") or {}
    rt = lambda k: f"{f[k]['real'] / f[k]['sim']:.3f}" if k in f else "-"
    fe = lambda k: f"{e[k]['value']:.3f}±{e[k]['sigma']:.3f}" if k in e else "-"
    print(f"{it['iter']:>3} {it['mu']:>7.3f} {it['lat']:>7.3f} {rt('torque'):>7} {rt('gain'):>7}  "
          f"{fe('mu'):>14} {fe('lat'):>14}  {it['status']}")
    print(f"      {it.get('reason', '')}")
PY
echo "資料與比對結果: $HOST_RUN_DIR"

case "$STATUS" in
    converged|max_iter)
        [[ "$STATUS" == "max_iter" ]] && echo "注意：沒有收斂，用的是最接近 real 的那一輪。"
        "$PYTHON" - "$HOST_RUN_DIR" "$CUR_MU" "$CUR_LAT" "$STATUS" <<'PY'
import json, os, sys
d, mu, lat, status = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
cfg = json.load(open(os.path.join(d, "run_config.json")))
res = {"mu": mu, "lat_ratio": lat, "front_share": cfg["front_share"], "status": status,
       "usd": cfg["usd"], "real_truth": cfg["real_truth"], "real_csv": cfg["real_csv"]}
json.dump(res, open(os.path.join(d, "calibrated_tire.json"), "w"), indent=2, ensure_ascii=False)
fs = "" if cfg["front_share"] is None else f"; t.front_share = {cfg['front_share']}"
snip = os.path.join(d, "calibrated_tire_snippet.py")
with open(snip, "w") as f:
    f.write(f"# run_tire_calib.sh 校正結果 ({status}); 先跑 scripts/isaac_tire_friction.py, 再在 Script Editor 執行這段\n"
            f"import builtins; t = builtins.kros_tire\n"
            f"t.mu = {mu:.3f}; t.lat_ratio = {lat:.3f}{fs}\n"
            f"print(f'[tire] change to mu: {{t.mu}}, lat_ratio: {{t.lat_ratio}}')\n")
print(f"自訂輪胎摩擦校正結果: μ {mu:.3f}, lat_ratio {lat:.3f}  ({status})")
t = cfg["real_truth"]
if t:
    print(f"  real 的真值 μ {t['mu']:g}, lat_ratio {t['lat_ratio']:g} -> "
          f"誤差 μ {mu - t['mu']:+.3f} ({100 * (mu - t['mu']) / t['mu']:+.1f}%), "
          f"lat {lat - t['lat_ratio']:+.3f}")
print(f"已寫入 {d}/calibrated_tire.json")
print(f"GUI 用的設定 (跟 scripts/isaac_change_tire.py 同格式): {snip}")
PY
        ;;
    *)
        echo "校正沒有完成 (STATUS=${STATUS:-未開始})。看上面的訊息與 $HISTORY。"
        exit 1 ;;
esac
echo "Isaac Sim 仍保持開啟狀態待命 (關掉它: kill ${SIM_PID:-<Isaac 的 PID>})。"
