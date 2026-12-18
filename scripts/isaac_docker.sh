#!/bin/bash
# ═════════════════════════════════════════════════════════════════════════════
#  Docker 版 Isaac Sim (nvcr.io/nvidia/isaac-sim:5.1.0), 用來取代本機的 isaac-sim.streaming.sh
#
#  image 裡就是同一版 Isaac (5.1.0-rc.19), 跑的也是同一個 isaacsim.exp.full.streaming.kit,
#  所以 web streaming client、ROS topic、USD 都跟本機版一樣。參數原樣傳給 Isaac:
#
#    scripts/isaac_docker.sh                         手動開, 用 web client 連 (Ctrl-C 關掉)
#    scripts/isaac_docker.sh --exec /abs/path/x.py   開完執行腳本 (例如 load_isaac_usd.py)
#    ISAAC_SIM_PATH=scripts/isaac_docker.sh ./run_car.sh   (run_car_docker.sh 就是這樣用)
#
#  容器裡看得到的路徑 (都掛在跟本機一樣的路徑, 所以 USD / 腳本裡的絕對路徑照用):
#    - 這個 repo
#    - $ISAAC_DOCKER_DIR (預設 ~/isaac-docker): 容器的 HOME = 其下 home/ (shader 快取、
#      設定、log: home/.nvidia-omniverse/logs/Kit/Isaac-Sim Streaming/5.1/), 旗標檔在 flags/
#    - $ISAAC_FLAG_DIR (有設而且不在上面兩個底下時)
#    其他地方的 USD 要用 ISAAC_DOCKER_ARGS="-v /路徑:/路徑" 掛進去。
#
#  環境變數 (都有預設):
#    ISAAC_IMAGE        image                      (預設 nvcr.io/nvidia/isaac-sim:5.1.0)
#    ISAAC_CONTAINER    容器名稱                   (預設 isaac_sim; 同一台機器多人用時要錯開)
#    ISAAC_DOCKER_DIR   快取 / 設定 / 旗標         (預設 $HOME/isaac-docker)
#    ROS_DOMAIN_ID      ROS 2 domain               (預設 82; 這個 app 會用這個值, 不看 USD 裡的)
#    ISAAC_FLAG_DIR     load_isaac_usd.py 交接用   (預設 $ISAAC_DOCKER_DIR/flags)
#    ISAAC_USD_LIST     有設就傳進去 (load_isaac_usd.py 的舊清單模式)
#    FASTRTPS_DEFAULT_PROFILES_FILE  有設就傳進去 (檔案要在掛進去的路徑裡)
#    ISAAC_DOCKER_ARGS  額外的 docker run 參數     (例如 "-v /data/usd:/data/usd")
#
#  執行身分: 你自己的 uid/gid + 補充群組 1234 (image 的 isaac-sim 群組, 要有它才讀得到
#  /isaac-sim)。容器寫出來的檔案 (存的 USD、旗標檔、log) 擁有者都是你。
#  ACCEPT_EULA=Y: 用這支腳本 = 同意 NVIDIA Isaac Sim 的授權條款。
#
#  停止: 互動模式 Ctrl-C; 被其他腳本在背景啟動時 kill 這支腳本的 PID (會 docker stop),
#        或直接 docker stop isaac_sim。容器用 --rm, 停了就自動刪除。
# ═════════════════════════════════════════════════════════════════════════════

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${ISAAC_IMAGE:-nvcr.io/nvidia/isaac-sim:5.1.0}"
NAME="${ISAAC_CONTAINER:-isaac_sim}"
DOCKER_DIR="${ISAAC_DOCKER_DIR:-$HOME/isaac-docker}"
ISAAC_GID=1234          # image 裡 isaac-sim 使用者的群組 (/isaac-sim 是 750)

mkdir -p "$DOCKER_DIR/home" || exit 1
DOCKER_DIR="$(cd "$DOCKER_DIR" && pwd)"
export ISAAC_FLAG_DIR="${ISAAC_FLAG_DIR:-$DOCKER_DIR/flags}"
mkdir -p "$ISAAC_FLAG_DIR" || exit 1
ISAAC_FLAG_DIR="$(cd "$ISAAC_FLAG_DIR" && pwd)"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "錯誤：本機沒有 image $IMAGE，先執行: docker pull $IMAGE" >&2
    exit 1
fi
if [[ -n "$(docker ps -aq --filter "name=^${NAME}\$")" ]]; then
    echo "錯誤：已經有名為「$NAME」的容器:" >&2
    docker ps -a --filter "name=^${NAME}\$" --format '    {{.Names}}  {{.Image}}  {{.Status}}' >&2
    echo "      還在跑就先 docker stop $NAME; 已經停了的殘留用 docker rm $NAME;" >&2
    echo "      或用 ISAAC_CONTAINER=<別的名字> 換名字。" >&2
    exit 1
fi

# 掛載: 已經在其他掛載底下的路徑不用重複掛
MOUNTS=("$REPO_DIR" "$DOCKER_DIR")
under_mount() {
    local p="$1" m
    for m in "${MOUNTS[@]}"; do
        [[ "$p" == "$m" || "$p" == "$m"/* ]] && return 0
    done
    return 1
}
under_mount "$ISAAC_FLAG_DIR" || MOUNTS+=("$ISAAC_FLAG_DIR")

# --network host + --ipc host: 網路與 /dev/shm 都跟本機共用, 對 ROS 來說就跟以前在本機開
# Isaac 一樣。少了 --ipc host 的話, 本機 (或 --network host 的容器) 上的 ROS 節點看得到
# topic 卻收不到資料: FastDDS 判斷是同一台機器, 改走共享記憶體, 但容器的 /dev/shm 是自己的。
ARGS=(--rm --name "$NAME"
      --gpus all --network host --ipc host
      --init -e TINI_KILL_PROCESS_GROUP=1
      -u "$(id -u):$(id -g)" --group-add "$ISAAC_GID"
      -e HOME="$DOCKER_DIR/home"
      -e ACCEPT_EULA=Y
      -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-82}"
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp
      -e ISAAC_FLAG_DIR="$ISAAC_FLAG_DIR")
[[ -n "${ISAAC_USD_LIST:-}" ]] && ARGS+=(-e ISAAC_USD_LIST="$ISAAC_USD_LIST")
[[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]] && \
    ARGS+=(-e FASTRTPS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE")
for m in "${MOUNTS[@]}"; do ARGS+=(-v "$m:$m"); done
# shellcheck disable=SC2206  # 刻意讓 ISAAC_DOCKER_ARGS 依空白拆開
[[ -n "${ISAAC_DOCKER_ARGS:-}" ]] && ARGS+=($ISAAC_DOCKER_ARGS)

# 互動模式 (直接在終端機開): 前景跑, Ctrl-C 關掉
if [[ -t 0 && -t 1 ]]; then
    exec docker run -it "${ARGS[@]}" "$IMAGE" "$@"
fi

# 被腳本在背景啟動 (run_car.sh: "$ISAAC_SIM_PATH" --exec ... > log &):
# 那邊用 kill <這支的 PID> 關 Isaac, docker 用戶端被 kill 不會停容器, 所以要自己 docker stop
stop_container() { docker stop -t 15 "$NAME" >/dev/null 2>&1; }
trap 'stop_container; exit 143' TERM
trap 'stop_container; exit 129' HUP
docker run "${ARGS[@]}" "$IMAGE" "$@" &
wait $!
