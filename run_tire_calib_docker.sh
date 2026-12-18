#!/bin/bash
# ═════════════════════════════════════════════════════════════════════════════
#  run_tire_calib.sh 的 Docker 版 Isaac: 參數、流程、輸出跟 run_tire_calib.sh 完全一樣
#  (直接呼叫它), 只是 Isaac 改用 scripts/isaac_docker.sh 在容器
#  (nvcr.io/nvidia/isaac-sim:5.1.0) 裡開。
#
#    ./run_tire_calib_docker.sh [run_tire_calib.sh 的參數]   例: ./run_tire_calib_docker.sh --real-mu 1.0
#    ./run_tire_calib_docker.sh --help
#
#  跟 run_tire_calib.sh 不一樣的地方:
#    - 不需要本機的 ~/isaac-sim; 要先 docker pull nvcr.io/nvidia/isaac-sim:5.1.0
#    - 跟 load_isaac_usd.py 交接的旗標檔在 ~/isaac-docker/flags (容器看不到本機的 /tmp)
#    - Isaac 跑完一樣保持開著待命; 關掉: docker stop isaac_sim
#      (結尾印的「kill <PID>」也可以, 會一起把容器停掉)
#    - --skip-isaac-launch (沿用開著的 Isaac): 那個 Isaac 要這樣開, 旗標目錄才會一樣:
#          scripts/isaac_docker.sh --exec "$PWD/load_isaac_usd.py"
#  Isaac 的 log: 終端機會印 /tmp/isaac_tire_calib_<pid>.log; Kit 自己的 log 在
#  ~/isaac-docker/home/.nvidia-omniverse/logs/Kit/Isaac-Sim Streaming/5.1/
#  其他設定 (image、容器名稱、domain、額外掛載) 見 scripts/isaac_docker.sh 檔頭。
# ═════════════════════════════════════════════════════════════════════════════
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ISAAC_SIM_PATH="$REPO_DIR/scripts/isaac_docker.sh"
export ISAAC_DOCKER_DIR="${ISAAC_DOCKER_DIR:-$HOME/isaac-docker}"
export ISAAC_FLAG_DIR="${ISAAC_FLAG_DIR:-$ISAAC_DOCKER_DIR/flags}"
mkdir -p "$ISAAC_FLAG_DIR" || exit 1

skip=0
for a in "$@"; do
    case "$a" in
        --skip-isaac-launch) skip=1 ;;
        -h|--help) exec "$REPO_DIR/run_tire_calib.sh" --help ;;
    esac
done
if (( ! skip )); then
    name="${ISAAC_CONTAINER:-isaac_sim}"
    if [[ -n "$(docker ps -aq --filter "name=^${name}\$")" ]]; then
        echo "錯誤：容器「$name」已經存在 (Isaac 已經開著, 或是停掉的殘留):"
        docker ps -a --filter "name=^${name}\$" --format '    {{.Names}}  {{.Status}}'
        echo "      關掉它: docker stop $name (殘留: docker rm $name);"
        echo "      或它是用 load_isaac_usd.py 開的話, 加 --skip-isaac-launch 沿用。"
        exit 1
    fi
    if pgrep -u "$(id -u)" -f "isaacsim.exp.full.streaming.kit" >/dev/null; then
        echo "錯誤：本機已經有 Isaac Sim (streaming) 在跑, 兩個會搶同一個 port / ROS domain:"
        pgrep -u "$(id -u)" -af "isaacsim.exp.full.streaming.kit" | cut -c1-150 | sed 's/^/    /'
        exit 1
    fi
fi

exec "$REPO_DIR/run_tire_calib.sh" "$@"
