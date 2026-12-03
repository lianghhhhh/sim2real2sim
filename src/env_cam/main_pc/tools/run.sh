#!/bin/bash
# 【主電腦】用 sim2real2sim 的 docker image 跑 tools/ 的工具 (主電腦本身的 Python 沒有 OpenCV)。
# 整個 repo 掛在容器的 /repo, 目前目錄對應過去, 所以相對路徑照常用 (要在 repo 裡面執行)。
#
#   src/env_cam/main_pc/tools/run.sh calib_intrinsics.py --name env_cam_0 ...
#   src/env_cam/main_pc/tools/run.sh click_markers.py car_run_data/env_cam/snaps/*.png ...     (網頁開 http://localhost:8765)
#   src/env_cam/main_pc/tools/run.sh yolo detect train ...                     (YOLO 訓練, 用 GPU)
#   src/env_cam/main_pc/tools/run.sh python3 任意.py                            (容器裡的 python)
#
# image 用 ENV_CAM_TOOLS_IMAGE 換 (預設 = run_car.sh 那個)。
# 資料在 repo 外面 (例如另一顆硬碟) 時: ENV_CAM_TOOLS_MOUNTS="/data/calib /mnt/x" 會用同樣的路徑掛進去。
set -e
IMAGE="${ENV_CAM_TOOLS_IMAGE:-registry.screamtrumpet.csie.ncku.edu.tw/liang/sim2real2sim:v3}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
case "$PWD/" in "$REPO"/*) REL="${PWD#"$REPO"}";; *) echo "要在 repo ($REPO) 裡面執行"; exit 1;; esac
tool="${1:?用法: run.sh <tools 裡的 .py | yolo | python3> 參數...}"; shift
TTY=(); [ -t 0 ] && [ -t 1 ] && TTY=(-it)
GPU=(); command -v nvidia-smi >/dev/null 2>&1 && GPU=(--gpus all)
case "$tool" in
    yolo)    CMD=(yolo "$@") ;;
    python3) CMD=(python3 "$@") ;;
    *.py)    CMD=(python3 "/repo/src/env_cam/main_pc/tools/$tool" "$@") ;;
    *)       echo "不認得 $tool"; exit 1 ;;
esac
MNT=(); for m in ${ENV_CAM_TOOLS_MOUNTS:-}; do MNT+=(-v "$m:$m"); done
exec docker run --rm "${TTY[@]}" "${GPU[@]}" "${MNT[@]}" --network host --ipc host \
    -u "$(id -u):$(id -g)" -e HOME=/tmp -e YOLO_CONFIG_DIR=/tmp/ultralytics \
    -v "$REPO:/repo" -w "/repo$REL" --entrypoint "" "$IMAGE" "${CMD[@]}"
