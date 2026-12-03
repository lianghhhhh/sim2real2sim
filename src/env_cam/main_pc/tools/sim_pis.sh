#!/bin/bash
# 【主電腦, Isaac 演練】設備到之前在 Isaac 上演練整條實體流程: 8 個「假樹莓派」+ 轉接節點。
# 跟實體唯一的差別是影像來源 (ROS 影像, 不是 picamera2); 其餘 —— ROI、YOLO、UDP、bridge、
# 融合 detector:=false —— 都是實體上會跑的同一份程式。
#
# 在 ros2_node 容器裡 (Isaac 開著 kros_car_new.usd 之類有 8 台相機的 stage, 按了 Play):
#     colcon build --symlink-install --packages-select env_cam_car bringup_pkg && source install/setup.bash
#     src/env_cam/main_pc/tools/sim_pis.sh                         # Ctrl-C 全部關掉
# 另一個 terminal:
#     ros2 launch bringup_pkg collect_all.launch.py detector:=false     # 其他參數照平常模擬
#
# 每台假樹莓派的預覽網頁: http://localhost:8080 ~ 8087
# 參數: N=8 (台數), FPS=15, BACKEND=auto (容器有 onnxruntime 就用它, 沒有就 ultralytics),
#       USE_SIM_TIME=true (bridge 算年齡用的時鐘)
set -m
N="${N:-8}"
FPS="${FPS:-15}"
BACKEND="${BACKEND:-auto}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$(cd "$HERE/../../.." && pwd)"     # <repo>/src
CAMS="${CAMS:-$SRC/car_loc_multicam/config/env_cameras.yaml}"
CAR="${CAR:-$SRC/car_loc_multicam/config/car_model.yaml}"
MODEL="${MODEL:-$SRC/car_loc_camera/resource/best.onnx}"
ODOM="${ODOM:-/fusion_loc/odom}"
export PYTHONPATH="$SRC/env_cam/pi:$SRC/car_loc_multicam:$SRC/car_loc_camera${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

USE_SIM_TIME="${USE_SIM_TIME:-true}"
cleanup() {
    echo "關掉 ..."
    for j in $(jobs -p); do kill -INT -- -"$j" 2>/dev/null; done
    sleep 3
    for j in $(jobs -p); do kill -- -"$j" 2>/dev/null; done
    exit 0
}
trap cleanup INT TERM

ros2 run env_cam_car env_cam_bridge --ros-args -p use_sim_time:="$USE_SIM_TIME" \
    -p cameras_file:="$CAMS" -p odom_topic:="$ODOM" &
for ((i = 0; i < N; i++)); do
    python3 -u -m env_cam_pi.pi_main --name "env_cam_$i" --source "ros:/env_cam_$i/rgb" \
        --cameras "$CAMS" --car-model "$CAR" --model "$MODEL" --backend "$BACKEND" \
        --bridge 127.0.0.1 --odom-port $((47801 + i)) --preview-port $((8080 + i)) \
        --fps "$FPS" --status-period 10 2>&1 | sed -u "s/^/[pi$i] /" &
done
echo "8 個假樹莓派 + bridge 開好了 (Ctrl-C 全關)。融合要給 detector:=false。"
wait
