#!/bin/bash
# Isaac 虛擬車: 定位 (全部) + 記錄 + 導航 (nav_mpc) + bag, 一鍵開; Ctrl-C 全部一起關。
# = scripts/nav_record_real.sh 的模擬版 (同一個 nav_record.launch.py, 資料格式一樣, 多了 GT /odom)。
#
# 先做好 (每次):
#   Isaac 開 kros_car_mpc_sensor.usd (有房間 = 有 /scan, 8 台環境相機), 按 Play
#     (host 裝的 Isaac 或 scripts/isaac_docker.sh 都可以; ROS_DOMAIN_ID 要跟容器一樣, 預設 82)
#   車子停著不要動 (imu_ / whl_ 的起點從 /odom 自動抓, 見 START)
# 然後在 ros2_node 容器裡 (./run_isaac_mpc.sh; 第一次先 r):
#   /workspaces/scripts/nav_record_sim.sh [這一輪的名字] [其他 launch 參數 ...]
#   例: /workspaces/scripts/nav_record_sim.sh nav_sim_01
#       /workspaces/scripts/nav_record_sim.sh nav_sim_02 robot_radius:=0.40
#       CAMS=0 /workspaces/scripts/nav_record_sim.sh nav_sim_nocam   # 跟實體車沒相機時一樣的組合
# 開起來之後: Foxglove (另一個 terminal: ros2 launch car_viz viz.launch.py) 3D 面板 (Display frame = map)
# 設定 -> Publish: Pose topic 改成 /goal_pose、Pose estimate topic 改成 /initialpose
# (或 Layout -> Import src/nav_mpc_pkg/config/foxglove_nav_layout.json), 用 Publish pose 給目標, 或:
#   ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
#       "{header: {frame_id: map}, pose: {position: {x: 3.5, y: 1.0}, orientation: {w: 1.0}}}"
# 停車放棄目標: ros2 service call /nav_mpc_manager/cancel std_srvs/srv/Trigger
# 放障礙物 (Isaac Script Editor, Play 中執行, 不要存檔):
#   exec(open('/home/liang/sim2real2sim/src/nav_mpc_pkg/scripts/isaac_obstacle.py').read())
#   add_obstacle_ahead(1.6); clear_obstacles()
#
# 資料: car_run_data/nav/<名字>/ (檔案說明見 src/nav_mpc_pkg/launch/nav_record.launch.py 檔頭)
#
# 跟實體車版的差別:
#   * use_sim_time:=true, topic 用 launch 的模擬預設 (/imu /joint_states), 地圖 = room.yaml (launch 預設)
#   * 圍籬用 sensor_mpc.launch.py 的預設 (kros_car_mpc_sensor.usd 的房間 + 圓柱), 不另外給
#   * 環境相機: Isaac 發影像 /env_cam_i/rgb, 本機跑 YOLO (detector:=true), 不開 bridge, 用模擬的內外參
#   * actuator_model 由 sensor_mpc.launch.py 自動開 (USD 吃 /joint_command_isaac); 不用切 controller
#   * GT: /odom 會進 collect_data_node 的 CSV 跟 sensor_mpc 的 track CSV (gt_topic 預設 /odom)
#
# 環境變數 (都有預設):
#   START=""              imu_ / whl_ 的起點 "x y yaw度"; 空 = 開始前從 /odom 抓 (GT, 跟 map 同座標)
#   CAMS=1                0 = 不用環境相機 (multicam:=false, 融合只剩 LiDAR + IMU + 輪速)
#   CAM1=auto             天花板單相機 cam_ (/rgb): auto = /rgb 有資料才開; 1 / 0 = 強制開 / 關
#   BAG=1                 0 = 不錄 bag
#   CHECK=1               0 = 跳過開始前的檢查 (START 空的時候還是會去 /odom 抓)
#   WAIT=60               檢查前最多等 /clock 幾秒 (剛按 Play 時資料要一下子才出來)
set -u

OUT=/workspaces/car_run_data/nav          # = host 的 ~/sim2real2sim/car_run_data/nav (run_isaac_mpc.sh 掛的)
START="${START:-}"
CAMS="${CAMS:-1}"; CAM1="${CAM1:-auto}"; BAG="${BAG:-1}"; CHECK="${CHECK:-1}"; WAIT="${WAIT:-60}"

RUN=""
if [ $# -gt 0 ] && [[ "$1" != *:=* ]]; then RUN="$1"; shift; fi
RUN="${RUN:-nav_sim_$(TZ=Asia/Taipei date +%Y%m%d_%H%M%S)}"

ok()   { echo "  ✔ $*"; }
bad()  { echo "  ✘ $*"; FAIL=1; }
warn() { echo "  ! $*"; }

# 型別要明講: 沒給型別時 ros2 topic echo 要先從 graph 查, 容器剛開 / 還沒 discovery 到就**馬上**失敗
# (不會等), 2026-12-24 前面的 topic 全 ✘、後面的又 ✔ 就是這個。best_effort 對 reliable 的發佈者也收得到。
declare -A TYPE=([/clock]=rosgraph_msgs/msg/Clock [/scan]=sensor_msgs/msg/LaserScan [/imu]=sensor_msgs/msg/Imu
                 [/joint_states]=sensor_msgs/msg/JointState [/odom]=nav_msgs/msg/Odometry
                 [/env_cam_0/rgb]=sensor_msgs/msg/Image [/rgb]=sensor_msgs/msg/Image)
echo1() {      # echo1 <timeout> <topic> [ros2 topic echo 的其他參數]: 收一則印出來
    local to=$1 t=$2; shift 2
    timeout "$to" ros2 topic echo --once --qos-reliability best_effort "$@" "$t" "${TYPE[$t]}" 2>/dev/null
}

has_data() {   # topic 有沒有在發 (收一則)
    echo1 12 "$1" --field "${2:-header}" >/dev/null
}

sim_now() {    # /clock 的秒數 (float), 收不到印空字串
    echo1 6 /clock --field clock | python3 -c '
import sys, yaml
try:
    d = yaml.safe_load(sys.stdin.read().split("---")[0]); print(d["sec"] + d["nanosec"] * 1e-9)
except Exception:
    pass'
}

odom_pose() {  # /odom 的 "x y yaw度 速度"; 收不到印空字串
    echo1 12 /odom | python3 -c '
import math, sys, yaml
try:
    d = yaml.safe_load(sys.stdin.read().split("---")[0])
    p = d["pose"]["pose"]["position"]; q = d["pose"]["pose"]["orientation"]; t = d["twist"]["twist"]
    yaw = math.degrees(math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2)))
    v = math.hypot(t["linear"]["x"], t["linear"]["y"]); w = abs(t["angular"]["z"])
    print("%.3f %.3f %.1f %.3f %.3f" % (p["x"], p["y"], yaw, v, w))
except Exception:
    pass'
}

FAIL=0
if [ "$CHECK" = 1 ]; then
    echo "== 開始前檢查"
    ros2 pkg prefix nav_mpc_pkg >/dev/null 2>&1 \
        && [ -f "$(ros2 pkg prefix nav_mpc_pkg)/share/nav_mpc_pkg/launch/nav_record.launch.py" ] \
        && ok "nav_mpc_pkg 有 build (含 nav_record.launch.py)" \
        || bad "nav_mpc_pkg 沒 build 或是舊的 -> 打 r"
    miss=""
    for p in nav2_map_server nav2_planner nav2_smac_planner nav2_lifecycle_manager; do
        ros2 pkg prefix "$p" >/dev/null 2>&1 || miss+="$p "
    done
    [ -z "$miss" ] && ok "Nav2 套件都在" || bad "缺 Nav2: $miss-> 見 src/nav_mpc_pkg/README.md 的 apt-get 那行"

    # 剛按 Play 時資料可能要一下子才開始流, 先等 /clock
    t0=$(sim_now); until_t=$(( $(date +%s) + WAIT ))
    [ -z "$t0" ] && echo "  … 等 Isaac 的 /clock (最多 ${WAIT} s; 剛按 Play 時資料要一下子才出來)"
    while [ -z "$t0" ] && [ "$(date +%s)" -lt "$until_t" ]; do
        sleep 1; t0=$(sim_now)
    done
    if [ -z "$t0" ]; then
        bad "/clock 等了 ${WAIT} s 都沒資料 -> Isaac 開了、按 Play 了嗎? (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-未設} 要跟 Isaac 一樣)"
    else
        sleep 1.5; t1=$(sim_now)
        if [ -n "$t1" ] && python3 -c "import sys; sys.exit(0 if $t1 > $t0 else 1)"; then
            ok "/clock 在走 (Isaac Play 中, 1.5 s 牆鐘走了 $(python3 -c "print(f'{$t1 - $t0:.2f}')") s 模擬時間)"
        else
            bad "/clock 停住了 -> Isaac 是 Pause / Stop?"
        fi
    fi
    has_data /scan && ok "/scan 有資料" \
        || bad "/scan 沒資料 -> USD 要 kros_car_mpc_sensor.usd (kros_car_mpc.usd 的房間是關的, 沒有牆就沒有 /scan)"
    for t in /imu /joint_states /odom; do
        has_data "$t" && ok "$t 有資料" || bad "$t 沒資料 -> Isaac 的 ROS bridge / ActionGraph 有在跑嗎?"
    done
    if [ "$CAMS" = 1 ]; then
        has_data /env_cam_0/rgb && ok "/env_cam_0/rgb 有資料 (環境相機)" \
            || bad "/env_cam_0/rgb 沒資料 -> 這個 USD 沒有環境相機? 不用相機就 CAMS=0"
    fi

    others=$(ros2 node list 2>/dev/null | grep -E '/(fusion_localizer|lidar_localizer|multicam_fusion|multicam_detector|camera_localizer|imu_localizer|wheel_localizer|sensor_mpc_node|path_tracker|nav_mpc_manager|planner_server|cmd_vel_bridge|collect_data_node|actuator_model)$' | tr '\n' ' ')
    [ -z "$others" ] && ok "沒有別的定位 / 導航 / actuator_model 節點在跑" \
        || bad "已經有這些節點在跑: $others-> 先關掉 (兩個融合搶 TF、兩個 YOLO、兩個 actuator_model 都會壞資料; cmd_vel_bridge 會跟 MPC 搶輪子)"
fi

# ---- imu_ / whl_ 的起點 ----
if [ -z "$START" ]; then
    o=""
    for _ in 1 2 3; do o=$(odom_pose); [ -n "$o" ] && break; done   # 偶爾一次收不到 (2026-12-24 測到)
    if [ -n "$o" ]; then
        read -r SX SY SYAW SV SW <<< "$o"
        echo "  ✔ 起點從 /odom 抓: ($SX, $SY, ${SYAW}°)"
        python3 -c "import sys; sys.exit(0 if $SV < 0.02 and $SW < 0.05 else 1)" \
            || warn "車子還在動 (v $SV m/s, ω $SW rad/s) -> 起點跟靜止校正都會不準, 建議等它停了再開"
    else
        bad "抓不到 /odom, 沒有起點 -> 用 START=\"x y yaw度\" 給"
    fi
else
    read -r SX SY SYAW <<< "$START"
fi

if [ "$FAIL" != 0 ]; then
    echo "== 有 ✘, 不開。確定要硬開: CHECK=0 START=\"x y yaw\" $0 $RUN $*"
    exit 1
fi

if [ "$CAM1" = auto ]; then
    has_data /rgb && CAM1=1 || CAM1=0
fi

ARGS=(
    use_sim_time:=true
    "imu_initial_pose:=[$SX, $SY, $SYAW]"
    run:=$RUN out_dir:=$OUT
    bridge:=false                            # 實體環境相機 (樹莓派) 才要
)
if [ "$CAMS" = 1 ]; then
    # 本機 multicam_detector 吃 Isaac 的 /env_cam_i/rgb; cameras_file / car_model_file 空 = 模擬那兩份
    ARGS+=(multicam:=true multicam_only:=true detector:=true)
else
    ARGS+=(multicam:=false multicam_only:=false)
fi
[ "$CAM1" = 1 ] && ARGS+=(camera:=true) || ARGS+=(camera:=false)
[ "$BAG" = 1 ] || ARGS+=(bag:=false)

cat <<EOF
== 開始: $RUN  ->  $OUT/$RUN/   (car_run_data/nav/$RUN/)
   起點 imu_/whl_ = ($SX, $SY, ${SYAW}°)  環境相機 $([ "$CAMS" = 1 ] && echo 開 || echo 關)  天花板單相機 $([ "$CAM1" = 1 ] && echo 開 || echo 關)  bag $([ "$BAG" = 1 ] && echo 錄 || echo 不錄)
   給目標之前:
     * 車停著不要動 ~2 s (IMU / 融合的靜止校正)
     * ros2 topic echo /fusion_loc/odom --field pose.pose   要跟 /odom (GT) 差幾公分以內
     * ros2 topic echo /fusion_loc/abs_age                  < 1 s
   停車: ros2 service call /nav_mpc_manager/cancel std_srvs/srv/Trigger     結束: Ctrl-C
EOF

trap ':' INT          # Ctrl-C 給 ros2 launch 處理, 這個 script 留著印結果
ros2 launch nav_mpc_pkg nav_record.launch.py "${ARGS[@]}" "$@"
trap - INT

D=$(ls -td "$OUT/$RUN"* 2>/dev/null | head -1)
echo
echo "== 結束。資料在 ${D:-$OUT/$RUN} :"
[ -n "$D" ] && ls -la "$D"
