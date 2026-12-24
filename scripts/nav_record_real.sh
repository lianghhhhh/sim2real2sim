#!/bin/bash
# 實體車 (A395): 定位 (全部) + 記錄 + 導航 (nav_mpc) + bag, 一鍵開; Ctrl-C 全部一起關。
#
# 先做好 (每次):
#   車上   real/scripts/start_all.sh          輪子 + 光達 + IMU + Foxglove bridge
#   主電腦 $S/pis.sh start detect; $S/pis.sh sync (都 ✔)
#   車停在校正原點 (中間的停車點), 車頭朝窗戶 (+X)  <- imu_ / whl_ 從這裡開始積分 (見 START)
# 然後在 s2r_real 容器裡 (real/scripts/sim2real2sim.sh; 第一次先 r):
#   /s2r/scripts/nav_record_real.sh [這一輪的名字] [其他 launch 參數 ...]
#   例: /s2r/scripts/nav_record_real.sh nav_a395_01
#       /s2r/scripts/nav_record_real.sh nav_a395_02 robot_radius:=0.40
# 開起來之後: Foxglove 3D 面板 (Display frame = map) 設定 -> Publish: Pose topic 改成 /goal_pose、
# Pose estimate topic 改成 /initialpose (預設是 /move_base_simple/goal), 用 Publish pose 給目標, 或:
#   ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
#       "{header: {frame_id: map}, pose: {position: {x: 1.5, y: 0.0}, orientation: {w: 1.0}}}"
# 停車放棄目標: ros2 service call /nav_mpc_manager/cancel std_srvs/srv/Trigger
#
# 資料: car_run_data/nav/<名字>/ (檔案說明見 src/nav_mpc_pkg/launch/nav_record.launch.py 檔頭)
#
# 環境變數 (都有預設):
#   START="0.07 0.0 0.0"  imu_ / whl_ 的起點 (map 座標 x y, yaw 度)。預設 = 校正原點車頭朝 +X
#                         (env_cameras_real.yaml 的 map_from_world 0.0682, 0.0036, -0.35°)
#   CAMS=1                0 = 不用環境相機 (不開 bridge, multicam:=false, 融合只剩 LiDAR + IMU + 輪速)
#   FENCE=1               0 = 不加下面 a395 的圍籬 (自己用 geofence_*:= 給)
#   SWITCH=1              0 = 不自動切到 wheel_velocity_controller
#   BAG=1                 0 = 不錄 bag
#   CHECK=1               0 = 跳過開始前的檢查
set -u

MAP=/s2r/src/car_loc_lidar/maps/a395.yaml
ENVC=/s2r/src/env_cam/config
OUT=/workspaces/car_run_data/nav          # = 車上的 ~/sim2real2sim/car_run_data/nav
START="${START:-0.07 0.0 0.0}"
CAMS="${CAMS:-1}"; FENCE="${FENCE:-1}"; SWITCH="${SWITCH:-1}"; BAG="${BAG:-1}"; CHECK="${CHECK:-1}"

RUN=""
if [ $# -gt 0 ] && [[ "$1" != *:=* ]]; then RUN="$1"; shift; fi
RUN="${RUN:-nav_real_$(TZ=Asia/Taipei date +%Y%m%d_%H%M%S)}"
read -r SX SY SYAW <<< "$START"

# ---- 實體車的定位參數 (= 報告 §6.2 的 $REAL, 換成 a395) ----
#   lidar_lock_see_through 0.04: a395 幾乎 180° 對稱, 只有穿牆比例分得出翻轉解 (正確 <= 2.3%, 翻轉 ~6%); 0 = 關掉這個檢查
#   fusion_lidar_sigma_floor 0.0175: a395 是 2.5 cm 地圖 (x 0.7); 預設 0.04 是模擬 5 cm 地圖的, 融合會幾乎只跟相機
ARGS=(
    use_sim_time:=false
    imu_topic:=/imu/data
    joint_states_topic:=/wheel_feedback      # collect_all 的名字
    wheel_feedback_topic:=/wheel_feedback    # sensor_mpc 的名字
    gravity_mode:=complementary yaw_source:=gyro fusion_sigma_acc:=0.35
    map_path:=$MAP
    lidar_lock_see_through:=0.04 lidar_lock_residual:=0.06 lidar_lock_inlier:=0.80
    fusion_lidar_sigma_max:=0.012 fusion_lidar_sigma_floor:=0.0175
    gt_topic:=/none                          # 實體車沒有 GT
    camera:=false                            # 天花板單相機 (/rgb) 只有模擬有
    "imu_initial_pose:=[$SX, $SY, $SYAW]"
    run:=$RUN out_dir:=$OUT
)
if [ "$CAMS" = 1 ]; then
    # = 報告 §10.1 的 $ENVCAM: 框由樹莓派自己算, 車上不開 YOLO, 讀實體相機的內外參與車型
    ARGS+=(multicam:=true multicam_only:=true detector:=false bridge:=true
           cameras_file:=$ENVC/env_cameras_real.yaml car_model_file:=$ENVC/car_model_real.yaml)
else
    ARGS+=(multicam:=false multicam_only:=false bridge:=false)
fi
if [ "$FENCE" = 1 ]; then
    # a395.pgm 的可走範圍 x -4.09~4.01, y -3.52~3.40 往內縮 0.4 m (跟模擬的圍籬同一個慣例);
    # 中間兩個障礙物 (約 0.4 x 0.5 m) 中心 (0.33, 1.14)、(0.24, -1.49), 半徑 0.6 (規劃器離它們 >= ~0.65)。
    # 從地圖推的, 第一次跑在 Foxglove 對一下; 障礙物搬走了就拿掉那兩個圓。
    ARGS+=(geofence_x_min:=-3.69 geofence_x_max:=3.61 geofence_y_min:=-3.12 geofence_y_max:=3.00
           "geofence_circles:=[0.33, 1.14, 0.6, 0.24, -1.49, 0.6]")
fi
[ "$BAG" = 1 ] || ARGS+=(bag:=false)

ok()   { echo "  ✔ $*"; }
bad()  { echo "  ✘ $*"; FAIL=1; }

has_data() {   # topic 有沒有在發 (收一則)
    timeout 6 ros2 topic echo --once "$1" --field header >/dev/null 2>&1
}

controller_state() {   # 印某個 controller 的 state (active / inactive / ...), 查不到印空字串
    timeout 10 ros2 service call /controller_manager/list_controllers \
        controller_manager_msgs/srv/ListControllers 2>/dev/null | python3 -c '
import re, sys
for blk in sys.stdin.read().split("ControllerState(")[1:]:
    n = re.search(r"name=.([a-z_]+).", blk); s = re.search(r"state=.([a-z]+).", blk)
    if n and s and n.group(1) == sys.argv[1]:
        print(s.group(1)); break' "$1"
}

if [ "$CHECK" = 1 ]; then
    FAIL=0
    echo "== 開始前檢查"
    ros2 pkg prefix nav_mpc_pkg >/dev/null 2>&1 \
        && [ -f "$(ros2 pkg prefix nav_mpc_pkg)/share/nav_mpc_pkg/launch/nav_record.launch.py" ] \
        && ok "nav_mpc_pkg 有 build (含 nav_record.launch.py)" \
        || bad "nav_mpc_pkg 沒 build 或是舊的 -> 打 r"
    [ -f "$MAP" ] && ok "地圖 $MAP" || bad "找不到地圖 $MAP"
    for t in /scan /imu/data /wheel_feedback; do
        has_data "$t" && ok "$t 有資料" || bad "$t 沒資料 -> 車上 real/scripts/start_all.sh 開了嗎"
    done

    st=$(controller_state wheel_velocity_controller)
    if [ "$st" = active ]; then
        ok "wheel_velocity_controller active"
    elif [ "$SWITCH" = 1 ] && [ -n "$st" ]; then
        echo "  … wheel_velocity_controller 是 $st, 切換過去 (base_controller 停掉)"
        timeout 15 ros2 service call /controller_manager/switch_controller \
            controller_manager_msgs/srv/SwitchController \
            "{activate_controllers: [wheel_velocity_controller], deactivate_controllers: [base_controller], strictness: 2}" \
            >/dev/null 2>&1
        [ "$(controller_state wheel_velocity_controller)" = active ] \
            && ok "wheel_velocity_controller active" \
            || bad "切換失敗 -> 見 real/REAL_CAR_TELEOP_LIDAR_GUIDE.md 第 4 節"
    else
        bad "wheel_velocity_controller 不是 active (${st:-查不到 controller_manager}) -> 沒切的話 /joint_command 會被忽略"
    fi

    others=$(ros2 node list 2>/dev/null | grep -E '/(fusion_localizer|lidar_localizer|sensor_mpc_node|nav_mpc_manager|cmd_vel_bridge|collect_data_node|env_cam_bridge)$' | tr '\n' ' ')
    [ -z "$others" ] && ok "沒有別的定位 / 導航節點在跑" \
        || bad "已經有這些節點在跑: $others-> 先關掉 (兩個融合會搶 TF, cmd_vel_bridge 會跟 MPC 搶輪子)"

    if [ "$FAIL" != 0 ]; then
        echo "== 有 ✘, 不開。確定要硬開: CHECK=0 $0 $RUN $*"
        exit 1
    fi
fi

cat <<EOF
== 開始: $RUN  ->  $OUT/$RUN/   (car_run_data/nav/$RUN/)
   起點 imu_/whl_ = ($SX, $SY, ${SYAW}°)  環境相機 $([ "$CAMS" = 1 ] && echo 開 || echo 關)  圍籬 $([ "$FENCE" = 1 ] && echo a395 || echo 沒加)  bag $([ "$BAG" = 1 ] && echo 錄 || echo 不錄)
   給目標之前:
     * 車停著不要動 ~2 s (IMU / 融合的靜止校正)
     * bridge 的 log: 8/8 ✔、延遲 50–200 ms
     * ros2 topic echo /fusion_loc/odom --field pose.pose   yaw 要 ≈ 0°, 不是 ±180° (a395 對稱)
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
