#!/usr/bin/env python3
"""把 ground truth 跟六條定位結果記到同一個 CSV。

一列 = 一個時刻的七個答案:

    /odom              Isaac ground truth      -> car_position_x/y, gt_yaw
    /camera_loc/odom   相機 + YOLO             -> cam_x/y/yaw
    /lidar_loc/odom    LiDAR 對地圖配準        -> lid_x/y/yaw
    /imu_loc/odom      純 IMU 慣性導航         -> imu_x/y/yaw
    /wheel_loc/odom    IMU + 四輪輪速航位推算  -> whl_x/y/yaw
    /fusion_loc/odom   **全部結合** (方法五)   -> fus_x/y/yaw
    /multicam_loc/odom 8 台斜拍相機 (方法六)   -> mc_x/y/yaw, mc_ncam

前四條各自獨立 —— 誰沒開就是誰那幾欄是 NaN, 其他照記。這是刻意的: 想單獨
評估某一條時不必把另外三條也開起來。

**第五條 (`fus_`) 不一樣: 它吃別條的東西。** `car_loc_fusion` 的絕對量測是 8 台斜拍
相機各自的 YOLO 框與 `/lidar_loc/odom`, 自己再吃 `/imu` 與 `/joint_states` 做遞推
(**不吃 `cam_`**: 單一天花板相機現在是獨立的一條)。所以:

* `fus_` 有值但 `lid_` 是 NaN 是**正常的**: LiDAR 斷了 `fus_` 還在, 那正是融合的賣點。
* 拿 `fus_` 跟 `lid_` 比是**公平的** (同一份輸入), 但它們**不獨立** ——
  不要把它們當成獨立樣本去做統計。

**第六條 (`mc_`, car_loc_multicam) 跟 `fus_` 是同一個節點**, 只差 `fus_` 多吃 LiDAR。
所以 `mc_` vs `fus_` 比的就是「LiDAR 值多少」, 其他完全一樣。`mc_ncam` = 最近一幀
(0.3 s 內) 有幾台相機框到車 —— 拿它切「被擋到只剩一兩台」的片段。

每台相機的原始框另存 `<csv 檔名>_bbox.csv` (見下面), 主 CSV 只放上面那幾欄。

**每一欄都配一個 `_stamp` 跟 `_age`**, 不要省。原因:

  _stamp  是那個來源自己的時戳。同一列的四個值**不是同一個時刻**的 ——
          相機 ~30 Hz、LiDAR 10 Hz、IMU 200 Hz、本節點 20 Hz。算誤差時要拿
          _stamp 去內插對齊, 直接相減會把時間差當成定位誤差 (車子 0.8 m/s
          時, 50 ms 的錯位就是 4 cm, 跟 LiDAR 的真實誤差同一個量級)。

  _age    是「這個值放多久了」= 記錄當下 - 收到那則訊息的時刻。節點掛掉或
          topic 斷掉時, 最後一個值會被一路複製到檔案結束, 看起來像車子停在
          那裡不動 —— 統計出來的誤差是假的。

  _sigma  是定位節點**自己回報的**位置 1-sigma。純雷射在長方形房間裡會鎖到
          180 度的對稱解, 鎖住之後位置看起來還合理但 yaw 差 180 度, 而且回不
          來。sigma 對這件事很靈敏 (正常 ~0.0015, 追丟 ~0.0145), 拿它當過濾器
          比拿角速度準 —— 車子停下來之後還是鎖著的, 角速度濾不掉。

分析時**兩個條件都要**:

    df[(df.lid_age < 0.3) & (df.lid_sigma < 0.0025)]

`fus_sigma` 的讀法又不一樣: 融合有絕對參考, 所以它**不是**單調長大的 (那是
imu_/whl_), 也**不是**「這一幀追丟了」的指標 (那是 lid_)。它是「所有來源合起來
還剩多少不確定」—— 絕對量測掉線時它會長大, 回來之後縮回去。**用它切出「那幾秒
只有遞推在撐」的片段**, 那正是融合值不值得的地方。

0.0025 這個門檻是量出來的 (三輪資料都是 0 漏網; 用 0.005 有一輪漏掉 14 幀,
yaw RMS 就從 1.69 被拉到 9.15 度)。**看中位數不要只看 RMS** —— 追丟幀的 yaw
誤差接近 180 度, 漏個十幾幀 RMS 就翻倍, 中位數幾乎不動。

不用自己寫: `scripts/eval_loc_csv.py` 就是做這件事的, 還會依角速度分組
(自旋超過 8 rad/s 的追丟是物理極限, 不是 bug) 並掃 sigma 門檻。

    ./scripts/eval_loc_csv.py --sweep

座標系
------
五個來源都必須在**同一個世界座標系**才能逐列比。camera / lidar 的 map 原點
就是 USD 的世界原點, 天生對齊。**兩條航位推算 (imu_ 與 whl_) 要自己對齊** ——
它們是從 `initial_pose` 開始積分的, 沒給就是從 (0,0) 起跑, 車子若不是生在原點,
整段會差一個常數平移, 看起來像超大飄移但其實是沒對起點:

    ros2 run car_loc_imu imu_localizer --ros-args \
        -p initial_pose:="[2.0,-0.3,0.0]"
    ros2 run car_loc_wheel wheel_localizer --ros-args \
        -p initial_pose:="[2.0,-0.3,0.0]"

跑完先看 status log 印的即時誤差, 常數偏移一眼就看得出來。

**而且開錄之前要讓車子停著一兩秒。** 那兩條都要靠開機靜止校正把陀螺零偏量掉,
車子一開始就在動的話零偏會一路帶著跑 —— 那不是方法的問題, 是資料的問題,
事後看 CSV 分不出來。

`_sigma` 對這兩條的意義跟 camera / lidar 不一樣: 航位推算的 sigma 是**單調長大**
的共變異數, 不是「這一幀追丟了」的指標 (它們根本沒有絕對參考可以追丟)。所以
`eval_loc_csv.py` 的 sigma 門檻掃描對 imu_/whl_ 只是在切「跑了多久」, 不要照
lid_ 那套讀。看它們要看**誤差 / 已走距離**。

沒有 ground truth 也照記 (真車)
------------------------------
以前 GT 是硬需求, 真車上一列都記不到。現在 GT 那幾欄是 NaN, 其他照記。

IMU 全速率另存一個檔: `<csv 檔名>_imu.csv`
-----------------------------------------
摩擦力分析 (scripts/estimate_friction.py) 的急煞 / 起步特徵只有 0.1~0.3 秒 ——
主 CSV 的取樣是「最新一則」(時間點不準)。所以 /imu 每一則訊息都在 callback 裡
直接寫一列:

    stamp, recv, scenario_name, phase, scenario_recv, cmd_recv,
    gyro_x/y/z, acc_x/y/z,
    velocity_command_* (最新輪速指令), *_velocity (最新輪速), *_effort (最新輪子扭矩)

`*_effort` 是**量到的**輪子扭矩 (N·m), 摩擦力分析的主特徵就是它 —— 等速原地轉時
的扭矩正比於 mu。來源是 `wheel_feedback_topic`: 模擬用 /joint_states (Isaac 的
ROS2PublishJointState), 實體車要改成 /wheel_feedback (馬達電流 x 扭矩常數, 50 Hz,
時戳比 /joint_states 準)。

`scenario_recv` / `cmd_recv` 是**收到目前這個段落標籤 / 這組輪速指令的時刻**
(跟 stamp 同一個時鐘)。分析端要量「指令跳變之後多久車子有反應」這類特徵時,
起點只能靠「第一列帶著新標籤的 IMU 資料」去猜, 誤差就是一個 IMU 週期
(60 Hz = 16.7 ms)。有了 scenario_recv 就能直接拿到段落起點, 不用猜。

檔案一直開著、定期 flush (200 Hz 每則 open/close 太貴)。沒有 IMU 就是空檔 (只有
header)。`imu_csv:=false` 可以關掉。

多相機的原始框另存一個檔: `<csv 檔名>_bbox.csv`
-------------------------------------------------
跟 yolo_px 的理由一樣: 只有 mc_x/y 的話, 車型 (car_model.yaml) 或相機參數一改就對
不回去了。/env_cam_i/car_bbox 每一則 (8 台 x ~15 Hz) 每個框寫一列:

    stamp, recv, scenario_name, phase, cam, n_boxes, u1, v1, u2, v2, conf, cls

`stamp` = 曝光時刻, 像素是 env_cameras.yaml 的解析度。**沒框到車也寫一列**
(n_boxes = 0, 框是 NaN) —— 分得出「那台沒看到」跟「那台沒在發」。
`car_loc_multicam/scripts/fit_car_model.py` 可以直接吃這個檔 (GT 從主 CSV 拿)。
`bbox_csv:=false` 可以關掉。

各定位線另外記 `<pre>_v` (twist.linear.x) 與 `<pre>_wz` (twist.angular.z)。
**`fus_v` / `whl_v` / `mc_v` 吃輪速, 打滑時是錯的** —— 別拿它量摩擦。
"""
import os
import csv
import math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String, Float32MultiArray

NAN = float('nan')
JOINT_NAMES = ('front_left_joint', 'front_right_joint',
               'rear_left_joint', 'rear_right_joint')
WHEEL_KEYS = ('front_left', 'front_right', 'rear_left', 'rear_right')
# car_loc_multicam 的 env_cameras.yaml 裡 8 台相機的偵測 topic
MULTICAM_BBOX_TOPICS = [f'/env_cam_{i}/car_bbox' for i in range(8)]


def quat_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Source:
    """一條定位線的最新狀態。

    沒收到過任何訊息時所有欄位都是 NaN —— 不是 0。0 是一個合法的座標,
    寫 0 會讓「沒開這條線」跟「車子剛好在原點」分不出來。
    """

    __slots__ = ('name', 'x', 'y', 'yaw', 'stamp', 'sigma', 'recv', 'count', 'v', 'wz')

    def __init__(self, name):
        self.name = name
        self.x = self.y = self.yaw = NAN
        self.stamp = self.sigma = NAN
        self.v = self.wz = NAN
        self.recv = NAN
        self.count = 0

    def update(self, msg, now: float):
        p = msg.pose.pose
        self.x = p.position.x
        self.y = p.position.y
        self.yaw = quat_yaw(p.orientation)
        self.stamp = (msg.header.stamp.sec
                      + msg.header.stamp.nanosec * 1e-9)
        # 位置的 1-sigma 半徑。定位節點自己回報的可信度, 分析時可以用它
        # 加權, 或是抓出「節點自己就知道這一幀不準」的片段。
        cov = msg.pose.covariance
        s = cov[0] + cov[7]
        self.sigma = math.sqrt(s) if s > 0.0 else NAN
        self.v = msg.twist.twist.linear.x
        self.wz = msg.twist.twist.angular.z
        self.recv = now
        self.count += 1

    COLUMNS = ('x', 'y', 'yaw', 'stamp', 'age', 'sigma', 'v', 'wz')

    def row(self, now: float):
        age = NAN if math.isnan(self.recv) else now - self.recv
        return [self.x, self.y, self.yaw, self.stamp, age, self.sigma, self.v, self.wz]


class CollectDataNode(Node):
    def __init__(self):
        super().__init__('collect_data_node')
        self.get_logger().info("CollectDataNode has been started.")

        # --- topic 名稱全部可以改, 換 namespace / 同時比兩份設定時用得到 ---
        p = self.declare_parameter
        p('joint_command_topic', 'joint_command')
        # 輪子的位置 / 輪速 / **扭矩**回授。實體車請給 /wheel_feedback
        # (/joint_states 也有同樣的值, 但時戳被控制迴圈量化成 20 ms)。
        p('wheel_feedback_topic', 'joint_states')

        self.command_subscriber = self.create_subscription(
            JointState,
            self.get_parameter('joint_command_topic').value,
            self.joint_command_callback,
            10
        )

        # BEST_EFFORT: 實體車的 /wheel_feedback 是 BEST_EFFORT 發的, 用預設的 RELIABLE 訂會
        # "offering incompatible QoS", 一則都收不到 (2026-12-23 之前的實體車 CSV 都沒有四輪轉速)。
        # BEST_EFFORT 的訂閱者也收得到 RELIABLE 的發佈者 (Isaac 的 /joint_states), 兩邊都能用。
        self.joint_subscriber = self.create_subscription(
            JointState,
            self.get_parameter('wheel_feedback_topic').value,
            self.joint_state_callback,
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=50)
        )

        p('gt_odom_topic', '/odom')
        p('camera_odom_topic', '/camera_loc/odom')
        p('lidar_odom_topic', '/lidar_loc/odom')
        p('imu_odom_topic', '/imu_loc/odom')
        p('wheel_odom_topic', '/wheel_loc/odom')
        p('fusion_odom_topic', '/fusion_loc/odom')
        p('multicam_odom_topic', '/multicam_loc/odom')
        p('multicam_bbox_topics', MULTICAM_BBOX_TOPICS)
        p('camera_px_topic', '/camera_loc/detection_px')
        p('status_period', 10.0)
        # 主 CSV 的取樣週期 (s)。0.02 = 50 Hz, 跟 control_car_node 的控制迴圈同步;
        # 舊版是 0.05 (20 Hz), 位姿類特徵與定位一致性檢查的點數只有一半。
        p('log_period', 0.02)

        def topic(n):
            return self.get_parameter(n).get_parameter_value().string_value

        self.odom_subscriber = self.create_subscription(
            Odometry,
            topic('gt_odom_topic'),
            self.odom_callback,
            10
        )

        # 訂閱 control_car_node 廣播的目前測試情境名稱，
        # 讓每一列資料都能標記對應的 throttle/steer 組合與重複次數，
        # 之後做摩擦力分析時才能依情境分組比較
        self.scenario_subscriber = self.create_subscription(
            String,
            'test_scenario',
            self.scenario_callback,
            10
        )
        self.latest_scenario_name = "Unknown"
        self.scenario_recv = float('nan')     # 收到目前這個段落標籤的時刻
        self.cmd_recv = float('nan')          # 收到目前這組輪速指令的時刻

        # control_car_node 廣播的階段標籤:
        #   measure / reposition / brake / aborted / idle
        # 分析時**只取 measure** —— reposition 是閉迴路開回起點 (控制器會補償掉
        # 摩擦力差異, 正是我們要量的東西), brake 是段落之間的主動煞停,
        # aborted 是撞牆保護中止的殘缺資料。三者都會汙染回歸。
        self.phase_subscriber = self.create_subscription(
            String,
            'test_phase',
            self.phase_callback,
            10
        )
        self.latest_phase = "unknown"

        # ------------------------------------------------------------------
        # 五條定位線。誰沒開就是 NaN, 不影響其他欄位。
        # imu_ 與 whl_ 是**同一類**的東西 (都是航位推算, 都從 initial_pose 起算),
        # 差在 whl_ 多吃了 /joint_states 的四輪輪速 —— 這一組是拿來直接回答
        # 「加了輪速值多少」的, 所以兩條要**同時開**才有意義。
        # fus_ 是方法五 (car_loc_fusion): 它吃 8 台相機的車框與 lid_ 的輸出當絕對量測,
        # 再加上 /imu + /joint_states 的遞推。要看它的價值就跟另外幾條一起錄,
        # 尤其要看**相機或 LiDAR 斷掉的那幾秒** —— 平均誤差看不出融合的好處,
        # 中斷才看得出來。
        # ------------------------------------------------------------------
        self.src_cam = Source('camera')
        self.src_lid = Source('lidar')
        self.src_imu = Source('imu')
        self.src_whl = Source('wheel')
        self.src_fus = Source('fusion')
        # mc_ 是方法六 (car_loc_multicam), 見檔頭
        self.src_mc = Source('multicam')
        for name, src in (('camera_odom_topic', self.src_cam),
                          ('lidar_odom_topic', self.src_lid),
                          ('imu_odom_topic', self.src_imu),
                          ('wheel_odom_topic', self.src_whl),
                          ('fusion_odom_topic', self.src_fus),
                          ('multicam_odom_topic', self.src_mc)):
            self.create_subscription(
                Odometry, topic(name),
                lambda msg, s=src: s.update(msg, self._now()), 10)

        # ------------------------------------------------------------------
        # YOLO bbox 中心的原始像素 [px, py, conf] (car_loc_camera 發的)。
        # 重新校正相機 (擬合 camera_ground.yaml) 與 scripts/replay_camera_csv.py
        # 量延遲都要吃這個 —— 只有 cam_x/y 的話, 公式一改就對不回去了。
        # 欄名沿用舊的 yolo_px/yolo_py/yolo_conf, 那些腳本照這個名字讀。
        # 相機那條沒開就是 NaN。
        #
        # (以前還記了 yolo_x/yolo_y 與 loc_* 那兩組, 來源是已經刪掉的
        #  car_inference 與 car_localization, 永遠是 NaN, 2026-09 拿掉了。)
        # ------------------------------------------------------------------
        self.yolo_px_subscriber = self.create_subscription(
            Float32MultiArray,
            topic('camera_px_topic'),
            self.yolo_px_callback,
            10
        )
        self.latest_yolo_px = (NAN, NAN, NAN)

        # 可透過 ROS2 參數自訂輸出資料夾與檔名，例如：
        #   ros2 run calibrate_env_pkg calibrate_env_node --ros-args \
        #       -p output_dir:=/workspaces -p csv_filename:=gravel_run.csv
        p('output_dir', '/workspaces/car_run_data')
        p('csv_filename', 'sim_data.csv')
        output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        csv_filename = self.get_parameter('csv_filename').get_parameter_value().string_value

        self.filepath = os.path.join(output_dir, csv_filename)
        os.makedirs(os.path.dirname(self.filepath), exist_ok=True)
        # 同名的舊檔先改名留著 (不然 'w' 一開就清空, 2026-11-03 那一輪就把前一輪蓋掉了)。
        # 新的照樣寫在原本的名字, 分析腳本的路徑不用改。
        p('backup_existing', True)
        # 備份檔名裡的時間用哪個時區 (容器是 UTC, 不設的話 16:39 那一輪會變成 _083907)
        p('backup_timezone', 'Asia/Taipei')
        if self.get_parameter('backup_existing').value:
            self._backup_old()
        self.get_logger().info(f"Data will be logged to: {self.filepath}")
        self.count = 0

        with open(self.filepath, 'w') as f:
            writer = csv.writer(f)
            header = [
                'timestamp',
                'scenario_name',
                'phase',
                # 輪速指令 (rad/s)。舊的 effort 控制版這四欄叫 effort_command_*
                'velocity_command_front_left',
                'velocity_command_front_right',
                'velocity_command_rear_left',
                'velocity_command_rear_right',
                'front_left_angle',
                'front_right_angle',
                'rear_left_angle',
                'rear_right_angle',
                'front_left_velocity',
                'front_right_velocity',
                'rear_left_velocity',
                'rear_right_velocity',
                'car_position_x',
                'car_position_y',
                'yolo_px', 'yolo_py', 'yolo_conf',
                # ground truth 自己的時戳 (秒)。各定位線的時戳在後面的 <pre>_stamp,
                # 分析時用它們逐筆內插對齊, 不要假設同一列是同一個時刻。
                'odom_stamp',
                'car_position_z',
                'car_orientation_x',
                'car_orientation_y',
                'car_orientation_z',
                'car_orientation_w',
                'car_linear_velocity_x',
                'car_linear_velocity_y',
                'car_linear_velocity_z',
                'car_angular_velocity_x',
                'car_angular_velocity_y',
                'car_angular_velocity_z',
                # --- 五種定位 + GT 的 yaw。分析腳本都是照欄名取的 (pandas),
                #     所以欄位順序變了、多幾欄少幾欄都不影響。
                'gt_yaw',
            ]
            for pre in ('cam', 'lid', 'imu', 'whl', 'fus'):
                header += [f'{pre}_{c}' for c in Source.COLUMNS]
            # /imu 原始值的最新一則 (全速率的在 _imu.csv)
            header += ['gyro_z', 'acc_x', 'acc_y', 'imu_msg_stamp']
            # 量到的輪子扭矩 (N·m) 與那一則回授的時戳。放在最後面: 分析腳本都是
            # 照欄名取的, 不影響舊腳本。
            header += [f'{w}_effort' for w in WHEEL_KEYS] + ['wheel_stamp']
            # 方法六 (後來加的, 一樣放最後面)
            header += [f'mc_{c}' for c in Source.COLUMNS] + ['mc_ncam']
            writer.writerow(header)

        # ---- IMU 全速率檔 ----
        p('imu_topic', '/imu')
        p('imu_csv', True)
        self.latest_imu = None
        self.imu_count = 0
        self._imu_file = None
        if self.get_parameter('imu_csv').value:
            stem, _ = os.path.splitext(self.filepath)
            self.imu_filepath = stem + '_imu.csv'
            self._imu_file = open(self.imu_filepath, 'w', newline='')
            self._imu_writer = csv.writer(self._imu_file)
            self._imu_writer.writerow(
                ['stamp', 'recv', 'scenario_name', 'phase',
                 'scenario_recv', 'cmd_recv',
                 'gyro_x', 'gyro_y', 'gyro_z', 'acc_x', 'acc_y', 'acc_z']
                + [f'velocity_command_{w}' for w in WHEEL_KEYS]
                + [f'{w}_velocity' for w in WHEEL_KEYS]
                + [f'{w}_effort' for w in WHEEL_KEYS])
            self.get_logger().info(f'IMU 全速率記到: {self.imu_filepath}')
        self.create_subscription(
            Imu, topic('imu_topic'), self.imu_callback,
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=50))

        # ---- 多相機原始框 (見檔頭) ----
        p('bbox_csv', True)
        self.bbox_count = 0
        self.bbox_seen = {}               # 相機 -> (收到時刻, 那一幀有沒有框到車)
        self._bbox_file = None
        if self.get_parameter('bbox_csv').value:
            stem, _ = os.path.splitext(self.filepath)
            self.bbox_filepath = stem + '_bbox.csv'
            self._bbox_file = open(self.bbox_filepath, 'w', newline='')
            self._bbox_writer = csv.writer(self._bbox_file)
            self._bbox_writer.writerow(
                ['stamp', 'recv', 'scenario_name', 'phase', 'cam', 'n_boxes',
                 'u1', 'v1', 'u2', 'v2', 'conf', 'cls'])
            self.get_logger().info(f'多相機原始框記到: {self.bbox_filepath}')
        for t in self.get_parameter('multicam_bbox_topics').value:
            self.create_subscription(PolygonStamped, t, self.bbox_callback, 50)

        self.timer = self.create_timer(
            max(float(self.get_parameter('log_period').value), 0.005), self.log_data)
        self.create_timer(
            max(float(self.get_parameter('status_period').value), 1.0),
            self.status)

    def _time_tag(self, ts: float) -> str:
        """時間戳 -> YYYYmmdd_HHMMSS (backup_timezone 的當地時間)。"""
        import datetime
        tz = None
        try:
            from zoneinfo import ZoneInfo
            tz = ZoneInfo(str(self.get_parameter('backup_timezone').value))
        except Exception:
            # 容器裡沒有時區資料: 退回 UTC+8, 名字至少跟台灣時間一致
            tz = datetime.timezone(datetime.timedelta(hours=8))
        return datetime.datetime.fromtimestamp(ts, tz).strftime('%Y%m%d_%H%M%S')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _backup_old(self):
        """<stem>.csv / _imu / _bbox 已經存在就改名成 <stem>_<時間>[_imu|_bbox].csv。

        三個檔用**同一個**時間 (主檔的修改時間): 三個檔最後寫入的時刻會差幾秒, 各取各的
        話名字就對不起來 (estimate_friction.py 是用 <主檔>_imu.csv 去找的)。
        """
        stem, ext = os.path.splitext(self.filepath)
        olds = [(sfx, stem + sfx + ext) for sfx in ('', '_imu', '_bbox')
                if os.path.exists(stem + sfx + ext)]
        if not olds:
            return
        tag = self._time_tag(os.path.getmtime(olds[0][1]))
        k = 0
        while any(os.path.exists(f'{stem}_{tag}{"-%d" % k if k else ""}{sfx}{ext}')
                  for sfx, _ in olds):
            k += 1
        tag = f'{tag}-{k}' if k else tag
        for suffix, old in olds:
            new = f'{stem}_{tag}{suffix}{ext}'
            os.replace(old, new)
            self.get_logger().warn(f'{os.path.basename(old)} 已經存在, 舊的改名成 {os.path.basename(new)}')

    def joint_command_callback(self, msg):
        # 指令**變了**才更新時刻: control_car_node 每個迴圈都發一次, 記「最後一次
        # 收到」沒有意義; 要的是「這組輪速指令是什麼時候開始生效的」。
        prev = getattr(self, 'latest_joint_command', None)
        if prev is None or list(prev.velocity) != list(msg.velocity):
            self.cmd_recv = self._now()
        self.latest_joint_command = msg

    def joint_state_callback(self, msg):
        self.latest_joint_state = msg

    @staticmethod
    def _by_joint(msg, field):
        """依輪子名稱取欄位 (effort / position / velocity), 缺就是 NaN。"""
        if msg is None:
            return [NAN] * 4
        try:
            vals = getattr(msg, field)
            return [vals[msg.name.index(n)] for n in JOINT_NAMES]
        except (ValueError, IndexError):
            return [NAN] * 4

    def imu_callback(self, msg):
        self.latest_imu = msg
        self.imu_count += 1
        if self._imu_file is None:
            return
        a, g = msg.linear_acceleration, msg.angular_velocity
        self._imu_writer.writerow(
            [self._stamp_sec(msg.header), self._now(),
             self.latest_scenario_name, self.latest_phase,
             self.scenario_recv, self.cmd_recv,
             g.x, g.y, g.z, a.x, a.y, a.z]
            + self._by_joint(getattr(self, 'latest_joint_command', None), 'velocity')
            + self._by_joint(getattr(self, 'latest_joint_state', None), 'velocity')
            + self._by_joint(getattr(self, 'latest_joint_state', None), 'effort'))

    def bbox_callback(self, msg):
        # 格式見 car_loc_multicam/bbox_msg.py: 每個框兩個點 (u1, v1, conf), (u2, v2, cls),
        # frame_id = 相機名字。沒有點 = 這台這一幀沒看到車。
        pts = msg.polygon.points
        boxes = [(pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, pts[i].z, pts[i + 1].z)
                 for i in range(0, len(pts) - 1, 2)]
        now = self._now()
        self.bbox_count += 1
        self.bbox_seen[msg.header.frame_id] = (now, bool(boxes))
        if self._bbox_file is None:
            return
        head = [self._stamp_sec(msg.header), now, self.latest_scenario_name,
                self.latest_phase, msg.header.frame_id, len(boxes)]
        for b in boxes or [(NAN,) * 6]:
            self._bbox_writer.writerow(head + list(b))

    def _mc_ncam(self, now: float) -> int:
        """最近一幀 (0.3 s 內) 有框到車的相機數。"""
        return sum(1 for t, hit in self.bbox_seen.values() if hit and now - t < 0.3)

    def destroy_node(self):
        if self._imu_file is not None:
            self._imu_file.close()
            self._imu_file = None
        if self._bbox_file is not None:
            self._bbox_file.close()
            self._bbox_file = None
        return super().destroy_node()

    def odom_callback(self, msg):
        self.latest_odom = msg

    def scenario_callback(self, msg):
        if msg.data != self.latest_scenario_name:
            self.scenario_recv = self._now()      # 段落起點 (見檔頭說明)
        self.latest_scenario_name = msg.data

    def phase_callback(self, msg):
        self.latest_phase = msg.data

    def yolo_px_callback(self, msg):
        # 補滿 3 個: 發布端只給 (px, py) 沒給 conf 的話, log_data 那邊的 [2]
        # 會丟 IndexError —— timer callback 裡爆掉就整個記錄靜悄悄停掉。
        d = list(msg.data)[:3]
        self.latest_yolo_px = tuple(d + [NAN] * (3 - len(d)))

    @staticmethod
    def _stamp_sec(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    # ------------------------------------------------------------------
    def status(self):
        """每 10 秒回報各條線的狀況 —— 跑完才發現某一條整段是 NaN 太浪費了。

        誤差是「同一列直接相減」, 沒有做時間對齊, 所以只能當**健康檢查**看
        (常數偏移 = 起點沒對齊, 一路長大 = 飄移)。正式數字要用 _stamp 內插算。
        """
        if self._imu_file is not None:
            self._imu_file.flush()
        if self._bbox_file is not None:
            self._bbox_file.flush()
        now = self._now()
        imu = f'IMU {self.imu_count} 則' if self.imu_count else 'IMU=off'
        if self.bbox_count:
            imu += f' | 框 {self.bbox_count} 則 ({self._mc_ncam(now)} 台看到車)'
        srcs = (self.src_cam, self.src_lid, self.src_imu, self.src_whl,
                self.src_fus, self.src_mc)
        if not hasattr(self, 'latest_odom'):
            # 真車沒有 GT 是正常的; 只印各條線有沒有在跑
            parts = [s.name + '=' + ('off' if s.count == 0 else '%.1fs' % (now - s.recv))
                     for s in srcs]
            self.get_logger().info(f'{self.count} 列 | 無 GT | {imu} | ' + ' '.join(parts))
            return
        gx = self.latest_odom.pose.pose.position.x
        gy = self.latest_odom.pose.pose.position.y
        parts = [imu]
        for src in srcs:
            if src.count == 0:
                parts.append(f'{src.name}=off')
                continue
            age = now - src.recv
            if age > 1.0:
                parts.append(f'{src.name}=stale({age:.0f}s)')
                continue
            e = math.hypot(src.x - gx, src.y - gy)
            parts.append(f'{src.name}={e * 100:.1f}cm')
        self.get_logger().info(
            f'{self.count} 列 | GT({gx:+.2f},{gy:+.2f}) | ' + ' '.join(parts))

    def log_data(self):
        # **沒有任何必要欄位**: GT (真車沒有)、joint_command (teleop 時沒有)、
        # 各定位線 (沒開) 缺了都寫 NaN, 不整列丟掉。但一個訊號都還沒收到的話
        # 就先不寫, 免得開頭一大段全 NaN。摩擦力分析只取 phase=='measure'。
        gt = getattr(self, 'latest_odom', None)
        js = getattr(self, 'latest_joint_state', None)
        jc = getattr(self, 'latest_joint_command', None)
        srcs = (self.src_cam, self.src_lid, self.src_imu, self.src_whl, self.src_fus)
        if gt is None and js is None and jc is None and self.latest_imu is None \
                and not any(s.count for s in srcs) and not self.src_mc.count:
            return

        cmd = self._by_joint(jc, 'velocity')
        pos = self._by_joint(js, 'position')
        vel = self._by_joint(js, 'velocity')
        eff = self._by_joint(js, 'effort')
        wheel_stamp = self._stamp_sec(js.header) if js is not None else NAN

        now = self._now()
        if gt is not None:
            P, O = gt.pose.pose.position, gt.pose.pose.orientation
            L, A = gt.twist.twist.linear, gt.twist.twist.angular
            gt_cols = [P.x, P.y]
            gt_rest = [self._stamp_sec(gt.header), P.z, O.x, O.y, O.z, O.w,
                       L.x, L.y, L.z, A.x, A.y, A.z, quat_yaw(O)]
        else:
            gt_cols = [NAN] * 2
            gt_rest = [NAN] * 13
        imu = self.latest_imu
        imu_cols = ([imu.angular_velocity.z, imu.linear_acceleration.x,
                     imu.linear_acceleration.y, self._stamp_sec(imu.header)]
                    if imu is not None else [NAN] * 4)
        with open(self.filepath, 'a') as f:
            writer = csv.writer(f)
            row = ([now, self.latest_scenario_name, self.latest_phase]
                   + cmd + pos + vel + gt_cols + list(self.latest_yolo_px) + gt_rest)
            for s in srcs:
                row += s.row(now)
            row += imu_cols
            row += eff + [wheel_stamp]
            row += self.src_mc.row(now) + [self._mc_ncam(now)]
            writer.writerow(row)
            self.count += 1


def main(args=None):
    """只跑蒐集節點, 不跑 control_car_node 的自動測試腳本。

    `calibrate_env_node` 那個進入點會同時啟動 ControlCarNode, 車子自己就開始
    跑摩擦力測試腳本, 而且腳本跑完整個 process 就結束 —— 想「自己用 teleop
    開車, 一路記六種定位 + GT」的話要用這一個, 它會一直跑到 Ctrl-C:

        ros2 run calibrate_env_pkg collect_data_node --ros-args \
            -p output_dir:=/workspaces/car_run_data -p csv_filename:=all_loc.csv
    """
    import rclpy
    rclpy.init(args=args)
    node = CollectDataNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f'共記錄 {node.count} 筆資料 -> {node.filepath}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
