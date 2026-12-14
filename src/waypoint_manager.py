#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
import json
from geometry_msgs.msg import PoseArray, PoseStamped, Twist, Pose
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration as DurationMsg
import time
import math
import tf_transformations
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Empty
from std_msgs.msg import Float32
from std_msgs.msg import Bool
from std_msgs.msg import Int32
from rcl_interfaces.srv import SetParameters
import threading
import sys
import os
import argparse
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, GridCells, Odometry
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
import numpy as np
try:
    from src.initial_motion import InitialMotionPlanner, CostmapEscapePlanner
    from src import initial_motion_viz
except ImportError:  # src/ を直接実行したとき
    from initial_motion import InitialMotionPlanner, CostmapEscapePlanner
    import initial_motion_viz

# lifetime=0 (無期限) を vizanti が即期限切れとして扱うため、十分長い有限値を使う
MARKER_LIFETIME = DurationMsg(sec=86400)
# 後から接続した RViz / vizanti にも最新のマーカーが届くように最後の1件を保持する
LATCHED_QOS = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

class Nav2WaypointManager(Node):
    def __init__(self, filename, is_looping=True):
        super().__init__('nav2_waypoint_manager_executor')

        bool_descriptor = ParameterDescriptor(
            name='use_gnss_switch',
            type=ParameterType.PARAMETER_BOOL,
            description='Enable or disable the feature',
            read_only=False
        )
        self.declare_parameter("use_gnss_switch", False, bool_descriptor)
        self.declare_parameter('yaw_goal_tolerance', 0.25) 
        self.declare_parameter('xy_goal_tolerance', 0.25)
        self.declare_parameter('waypoint_timeout', 0.0)

        self.yaw_tolerance = self.get_parameter('yaw_goal_tolerance').get_parameter_value().double_value
        self.xy_tolerance = self.get_parameter('xy_goal_tolerance').get_parameter_value().double_value
        self.waypoint_timeout = self.get_parameter('waypoint_timeout').get_parameter_value().double_value

        self.use_gnss_switch_flg = self.get_parameter("use_gnss_switch").value
        self.cmd_vel_topic = self.declare_parameter("cmd_vel_topic", "/cmd_vel").value
        self.initialize_cmd_vel_linear_x = self.declare_parameter("initialize_cmd_vel_linear_x", 0.3).value
        self.initialize_radius = self.declare_parameter("initialize_radius", 3.0).value
        # gnss-lio-switch 初期化中の動き方
        #   avoid   : 3D 点群だけを見て障害物を避けながら進む (地図・costmap は使わない. 既定)
        #   straight: 従来どおり initialize_cmd_vel_linear_x で直進するだけ
        self.initialize_mode = self.declare_parameter("initialize_mode", "avoid").value
        self.init_cloud_topic = self.declare_parameter("initialize_cloud_topic", "/hokuyo3d/hokuyo_cloud2").value
        self.init_base_frame = self.declare_parameter("initialize_base_frame", "base_link").value
        # 初期化中 (と見失っている間) の自己位置は、LIO のオドメトリ (位置と向きが同じ座標系で一貫している) から取る.
        # map -> base_link の TF は、初期化中は位置が GNSS 由来・向きが LIO 由来で、向きが地図に対して回ごとに
        # まちまちにずれており、位置と向きが食い違う (TF で見ると真横に動いているように見える).
        # 見えなくなった (真横・後ろの) 点の記憶と、元の進路に戻る処理はこの座標系で行う.
        # オドメトリが届かないときは initialize_memory_frame の TF を使う
        self.init_odom_topic = self.declare_parameter("initialize_odom_topic", "/rsf/lio_imu_rate_odom").value
        self.init_odom_msg = None
        self.init_odom_stamp = 0.0
        # 見えなくなった (真横・後ろの) 点を覚えておく座標系 (オドメトリが届かないとき) と時間. 自己位置が飛んだら記憶を捨てる
        self.init_memory_frame = self.declare_parameter("initialize_memory_frame", "map").value
        self.init_memory_time = self.declare_parameter("initialize_memory_time", 10.0).value
        self.init_ground_z = self.declare_parameter("initialize_ground_z", -0.068).value
        self.init_min_obstacle_height = self.declare_parameter("initialize_min_obstacle_height", 0.10).value
        self.init_max_obstacle_height = self.declare_parameter("initialize_max_obstacle_height", 1.5).value
        self.init_max_range = self.declare_parameter("initialize_max_range", 6.0).value
        # センサからの水平距離がこれ未満の点は捨てる (obstacle_monitor の min_range と同じ).
        # 反射が返らなかった点は (0, 0, 0) で入ってくるため、捨てないとセンサの位置に障害物があることになる
        self.init_min_range = self.declare_parameter("initialize_min_range", 0.3).value
        # 障害物から左右に空けたい幅 [m]. 初期化後に車体が costmap の膨張域にかからないように
        self.init_side_margin = self.declare_parameter("initialize_side_margin", 0.4).value
        self.init_stop_distance = self.declare_parameter("initialize_stop_distance", 0.6).value
        self.init_slow_distance = self.declare_parameter("initialize_slow_distance", 2.0).value
        self.init_max_angular = self.declare_parameter("initialize_max_angular", 0.4).value
        self.init_footprint = self.declare_parameter(
            "initialize_footprint", [-0.535, 0.195, 0.29]).value  # [後端 x, 前端 x, 半幅] (base_link 基準)
        # 初期化が終わったら、初期化中に溜まった (位置のずれた) 障害物を消してから走り出す
        self.init_clear_costmaps = self.declare_parameter("initialize_clear_costmaps", True).value
        # 切替 (初期化の完了) から自律走行に移るまでの待ちを最小限にする. 切替で止まり、記憶と costmap の消去は
        # 依頼だけして待たず、動けない位置かは初期化中から受け取っている global_costmap ですぐ確かめて (動けない位置の
        # ときだけ抜け出す)、すぐにゴールを送る. false なら消去の完了と costmap の更新を待ってから走り出す (以前の動き)
        self.init_smooth_handover = self.declare_parameter("initialize_smooth_handover", False).value
        # 引き継ぎの間 (Nav2 がゴールを受け付けるまで) も止まらずに初期動作の指令を出し続ける (既定はしない)
        self.init_handover_drive = self.declare_parameter("initialize_handover_drive", False).value
        self.handover = False          # 初期動作から自律走行へ引き継いでいる途中か
        self.init_costmap_latest = None
        self.init_costmap_sub = None
        self._clear_futures = []
        # 初期化が終わったら global_costmap で動けない位置か確かめ、そうなら旋回・前進で抜け出す
        self.init_escape_costmap = self.declare_parameter("initialize_escape_costmap", True).value
        self.init_costmap_topic = self.declare_parameter("initialize_costmap_topic", "/global_costmap/costmap").value
        self.init_costmap_wait = self.declare_parameter("initialize_costmap_wait", 5.0).value  # [s]
        self.init_footprint_padding = self.declare_parameter("initialize_footprint_padding", 0.1).value  # nav2 と同じ
        self.init_escape_speed = self.declare_parameter("initialize_escape_speed", 0.15).value  # [m/s]
        self.init_escape_max_distance = self.declare_parameter("initialize_escape_max_distance", 3.0).value  # [m]

        # ---- 走行中の復旧 (自己位置を見失ったとき / スタックしたとき) ----
        # 止まって (見失ったときは自己位置が戻るのを待って)、記憶と costmap を消し、global_costmap で動けない位置なら
        # 抜け出してから、同じウェイポイントへゴールを送り直す
        self.recovery_enable = self.declare_parameter("recovery_enable", True).value
        # 自己位置を見失ったときの復旧は、gnss モード (use_gnss_switch) では既定でしない. true で gnss モードでもする.
        # スタックしたとき (進まない / ゴールが ABORTED) の復旧は、どちらのモードでも行う
        self.lost_recovery_in_gnss_mode = self.declare_parameter("lost_recovery_in_gnss_mode", False).value
        # localization モード (use_gnss_switch=false) では、見失ったとき・スタックしたときのどちらの復旧も既定でしない.
        # true で localization モードでも復旧する
        self.recovery_in_localization_mode = self.declare_parameter("recovery_in_localization_mode", False).value
        # 自己位置を見失ったことの判定
        #   gnss モード: /rsf/rsf_odom_type が good_odom_types (既定 "GNSS (switch)" / "LIO (switch)") 以外である状態が
        #                lost_hold_time 続いたら見失った、good_odom_types のどれかである状態が recovered_hold_time 続いたら
        #                戻った. "LIO raw" (地図上の向きが定まっていない) だけでなく、"LIO ( gnss is abnormal )" などの
        #                誤差が溜まっていく状態も見失ったとして扱う. 比べるときは大文字小文字・空白の違いを無視する
        #   localization モード: 地図との照合 (/localization/registration_converged) が loc_lost_count 回続けて
        #                収束しなかったら見失った、loc_recovered_count 回続けて収束したら戻った
        self.good_odom_types = list(self.declare_parameter("good_odom_types", ["GNSS (switch)", "LIO (switch)"]).value)
        self.lost_hold_time = self.declare_parameter("lost_hold_time", 2.0).value
        self.recovered_hold_time = self.declare_parameter("recovered_hold_time", 2.0).value
        self.loc_converged_topic = self.declare_parameter(
            "loc_converged_topic", "/localization/registration_converged").value
        self.loc_lost_count = self.declare_parameter("loc_lost_count", 3).value
        self.loc_recovered_count = self.declare_parameter("loc_recovered_count", 2).value
        # 見失っている間の動き. auto: gnss モードは avoid (GNSS で向きを求め直すには動く必要がある)、
        # localization モードは stop. avoid は初期動作と同じく点群を見て障害物を避けながら進む.
        # relocalize_timeout を過ぎても戻らなければ止まって待ち続ける
        self.relocalize_motion = self.declare_parameter("relocalize_motion", "auto").value
        self.relocalize_timeout = self.declare_parameter("relocalize_timeout", 60.0).value
        # スタックの判定: Nav2 のゴールが ABORTED になったとき、または stuck_time 秒のあいだ目指しているウェイポイントに
        # stuck_distance 以上近づかなかったとき (obstacle_monitor が人などで止めている間・stop / wait 属性・一時停止中は
        # 数えない. Nav2 のリカバリで後退・旋回しても近づいていなければ数える)
        self.stuck_time = self.declare_parameter("stuck_time", 30.0).value
        self.stuck_distance = self.declare_parameter("stuck_distance", 0.3).value
        # 同じウェイポイントで抜け出しを試す回数. 超えたら costmap の消去とゴールの送り直しだけにする
        self.stuck_max_retries = self.declare_parameter("stuck_max_retries", 3).value
        self.recovery_backoff = self.declare_parameter("recovery_backoff", 5.0).value  # 諦めたあとに送り直すまで [s]
        self.recovery_request = None       # 復旧の理由 (main の spin ループの合間で run_recovery が処理する)
        self.stuck_anchor = None           # (x, y, 時刻): ここから stuck_distance 進んだら更新する
        self.stuck_retries = {}            # ウェイポイント番号 -> 抜け出しを試した回数
        self.odom_type_since = time.monotonic()  # /rsf/rsf_odom_type が今の値になった時刻
        self.odom_type_received = False
        self.loc_fail_streak = 0
        self.loc_ok_streak = 0
        self.loc_last_result = None        # 最後に照合結果を受け取った時刻
        self.obstacle_status = ""
        self.navigation_ready = False      # 初期化が終わり、走行を始めたか (それまでは復旧の判定をしない)

        self.waypoints = []
        self.attributes = []
        self.filename = filename
        self.is_looping = is_looping
        self.last_waypoint_index = -1
        self.current_attr_type = "normal"
        self.current_attr_value = 0
        self.last_attr_time = self.get_clock().now()


        self.current_waypoint_index = 0
        # WP 0 の通り過ぎ判定で「1つ前の点」として使う位置 (WP 0 へ向かい始めたときのロボット位置)
        self.wp0_ref_pos = None
        self.is_navigating = False
        self.arrival_check_count = 0
        self.shutdown_flag = threading.Event()
        self.error_flag = threading.Event()
        self.odometry_switch_type = "LIO raw"
        self.goal_handle = None
        self.navigation_start_time = None

        self.waypoint_pub = self.create_publisher(PoseArray, 'waypoints', 10)
        self.marker_array_pub = self.create_publisher(MarkerArray, 'waypoint_marker_array', LATCHED_QOS)
        # vizanti は MarkerArray のみ表示できるため MarkerArray で送る。目標が変わったときだけ publish する
        self.current_goal_marker_pub = self.create_publisher(MarkerArray, 'current_goal_marker', LATCHED_QOS)
        self.published_goal_index = None
        # wait 属性で待機中のウェイポイント番号 (-1 = 待機していない)。RViz の開始ボタンパネルが使う
        self.waiting_pub = self.create_publisher(Int32, 'waiting_waypoint', LATCHED_QOS)
        self.waiting_pub.publish(Int32(data=-1))
        # /pause_waypoint で一時停止中か。一時停止中は Nav2 のゴールをキャンセルしたままにし、
        # /resume_waypoint を受けたら止まる前に目指していたウェイポイントへのゴールを送り直す
        self.paused = False
        # 一時停止中に目指していたウェイポイント番号 (-1 = 一時停止していない)。waiting_waypoint と同じく後から接続しても受け取れる
        self.paused_pub = self.create_publisher(Int32, 'paused_waypoint', LATCHED_QOS)
        self.paused_pub.publish(Int32(data=-1))


        self.original_speed = self.declare_parameter('original_speed', 0.56).value
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # ゴールを送る前に、ゴールを受け付けるノード (bt_navigator) が active になったかを確かめる.
        # map -> base_link の TF が出ても Nav2 はまだ残りのノードを起動中のことがあり、そこでゴールを送ると拒否される.
        # 確かめるのは main_loop (タイマー) の中なので、サービスは待たずに非同期で問い合わせる
        self.nav2_ready_node = self.declare_parameter("nav2_ready_node", "bt_navigator").value
        self.nav2_ready_timeout = self.declare_parameter("nav2_ready_timeout", 20.0).value  # [s] 0 以下なら待ち続ける
        self.goal_reject_retries = self.declare_parameter("goal_reject_retries", 5).value     # 拒否されたら送り直す回数
        self.goal_retry_interval = self.declare_parameter("goal_retry_interval", 2.0).value  # [s]
        self._nav2_state_client = self.create_client(GetState, f'/{self.nav2_ready_node}/get_state')
        self._nav2_active = False
        self._nav2_state_future = None
        self._nav2_next_check = 0.0
        self._nav2_wait_start = None
        self._goal_pending = False        # ゴールを送って受理・拒否の応答を待っている間
        self._goal_reject_count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odometry_switch_type_sub = self.create_subscription(String, '/rsf/rsf_odom_type', self.odometry_switch_type_callback, 10)
        # 自己位置を見失ったことの判定と、スタックの判定に使う
        self.create_subscription(Bool, self.loc_converged_topic, self.loc_converged_callback, 10)
        self.create_subscription(String, '/obstacle_monitor/status', self.obstacle_status_callback, 10)
        self.initialize_cmdvel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        # obstacle_monitor の障害物の記憶を消す (gnss-lio-switch の初期化が終わったとき)
        self.obstacle_memory_clear_pub = self.create_publisher(Empty, '/obstacle_monitor/clear_memory', 10)
        self.init_cloud_sub = None
        if self.init_odom_topic:
            self.create_subscription(Odometry, self.init_odom_topic, self._init_odom_callback, qos_profile_sensor_data)
        # 初期動作の様子 (RViz の MarkerArray. 中身は initial_motion_viz.py)
        self.init_marker_pub = self.create_publisher(MarkerArray, '/initial_motion/markers', 10)
        # vizanti 用 (vizanti は LINE_LIST / POINTS を描けないため、描ける形に直したものと GridCells を別に出す)
        self.init_marker_2d_pub = self.create_publisher(MarkerArray, '/initial_motion/markers_2d', 10)
        self.init_points_cells_pub = self.create_publisher(GridCells, '/initial_motion/points_cells', 10)
        self.init_lethal_cells_pub = self.create_publisher(GridCells, '/initial_motion/lethal_cells', 10)
        self._escape_viz = None
        self._escape_viz_time = 0.0
        self.stop_command_pub = self.create_publisher(Empty, '/wizurg/stop_cmd_vel', 10)
        self.start_command_pub = self.create_publisher(Empty, '/wizurg/start_cmd_vel', 10)
        self.slow_command_pub = self.create_publisher(Float32, '/wizurg/slow_cmd_vel', 10)
        # obstacle_monitor の検出範囲 (停止判定の範囲・不感帯・costmap 除外) を、いま走っている区間
        # (最後に到着したウェイポイントから次まで) の属性に合わせて切り替える.
        # 書式は "<属性>" または "<属性>;<項目>=<値>;..." (項目はウェイポイント個別の上書き, 属性の zone_<項目>).
        # レベル方式で出し続け、途絶えると obstacle_monitor 側で normal に戻る.
        self.zone_pub = self.create_publisher(String, '/wizurg/obstacle_zone', 10)
        self.zone_attribute = None  # 検出範囲を決める属性 (最後に到着したウェイポイントの属性)
        self.zone_file_mtime = None  # 個別の検出範囲 (zone_*) を読み直すためのファイルの更新時刻
        self.zone_reload_check = 0.0
        self.skip_command_sub = self.create_subscription(Empty, '/skip_waypoint', self.skip_command_callback, 10)
        # wait 属性のウェイポイントで停止中に受け取ると、停止を解除して次のウェイポイントへ進む
        self.start_waypoint_sub = self.create_subscription(Empty, '/start_waypoint', self.start_waypoint_callback, 10)
        # ウェイポイントの途中で止めて待機する (一時停止) / 再開する.
        # /wizurg/stop_cmd_vel は速度を 0 にするだけでゴールが残るため、長く止まると Nav2 の progress checker と
        # リカバリの上限で NavigateToPose が ABORTED になる。こちらはゴールをキャンセルするので何分待ってもよい
        self.pause_waypoint_sub = self.create_subscription(Empty, '/pause_waypoint', self.pause_waypoint_callback, 10)
        self.resume_waypoint_sub = self.create_subscription(Empty, '/resume_waypoint', self.resume_waypoint_callback, 10)

        self.load_waypoints_from_json()
        # ウェイポイントの表示 (中で 3 秒待つ) は初期化の前に済ませる (初期化のあと止まらずに走り出すため)
        self.update_waypoint_visualization()
        self.wait_for_stable_odometry_switch_type()
        self.navigation_ready = True
        self.main_loop_timer = self.create_timer(0.1, self.main_loop)
        self.get_logger().info("Execute mode enabled. Starting navigation...")

    def reset_attribute_state(self):
        self.start_command_pub.publish(Empty())
        if self.current_attr_type == "wait":
            self.waiting_pub.publish(Int32(data=-1))
        if self.current_attr_type == "pass_through":
            self.get_logger().info("pass_through segment finished.")
        self.current_attr_type = "normal"
        self.current_attr_value = 0
        self.last_attr_time = self.get_clock().now()

    def load_waypoints_from_json(self):
        try:
            with open(self.filename, 'r') as f:
                data = json.load(f)
                self.waypoints = []
                self.attributes = []
                for item in data:
                    pose_stamped = PoseStamped()
                    pose_stamped.header.frame_id = "map"
                    pose_stamped.pose.position.x = float(item[0][0])
                    pose_stamped.pose.position.y = float(item[0][1])
                    pose_stamped.pose.position.z = float(item[0][2]) # Z座標をJSONから読み込む
                    pose_stamped.pose.orientation.x = float(item[1][0]) # X成分をJSONから読み込む
                    pose_stamped.pose.orientation.y = float(item[1][1]) # Y成分をJSONから読み込む
                    pose_stamped.pose.orientation.z = float(item[1][2])
                    pose_stamped.pose.orientation.w = float(item[1][3])
                    self.waypoints.append(pose_stamped)

                    # 属性のロード時にデフォルト値を設定
                    attribute = item[2] if len(item) > 2 else {"type": "normal", "value": 0, "xy_tolerance": 1.0, "yaw_tolerance": 3.14}
                    attribute["xy_tolerance"] = attribute.get("xy_tolerance", 1.0)
                    attribute["yaw_tolerance"] = attribute.get("yaw_tolerance", 3.14)
                    # GUI などで数値が文字列 ("0.2") で保存されることがあるため数値に直す
                    for key in ("value", "xy_tolerance", "yaw_tolerance"):
                        try:
                            attribute[key] = float(attribute.get(key, 0))
                        except (TypeError, ValueError):
                            self.get_logger().warn(f"waypoint {len(self.attributes)}: invalid {key}={attribute.get(key)!r}, using 0")
                            attribute[key] = 0.0
                    self.attributes.append(attribute)

            self.get_logger().info(f"Loaded {len(self.waypoints)} waypoints from {self.filename}")
            self.zone_file_mtime = os.path.getmtime(self.filename)
        except FileNotFoundError:
            self.get_logger().warn(f"Waypoint file {self.filename} not found. Creating a new one.")
            self.save_waypoints_to_json()
        except json.JSONDecodeError:
            self.get_logger().error(f"Failed to decode JSON in {self.filename}. Please check the file format.")
        except IndexError:
            self.get_logger().error(f"Invalid JSON format in {self.filename}. Expected [[x, y, 0.0], [0.0, 0.0, z, w], {{'type': '...', 'value': ...}}].")

    def save_waypoints_to_json(self):
        data = []
        for i, pose_stamped in enumerate(self.waypoints):
            position = [pose_stamped.pose.position.x, pose_stamped.pose.position.y, pose_stamped.pose.position.z] # Z座標を保存
            orientation = [pose_stamped.pose.orientation.x, pose_stamped.pose.orientation.y, pose_stamped.pose.orientation.z, pose_stamped.pose.orientation.w] # X, Y成分を保存
            attribute = self.attributes[i] if i < len(self.attributes) else {"type": "normal", "value": 0, "xy_tolerance": 1.0, "yaw_tolerance": 3.14}
            data.append([position, orientation, attribute])
        try:
            with open(self.filename, 'w') as f:
                json.dump(data, f, indent=4)
            self.get_logger().info(f"Saved {len(self.waypoints)} waypoints to {self.filename}")
        except IOError as e:
            self.get_logger().error(f"Failed to write waypoint to JSON: {e}")

    def update_waypoint_visualization(self):
            """GUIからの操作後にウェイポイントの可視化を更新する"""
            time.sleep(3.0)  # 少し待ってから更新
            # PoseArrayのパブリッシュを停止
            # pose_array = PoseArray()
            # pose_array.header.frame_id = "map"
            # pose_array.header.stamp = self.get_clock().now().to_msg()
            # for pose_stamped in self.waypoints:
            #     pose_array.poses.append(pose_stamped.pose)
            # self.waypoint_pub.publish(pose_array)

            marker_array = MarkerArray()
            # 既存のマーカーをすべて削除
            delete_marker = Marker()
            delete_marker.action = Marker.DELETEALL
            delete_marker.header.frame_id = "map"
            delete_marker.header.stamp = self.get_clock().now().to_msg()
            marker_array.markers.append(delete_marker)

            # 新しいマーカー（矢印とテキスト）を追加
            # vizanti は受信順に描画するため、テキストを先・矢印を後に並べて矢印がテキストに隠れないようにする
            arrow_markers = []
            text_markers = []
            for i, pose_stamped in enumerate(self.waypoints):
                # --- 矢印マーカーの作成 ---
                arrow_marker = Marker()
                arrow_marker.header.frame_id = "map"
                arrow_marker.header.stamp = self.get_clock().now().to_msg()
                arrow_marker.ns = "waypoint_arrows"
                arrow_marker.id = i
                arrow_marker.type = Marker.ARROW
                arrow_marker.action = Marker.ADD
                arrow_marker.pose = pose_stamped.pose
                arrow_marker.scale.x = 1.0  # 矢印の長さ
                arrow_marker.scale.y = 0.25 # 矢印の幅
                arrow_marker.scale.z = 0.25 # 矢印の高さ
                arrow_marker.color.a = 1.0
                arrow_marker.color.r = 0.0
                arrow_marker.color.g = 1.0
                arrow_marker.color.b = 0.0
                arrow_marker.lifetime = MARKER_LIFETIME
                arrow_markers.append(arrow_marker)

                # --- テキストマーカーの作成 ---
                text_marker = Marker()
                text_marker.header.frame_id = "map"
                text_marker.header.stamp = self.get_clock().now().to_msg()
                text_marker.ns = "waypoint_markers"
                text_marker.id = i
                text_marker.type = Marker.TEXT_VIEW_FACING
                text_marker.action = Marker.ADD
                text_marker.pose.position.x = pose_stamped.pose.position.x # X座標
                text_marker.pose.position.y = pose_stamped.pose.position.y # Y座標
                text_marker.pose.position.z = pose_stamped.pose.position.z + 0.5 # Z座標 + 0.5m (テキストが地面から浮くように)
                
                # テキストは回転させない (RViz の TEXT_VIEW_FACING は向きを無視するが、vizanti は向きどおりに回転させて描画するため)
                text_marker.pose.orientation.w = 1.0
                
                text_marker.scale.z = 0.5
                text_marker.color.a = 1.0
                text_marker.color.r = 0.0
                text_marker.color.g = 0.0
                text_marker.color.b = 1.0

                # 属性情報を取得
                attr = self.attributes[i] if i < len(self.attributes) else {"type": "normal", "value": 0}
                attr_type = attr.get('type', 'normal')
                attr_value = attr.get('value', 0)
                xy_tolerance = attr.get('xy_tolerance', self.get_parameter('xy_goal_tolerance').get_parameter_value().double_value)
                yaw_tolerance = attr.get('yaw_tolerance', self.get_parameter('yaw_goal_tolerance').get_parameter_value().double_value)
                
                unit = ""
                value_display = f"{attr_value:.2f}"
                
                if attr_type == "stop":
                    value_display = f"{attr_value:.2f}"
                    unit = "[s]"
                    
                elif attr_type == "slow":
                    value_display = f"{attr_value:.2f}"
                    unit = "[m/s]"

                elif attr_type == "wait":
                    value_display = "until /start_waypoint"
                
                # 'normal' 属性の場合は、元の速度と単位を表示
                if attr_type == "normal":
                    value_display = "None"
                    unit = "" 

                # テキスト文字列をカスタマイズして、x, y座標、属性情報、向き(qz, qw)を表示
                x = pose_stamped.pose.position.x
                y = pose_stamped.pose.position.y
                qz = pose_stamped.pose.orientation.z
                qw = pose_stamped.pose.orientation.w

                text_marker.text = (
                    f"#{i}"
                    f"\nType:{attr_type}"
                    f"\nValue:{value_display}{unit}"
                    f"\nxy_tol:{xy_tolerance:.2f}[m]"
                    f"\nyaw_tol:{yaw_tolerance:.2f}[rad]"
                )

                text_marker.lifetime = MARKER_LIFETIME
                text_markers.append(text_marker)

            marker_array.markers.extend(text_markers)
            marker_array.markers.extend(arrow_markers)
            self.marker_array_pub.publish(marker_array)

    def wait_for_stable_odometry_switch_type(self):
        if self.use_gnss_switch_flg:
            start_time = self.get_clock().now()
            timeout_sec = 50.0
            avoid = self.initialize_mode == "avoid"
            if avoid:
                self.start_initial_motion()
            while self.odometry_switch_type == "LIO raw":
                # タイムアウトチェック
                elapsed_time = (self.get_clock().now() - start_time).nanoseconds / 1e9
                if elapsed_time > timeout_sec:
                    self.get_logger().error(f"Timeout: Odometry switch type did not become stable within {timeout_sec} seconds. Shutting down.")
                    self.initialize_cmdvel_pub.publish(Twist())
                    self.error_flag.set()
                    self.shutdown_flag.set()
                    return

                msg = Twist()
                status = ""
                if avoid:
                    # 点群を見て障害物を避けながら進む (0.1 秒ごとに決め直す)
                    v, w, status = self.initial_motion_command()
                    msg.linear.x = float(v)
                    msg.angular.z = float(w)
                else:
                    msg.linear.x = self.initialize_cmd_vel_linear_x  # 従来の初期動作: 前進のみ
                    msg.angular.z = 0.0
                    # msg.angular.z = msg.linear.x / self.initialize_radius # 前進 + ゆっくり旋回
                self.initialize_cmdvel_pub.publish(msg)
                remaining_time = timeout_sec - elapsed_time
                if avoid:
                    self._publish_init_viz(f"LIO raw, {remaining_time:.0f} s left: {status}")
                self.get_logger().info(
                    f"gnss-lio-switch initializing... Timeout in {remaining_time:.1f} seconds. {status}",
                    throttle_duration_sec=1.0)
                # 待つ間も spin_once でコールバック (点群・切替状態) を処理する
                end_time = time.time() + (0.1 if avoid else 1.0)
                while time.time() < end_time:
                    rclpy.spin_once(self, timeout_sec=0.02)
            self.get_logger().info("gnss-lio-switch is stable now.")
            self.finish_initial_motion()
            # time.sleep(10)
        else:
            self.get_logger().info("use_gnss_switch is false. Waiting for Nav2 to be ready by checking TF.")
            # TFが利用可能になるまで待機することで、Nav2スタック（特にlocalization）の準備が整うのを待つ
            timeout = rclpy.duration.Duration(seconds=30.0)
            start_time = self.get_clock().now()
            self.get_logger().info('Waiting for transform from map to base_link...')
            while rclpy.ok() and (self.get_clock().now() - start_time) < timeout:
                if self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                    self.get_logger().info("TF from map to base_link is available. Nav2 should be ready.")
                    # localization モードではスタックの判定・抜け出し (と RViz の STUCK 表示) を既定でしない.
                    # recovery_in_localization_mode=true のときだけ、走り出す前に global_costmap で動けない位置か確かめて抜け出す
                    if (self.recovery_in_localization_mode and self.init_escape_costmap
                            and self.initialize_mode == "avoid"):
                        self.start_sensor()
                        self.clear_and_escape("起動時", clear=False)
                    return
                rclpy.spin_once(self, timeout_sec=0.5)

            self.get_logger().error(f"Timeout waiting for TF from map to base_link after {timeout.nanoseconds / 1e9} seconds. Shutting down.")
            self.error_flag.set()
            self.shutdown_flag.set()

    # ------------------------------------------------------------ gnss-lio-switch 初期化中の動作
    def start_initial_motion(self):
        self.start_sensor()
        if self.init_smooth_handover and self.init_escape_costmap and self.init_costmap_sub is None:
            # 切替のあとすぐに動けない位置か確かめられるよう、初期化中から global_costmap を受け取っておく
            self.init_costmap_sub = self.create_subscription(
                OccupancyGrid, self.init_costmap_topic, lambda m: setattr(self, 'init_costmap_latest', m),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.get_logger().info(
            f"初期動作: 点群 {self.init_cloud_topic} を見て障害物を避けながら進みます "
            f"(最高 {self.initialize_cmd_vel_linear_x} m/s, 左右の余裕 {self.init_side_margin} m)")

    def start_sensor(self):
        """点群を見て進む (初期動作・見失っている間) / 抜け出すときの当たり判定のために点群を購読する"""
        if getattr(self, 'init_cloud_sub', None) is not None:
            return
        fp = list(self.init_footprint)
        self.init_planner = InitialMotionPlanner(
            max_speed=self.initialize_cmd_vel_linear_x, max_angular=self.init_max_angular,
            footprint_min_x=fp[0], footprint_max_x=fp[1], footprint_half_width=fp[2],
            side_margin=self.init_side_margin, stop_distance=self.init_stop_distance,
            slow_distance=self.init_slow_distance)
        self.init_memory = {}          # (ix, iy) -> [x, y, 時刻] (initialize_memory_frame)
        self.init_last_pose = None     # 前回の点群のときの (x, y, yaw) (自己位置の飛びの検出用)
        self.init_cloud_stamp = None
        self.init_cloud_sub = self.create_subscription(
            PointCloud2, self.init_cloud_topic, self.initial_cloud_callback, qos_profile_sensor_data)

    def stop_sensor(self):
        if getattr(self, 'init_cloud_sub', None) is not None:
            self.destroy_subscription(self.init_cloud_sub)
            self.init_cloud_sub = None
            self.init_memory = {}

    def _lookup_xyyaw(self, target, source):
        t = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t, (t.transform.translation.x, t.transform.translation.y, yaw)

    def _init_odom_callback(self, msg):
        self.init_odom_msg = msg
        self.init_odom_stamp = time.monotonic()

    def _memory_pose(self):
        """初期動作で使う自己位置 (x, y, yaw) (base_link). LIO のオドメトリが届いていればその座標系で、
        届いていなければ initialize_memory_frame の TF で. 取れなければ TransformException"""
        m = self.init_odom_msg
        if m is not None and time.monotonic() - self.init_odom_stamp < 0.5:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            x, y = p.x, p.y
            child = m.child_frame_id
            if child and child != self.init_base_frame:
                # オドメトリはセンサなどの姿勢. base_link の姿勢に直す (固定の TF). TF に無ければそのまま使う
                try:
                    t, (bx, by, byaw) = self._lookup_xyyaw(child, self.init_base_frame)
                    c, s = math.cos(yaw), math.sin(yaw)
                    x, y, yaw = x + c * bx - s * by, y + s * bx + c * by, yaw + byaw
                except TransformException:
                    self.get_logger().warn(
                        f"{child} -> {self.init_base_frame} の TF が無いため、{self.init_odom_topic} の姿勢を "
                        f"{self.init_base_frame} の姿勢とみなします", throttle_duration_sec=10.0)
            return x, y, yaw
        if self.init_odom_topic:
            self.get_logger().warn(
                f"{self.init_odom_topic} が届いていないため、{self.init_memory_frame} の TF で自己位置を取ります "
                "(初期化中は向きがずれていることがあります)", throttle_duration_sec=5.0)
        return self._lookup_xyyaw(self.init_memory_frame, self.init_base_frame)[1]

    @staticmethod
    def _tf_matrix(t):
        q = t.transform.rotation
        m = np.array(tf_transformations.quaternion_matrix([q.x, q.y, q.z, q.w]))
        m[:3, 3] = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
        return m

    def initial_cloud_callback(self, cloud):
        try:
            from sensor_msgs_py import point_cloud2
            # read_points_numpy は全フィールドの型が同じでないと例外になる (hokuyo_cloud2 は FLOAT32 と UINT32 が混在)
            pts = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
            xyz = np.stack([pts['x'], pts['y'], pts['z']], axis=-1)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"初期動作: 点群を読めません: {e}", throttle_duration_sec=5.0)
            return
        try:
            sensor_to_base = self.tf_buffer.lookup_transform(
                self.init_base_frame, cloud.header.frame_id, rclpy.time.Time())
            pose = self._memory_pose()
        except TransformException as e:
            self.get_logger().warn(f"初期動作: 座標変換できません: {e}", throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        # 自己位置が飛んだ (オドメトリの切替など) ら、覚えている点は位置がずれているので捨てる
        if self.init_last_pose is not None:
            dt = max(1e-3, now - self.init_cloud_stamp)
            dx = math.hypot(pose[0] - self.init_last_pose[0], pose[1] - self.init_last_pose[1])
            dyaw = abs(math.atan2(math.sin(pose[2] - self.init_last_pose[2]), math.cos(pose[2] - self.init_last_pose[2])))
            if dx > 0.3 + 1.0 * dt or dyaw > math.radians(10) + 1.0 * dt:
                self.get_logger().info(f"初期動作: 自己位置が飛んだため記憶を消します ({dx:.2f} m, {math.degrees(dyaw):.0f} deg)")
                self.init_memory.clear()
                self.init_planner.reset_reference()  # 位置と向きが飛んだので、元の進路を取り直す
        self.init_last_pose = pose
        self.init_cloud_stamp = now
        xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1) & (np.hypot(xyz[:, 0], xyz[:, 1]) >= self.init_min_range)]
        if len(xyz) == 0:
            return
        m = self._tf_matrix(sensor_to_base)
        pb = xyz @ m[:3, :3].T + m[:3, 3]
        h = pb[:, 2] - self.init_ground_z
        keep = ((h >= self.init_min_obstacle_height) & (h <= self.init_max_obstacle_height) &
                (np.hypot(pb[:, 0], pb[:, 1]) <= self.init_max_range))
        pb = pb[keep]
        if len(pb) == 0:
            return
        # 記憶用の座標系へ直し、0.1 m のセルにまとめて覚える
        c, s = math.cos(pose[2]), math.sin(pose[2])
        mx = pose[0] + c * pb[:, 0] - s * pb[:, 1]
        my = pose[1] + s * pb[:, 0] + c * pb[:, 1]
        keys = np.floor(np.c_[mx, my] / 0.1).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        for i in idx:
            self.init_memory[(int(keys[i, 0]), int(keys[i, 1]))] = (float(mx[i]), float(my[i]), now)

    def initial_motion_command(self):
        """記憶している点を base_link に直して、進む向き・速度を決める. 点群が来ていなければ止まる."""
        now = time.monotonic()
        if self.init_cloud_stamp is None or now - self.init_cloud_stamp > 1.0:
            self.init_planner.debug = None
            return 0.0, 0.0, "waiting for point cloud"
        try:
            pose = self._memory_pose()
        except TransformException:
            self.init_planner.debug = None
            return 0.0, 0.0, "waiting for TF"
        self.init_memory = {k: v for k, v in self.init_memory.items() if now - v[2] <= self.init_memory_time}
        c, s = math.cos(pose[2]), math.sin(pose[2])
        if self.init_memory:
            arr = np.array([(v[0], v[1]) for v in self.init_memory.values()])
            rx, ry = arr[:, 0] - pose[0], arr[:, 1] - pose[1]
            pts = np.c_[c * rx + s * ry, -s * rx + c * ry]
        else:
            pts = np.zeros((0, 2))
        # いまの位置と向きを渡す (障害物を避けたあと、初期動作を始めたときの進路の線に戻るため)
        return self.init_planner.compute(pts, yaw=pose[2], x=pose[0], y=pose[1])

    def finish_initial_motion(self):
        """初期化が終わったら止まり、初期化中に溜まった障害物を消してから走り出す.
        初期化中の map 座標は切替の瞬間に飛ぶため、その前に costmap / obstacle_monitor に入った障害物は
        実際とずれた位置に残り、車体を囲んで動けなくなる (スタック) ことがある.
        そのあと global_costmap で動けない位置 (車体が障害物にかかっている) なら抜け出してから走り出す.
        initialize_smooth_handover なら止まらずに自律走行へ引き継ぐ (動けない位置のときだけ止まって抜け出す)."""
        if not self.init_smooth_handover:
            self.clear_and_escape("初期化後", clear=self.init_clear_costmaps)
            return
        if self.init_clear_costmaps:
            self.request_clear("初期化後")
        grid = self.init_costmap_latest
        if self.init_costmap_sub is not None:
            self.destroy_subscription(self.init_costmap_sub)
            self.init_costmap_sub = None
        if self.init_escape_costmap and grid is not None:
            reason = self.quick_stuck_check(grid)
            if reason is not None:
                self.get_logger().warn(f"初期化後: global_costmap 上で動けない位置です ({reason}). 止まって抜け出します")
                self.clear_and_escape("初期化後", clear=False, grid=grid)
                return
        elif self.init_escape_costmap:
            # costmap がまだ届いていない: 今までどおり止まって確かめる
            self.clear_and_escape("初期化後", clear=False)
            return
        if self.init_handover_drive:
            # 止まらずに引き継ぐ: Nav2 がゴールを受け付けるまで main_loop が初期動作の指令を出し続ける
            self.handover = True
            self.get_logger().info("初期化後: 止まらずに自律走行へ引き継ぎます (Nav2 がゴールを受け付けるまで初期動作を続けます)")
            return
        # 止まって、待たずにすぐゴールを送る (main_loop が送る)
        for _ in range(3):
            self.initialize_cmdvel_pub.publish(Twist())
        stamp = self.get_clock().now().to_msg()
        self.init_marker_pub.publish(initial_motion_viz.delete_markers(
            self.init_base_frame, stamp, initial_motion_viz.INIT_NS))
        self.init_marker_2d_pub.publish(initial_motion_viz.delete_all(self.init_base_frame, stamp))
        self.stop_sensor()
        self.get_logger().info("初期化後: 止まって、待たずに自律走行へ移ります")

    def request_clear(self, context):
        """obstacle_monitor の記憶と local / global costmap の消去を依頼する (完了は待たない)"""
        self.obstacle_memory_clear_pub.publish(Empty())
        for name in ('/local_costmap/clear_entirely_local_costmap',
                     '/global_costmap/clear_entirely_global_costmap'):
            cli = self.create_client(ClearEntireCostmap, name)
            if cli.service_is_ready() or cli.wait_for_service(timeout_sec=0.2):
                fut = cli.call_async(ClearEntireCostmap.Request())
                self._clear_futures.append((cli, fut))  # 完了するまで client を残す
                self.get_logger().info(f"{context}: {name} の消去を依頼しました")
            else:
                self.get_logger().warn(f"{context}: {name} が見つからないため消去しません")
                self.destroy_client(cli)

    def quick_stuck_check(self, grid):
        """受け取り済みの global_costmap と今の自己位置で、動けない位置か確かめる (待たない). 動けるなら None"""
        fp = list(self.init_footprint)
        planner = CostmapEscapePlanner(
            footprint_min_x=fp[0], footprint_max_x=fp[1], footprint_half_width=fp[2],
            padding=self.init_footprint_padding, max_distance=self.init_escape_max_distance)
        planner.set_grid(grid.data, grid.info.width, grid.info.height, grid.info.resolution,
                         grid.info.origin.position.x, grid.info.origin.position.y)
        try:
            _, (x, y, yaw) = self._lookup_xyyaw(grid.header.frame_id or 'map', self.init_base_frame)
        except TransformException:
            return None
        return planner.stuck_reason(x, y, yaw)

    def handover_step(self):
        """初期動作から自律走行への引き継ぎ中 (main_loop から呼ぶ). Nav2 がゴールを受け付けたら終える"""
        if self.is_navigating or not self.handover:
            self.handover = False
            stamp = self.get_clock().now().to_msg()
            self.init_marker_pub.publish(initial_motion_viz.delete_markers(
                self.init_base_frame, stamp, initial_motion_viz.INIT_NS))
            self.init_marker_2d_pub.publish(initial_motion_viz.delete_all(self.init_base_frame, stamp))
            self.stop_sensor()
            self.get_logger().info("自律走行へ引き継ぎました")
            return
        v, w, status = self.initial_motion_command()
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.initialize_cmdvel_pub.publish(msg)
        self._publish_init_viz(f"handing over to Nav2: {status}", label="HANDOVER")

    def clear_and_escape(self, context, clear=True, escape=True, grid=None):
        """止まり、(clear なら) obstacle_monitor の記憶と local / global costmap を消し、(escape なら)
        global_costmap で動けない位置か確かめて抜け出す. 最後に点群の購読をやめる.
        初期化後・自己位置を見失って戻ったあと・スタックしたときに使う."""
        for _ in range(3):
            self.initialize_cmdvel_pub.publish(Twist())
        if getattr(self, 'init_planner', None) is not None:
            stamp = self.get_clock().now().to_msg()
            self.init_marker_pub.publish(initial_motion_viz.delete_markers(
                self.init_base_frame, stamp, initial_motion_viz.INIT_NS))
            self.init_marker_2d_pub.publish(initial_motion_viz.delete_all(self.init_base_frame, stamp))
            self.init_points_cells_pub.publish(initial_motion_viz._grid_cells(self.init_base_frame, stamp, [], 0.1))
        if clear:
            self.obstacle_memory_clear_pub.publish(Empty())
            for name in ('/local_costmap/clear_entirely_local_costmap',
                         '/global_costmap/clear_entirely_global_costmap'):
                cli = self.create_client(ClearEntireCostmap, name)
                if cli.wait_for_service(timeout_sec=2.0):
                    fut = cli.call_async(ClearEntireCostmap.Request())
                    # 大きな地図の global_costmap は消去に数秒かかる
                    rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
                    if fut.done():
                        self.get_logger().info(f"{context}: {name} を消去しました")
                    else:
                        self.get_logger().warn(f"{context}: {name} の消去が 10 秒で終わりませんでした")
                else:
                    self.get_logger().warn(f"{context}: {name} が見つからないため消去しません")
                self.destroy_client(cli)
        if escape and self.init_escape_costmap:
            try:
                self.escape_from_costmap(grid)
            except Exception as e:  # noqa: BLE001  抜け出しに失敗しても走行は始める
                self.get_logger().error(f"{context}: global_costmap からの抜け出しで例外: {e}")
            self.initialize_cmdvel_pub.publish(Twist())
        self.stop_sensor()

    # ------------------------------------------------------------ 走行中の復旧 (見失い / スタック)
    @staticmethod
    def _normalize_type(text):
        return ''.join(str(text).lower().split())

    def odom_type_is_lost(self):
        """/rsf/rsf_odom_type が good_odom_types 以外 (LIO raw, LIO ( gnss is abnormal ) など) なら True"""
        t = self._normalize_type(self.odometry_switch_type)
        return not any(t == self._normalize_type(x) for x in self.good_odom_types)

    def loc_converged_callback(self, msg):
        self.loc_last_result = time.monotonic()
        if msg.data:
            self.loc_ok_streak += 1
            self.loc_fail_streak = 0
        else:
            self.loc_fail_streak += 1
            self.loc_ok_streak = 0

    def obstacle_status_callback(self, msg):
        self.obstacle_status = msg.data

    def localization_lost(self, lost_now=False):
        """自己位置を見失っているか. lost_now=True (見失っている最中) のときは、戻ったと言えるまで True を返す"""
        if self.use_gnss_switch_flg:
            if not self.odom_type_received:
                return False
            lost = self.odom_type_is_lost()
            held = time.monotonic() - self.odom_type_since
            if lost_now:
                return not (not lost and held >= self.recovered_hold_time)
            return lost and held >= self.lost_hold_time
        if self.loc_last_result is None:
            return False
        if lost_now:
            return self.loc_ok_streak < self.loc_recovered_count
        return self.loc_fail_streak >= self.loc_lost_count

    def _relocalize_motion_mode(self):
        if self.relocalize_motion == "auto":
            return "avoid" if self.use_gnss_switch_flg else "stop"
        return self.relocalize_motion

    def recovery_active(self):
        """スタックしたとき (進まない / ゴールが ABORTED) に復旧するか. localization モードでは既定でしない"""
        return self.recovery_enable and (self.use_gnss_switch_flg or self.recovery_in_localization_mode)

    def lost_recovery_active(self):
        """自己位置を見失ったときに復旧するか. gnss モードでは既定でしない"""
        if self.use_gnss_switch_flg:
            return self.recovery_enable and self.lost_recovery_in_gnss_mode
        return self.recovery_active()  # localization モード: recovery_in_localization_mode のときだけ

    def check_recovery_needed(self):
        """走行中に見失い・スタックを調べ、必要なら recovery_request を立てる (main_loop から呼ぶ)"""
        if (not self.recovery_active() or not self.navigation_ready or self.recovery_request is not None
                or self.paused or self.current_attr_type in ("stop", "wait")):
            self.stuck_anchor = None
            return
        if self.lost_recovery_active() and self.localization_lost():
            self.recovery_request = "lost"
            return
        if not self.is_navigating:
            self.stuck_anchor = None
            return
        try:
            _, (x, y, _) = self._lookup_xyyaw('map', self.init_base_frame)
        except TransformException:
            return
        now = time.monotonic()
        # 進んだかどうかは、目指しているウェイポイントまでの距離が縮んだかで見る. 単に動いた量で見ると、
        # Nav2 のリカバリ (後退・その場旋回) で動くたびに「進んだ」ことになり、経路を作れないまま止まらない
        goal = self.waypoints[self.current_waypoint_index].pose.position
        dist = math.hypot(goal.x - x, goal.y - y)
        index = self.current_waypoint_index
        # stuck_anchor = (いちばん近づいた距離, その時刻, ウェイポイント番号)
        if (self.stuck_anchor is None or self.stuck_anchor[2] != index
                or dist <= self.stuck_anchor[0] - self.stuck_distance):
            self.stuck_anchor = (dist, now, index)
            return
        # obstacle_monitor が人などで止めている間は、進まなくてもスタックとは数えない
        if self.obstacle_status in ("WAIT_BLOCKED", "NO_SENSOR"):
            self.stuck_anchor = (min(dist, self.stuck_anchor[0]), now, index)
            return
        if now - self.stuck_anchor[1] >= self.stuck_time:
            self.get_logger().warn(
                f"{self.stuck_time:.0f} 秒のあいだウェイポイント {index} に {self.stuck_distance} m 以上近づいていません "
                f"(スタック. 位置 ({x:.2f}, {y:.2f}), 残り {dist:.2f} m)")
            self.recovery_request = "stuck"

    def goal_result_callback(self, future, goal_handle, index):
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            return
        if (status == GoalStatus.STATUS_ABORTED and goal_handle is self.goal_handle and self.is_navigating
                and index == self.current_waypoint_index and not self.paused):
            self.get_logger().warn(f"ウェイポイント {index} へのゴールが ABORTED になりました (Nav2 のリカバリで抜け出せず)")
            if self.recovery_active() and self.recovery_request is None:
                self.recovery_request = "aborted"
            else:
                self.is_navigating = False  # 復旧しない設定でも、ゴールは送り直す

    def run_recovery(self):
        """recovery_request を処理する (main の spin ループの合間で呼ぶ. 中で spin_once する)"""
        reason = self.recovery_request
        index = self.current_waypoint_index
        self.get_logger().warn(f"復旧を始めます (理由: {reason}, ウェイポイント {index})")
        # ゴールを止める (一時停止と同じく、終わったら同じウェイポイントへ送り直す)
        if self.goal_handle is not None and self.is_navigating:
            self.goal_handle.cancel_goal_async()
        self.is_navigating = False
        self.arrival_check_count = 0
        for _ in range(3):
            self.initialize_cmdvel_pub.publish(Twist())
        self.start_sensor()
        lost = reason == "lost" or (self.lost_recovery_active() and self.localization_lost())
        if lost:
            self.wait_for_relocalization()
        escape = True
        if reason in ("stuck", "aborted"):
            self.stuck_retries[index] = self.stuck_retries.get(index, 0) + 1
            if self.stuck_retries[index] > self.stuck_max_retries:
                self.get_logger().warn(
                    f"ウェイポイント {index} で抜け出しを {self.stuck_max_retries} 回試したため、"
                    "costmap の消去とゴールの送り直しだけにします")
                escape = False
        self.clear_and_escape({"lost": "自己位置が戻ったあと", "stuck": "スタック",
                               "aborted": "ゴール ABORTED"}.get(reason, reason), clear=True, escape=escape)
        if not escape:
            # 抜け出しを諦めたあとは、すぐに ABORTED になる場合に送り直しを繰り返さないよう少し待つ
            end = time.time() + self.recovery_backoff
            while rclpy.ok() and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
        self.stuck_anchor = None
        self.recovery_request = None
        self.get_logger().info(f"復旧しました. ウェイポイント {index} へのゴールを送り直します")
        # ゴールは main_loop が送り直す (is_navigating = False)

    def wait_for_relocalization(self):
        """自己位置が戻るまで待つ. gnss モードでは (既定で) 点群を見て障害物を避けながらゆっくり進む"""
        mode = self._relocalize_motion_mode()
        start = time.monotonic()
        self.get_logger().warn(f"自己位置を見失いました. 戻るのを待ちます (動き: {mode})")
        while rclpy.ok() and self.localization_lost(lost_now=True):
            elapsed = time.monotonic() - start
            msg = Twist()
            if mode == "avoid" and elapsed < self.relocalize_timeout:
                v, w, status = self.initial_motion_command()
                msg.linear.x, msg.angular.z = float(v), float(w)
            else:
                status = "stopped, waiting" if mode != "avoid" else "timeout: stopped, waiting"
                if getattr(self, 'init_planner', None) is not None:
                    self.init_planner.debug = None
            self.initialize_cmdvel_pub.publish(msg)
            state = self.odometry_switch_type if self.use_gnss_switch_flg else (
                f"registration fail x{self.loc_fail_streak}, ok x{self.loc_ok_streak}")
            self._publish_init_viz(f"LOST ({state}), {elapsed:.0f} s: {status}", label="RELOCALIZE")
            self.get_logger().warn(
                f"自己位置を見失っています ({state}). {elapsed:.0f} 秒. {status}", throttle_duration_sec=2.0)
            end = time.time() + 0.1
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.02)
        self.initialize_cmdvel_pub.publish(Twist())
        self.get_logger().info(f"自己位置が戻りました ({time.monotonic() - start:.0f} 秒)")

    def escape_from_costmap(self, grid=None):
        """global_costmap で動けない位置 (footprint が lethal にかかる / 周りがすべて inscribed) なら、
        旋回・前進 (後退はしない) で抜け出す. センサで見えない段差や地図に描いた壁も costmap で避ける.
        動いている間は点群でも当たらないことを確かめ、当たりそうなら止める."""
        grids = [] if grid is None else [grid]
        sub = None if grid is not None else self.create_subscription(
            OccupancyGrid, self.init_costmap_topic, lambda m: grids.append(m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        try:
            # 消去後に作り直された costmap を使う (消去前の古いものは捨てる). 1 Hz で出るので 2 つ目まで待つ
            end = time.time() + self.init_costmap_wait
            while sub is not None and time.time() < end and len(grids) < 2:
                rclpy.spin_once(self, timeout_sec=0.1)
        finally:
            if sub is not None:
                self.destroy_subscription(sub)
        if not grids:
            self.get_logger().warn(f"{self.init_costmap_topic} が届かないため、動けない位置かどうかを確かめません")
            return
        g = grids[-1]
        fp = list(self.init_footprint)
        planner = CostmapEscapePlanner(
            footprint_min_x=fp[0], footprint_max_x=fp[1], footprint_half_width=fp[2],
            padding=self.init_footprint_padding, max_distance=self.init_escape_max_distance)
        planner.set_grid(g.data, g.info.width, g.info.height, g.info.resolution,
                         g.info.origin.position.x, g.info.origin.position.y)
        try:
            _, (x, y, yaw) = self._lookup_xyyaw(g.header.frame_id or 'map', self.init_base_frame)
        except TransformException as e:
            self.get_logger().warn(f"自己位置を得られないため、動けない位置かどうかを確かめません: {e}")
            return
        frame = g.header.frame_id or 'map'
        reason = planner.stuck_reason(x, y, yaw)
        if reason is None:
            self.get_logger().info("global_costmap 上で動ける位置です (抜け出しは不要)")
            self._publish_escape(planner, frame, (x, y, yaw), [], "OK: not stuck on global_costmap", False)
            return
        seq = planner.find_escape(x, y, yaw)
        if not seq:
            self._publish_escape(planner, frame, (x, y, yaw), [],
                                 f"STUCK ({reason}), no safe escape -> leave it to Nav2 recovery", True, 30.0)
            self.get_logger().warn(
                f"global_costmap 上で動けない位置です ({reason}, 位置 ({x:.2f}, {y:.2f}), 向き {math.degrees(yaw):.0f} deg) "
                "が、安全に抜け出す動きが見つかりません. そのまま走り出します (Nav2 のリカバリに任せます)")
            return
        rot = max([d[2] for d in seq if d[3] == 0.0], default=0.0, key=abs)
        dist = seq[-1][3]
        dx, dy, dyaw = seq[-1][0], seq[-1][1], seq[-1][2]
        ignored = (f", 重なっている lethal {planner.ignored_cells} セルは実在しないとみなしました"
                   if planner.ignored_cells else "")
        self.get_logger().info(
            f"global_costmap 上で動けない位置です ({reason}, 位置 ({x:.2f}, {y:.2f}), 向き {math.degrees(yaw):.0f} deg{ignored}). "
            f"抜け出します: 旋回 {math.degrees(rot):+.0f} deg → 前進 {dist:.2f} m "
            f"(到達点: 前 {dx:+.2f} m, 左 {dy:+.2f} m, 向き {math.degrees(dyaw):+.0f} deg)")
        plan_text = f"STUCK ({reason}) -> turn {math.degrees(rot):+.0f} deg, forward {dist:.2f} m"
        self._escape_viz = (planner, frame, (x, y, yaw), seq, plan_text)
        self._publish_escape(planner, frame, (x, y, yaw), seq, plan_text + " (running)", True)
        ok = self._run_escape(seq, frame, (x, y, yaw))
        self._escape_viz = None
        try:
            _, (x2, y2, yaw2) = self._lookup_xyyaw(frame, self.init_base_frame)
            after = planner.stuck_reason(x2, y2, yaw2)
        except TransformException:
            after = "unknown"
        if ok and after is None:
            self.get_logger().info("抜け出しました")
            done = plan_text + " -> DONE"
        else:
            self.get_logger().warn(f"抜け出しを途中でやめました ({after or '点群で障害物を検出'}). そのまま走り出します")
            done = plan_text + f" -> ABORTED ({after or 'obstacle in point cloud'})"
        self._publish_escape(planner, frame, (x, y, yaw), seq, done, True, 30.0)

    def _publish_escape(self, planner, frame, pose, seq, status, stuck, lifetime=10.0):
        stamp = self.get_clock().now().to_msg()
        arr = initial_motion_viz.escape_markers(planner, frame, stamp, pose, seq, status, stuck, lifetime)
        self.init_marker_pub.publish(arr)
        # vizanti 用 (購読者がいるときだけ)
        if self.init_marker_2d_pub.get_subscription_count() > 0:
            self.init_marker_2d_pub.publish(initial_motion_viz.to_vizanti(arr))
        if self.init_lethal_cells_pub.get_subscription_count() > 0:
            self.init_lethal_cells_pub.publish(initial_motion_viz.lethal_cells(planner, frame, stamp, pose))

    def _publish_init_viz(self, status, lifetime=0.5, label="INIT"):
        """初期化中 (と抜け出し中の点群の当たり判定) の表示を出す. vizanti 用は購読者がいるときだけ"""
        stamp = self.get_clock().now().to_msg()
        arr = initial_motion_viz.init_markers(self.init_planner, self.init_base_frame, stamp, status, lifetime, label)
        self.init_marker_pub.publish(arr)
        if self.init_marker_2d_pub.get_subscription_count() > 0:
            self.init_marker_2d_pub.publish(initial_motion_viz.to_vizanti(arr))
        if self.init_points_cells_pub.get_subscription_count() > 0:
            self.init_points_cells_pub.publish(
                initial_motion_viz.points_cells(self.init_planner, self.init_base_frame, stamp))

    def _run_escape(self, seq, frame, pose0):
        """計画した動き seq (出発時の base_link 基準の (dx, dy, dyaw, 進んだ距離) の列) をたどる.
        最初の旋回の部分 (進んだ距離 0) は向きを合わせ、前進の部分は経路上の lookahead 先の点を目指す (pure pursuit).
        点群で当たりそうなら止めて False を返す."""
        v_max = self.init_escape_speed
        w_max = self.init_max_angular * 0.75
        lookahead = 0.3
        deadline = time.time() + 40.0
        x0, y0, yaw0 = pose0
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        # 経路を global_costmap の frame に直す
        path = [(x0 + c0 * dx - s0 * dy, y0 + s0 * dx + c0 * dy, yaw0 + dth, dist) for dx, dy, dth, dist in seq]
        rot = [p for p in path if p[3] == 0.0]
        fwd = [p for p in path if p[3] > 0.0]
        # 旋回
        if rot:
            target = rot[-1][2]
            while time.time() < deadline:
                _, (_, _, yaw) = self._lookup_xyyaw(frame, self.init_base_frame)
                remain = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
                if abs(remain) < math.radians(3.0):
                    break
                w = math.copysign(min(w_max, max(0.15, 1.5 * abs(remain))), remain)
                if not self._escape_step(0.0, w):
                    return False
        # 前進 (経路をたどる)
        if fwd:
            gx, gy = fwd[-1][0], fwd[-1][1]
            k = 0
            while time.time() < deadline:
                _, (x, y, yaw) = self._lookup_xyyaw(frame, self.init_base_frame)
                if math.hypot(gx - x, gy - y) < 0.08:
                    break
                # いちばん近い点から先で、lookahead 以上離れた最初の点を目指す
                k = min(range(k, len(fwd)), key=lambda i: math.hypot(fwd[i][0] - x, fwd[i][1] - y))
                t = next((i for i in range(k, len(fwd)) if math.hypot(fwd[i][0] - x, fwd[i][1] - y) >= lookahead),
                         len(fwd) - 1)
                if k == len(fwd) - 1 and math.hypot(gx - x, gy - y) < 0.15:
                    break
                tx, ty = fwd[t][0] - x, fwd[t][1] - y
                lx = math.cos(yaw) * tx + math.sin(yaw) * ty
                ly = -math.sin(yaw) * tx + math.cos(yaw) * ty
                d2 = max(1e-6, lx * lx + ly * ly)
                remain = math.hypot(gx - x, gy - y)
                v = v_max if remain > 0.2 else max(0.05, v_max * 0.5)
                if lx < 0.0:  # 目指す点が後ろ (行き過ぎ・ずれ): その場で向きを直す
                    v = 0.0
                    w = math.copysign(w_max, ly)
                else:
                    w = max(-w_max, min(w_max, 2.0 * v * ly / d2))
                if not self._escape_step(v, w):
                    return False
        self.initialize_cmdvel_pub.publish(Twist())
        return time.time() < deadline

    def _escape_step(self, v, w):
        """点群で当たらないことを確かめてから 0.1 秒だけ (v, w) を出す"""
        pts = np.zeros((0, 2))
        if self.init_memory:
            try:
                pose = self._memory_pose()
                arr = np.array([(m[0], m[1]) for m in self.init_memory.values()])
                c, s = math.cos(pose[2]), math.sin(pose[2])
                rx, ry = arr[:, 0] - pose[0], arr[:, 1] - pose[1]
                pts = np.c_[c * rx + s * ry, -s * rx + c * ry]
            except TransformException:
                pass
        if self.init_planner.collides(pts, v, w):
            self.initialize_cmdvel_pub.publish(Twist())
            self.get_logger().warn("抜け出しの途中で、点群の障害物に当たりそうなため止まりました")
            return False
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.initialize_cmdvel_pub.publish(msg)
        if self._escape_viz is not None and time.time() - self._escape_viz_time > 1.0:
            # 抜け出しの途中も表示を出し直す (計画は出発時の位置で描く)
            self._escape_viz_time = time.time()
            planner, frame, pose0, seq, text = self._escape_viz
            self._publish_escape(planner, frame, pose0, seq, text + f" (running v={v:.2f} w={w:+.2f})", True)
            # 抜け出し中の当たり判定に使っている点群と、2 秒先までの車体も出す
            self.init_planner.debug = {'points': pts, 'headings': self.init_planner.headings, 'free': None,
                                       'margin': 0.0, 'chosen': None, 'cmd': (v, w), 'mode': 'forward'}
            self._publish_init_viz("point cloud check", lifetime=1.5, label="ESCAPING")
        end = time.time() + 0.1
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return True

    def odometry_switch_type_callback(self, msg):
        if not self.odom_type_received or msg.data != self.odometry_switch_type:
            self.odom_type_since = time.monotonic()
        self.odom_type_received = True
        self.odometry_switch_type = msg.data

    def nav2_active_check(self):
        """bt_navigator が active なら True. まだなら状態を非同期で問い合わせて False を返す (待たない)"""
        if self._nav2_active:
            return True
        now = time.monotonic()
        if self._nav2_wait_start is None:
            self._nav2_wait_start = now
            self.get_logger().info(f"Waiting for Nav2 ({self.nav2_ready_node}) to become active before sending goals...")
        fut = self._nav2_state_future
        if fut is not None:
            if not fut.done():
                return False
            self._nav2_state_future = None
            res = fut.result()
            state = res.current_state if res is not None else None
            if state is not None and state.id == State.PRIMARY_STATE_ACTIVE:
                self._nav2_active = True
                self.get_logger().info(
                    f"Nav2 ({self.nav2_ready_node}) is active (waited {now - self._nav2_wait_start:.1f} s).")
                self._nav2_wait_start = None
                return True
            self.get_logger().info(
                f"Nav2 ({self.nav2_ready_node}) is not active yet ({state.label if state is not None else 'no answer'}). Waiting...",
                throttle_duration_sec=2.0)
            self._nav2_next_check = now + 0.5
        if self.nav2_ready_timeout > 0.0 and now - self._nav2_wait_start > self.nav2_ready_timeout:
            self.get_logger().error(
                f"Nav2 ({self.nav2_ready_node}) did not become active within {self.nav2_ready_timeout:.0f} s. Shutting down.")
            self.error_flag.set()
            self.shutdown_flag.set()
            return False
        if now >= self._nav2_next_check:
            if self._nav2_state_client.service_is_ready():
                self._nav2_state_future = self._nav2_state_client.call_async(GetState.Request())
            else:
                self.get_logger().info(
                    f"Waiting for /{self.nav2_ready_node}/get_state service...", throttle_duration_sec=2.0)
                self._nav2_next_check = now + 0.5
        return False

    def send_goal(self, pose_stamped: PoseStamped):
        """Nav2 Action Server に移動目標を送信する"""
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_stamped

        self.get_logger().info("Waiting for Nav2 action server...")
        if not self._action_client.wait_for_server(timeout_sec=5.0):
             self.get_logger().error('Nav2 action server not available after waiting!')
             self.error_flag.set()
             self.shutdown_flag.set() # メインループを終了させる
             return

        self.get_logger().info(f'Sending goal for waypoint {self.current_waypoint_index}...')
        self._goal_pending = True
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self._goal_pending = False
        self.goal_handle = future.result()
        print(f"Goal accepted: {self.goal_handle.accepted}")
        if not self.goal_handle.accepted:
            # Nav2 がまだ起動中 (bt_navigator が active でない) などで拒否された. 状態を確かめ直してから送り直す
            if self._goal_reject_count < self.goal_reject_retries:
                self._goal_reject_count += 1
                self.get_logger().warn(
                    f'Goal was rejected by action server. Retrying in {self.goal_retry_interval:.1f} s '
                    f'({self._goal_reject_count}/{self.goal_reject_retries}) after checking that Nav2 is active.')
                self._nav2_active = False
                self._nav2_next_check = time.monotonic() + self.goal_retry_interval
                return
            self.get_logger().error('Goal was rejected by action server')
            self.error_flag.set()
            self.shutdown_flag.set() # メインループを終了させる
            return
        self._goal_reject_count = 0

        # 受理の応答を待っている間に /pause_waypoint を受けていた場合は、受理されたゴールをすぐにキャンセルする
        if self.paused:
            self.get_logger().info('Goal accepted while paused. Canceling it.')
            self.goal_handle.cancel_goal_async()
            return

        self.get_logger().info('Goal accepted. Starting custom arrival check...')
        self.is_navigating = True
        self.navigation_start_time = self.get_clock().now()
        # Nav2 がリカバリを使い切って ABORTED になったら復旧する (そのままだと止まったまま待ち続ける)
        handle, index = self.goal_handle, self.current_waypoint_index
        handle.get_result_async().add_done_callback(lambda f: self.goal_result_callback(f, handle, index))

    def skip_command_callback(self, msg):
        if self.is_navigating:
            self.get_logger().info("Skip command received. Skipping current waypoint.")
            self.skip_current_waypoint()

    def start_waypoint_callback(self, msg):
        # wait 中以外に届いた start は無視する (到着前に押された start で素通りしないように)
        if self.current_attr_type == "wait":
            self.get_logger().info("Start command received. Resuming navigation to the next waypoint.")
            self.reset_attribute_state()
        else:
            self.get_logger().info("Start command received but not waiting at a waypoint. Ignored.")

    def pause_waypoint_callback(self, msg):
        if self.paused:
            self.get_logger().info("Pause command received but already paused. Ignored.")
            return
        # wait 属性で待機中はもともとゴールを持っていないので、一時停止する必要がない
        if self.current_attr_type == "wait":
            self.get_logger().info("Pause command received but waiting at a waypoint (wait attribute). Ignored.")
            return
        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info("Pause command received but no waypoint to navigate. Ignored.")
            return

        self.get_logger().info(
            f"Pause command received. Canceling the goal for waypoint {self.current_waypoint_index}. "
            "Publish std_msgs/Empty to /resume_waypoint to resume.")
        self.paused = True
        # ゴールをキャンセルすると Nav2 (controller_server / behavior_server) が速度 0 を出して止まる.
        # cmdvel_stopper の stop/start/slow には触れないので、stop・slow などの属性の状態はそのまま残る
        if self.is_navigating and self.goal_handle:
            self.goal_handle.cancel_goal_async()
        # 受理の応答待ちのゴールは goal_response_callback でキャンセルする
        self.is_navigating = False
        self.arrival_check_count = 0
        # 再開したら同じウェイポイントを目指すので、current_waypoint_index と目標マーカーはそのまま残す
        self.paused_pub.publish(Int32(data=self.current_waypoint_index))

    def resume_waypoint_callback(self, msg):
        if not self.paused:
            self.get_logger().info("Resume command received but not paused. Ignored.")
            return
        self.get_logger().info(f"Resume command received. Resending the goal for waypoint {self.current_waypoint_index}.")
        self.paused = False
        self.paused_pub.publish(Int32(data=-1))
        # ゴールは main_loop が送り直す (受理されたときに navigation_start_time もリセットされる)

    def skip_current_waypoint(self):
        # マーカー削除
        self.delete_current_goal_marker()

        self.is_navigating = False
        self.arrival_check_count = 0
        self.current_waypoint_index += 1

        # 進行中のゴールをキャンセル
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()

        # 全てのウェイポイントが完了したかチェック
        if self.current_waypoint_index >= len(self.waypoints):
            self.check_loop_or_finish()

    def check_loop_or_finish(self):
        self.get_logger().info('All waypoints finished!')
        if self.is_looping:
            self.get_logger().info('Looping waypoints...')
            self.current_waypoint_index = 0
            self.wp0_ref_pos = None  # 次に WP 0 へ向かい始めた位置を取り直す
        else:
            self.get_logger().info('Run once mode. Shutting down node...')
            self.destroy_timer(self.main_loop_timer)
            self.shutdown_flag.set()

    def angle_diff(self, target, current):
        """-piからpiの範囲で角度の差を計算する"""
        diff = target - current
        while diff > math.pi:
            diff -= 2 * math.pi
        while diff <= -math.pi:
            diff += 2 * math.pi
        return abs(diff)

    def callback_behavior_timer(self):
        current_time = self.get_clock().now()
        time_diff = current_time - self.last_attr_time
        if self.current_attr_type == "stop":
            if time_diff.nanoseconds / 1e9 > self.current_attr_value:
                self.reset_attribute_state()
                self.get_logger().info("Stop duration completed. Resuming navigation.")

    def publish_current_goal_marker(self, index):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "current_goal"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = self.waypoints[index].pose
        marker.scale.x = 1.5  # 矢印の長さ
        marker.scale.y = 0.3  # 矢印の幅
        marker.scale.z = 0.3  # 矢印の高さ
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.lifetime = MARKER_LIFETIME
        self.current_goal_marker_pub.publish(MarkerArray(markers=[marker]))
        self.published_goal_index = index

    def delete_current_goal_marker(self):
        delete_marker = Marker()
        delete_marker.header.frame_id = "map"
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = "current_goal"
        delete_marker.id = 0
        delete_marker.action = Marker.DELETE
        self.current_goal_marker_pub.publish(MarkerArray(markers=[delete_marker]))
        self.published_goal_index = None

    # ウェイポイント個別に上書きできる検出範囲の項目 (属性のキーは zone_<項目>)
    ZONE_FIELDS = (
        'stop_distance', 'stop_distance_back', 'path_clearance_left', 'path_clearance_right',
        'min_blocking_cells', 'deadband_left_ratio', 'deadband_right_ratio', 'costmap_margin',
        'lookahead', 'lookbehind', 'avoid', 'avoid_wait',
    )

    def reload_zone_overrides(self):
        """ウェイポイントファイルが書き換えられていたら、個別の検出範囲 (zone_*) だけを読み直す.
        GUI の障害物検出設定で保存した個別設定を、走行中にも次の周期から反映するため.
        位置・属性の種類などは読み直さない (走行中に変わると到着判定がずれるため)."""
        try:
            mtime = os.path.getmtime(self.filename)
        except OSError:
            return
        if self.zone_file_mtime is None:
            self.zone_file_mtime = mtime
            return
        if mtime == self.zone_file_mtime:
            return
        try:
            with open(self.filename, 'r') as f:
                data = json.load(f)
        except (OSError, json.JSONDecodeError):
            return  # 書き込み途中などで読めないときは次の周期に読み直す
        self.zone_file_mtime = mtime
        if not isinstance(data, list) or len(data) != len(self.attributes):
            self.get_logger().warn(
                "ウェイポイントファイルの個数が変わったため、個別の検出範囲は読み直しません (再起動で反映)")
            return
        changed = 0
        for attr, item in zip(self.attributes, data):
            new_attr = item[2] if isinstance(item, list) and len(item) > 2 else {}
            if isinstance(new_attr, list):
                new_attr = new_attr[0] if new_attr else {}
            if not isinstance(new_attr, dict):
                new_attr = {}
            old = {k: v for k, v in attr.items() if k.startswith('zone_')}
            new = {k: v for k, v in new_attr.items() if k.startswith('zone_')}
            if old != new:
                for k in old:
                    attr.pop(k, None)
                attr.update(new)  # zone_attribute は同じ dict なので、走行中の区間にもそのまま効く
                changed += 1
        if changed:
            self.get_logger().info(
                f"個別の検出範囲を読み直しました ({changed} 個). 現在の区間: {self.zone_request()}")

    def zone_request(self):
        """obstacle_monitor に送る検出範囲の指令 ("<属性>;<項目>=<値>;...")"""
        attr = self.zone_attribute or {}
        parts = [str(attr.get('type', 'normal'))]
        for field in self.ZONE_FIELDS:
            v = attr.get('zone_' + field)
            if v is None or v == '':
                continue
            try:
                parts.append(f"{field}={float(v)}")
            except (TypeError, ValueError):
                self.get_logger().warn(f"zone_{field} の値を読めません: {v!r}", throttle_duration_sec=10.0)
        return ';'.join(parts)

    def main_loop(self):
        """メインループ (カスタムの到着判定ロジックを実行)"""
        self.callback_behavior_timer()
        now = time.monotonic()
        if now - self.zone_reload_check >= 1.0:
            self.zone_reload_check = now
            self.reload_zone_overrides()
        # wait で止まっている間も出し続ける (止まっている間の検出範囲もその区間の属性で決まる)
        self.zone_pub.publish(String(data=self.zone_request()))

        # 終わった costmap 消去の依頼を片付ける
        for cli, fut in list(self._clear_futures):
            if fut.done():
                self.destroy_client(cli)
                self._clear_futures.remove((cli, fut))
        # 初期動作から自律走行への引き継ぎ中 (ゴールを受け付けるまで初期動作を続ける)
        if self.handover:
            self.handover_step()

        # 見失い・スタックを調べる. 復旧は main の spin ループの合間で run_recovery が行う
        self.check_recovery_needed()
        if self.recovery_request is not None:
            return

        # /pause_waypoint で一時停止中はゴールを送らず、/resume_waypoint を待つ
        if self.paused:
            self.get_logger().info(
                f"Paused before waypoint {self.current_waypoint_index}. Publish std_msgs/Empty to /resume_waypoint to resume.",
                throttle_duration_sec=5.0)
            return

        # wait 属性で停止中は次のゴールを送らず、/start_waypoint を待つ
        if self.current_attr_type == "wait":
            self.get_logger().info(
                f"Waiting at waypoint {self.last_waypoint_index}. Publish std_msgs/Empty to /start_waypoint to resume.",
                throttle_duration_sec=5.0)
            return

        # --- 現在の目標ウェイポイントマーカーの更新 (目標が変わったときだけ publish) ---
        if (self.is_navigating and self.current_waypoint_index < len(self.waypoints)
                and self.published_goal_index != self.current_waypoint_index):
            self.publish_current_goal_marker(self.current_waypoint_index)

        # 1. ナビゲーション中でない場合は、次のゴールを送信
        if not self.is_navigating and self.current_waypoint_index < len(self.waypoints):
            # self.is_navigating は goal_response_callback でゴールが受理されたときに True に設定される.
            # 応答待ちの間は送り直さない. Nav2 (bt_navigator) が active になるまでは送らない
            if self._goal_pending or not self.nav2_active_check():
                return
            next_pose = self.waypoints[self.current_waypoint_index]
            self.send_goal(next_pose)

        # 2. ナビゲーション中の場合、到着判定ロジックを実行
        elif self.is_navigating:
            # タイムアウト判定 (0より大きい場合のみ有効)
            if self.waypoint_timeout > 0.0 and self.navigation_start_time:
                elapsed_time = (self.get_clock().now() - self.navigation_start_time).nanoseconds / 1e9
                if elapsed_time > self.waypoint_timeout:
                    self.get_logger().warn(f"Waypoint timeout ({self.waypoint_timeout}s) exceeded. Skipping waypoint {self.current_waypoint_index}.")
                    self.skip_current_waypoint()
                    return

            try:
                # TF (現在位置) を取得
                now = rclpy.time.Time()
                transform = self.tf_buffer.lookup_transform('map', 'base_link', now, timeout=rclpy.duration.Duration(seconds=0.1))
                
                # 現在の自己位置と目標位置を取得
                pos = transform.transform.translation
                rot = transform.transform.rotation
                current_euler = tf_transformations.euler_from_quaternion([rot.x, rot.y, rot.z, rot.w])
                
                goal_pose = self.waypoints[self.current_waypoint_index].pose
                goal_rot = goal_pose.orientation
                goal_euler = tf_transformations.euler_from_quaternion([goal_rot.x, goal_rot.y, goal_rot.z, goal_rot.w])

                # 現在のウェイポイントの属性から許容誤差を取得
                current_attribute = self.attributes[self.current_waypoint_index]
                xy_tolerance = current_attribute.get('xy_tolerance', self.get_parameter('xy_goal_tolerance').get_parameter_value().double_value)
                yaw_tolerance = current_attribute.get('yaw_tolerance', self.get_parameter('yaw_goal_tolerance').get_parameter_value().double_value)

                # デバッグ情報の表示
                attr_type = current_attribute.get('type', 'normal')
                attr_value = current_attribute.get('value', 0)
                # 距離と角度の差を計算
                dist_err = math.sqrt((pos.x - goal_pose.position.x)**2 + (pos.y - goal_pose.position.y)**2)
                yaw_err = self.angle_diff(goal_euler[2], current_euler[2])
                self.get_logger().info(
                    f"Target WP[{self.current_waypoint_index}]: xy_tol={xy_tolerance:.2f}, yaw_tol={yaw_tolerance:.2f}, attr='{attr_type}', val={attr_value}, yaw_err='{yaw_err}, dist_err='{dist_err}'"
                )

                # WP 0 には1つ前の WP がないので、WP 0 へ向かい始めたときの位置を代わりに使う
                if self.current_waypoint_index == 0:
                    if self.wp0_ref_pos is None:
                        self.wp0_ref_pos = (pos.x, pos.y)
                else:
                    self.wp0_ref_pos = None

                # --- ウェイポイントを通り過ぎたかどうかの判定（複数スキップ対応） ---
                # 通り過ぎた最後の WP を「到着した WP」として扱い、下の到着処理で属性を処理して次へ進む.
                # (ここで index を進めると到着処理でもう1つ進み、1つ通り過ぎただけで2つ進んでしまう)
                is_passed = False
                passed_index = None
                k = self.current_waypoint_index
                while k < len(self.waypoints) and self.is_waypoint_passed(k, pos.x, pos.y):
                    self.get_logger().info(f"Waypoint {k} has been passed.")
                    passed_index = k
                    # stop / wait の WP は通り過ぎても読み飛ばさず、必ずその属性を処理する
                    if k < len(self.attributes) and self.attributes[k].get('type', 'normal') in ('stop', 'wait'):
                        break
                    k += 1
                if passed_index is not None:
                    self.current_waypoint_index = passed_index
                    is_passed = True
                # -----------------------------------------

                # 到着判定: 距離と角度がそれぞれの許容誤差以内であること(AND条件)
                if dist_err <= xy_tolerance and yaw_err <= yaw_tolerance:
                    self.arrival_check_count += 1
                else:
                    self.arrival_check_count = 0
                
            except TransformException as ex:
                self.get_logger().error(f'Could not transform "base_link" to "map": {ex}. Shutting down node for retry.')
                self.error_flag.set()
                self.shutdown_flag.set() # メインループを終了させる
                
            # 3. 5回連続で閾値内にいれば到達と見なす
            if self.arrival_check_count > 1 or is_passed:
                self.get_logger().info(f"Reached waypoint {self.current_waypoint_index}.")
                
                # ウェイポイント到達後の属性処理 (last_waypoint_indexが更新された場合のみ)
                if self.current_waypoint_index != self.last_waypoint_index and self.current_waypoint_index < len(self.attributes):
                    attribute = self.attributes[self.current_waypoint_index] # 次のウェイポイントの属性
                    self.process_waypoint_attribute(attribute)
                    self.last_waypoint_index = self.current_waypoint_index
                    self.get_logger().info(f"Processing attribute for waypoint {self.current_waypoint_index}")
                
                # 次のウェイポイントへ
                # is_navigatingをFalseにする前に、マーカーを削除する
                self.delete_current_goal_marker()

                self.is_navigating = False
                self.arrival_check_count = 0
                self.current_waypoint_index += 1

                # 進行中のゴールをキャンセル
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()

                # 全てのウェイポイントが完了したかチェック
                if self.current_waypoint_index >= len(self.waypoints):
                    self.check_loop_or_finish()

    def is_waypoint_passed(self, index, x, y):
        """ロボット (x, y) がウェイポイント index を進行方向に通り過ぎたか.

        「1つ前の点 -> WP」のベクトルと「WP -> ロボット」のベクトルの内積が正なら通り過ぎたとみなす.
        WP 0 の「1つ前の点」は WP 0 へ向かい始めたときのロボット位置 (wp0_ref_pos).
        """
        goal = self.waypoints[index].pose.position
        if index > 0:
            prev = self.waypoints[index - 1].pose.position
            prev_x, prev_y = prev.x, prev.y
        elif self.wp0_ref_pos is not None:
            prev_x, prev_y = self.wp0_ref_pos
        else:
            return False

        # ベクトルA: prev -> wp
        vec_a_x = goal.x - prev_x
        vec_a_y = goal.y - prev_y
        # 1つ前の点と WP がほぼ同じ位置だと向きが決まらず、誤って通り過ぎ判定になるので判定しない
        # (WP 0 の上から走り始めた場合など. そのときは通常の到着判定に任せる)
        if math.hypot(vec_a_x, vec_a_y) < 0.1:
            return False
        # ベクトルB: wp -> robot
        vec_b_x = x - goal.x
        vec_b_y = y - goal.y
        return vec_a_x * vec_b_x + vec_a_y * vec_b_y > 0

    def process_waypoint_attribute(self, attribute):
        self.reset_attribute_state()  # 前回のwaypointのattributeを解除する
        # 次のウェイポイントに到達するまで、この属性 (と個別の上書き) で検出範囲を決める
        self.zone_attribute = attribute
        self.get_logger().info(f"Obstacle detection zone: {self.zone_request()}")

        attr_type = attribute.get("type", "normal")
        attr_value = attribute.get("value", 0)
        xy_tolerance = attribute.get("xy_tolerance", self.get_parameter("xy_goal_tolerance").value)
        yaw_tolerance = attribute.get("yaw_tolerance", self.get_parameter("yaw_goal_tolerance").value)

        self.get_logger().info(f"Processing attribute: type={attr_type}, value={attr_value}, xy_tolerance={xy_tolerance}, yaw_tolerance={yaw_tolerance}")

        if attr_type == "stop":
            self.get_logger().info(f"Stopping for {attr_value} seconds...")
            self.stop_command_pub.publish(Empty())
            self.last_attr_time = self.get_clock().now()
            self.current_attr_value = attr_value
            self.current_attr_type = "stop"

        elif attr_type == "wait":
            # 停止したまま待機し、/start_waypoint を受けたら次のウェイポイントへ進む (value は使わない)
            self.get_logger().info("Waiting for start command on /start_waypoint...")
            self.stop_command_pub.publish(Empty())
            self.last_attr_time = self.get_clock().now()
            self.current_attr_value = attr_value
            self.current_attr_type = "wait"
            self.waiting_pub.publish(Int32(data=self.current_waypoint_index))

        elif attr_type == "slow":
            self.get_logger().info(f"Setting max_speed_xy to {attr_value} m/s.")
            slow_speed = float(attr_value)
            msg = Float32()
            msg.data = slow_speed
            self.slow_command_pub.publish(msg)
            self.last_attr_time = self.get_clock().now()
            self.current_attr_value = attr_value
            self.curent_attr_type = "slow"

        elif attr_type == "pass_through":
            # 次のウェイポイントまで経路付近の障害物 (通路に張り出した枝葉など) を無視し、value m/s で徐行する.
            # 区間内では経路上の人も無視されるため、使う区間は最小限にすること.
            self.get_logger().info(f"pass_through: ignoring obstacles near the path at {attr_value} m/s until next waypoint.")
            # value が 0 以下だと cmdvel_stopper が 0 m/s に制限して動けなくなるため、その場合は速度制限しない
            if float(attr_value) > 0.0:
                msg = Float32()
                msg.data = float(attr_value)
                self.slow_command_pub.publish(msg)
            self.last_attr_time = self.get_clock().now()
            self.current_attr_value = attr_value
            self.current_attr_type = "pass_through"

        elif attr_type == "normal":
            # param = rclpy.parameter.Parameter('max_speed_xy', rclpy.Parameter.Type.DOUBLE, self.original_speed)
            self.get_logger().info(f"Setting max_speed_xy to original speed {self.original_speed} m/s.")
            self.get_logger().info(f"Resuming original speed ({self.original_speed} m/s).")
            self.start_command_pub.publish(Empty())
            self.current_attr_type = "normal"

def main(args=None):
    rclpy.init(args=args)

    parser = argparse.ArgumentParser(description='A waypoint manager for Nav2.')
    parser.add_argument('filename', type=str, help='The name of the waypoint JSON file.')
    parser.add_argument('--once', action='store_true', help='Execute waypoints only once, do not loop.')

    parsed_args, _ = parser.parse_known_args()

    if not parsed_args.filename:
        parser.print_help()
        rclpy.shutdown()
        return

    node = None
    try:
        node = Nav2WaypointManager(parsed_args.filename, not parsed_args.once)
        # rclpy.spin(node)
        while rclpy.ok() and not node.shutdown_flag.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            # 見失い・スタックからの復旧 (中で spin_once するため、コールバックの外で行う)
            if node.recovery_request is not None:
                node.run_recovery()
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt, shutting down.')
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        # エラーフラグが立っている場合は、異常終了コードを返す
        if node and node.error_flag.is_set():
            print("Exiting with error code 1 due to shutdown flag.")
            sys.exit(1)

if __name__ == '__main__':
    main()