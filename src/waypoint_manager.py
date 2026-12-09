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
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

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

        self.waypoints = []
        self.attributes = []
        self.filename = filename
        self.is_looping = is_looping
        self.last_waypoint_index = -1
        self.current_attr_type = "normal"
        self.current_attr_value = 0
        self.last_attr_time = self.get_clock().now()


        self.current_waypoint_index = 0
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

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odometry_switch_type_sub = self.create_subscription(String, '/rsf/rsf_odom_type', self.odometry_switch_type_callback, 10)
        self.initialize_cmdvel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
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
        self.wait_for_stable_odometry_switch_type()
        self.update_waypoint_visualization()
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
            while self.odometry_switch_type == "LIO raw":
                # タイムアウトチェック
                elapsed_time = (self.get_clock().now() - start_time).nanoseconds / 1e9
                if elapsed_time > timeout_sec:
                    self.get_logger().error(f"Timeout: Odometry switch type did not become stable within {timeout_sec} seconds. Shutting down.")
                    self.error_flag.set()
                    self.shutdown_flag.set()
                    return

                msg = Twist()
                
                ############################## 初期動作 選択 ##############################
                msg.linear.x = self.initialize_cmd_vel_linear_x # 初期動作1. 前進
                msg.angular.z = 0.0
                # msg.angular.z = msg.linear.x / self.initialize_radius # 初期動作1 + 初期動作2. ゆっくり旋回
                #########################################################################
                
                self.initialize_cmdvel_pub.publish(msg)
                remaining_time = timeout_sec - elapsed_time
                self.get_logger().info(f"gnss-lio-switch initializing... Timeout in {remaining_time:.1f} seconds.")
                # 1秒待機する代わりに、spin_onceでコールバックを処理しつつ待機
                end_time = time.time() + 1.0
                while time.time() < end_time:
                    rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().info("gnss-lio-switch is stable now.")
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
                    return
                rclpy.spin_once(self, timeout_sec=0.5)

            self.get_logger().error(f"Timeout waiting for TF from map to base_link after {timeout.nanoseconds / 1e9} seconds. Shutting down.")
            self.error_flag.set()
            self.shutdown_flag.set()

    def odometry_switch_type_callback(self, msg):
        self.odometry_switch_type = msg.data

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
        
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        print(f"Goal accepted: {self.goal_handle.accepted}")
        if not self.goal_handle.accepted:
            self.get_logger().error('Goal was rejected by action server')
            self.error_flag.set()
            self.shutdown_flag.set() # メインループを終了させる
            return

        # 受理の応答を待っている間に /pause_waypoint を受けていた場合は、受理されたゴールをすぐにキャンセルする
        if self.paused:
            self.get_logger().info('Goal accepted while paused. Canceling it.')
            self.goal_handle.cancel_goal_async()
            return

        self.get_logger().info('Goal accepted. Starting custom arrival check...')
        self.is_navigating = True
        self.navigation_start_time = self.get_clock().now()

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
            # self.is_navigating は goal_response_callback でゴールが受理されたときに True に設定される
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

                # --- ウェイポイントを通り過ぎたかどうかの判定（複数スキップ対応） ---
                is_passed = False
                passed_check_done = False
                while not passed_check_done and self.current_waypoint_index < len(self.waypoints):
                    # 最初のウェイポイント以外、かつ、目標地点に十分近づいている場合に判定
                    # 遠くで障害物回避した場合などに誤ってスキップするのを防ぐ
                    if self.current_waypoint_index > 0:
                        current_goal_pose = self.waypoints[self.current_waypoint_index].pose
                        prev_pose = self.waypoints[self.current_waypoint_index - 1].pose

                        # ベクトルA: prev_wp -> current_wp
                        vec_a_x = current_goal_pose.position.x - prev_pose.position.x
                        vec_a_y = current_goal_pose.position.y - prev_pose.position.y
                        # ベクトルB: current_wp -> robot_pos
                        vec_b_x = pos.x - current_goal_pose.position.x
                        vec_b_y = pos.y - current_goal_pose.position.y

                        dot_product = vec_a_x * vec_b_x + vec_a_y * vec_b_y
                        
                        if dot_product > 0:
                            self.get_logger().info(f"Waypoint {self.current_waypoint_index} has been passed. Checking next one.")
                            self.current_waypoint_index += 1 # 次のウェイポイントをチェック
                            is_passed = True
                        else:
                            passed_check_done = True # 通り過ぎていないのでチェック終了
                    else:
                        passed_check_done = True # 最初のウェイポイントなのでチェック終了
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