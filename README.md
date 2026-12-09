# waypoint_manager

## 概要
このパッケージは、Nav2を使用してウェイポイント追従を行うためのROS 2ノード `waypoint_manager` を提供します。
JSONファイルからウェイポイントを読み込み、Nav2の `navigate_to_pose` アクションを使用してロボットを順番に移動させます。
各ウェイポイントには属性（停止、減速など）や許容誤差を設定でき、柔軟なナビゲーションが可能です。

---

## 目次
- [waypoint\_manager](#waypoint_manager)
  - [概要](#概要)
  - [目次](#目次)
  - [インストール](#インストール)
  - [ウェイポイントファイル (JSON) の形式](#ウェイポイントファイル-json-の形式)
  - [ノード: waypoint\_manager](#ノード-waypoint_manager)
    - [クラス: Nav2WaypointManager](#クラス-nav2waypointmanager)
      - [パラメータ](#パラメータ)
      - [トピック (Publishers)](#トピック-publishers)
      - [トピック (Subscribers)](#トピック-subscribers)
      - [アクションクライアント](#アクションクライアント)
    - [主な機能](#主な機能)
  - [実行方法](#実行方法)
    - [実行例](#実行例)

---

## インストール

```bash
cd <YOUR-ROS2-WORKSPACE>/src
git clone https://github.com/hokuyo-rd/waypoint_manager.git
cd ../
colcon build --packages-select waypoint_manager
```


## ウェイポイントファイル (JSON) の形式
ウェイポイントはJSON形式で保存されます。各ウェイポイントは以下のリスト構造を持ちます。

```json
[
  [position_x, position_y, position_z],
  [orientation_x, orientation_y, orientation_z, orientation_w],
  {
    "type": "normal",      // 属性タイプ ("normal", "stop", "slow", "pass_through", "wait")
    "value": 0,            // 属性の値 (停止時間[s] や 制限速度[m/s]。"wait" では未使用)
    "xy_tolerance": 0.25,  // 到着判定の距離許容誤差 [m]
    "yaw_tolerance": 0.25  // 到着判定の角度許容誤差 [rad]
  }
]
```

## ノード: waypoint_manager

### クラス: Nav2WaypointManager

Nav2のアクションクライアントとして動作し、ウェイポイントの管理と実行を行います。

#### パラメータ

| パラメータ名 | 型 | デフォルト値 | 説明 |
| --- | --- | --- | --- |
| `use_gnss_switch` | bool | `False` | GNSS/LIOの切り替え安定待ち機能を使用するかどうか |
| `yaw_goal_tolerance` | double | `0.25` | デフォルトの角度許容誤差 [rad] |
| `xy_goal_tolerance` | double | `0.25` | デフォルトの距離許容誤差 [m] |
| `cmd_vel_topic` | string | `"/cmd_vel"` | 初期化動作時に使用する速度トピック名 |
| `initialize_cmd_vel_linear_x` | double | `0.3` | 初期化動作時の並進速度 (`avoid` では最高速度) [m/s] |
| `initialize_radius` | double | `3.0` | 初期化動作時の旋回半径 (`straight` で旋回を使うときのみ) |
| `initialize_mode` | string | `"avoid"` | 初期化動作。`avoid`: 点群を見て障害物を避けながら進む / `straight`: 従来どおり直進のみ |
| `initialize_cloud_topic` | string | `"/hokuyo3d/hokuyo_cloud2"` | `avoid` で使う 3D 点群 |
| `initialize_side_margin` | double | `0.4` | 障害物から左右に空ける幅 [m]。通れないときは半分、0.05 m と減らす |
| `initialize_stop_distance` | double | `0.6` | 前方の空きがこれ未満の向きには進まない [m] (車体前端から) |
| `initialize_slow_distance` | double | `2.0` | 前方の空きがこれ未満なら減速し、これ以上空いた向きへ早めに避ける [m] |
| `initialize_max_angular` | double | `0.4` | 初期化動作時の最大角速度 [rad/s] |
| `initialize_footprint` | double[] | `[-0.535, 0.195, 0.29]` | 車体の後端 x・前端 x・半幅 [m] (base_link 基準) |
| `initialize_odom_topic` | string | `"/rsf/lio_imu_rate_odom"` | 初期化中 (と見失っている間) の自己位置を取る LIO のオドメトリ。初期化中の map -> base_link の TF は位置が GNSS 由来・向きが LIO 由来で食い違うため、点の記憶と元の進路に戻る処理はこの座標系で行う。届かないときは下の座標系の TF を使う |
| `initialize_memory_frame` / `initialize_memory_time` | string / double | `"map"` / `10.0` | オドメトリが届かないときに使う座標系と、見えなくなった (真横・後ろの) 点を覚えておく時間 [s] |
| `initialize_ground_z`, `initialize_min_obstacle_height`, `initialize_max_obstacle_height`, `initialize_max_range` | double | `-0.068`, `0.10`, `1.5`, `6.0` | 点群から障害物とする点の範囲 (obstacle_monitor と同じ考え方) |
| `initialize_smooth_handover` | bool | `True` | 切替 (初期化の完了) から自律走行に移るまでの待ちを最小限にする。切替で止まり、消去は依頼だけして待たず、動けない位置かは初期化中から受け取っている global_costmap ですぐ確かめて (動けない位置のときだけ抜け出す)、すぐにゴールを送る。false なら消去の完了と costmap の更新を待ってから走り出す |
| `initialize_handover_drive` | bool | `False` | 引き継ぎの間 (Nav2 がゴールを受け付けるまで) も止まらずに初期動作の指令を出し続ける |
| `initialize_clear_costmaps` | bool | `True` | 初期化が終わったら obstacle_monitor の記憶と local / global costmap を消してから走り出す |
| `initialize_min_range` | double | `0.3` | センサからの水平距離がこれ未満の点は捨てる [m] (反射なしの点が (0,0,0) で入るため) |
| `initialize_escape_costmap` | bool | `True` | 初期化が終わったら global_costmap で動けない位置か確かめ、そうなら旋回・前進で抜け出す |
| `initialize_costmap_topic` | string | `"/global_costmap/costmap"` | 抜け出しの判定に使う costmap (OccupancyGrid) |
| `initialize_costmap_wait` | double | `5.0` | 消去後の costmap が届くのを待つ時間 [s] |
| `initialize_footprint_padding` | double | `0.1` | Nav2 の `footprint_padding` と同じ値にする [m] |
| `initialize_escape_speed` / `initialize_escape_max_distance` | double | `0.15` / `3.0` | 抜け出すときの速度 [m/s] と、最も遠くまで進む距離 [m] |
| `recovery_enable` | bool | `True` | 走行中に自己位置を見失ったとき・スタックしたときに復旧する |
| `lost_recovery_in_gnss_mode` | bool | `False` | gnss モード (`use_gnss_switch`) でも、自己位置を見失ったときの復旧をする。既定ではしない (gnss モードでもスタックしたときの復旧は行う) |
| `recovery_in_localization_mode` | bool | `False` | localization モードでも走行中の復旧 (見失ったとき・スタックしたとき) と、起動時の global_costmap からの抜け出しをする。既定ではどれもしない |
| `good_odom_types` | string[] | `["GNSS (switch)", "LIO (switch)"]` | gnss モード: `/rsf/rsf_odom_type` がこれら以外 (`LIO raw`、`LIO ( gnss is abnormal )` など) なら見失った、これらのどれかなら戻った (大文字小文字・空白の違いは無視) |
| `lost_hold_time` / `recovered_hold_time` | double | `2.0` / `2.0` | gnss モード: 上の状態がこの時間続いたら見失った / 戻ったとする [s] |
| `loc_converged_topic` | string | `"/localization/registration_converged"` | localization モード: 地図との照合が収束したか (simple_fastlio_localization が出す) |
| `loc_lost_count` / `loc_recovered_count` | int | `3` / `2` | localization モード: 照合がこの回数続けて失敗 / 収束したら見失った / 戻ったとする |
| `relocalize_motion` | string | `"auto"` | 見失っている間の動き。`avoid`: 点群を見て障害物を避けながら進む / `stop`: 止まって待つ / `auto`: gnss は avoid、localization は stop |
| `relocalize_timeout` | double | `60.0` | `avoid` で進むのはこの時間まで。過ぎたら止まって待ち続ける [s] |
| `stuck_time` / `stuck_distance` | double | `30.0` / `0.3` | この時間のあいだ、目指しているウェイポイントにこの距離以上近づかなければスタックとする [s] / [m] (Nav2 のリカバリで後退・旋回しても、近づいていなければ数える) |
| `stuck_max_retries` | int | `3` | 同じウェイポイントで抜け出しを試す回数。超えたら costmap の消去とゴールの送り直しだけ |
| `recovery_backoff` | double | `5.0` | 抜け出しを諦めたあと、ゴールを送り直すまで待つ時間 [s] |
| `original_speed` | double | `0.56` | `normal` 属性時に復帰する速度 [m/s] |

#### トピック (Publishers)

| トピック名 | 型 | 説明 |
| --- | --- | --- |
| `waypoints` | `geometry_msgs/PoseArray` | 読み込んだウェイポイントの可視化用。 |
| `waypoint_marker_array` | `visualization_msgs/MarkerArray` | ウェイポイントの詳細情報（矢印、属性テキスト）の可視化用。 |
| `current_goal_marker` | `visualization_msgs/Marker` | 現在目指しているウェイポイントの可視化用。 |
| `cmd_vel_topic` | `geometry_msgs/Twist` | `use_gnss_switch` 有効時の初期化動作指令。 |
| `/wizurg/stop_cmd_vel` | `std_msgs/Empty` | 停止指令（属性 `stop` / `wait` 時など）。 |
| `/wizurg/start_cmd_vel` | `std_msgs/Empty` | 再開指令（属性 `normal` 時など）。 |
| `/wizurg/slow_cmd_vel` | `std_msgs/Float32` | 減速指令（属性 `slow` 時）。 |
| `paused_waypoint` | `std_msgs/Int32` | `/pause_waypoint` で一時停止中に目指していたウェイポイント番号（-1 = 一時停止していない）。TRANSIENT_LOCAL。 |

#### トピック (Subscribers)

| トピック名 | 型 | 説明 |
| --- | --- | --- |
| `/rsf/rsf_odom_type` | `std_msgs/String` | オドメトリのスイッチタイプ監視用 (`use_gnss_switch` が True の場合)。 |
| `/skip_waypoint` | `std_msgs/Empty` | 走行中に受け取ると、現在のウェイポイントをスキップする。 |
| `/start_waypoint` | `std_msgs/Empty` | 属性 `wait` のウェイポイントで停止中に受け取ると、停止を解除して次のウェイポイントへ進む。停止中以外は無視する。 |
| `/pause_waypoint` | `std_msgs/Empty` | 走行中に受け取ると、Nav2 のゴールをキャンセルして一時停止し、`/resume_waypoint` を待つ。ゴールを持たないので、何分待っても NavigateToPose が ABORTED にならない。`wait` 属性で待機中・一時停止中は無視する。 |
| `/resume_waypoint` | `std_msgs/Empty` | 一時停止中に受け取ると、止まる前に目指していたウェイポイントへのゴールを送り直す。一時停止中以外は無視する。 |

#### アクションクライアント

- `navigate_to_pose` (`nav2_msgs/NavigateToPose`): Nav2への移動目標送信。

### 主な機能

1.  **ウェイポイントの読み込み**: 指定されたJSONファイルからウェイポイントと属性を読み込みます。
2.  **初期化動作 (`wait_for_stable_odometry_switch_type`)**: `use_gnss_switch` が有効な場合、オドメトリタイプが "LIO raw" 以外になるまで待機し、その間ゆっくり進みます (`src/initial_motion.py`)。
    - 初期化中は地図上の向きが当てにならないため、地図・costmap は使わず、3D 点群を base_link に直した点だけで進む向きを決めます。
    - 正面から左右 60° までの向きごとに、車体の幅 + 左右の余裕 (`initialize_side_margin`) の帯の空き距離を求め、前方 `initialize_slow_distance` 以上空いた向きのうち、元の進路 (初期動作を始めたときの位置と向きの直線) の先へ戻る向き (2 m 先で線に合流する向き。進路から最大 45°) に最も近い向きへ進みます。障害物を避けたあとは進路の線に戻り、元の向きで進みます (GNSS で向きを求めやすいよう、なるべく同じ線の上をまっすぐ進む)。行き止まりでその場で旋回したときだけ、旋回し終えて進み出した位置と向きを新しい進路にします。壁や障害物から左右に余裕を取るため、初期化後に車体が costmap の膨張域にかかって動けなくなるのを防ぎます。
    - 指令は 2 秒先まで車体の軌跡をなぞって当たらないことを確かめてから出します (曲がるときに後部が外へ振れる分も含む)。進めないときはその場で旋回できる場合だけ旋回し、それもできなければ止まって待ちます。
    - 初期化が終わると、`/obstacle_monitor/clear_memory` と Nav2 の `clear_entirely_*_costmap` で、初期化中に溜まった (切替で位置のずれた) 障害物の消去を依頼し (完了は待たない)、止まってすぐにゴールを送ります (`initialize_smooth_handover`。切替からゴールの受け付けまで 0.1 秒程度)。ウェイポイントの表示 (3 秒かかる) は初期化の前に済ませます。
    - そのあと (自己位置が正しくなったので) global_costmap で動けない位置か確かめます。footprint (+ padding) が lethal にかかっている (DWB が動けない) か、中心と周り 8 セルがすべて inscribed 以上 (NavFn がプランを作れない) なら、旋回・前進・前進しながら曲がる動きの中から、旋回量 + 距離が最も小さく、抜け出した先で padding + 0.1 m の余裕が取れる動きを選んで抜け出します。センサで見えない段差や地図に描いた壁もここで避けられます。
      - 候補は「その場で旋回 → 直進」「前進しながら曲がる」「少し曲がってから直進 (横へずれる)」。選んだ経路は点列としてたどります (pure pursuit)。
      - 途中で車体が lethal に近づく・重なりが広がる動き (壁を突き抜ける、曲がるときに後部を食い込ませる) は使いません。後ろは見えないため後退もしません。
      - 車体が lethal に 0.1 m 以上深く重なっているとき (地図に描いた太い帯の中に入った、自己位置がずれたなど) は、車体が実際に物の中に入ることはないので、重なっている lethal の塊は実在しないとみなし、ロボットから 2 m 以内の部分を無視して抜け出す経路を探します (抜け出した先は元の costmap で余裕を取る)。浅い重なりは costmap のセルの粗さによることがあるため、細い壁を突き抜けないよう厳しく判定します。
      - 動いている間は点群でも当たらないことを確かめ、当たりそうなら止めます。安全な動きが見つからないとき (壁に数 cm まで寄っているときなど) はそのまま走り出し、Nav2 のリカバリに任せます。
    - 様子は RViz の `/initial_motion/markers` (MarkerArray) で見られます (nav2_view.rviz の「Initial Motion (gnss switch)」)。中身は `src/initial_motion_viz.py`。
      - 初期化中 (base_link): 検出している障害物 (0.1 m ごとの柱。車体からの距離で 赤 = 0.6 m 未満 / 橙 = 1.5 m 未満 / 黄 = それより遠い)、通ろうとしている経路 (選んだ向きへ向きを合わせながら進む経路を、空き距離 (最大 4 m) まで車体の幅の帯で水色に塗り、中心線と 0.5 m ごとの車体 (白) を重ねる)、空いている範囲 (候補の向きの扇形。緑 = 十分空いている / 黄 = 進めるが近い / 赤 = 進めない)、選んだ向き (水色の矢印)、車体の幅 + 左右の余裕の帯 (水色の枠)、状態の文字。マーカーの時刻は 0 (最新の TF で描く) なので、RViz とシミュレーション時刻が違っても表示されます。
      - 抜け出し (map): 周りの lethal セル (赤)、いまの footprint + padding (動けなければ赤)、抜け出すときに車体が通る範囲 (青く塗る)、抜け出す経路 (青) と抜け出した先 (緑. 外側の線は padding + 余裕)、状態の文字 (STUCK / DONE / ABORTED)。30 秒残ります。
      - vizanti では次のウィジェットを追加します (vizanti は LINE_LIST / POINTS を描けないため、描ける形に直したものを別のトピックで出します。購読者がいるときだけ出ます)。
        - MarkerArray: `/initial_motion/markers_2d` (上と同じ内容を LINE_STRIP・ARROW・TEXT で)
        - GridCells: `/initial_motion/points_cells` (初期化中に判断に使った障害物の点. 橙など)
        - GridCells: `/initial_motion/lethal_cells` (抜け出しのときの lethal セル. 赤など)
3.  **走行中の復旧 (`check_recovery_needed` / `run_recovery`)**: 走行中に次のことが起きたら止まって復旧し、同じウェイポイントへゴールを送り直します。既定では gnss モードでスタックしたときだけ行います。自己位置を見失ったときの復旧は gnss モードでは `lost_recovery_in_gnss_mode`、localization モードでの復旧 (見失ったとき・スタックしたとき) は `recovery_in_localization_mode` で有効にできます。localization モードで復旧しない場合も、ゴールが ABORTED になったら同じウェイポイントへゴールを送り直します。
    - 自己位置を見失った: gnss モードは `/rsf/rsf_odom_type` が `GNSS (switch)` / `LIO (switch)` (good_odom_types) 以外のまま 2 秒 (`LIO raw` のほか、`LIO ( gnss is abnormal )` などの誤差が溜まっていく状態も含む)、localization モードは地図との照合 (`/localization/registration_converged`) が 3 回続けて失敗。戻るまで待ち (gnss は既定で点群を見て障害物を避けながら進み、localization は止まる)、戻ったら記憶と costmap を消して抜け出してから走り出します。見失っている間は RViz に `[RELOCALIZE]` と表示します。
    - スタックした: Nav2 のゴールが ABORTED になった (リカバリを使い切った)、または `stuck_time` 秒のあいだ目指しているウェイポイントに `stuck_distance` 以上近づかなかった (Nav2 が経路を作れずにリカバリの後退・旋回を繰り返している場合も含む)。obstacle_monitor が人などで止めている間 (`WAIT_BLOCKED`)・stop / wait 属性・一時停止中は数えません。記憶と costmap を消し、global_costmap で動けない位置なら抜け出します (同じウェイポイントで `stuck_max_retries` 回まで)。
    - localization モードでは、起動時の global_costmap で動けない位置かの確認と抜け出し (RViz の `STUCK` / `not stuck` 表示) も既定でしません (`recovery_in_localization_mode` が true のときだけ行います)。
4.  **ナビゲーション実行 (`main_loop`)**:
    - 順番にNav2へゴールを送信します。
    - 独自の到着判定ロジックを持ち、Nav2の判定とは別に、設定された `xy_tolerance` と `yaw_tolerance` に基づいて到着を確認します。
    - ウェイポイント通過判定（スキップ機能）を実装しており、経路上でウェイポイントを通り過ぎた場合、次のウェイポイントへ自動的に切り替えます。
5.  **属性処理 (`process_waypoint_attribute`)**:
    - `stop`: 指定時間停止します。
    - `wait`: 到着後に停止したまま待機し、`/start_waypoint` (`std_msgs/Empty`) を受け取ると次のウェイポイントへ進みます。待機中は次のゴールを Nav2 に送りません。
      ```bash
      ros2 topic pub --once /start_waypoint std_msgs/msg/Empty "{}"
      ```
    - `slow`: 指定速度に減速します（`/wizurg/slow_cmd_vel` をPublish）。
    - `normal`: 通常速度に戻ります。
6.  **一時停止 (`/pause_waypoint` / `/resume_waypoint`)**: ウェイポイントの途中で止めたいときに使います。`/wizurg/stop_cmd_vel` は速度を 0 にするだけで Nav2 のゴールが残るため、長く止めると progress checker とリカバリの上限によって NavigateToPose が ABORTED になります。`/pause_waypoint` はゴールをキャンセルして待機し、`/resume_waypoint` で同じウェイポイントへのゴールを送り直します。cmdvel_stopper（stop / start / slow）には触れないので、`stop`・`slow` などの属性の状態はそのまま残ります。
      ```bash
      ros2 topic pub --once /pause_waypoint std_msgs/msg/Empty "{}"   # 一時停止
      ros2 topic pub --once /resume_waypoint std_msgs/msg/Empty "{}"  # 再開
      ```

## 実行方法

```bash
ros2 run waypoint_manager waypoint_manager <filename.json> [--once]
```

- `<filename.json>`: ウェイポイントファイルのパス。
- `--once`: オプション。指定するとループ実行せず、最後のウェイポイントで終了します。指定しない場合はループします。

### 実行例

```bash
# ループ実行
ros2 run waypoint_manager waypoint_manager /home/user/waypoints/path.json

# 1回のみ実行
ros2 run waypoint_manager waypoint_manager /home/user/waypoints/path.json --once
```