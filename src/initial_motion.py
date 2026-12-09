"""gnss-lio-switch の初期化中 (地図上の向きがまだ定まらない間) に、センサだけを見て障害物を避けながら進む.

初期化中は map 座標の自己位置 (特に向き) が当てにならないため、地図や costmap は使わず、
3D 点群を robot_base_frame (base_link) に直した点だけで決める. base_link とセンサの間は固定なので
初期化中でも正しい.

考え方:
  - 進む向きの候補 (正面から左右 max_heading まで) ごとに、車体の幅に左右の余裕 side_margin を足した帯を
    その向きにまっすぐ延ばし、最初に点に当たるまでの距離 (空き距離) を求める.
  - 空き距離が長く、正面に近い (GNSS で向きを求めやすいよう、なるべくまっすぐ進む) 向きを選ぶ.
    前回選んだ向きに近いものを少し優先し、左右にふらつかないようにする.
  - 帯に side_margin を足しているので、壁や障害物から side_margin 以上離れて進む.
    初期化が終わったとき車体が costmap の障害物 (膨張域) にかかって動けなくなるのを防ぐ.
  - 狭い通路で進める向きがないときは、side_margin を半分、0.05 m と減らして探し直す.
  - 決めた (並進, 角速度) で horizon 秒先まで車体の軌跡をなぞり、点に当たるなら曲がり・速度を弱めた候補に替える
    (曲がるときは車体の後部が外へ振れるため、真横の点にも当たりうる). どれも当たるなら進まない.
  - 進めないときは、その場で旋回して当たらない場合だけ空いている側へ旋回する. 旋回もできなければ
    止まって待つ (人がどくのを待つ).
  - YVT は真横より後ろが見えないため、呼び出し側で点を odom 座標で数秒覚えておき、真横・後ろの点も渡すこと.
"""
import math

import numpy as np


class InitialMotionPlanner:
    def __init__(self, *, max_speed=0.3, max_angular=0.4, footprint_min_x=-0.535, footprint_max_x=0.195,
                 footprint_half_width=0.29, side_margin=0.4, stop_distance=0.6, slow_distance=2.0,
                 lookahead=4.0, max_heading_deg=60.0, heading_step_deg=5.0, straight_weight=1.0,
                 keep_weight=0.5, heading_gain=1.2, collision_margin=0.05, horizon=2.0, sim_dt=0.1):
        self.max_speed = max_speed
        self.max_angular = max_angular
        self.min_x = footprint_min_x
        self.max_x = footprint_max_x
        self.half_width = footprint_half_width
        self.side_margin = side_margin
        self.stop_distance = stop_distance
        self.slow_distance = max(slow_distance, stop_distance + 1e-3)
        self.lookahead = lookahead
        n = int(round(max_heading_deg / heading_step_deg))
        self.headings = np.radians(np.arange(-n, n + 1) * heading_step_deg)
        self.straight_weight = straight_weight  # 正面からずれる 1 rad あたりの減点 [m]
        self.keep_weight = keep_weight          # 前回の向きから変わる 1 rad あたりの減点 [m]
        self.heading_gain = heading_gain
        self.collision_margin = collision_margin  # 当たり判定で車体に足す幅 [m]
        self.horizon = horizon                    # 当たり判定でこの時間先まで軌跡をなぞる [s]
        self.sim_dt = sim_dt
        self.last_heading = 0.0
        self.last_turn_dir = 0.0
        # 元の進路 (初期動作を始めたときの位置 ref_x, ref_y と向き ref_yaw の直線. 記憶の座標系).
        # 障害物を避けたあとは、この線の先へ戻る. その場で旋回したとき (行き止まりなど) は、旋回し終えて
        # 進み出した位置と向きを新しい進路にする
        self.ref_yaw = None
        self.ref_x = 0.0
        self.ref_y = 0.0
        self.return_lookahead = 2.0           # 進路に戻るとき、この距離 [m] 先で線に合流する向きを目指す
        self.return_max_angle = math.radians(45.0)  # 進路に戻るときに進路から傾ける最大の角度

    def reset_reference(self):
        """元の進路を捨てる (次に進むときの位置と向きを新しい進路にする). 自己位置が飛んだときなどに呼ぶ"""
        self.ref_yaw = None

    def free_distances(self, pts, margin=None):
        """各候補の向きの空き距離 [m] (車体の前端から). pts は base_link の (N, 2) [x, y]."""
        width = self.half_width + (self.side_margin if margin is None else margin)
        out = np.full(len(self.headings), self.lookahead)
        if len(pts) == 0:
            return out
        x, y = pts[:, 0], pts[:, 1]
        for i, th in enumerate(self.headings):
            c, s = math.cos(th), math.sin(th)
            fx = c * x + s * y        # その向きでの前方距離
            fy = -s * x + c * y       # その向きでの横ずれ
            # 車体の前端より後ろ (真横) の点は、まっすぐ進む限り当たらないので数えない
            hit = (np.abs(fy) <= width) & (fx > self.max_x)
            if np.any(hit):
                out[i] = min(self.lookahead, max(0.0, float(np.min(fx[hit])) - self.max_x))
        return out

    def predict(self, v, w, horizon=None, step=0.5):
        """(v, w) で進んだときの姿勢 (x, y, yaw) を step 秒ごとに返す (base_link 基準. 可視化用)"""
        out = []
        x = y = th = 0.0
        t = 0.0
        horizon = self.horizon if horizon is None else horizon
        while t <= horizon + 1e-9:
            if abs(t / step - round(t / step)) < 1e-6:
                out.append((x, y, th))
            x += v * math.cos(th) * self.sim_dt
            y += v * math.sin(th) * self.sim_dt
            th += w * self.sim_dt
            t += self.sim_dt
        return out

    def collides(self, pts, v, w):
        """(v, w) で horizon 秒進んだときに、車体 (+ collision_margin) が点に当たるか.
        曲がるときに後部が外へ振れる分も含めて確かめる."""
        if len(pts) == 0:
            return False
        m = self.collision_margin
        x, y, th = 0.0, 0.0, 0.0
        steps = max(1, int(round(self.horizon / self.sim_dt)))
        for _ in range(steps + 1):
            c, s = math.cos(th), math.sin(th)
            rx = pts[:, 0] - x
            ry = pts[:, 1] - y
            lx = c * rx + s * ry
            ly = -s * rx + c * ry
            if np.any((lx >= self.min_x - m) & (lx <= self.max_x + m) & (np.abs(ly) <= self.half_width + m)):
                return True
            x += v * math.cos(th) * self.sim_dt
            y += v * math.sin(th) * self.sim_dt
            th += w * self.sim_dt
        return False

    def safe_command(self, pts, v, w):
        """(v, w) に近く、当たらない指令を選ぶ. 無ければ None."""
        cands = [(v, w), (v, 0.5 * w), (0.5 * v, w), (0.5 * v, 0.5 * w), (v, 0.0), (0.5 * v, 0.0),
                 (0.25 * v, w), (0.25 * v, 0.0)]
        for cv, cw in cands:
            if not self.collides(pts, cv, cw):
                return cv, cw
        return None

    def compute(self, pts, yaw=None, x=None, y=None):
        """(並進速度, 角速度, 状態の説明) を返す. pts は base_link の (N, 2) [x, y].
        yaw, x, y はいまの向きと位置 (記憶の座標系). 与えると、元の進路 (初期動作を始めたときの位置と向きの直線)
        の先へ戻る向きに近い向きを選ぶ (障害物を避けたあとは進路の線に戻って、元の向きで進む).
        与えなければ、いまの正面に近い向きを選ぶ"""
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        if yaw is not None and self.ref_yaw is None:
            self.ref_yaw = yaw
            self.ref_x, self.ref_y = (x, y) if x is not None else (0.0, 0.0)
        # 目指す向き: 進路の線からの横ずれ e (進路の左が正) に応じて、return_lookahead 先で線に合流する向き
        ref = 0.0
        e = 0.0
        if yaw is not None:
            target = self.ref_yaw
            if x is not None and y is not None:
                e = (-math.sin(self.ref_yaw) * (x - self.ref_x) + math.cos(self.ref_yaw) * (y - self.ref_y))
                target -= max(-self.return_max_angle, min(self.return_max_angle,
                                                          math.atan2(e, self.return_lookahead)))
            ref = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
            ref = max(float(self.headings[0]), min(float(self.headings[-1]), ref))
        # 自車体の点 (車体の中) は除く
        if len(pts):
            inside = ((pts[:, 0] >= self.min_x) & (pts[:, 0] <= self.max_x) &
                      (np.abs(pts[:, 1]) <= self.half_width))
            pts = pts[~inside]
        # 可視化用に判断の中身を残す (debug)
        self.debug = {'points': pts, 'headings': self.headings, 'free': None, 'margin': self.side_margin,
                      'chosen': None, 'cmd': (0.0, 0.0), 'mode': 'blocked'}
        # 当たり判定は近くの点だけで足りる
        near = pts[np.hypot(pts[:, 0], pts[:, 1]) <= self.max_speed * self.horizon + 1.5] if len(pts) else pts
        # 左右の余裕を side_margin → 半分 → 0.05 m と減らしながら、進める向きを探す (狭い通路でも進めるように)
        for margin in (self.side_margin, 0.5 * self.side_margin, min(0.05, self.side_margin)):
            free = self.free_distances(pts, margin)
            valid = free >= self.stop_distance
            if np.any(valid):
                break
        self.debug['free'] = free
        self.debug['margin'] = margin
        if np.any(valid):
            # 基準の向き (元の進行方向) からずれるほど減点する
            turn_cost = (self.straight_weight * np.abs(self.headings - ref)
                         + self.keep_weight * np.abs(self.headings - self.last_heading))
            clear = free >= self.slow_distance
            if np.any(clear):
                # 前方 slow_distance 以上空いている向きのうち、いちばん曲がらない向き
                # (障害物の手前 slow_distance で早めに避け始める. 空いていればまっすぐ進む)
                score = -turn_cost
                score[~clear] = -np.inf
            else:
                # 十分空いた向きがない: いちばん空いている向き (曲がる量は少しだけ減点)
                score = free - 0.3 * turn_cost
                score[~valid] = -np.inf
            i = int(np.argmax(score))
            th = float(self.headings[i])
            # 空き距離に応じて減速し、向きを大きく変えるときも減速する
            ratio = (free[i] - self.stop_distance) / (self.slow_distance - self.stop_distance)
            v = self.max_speed * min(1.0, max(0.25, ratio)) * max(0.3, math.cos(th))
            w = max(-self.max_angular, min(self.max_angular, self.heading_gain * th))
            cmd = self.safe_command(near, v, w)
            if cmd is not None:
                self.last_heading = th
                self.last_turn_dir = 0.0
                self.debug.update(chosen=i, cmd=cmd, mode='forward')
                return cmd[0], cmd[1], (f"forward heading={math.degrees(th):+.0f}deg free={free[i]:.2f}m "
                                        f"margin={margin:.2f}m ref={math.degrees(ref):+.0f}deg offset={e:+.2f}m")
        # 進める向きがない: その場で旋回して当たらないなら空いている側へ (一度決めた向きは保つ)
        if self.last_turn_dir == 0.0:
            n = len(self.headings) // 2
            left, right = float(np.max(free[n + 1:])), float(np.max(free[:n]))
            self.last_turn_dir = 1.0 if left >= right else -1.0
        self.last_heading = 0.0
        for d in (self.last_turn_dir, -self.last_turn_dir):
            w = d * self.max_angular * 0.75
            if not self.collides(near, 0.0, w):
                self.last_turn_dir = d
                self.debug.update(cmd=(0.0, w), mode='turn')
                self.ref_yaw = None  # 行き止まりで向きを変えたので、旋回し終えて進み出した向きを新しい基準にする
                return 0.0, w, "turn in place (blocked ahead)"
        return 0.0, 0.0, "blocked: waiting for space"


class CostmapEscapePlanner:
    """初期化が終わった (地図上の自己位置が正しくなった) ときに、global_costmap 上で車体が障害物にかかって
    動けない位置にいないかを確かめ、そうなら抜け出す動き (その場で旋回 → 前進、または前進しながら曲がる) を探す.

    「動けない位置」の判定 (Nav2 の挙動に合わせる):
      - footprint (+ padding) のどこかが lethal (OccupancyGrid で 100): コントローラ (DWB) が動けない
      - ロボット中心のセルと周り 8 セルがすべて inscribed 以上 (99 以上): NavFn は開始セルだけを空きにして
        プランを作るため、周りがすべて障害物だと抜け出すプランを作れない
    センサで見えない段差・地図に描いた壁なども costmap には入っているため、ここで避けられる.
    後ろは見えない (YVT は水平 ±105°) ため後退はしない.

    途中の安全確認: lethal からの距離 (距離場. セルを upsample 分割した細かさ) で、padding を含まず
    body_shrink だけ小さく見た車体と lethal の符号付き距離 (重なっていれば深さを負で) を測り、
    出発時より tolerance 以上近づく動き (十分離れているときは tolerance より近づく動き) と、lethal に重なる面積が
    area_tolerance 以上広がる動きは使わない. 壁沿いに滑るのは良いが、壁を突き抜けたり、曲がるときに後部を
    壁に食い込ませたりしない. 出発時に重なっている (自己位置や地図のずれ, セルの粗さ) ときも同じ考え方で扱う.
    見える障害物は、実行時に点群でも当たらないことを確かめる.
    """

    INSCRIBED = 99
    LETHAL = 100

    def __init__(self, *, footprint_min_x=-0.535, footprint_max_x=0.195, footprint_half_width=0.29,
                 padding=0.1, max_distance=3.0, heading_step_deg=15.0, turn_weight=0.3, tolerance=0.02,
                 body_shrink=0.05, window=10.0, fine_resolution=0.0125, area_tolerance=0.01, goal_margin=0.1,
                 deep_overlap=0.1, ignore_radius=2.0):
        self.min_x = footprint_min_x
        self.max_x = footprint_max_x
        self.half_width = footprint_half_width
        self.padding = padding
        self.max_distance = max_distance
        n = int(round(180.0 / heading_step_deg))
        self.turns = np.radians(np.arange(-n + 1, n + 1) * heading_step_deg)  # -165〜180 deg (0 = 直進)
        self.turn_weight = turn_weight  # 旋回 1 rad を前進何 m と同じとみなすか
        self.tolerance = tolerance
        self.window = window            # 距離場を作る範囲 (ロボットの周り) [m]
        self.body_shrink = body_shrink  # 途中の確認では車体をこれだけ小さく見る (costmap のセルの粗さの分) [m]
        self.fine_resolution = fine_resolution  # 距離場はセルをこの細かさに分割して作る [m]
        # 出発時に車体が lethal にこれ以上深く重なっていたら、その lethal の塊は実在しない (地図に描いた太い帯・
        # 自己位置のずれ) とみなし、ロボットから ignore_radius 以内の部分を無いものとして抜け出す経路を探す.
        # 浅い重なりは costmap のセルの粗さによることがあるため、細い壁を突き抜けないよう厳しく判定する [m]
        self.deep_overlap = deep_overlap
        self.ignore_radius = ignore_radius
        self.area_tolerance = area_tolerance  # 途中で lethal に重なる面積が出発時より増えてよい量 [m^2]
        # 抜け出した先では、padding にさらにこの幅を足しても lethal にかからないこと
        # (ぎりぎりの位置で止まると、少しのずれでまた動けなくなるため) [m]
        self.goal_margin = goal_margin
        self.grid = None

    def set_grid(self, data, width, height, resolution, origin_x, origin_y):
        self.grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.res = resolution
        self.upsample = max(1, int(round(resolution / self.fine_resolution)))
        self.ox = origin_x
        self.oy = origin_y
        step = resolution * 0.5
        p = self.padding
        # footprint (+ padding) と車体 (padding なし) の中の点 (base_link 基準)
        self.fp = self._fill(self.min_x - p, self.max_x + p, self.half_width + p, step)
        q = p + self.goal_margin
        self.fp_goal = self._fill(self.min_x - q, self.max_x + q, self.half_width + q, step)
        b = self.body_shrink
        # 車体の点は 0.025 m 間隔 (距離場はさらに細かくして、点の位置の量子化を tolerance より小さくする)
        self.body = self._fill(self.min_x + b, self.max_x - b, self.half_width - b, max(resolution / self.upsample, 0.025))
        self.dist = None

    @staticmethod
    def _fill(x0, x1, hw, step):
        xs = np.linspace(x0, x1, max(2, int(math.ceil((x1 - x0) / step)) + 1))
        ys = np.linspace(-hw, hw, max(2, int(math.ceil(2 * hw / step)) + 1))
        gx, gy = np.meshgrid(xs, ys)
        return np.c_[gx.ravel(), gy.ravel()]

    def _index(self, pts):
        ix = np.floor((pts[:, 0] - self.ox) / self.res).astype(int)
        iy = np.floor((pts[:, 1] - self.oy) / self.res).astype(int)
        h, w = self.grid.shape
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        return ix, iy, ok

    def _costs(self, pts):
        ix, iy, ok = self._index(pts)
        out = np.full(len(pts), -1, dtype=np.int16)  # 地図の外は不明扱い
        out[ok] = self.grid[iy[ok], ix[ok]]
        return out

    def _place(self, local, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.c_[x + c * local[:, 0] - s * local[:, 1], y + s * local[:, 0] + c * local[:, 1]]

    def _build_distance(self, x, y, ignore_yaw=None):
        """ロボットの周り window の範囲で、lethal からの距離 [m] (外側) と lethal の中の深さ [m] を、
        セルを upsample 分割した細かさで求める (セルの境界までの距離を測るため).
        ignore_yaw を与えると、その姿勢の車体が重なっている lethal の塊 (つながったセル) のうち、ロボットから
        ignore_radius 以内の部分を無いものとして扱う (実在しない障害物. 地図に描いた太い帯・自己位置のずれ)"""
        from scipy.ndimage import distance_transform_edt, label
        h, w = self.grid.shape
        r = int(math.ceil(0.5 * self.window / self.res))
        cx = int(math.floor((x - self.ox) / self.res))
        cy = int(math.floor((y - self.oy) / self.res))
        self.dx0, self.dy0 = max(0, cx - r), max(0, cy - r)
        sub = self.grid[self.dy0:min(h, cy + r + 1), self.dx0:min(w, cx + r + 1)]
        coarse = sub >= self.LETHAL
        self.ignored_cells = 0
        if ignore_yaw is not None and np.any(coarse):
            labels, _ = label(coarse, structure=np.ones((3, 3), dtype=int))
            pts = self._place(self.body, x, y, ignore_yaw)
            bx = np.floor((pts[:, 0] - self.ox) / self.res).astype(int) - self.dx0
            by = np.floor((pts[:, 1] - self.oy) / self.res).astype(int) - self.dy0
            ok = (bx >= 0) & (bx < coarse.shape[1]) & (by >= 0) & (by < coarse.shape[0])
            ids = set(labels[by[ok], bx[ok]].tolist()) - {0}
            if ids:
                yy, xx = np.mgrid[0:coarse.shape[0], 0:coarse.shape[1]]
                near = np.hypot((xx + self.dx0 + 0.5) * self.res + self.ox - x,
                                (yy + self.dy0 + 0.5) * self.res + self.oy - y) <= self.ignore_radius
                drop = np.isin(labels, list(ids)) & near
                self.ignored_cells = int(np.count_nonzero(drop))
                coarse = coarse & ~drop
        lethal = np.kron(coarse, np.ones((self.upsample, self.upsample), dtype=bool))
        f = self.res / self.upsample
        self.fine_res = f
        self.dist = distance_transform_edt(~lethal) * f if np.any(lethal) else np.full(lethal.shape, 1e9)
        self.depth = distance_transform_edt(lethal) * f if np.any(~lethal) else np.full(lethal.shape, 1e9)

    def _clearance(self, x, y, yaw):
        """(小さく見た) 車体と lethal の符号付き距離 [m] と、lethal に重なった面積 [m^2]"""
        pts = self._place(self.body, x, y, yaw)
        ix = np.floor((pts[:, 0] - self.ox) / self.fine_res).astype(int) - self.dx0 * self.upsample
        iy = np.floor((pts[:, 1] - self.oy) / self.fine_res).astype(int) - self.dy0 * self.upsample
        h, w = self.dist.shape
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        depth_all = np.zeros(len(pts))
        if not np.any(inside):
            return 1e9, 0.0, depth_all
        ix, iy = ix[inside], iy[inside]
        depth = self.depth[iy, ix]
        depth_all[inside] = depth
        # 符号付き距離 (離れていれば正、lethal に入っていれば深さを負で)、lethal に重なった面積 [m^2]、
        # 車体の点ごとの lethal の中の深さ [m] (外なら 0)
        signed = -float(np.max(depth)) if np.any(depth > 0.0) else float(np.min(self.dist[iy, ix]))
        area = float(np.count_nonzero(depth > 0.0)) * self.fine_res * self.fine_res
        return signed, area, depth_all

    def stuck_reason(self, x, y, yaw, goal=False):
        """動けない位置なら理由の文字列、動けるなら None. goal=True は抜け出した先の判定 (goal_margin を足す)"""
        n = int(np.sum(self._costs(self._place(self.fp_goal if goal else self.fp, x, y, yaw)) >= self.LETHAL))
        if n:
            return f"footprint on {n} lethal points"
        around = np.array([[x + i * self.res, y + j * self.res] for i in (-1, 0, 1) for j in (-1, 0, 1)])
        if np.all(self._costs(around) >= self.INSCRIBED):
            return "surrounded by inscribed cells"
        return None

    def _candidates(self):
        """動きの候補: base_link 基準の姿勢の差分 (dx, dy, dyaw, 進んだ距離) の列 (細かく刻んだ経路)"""
        out = []
        d = self.max_distance
        n = max(1, int(math.ceil(d / 0.05)))
        # その場で旋回してから直進 (旋回 0 は直進だけ)
        for turn in self.turns:
            steps = max(1, int(math.ceil(abs(turn) / math.radians(5.0))))
            seq = [(0.0, 0.0, turn * k / steps, 0.0) for k in range(1, steps + 1)] if turn != 0.0 else []
            seq += [(d * k / n * math.cos(turn), d * k / n * math.sin(turn), turn, d * k / n) for k in range(1, n + 1)]
            out.append(seq)
        # 前進しながら曲がる (円弧). 曲率 [1/m]
        for kappa in (-2.0, -1.5, -1.0, -0.6, -0.3, -0.2, -0.1, -0.05, 0.05, 0.1, 0.2, 0.3, 0.6, 1.0, 1.5, 2.0):
            seq = []
            for k in range(1, n + 1):
                sk = d * k / n
                th = kappa * sk
                seq.append((math.sin(th) / kappa, (1.0 - math.cos(th)) / kappa, th, sk))
            out.append(seq)
        # 少し曲がってから直進する (横へずれる. 壁に平行に寄っているときなど). 曲率 [1/m] と曲がる距離 [m]
        for kappa in (-1.0, -0.6, -0.3, -0.15, 0.15, 0.3, 0.6, 1.0):
            for s1 in (0.3, 0.6, 1.0):
                seq = []
                th1 = kappa * s1
                x1, y1 = math.sin(th1) / kappa, (1.0 - math.cos(th1)) / kappa
                for k in range(1, n + 1):
                    sk = d * k / n
                    if sk <= s1:
                        th = kappa * sk
                        seq.append((math.sin(th) / kappa, (1.0 - math.cos(th)) / kappa, th, sk))
                    else:
                        r = sk - s1
                        seq.append((x1 + r * math.cos(th1), y1 + r * math.sin(th1), th1, sk))
                out.append(seq)
        return out

    def find_escape(self, x, y, yaw):
        """抜け出す動きを返す. 動けるなら []、見つからなければ None.
        動きは base_link 基準の姿勢の差分 (dx, dy, dyaw, 進んだ距離) の列. 旋回量 + 進む距離が最も小さいものを選ぶ."""
        if self.stuck_reason(x, y, yaw) is None:
            return []
        self._build_distance(x, y)
        s0, a0, d0 = self._clearance(x, y, yaw)
        self.ignored_cells = 0
        if a0 > 0.0 and float(np.max(d0)) >= self.deep_overlap:
            # 深く重なっている: 重なっている塊は実在しないとみなして無視し、残りの障害物で普通に判定する
            self._build_distance(x, y, ignore_yaw=yaw)
            s0, a0, d0 = self._clearance(x, y, yaw)
        overlap = a0 > 0.0
        inside0 = d0 > 0.0           # 出発時に lethal の中にあった車体の点
        deep0 = float(np.max(d0)) if overlap else 0.0
        # 途中の符号付き距離の下限:
        #   重なっていない: 十分離れていれば tolerance まで、近ければ出発時より tolerance だけ近づいてよい.
        #                   lethal に重なる面積も増やさない (薄い壁を突き抜けない・旋回で食い込まない)
        #   浅く重なっている (costmap のセルの粗さなど): 車体の点ごとに見て、出発時に lethal の外にあった点は
        #                   tolerance より深く入らない (細い壁を突き抜けない・旋回で食い込まない)、中にあった点は
        #                   出発時の最も深いところより tolerance 以上深くならない
        #   深く重なっている (deep_overlap 以上. 地図に描いた太い帯の中に入った・自己位置がずれた): 上で重なっている
        #                   塊を無視したので、残りの障害物で普通に判定する. 実際に当たらないかは実行時の点群で確かめる
        limit = min(s0 - self.tolerance, self.tolerance)
        c, si = math.cos(yaw), math.sin(yaw)
        best = None
        for seq in self._candidates():
            for k, (dx, dy, dth, dist) in enumerate(seq):
                cost = dist + self.turn_weight * abs(dth)
                if best is not None and cost >= best[0]:
                    break
                px, py, pth = x + c * dx - si * dy, y + si * dx + c * dy, yaw + dth
                sk, ak, dk = self._clearance(px, py, pth)
                if overlap:
                    bad = ((np.any(~inside0) and float(np.max(dk[~inside0])) > self.tolerance) or
                           (np.any(inside0) and float(np.max(dk[inside0])) > deep0 + self.tolerance))
                else:
                    bad = sk < limit or ak > a0 + self.area_tolerance
                if bad:
                    break  # 障害物に近づきすぎる / 重なりが深くなる・広がる
                if self.stuck_reason(px, py, pth, goal=True) is None:
                    best = (cost, seq[:k + 1])
                    break
        return None if best is None else best[1]

