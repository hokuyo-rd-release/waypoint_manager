"""gnss-lio-switch の初期動作の可視化 (RViz の MarkerArray).

初期化中 (frame = base_link. 地図上の向きが定まらない間もロボットに対して正しく描ける):
  ns init_obstacles  : 検出している障害物 (0.1 m のセルごとの柱. 見えなくなっても覚えている点を含む).
                       車体からの距離で 赤 = stop_distance 未満 / 橙 = 1.5 m 未満 / 黄 = それより遠い
  ns init_route      : 通ろうとしている経路. 選んだ向きへ向きを合わせながら進んだときの経路を、選んだ向きの
                       空き距離 (最大 4 m) まで、車体の幅の帯で水色に塗る (その場で旋回するときは 4 秒分)
  ns init_route_line : その中心線 (水色の太線)
  ns init_trajectory : その経路上の 0.5 m ごとの車体の外形 (白)
  ns init_free_area  : 空いている範囲 (候補の向きの扇形を塗る). 緑 = slow_distance 以上空いている,
                       黄 = 進めるが近い, 赤 = stop_distance 未満で進めない
  ns init_candidates : 候補の向きごとの空き距離 (車体の前端から. 線. 色は上と同じ)
  ns init_chosen     : 選んだ向き (水色の矢印)
  ns init_band       : 選んだ向きの帯 (車体の幅 + 左右の余裕). この中に障害物が入らないように進む
  ns init_status     : 状態の文字 (RViz は日本語を描けないため英語). [INIT] 初期化中 / [RELOCALIZE] 走行中に自己位置を
                       見失って戻るのを待っている間 / [ESCAPING] 抜け出し中の点群の当たり判定
初期化後の抜け出し (frame = global_costmap の frame. 自己位置が正しくなってから):
  ns escape_lethal   : ロボットの周りの lethal セル (赤)
  ns escape_start    : いまの footprint (+ padding). 動けない位置なら赤
  ns escape_route    : 抜け出すときに車体が通る範囲 (青く塗る)
  ns escape_path     : 抜け出す経路の車体の外形 (青) と、抜け出した先 (緑. 外側の線は padding + 余裕)
  ns escape_status   : 状態の文字

vizanti 用 (購読者がいるときだけ出す):
  /initial_motion/markers_2d   : 上の MarkerArray を vizanti で描ける形に直したもの (to_vizanti)
  /initial_motion/points_cells : 初期化中に判断に使った障害物の点 (GridCells, base_link)
  /initial_motion/lethal_cells : 抜け出しのときのロボットの周りの lethal セル (GridCells, map)
"""
import math

from builtin_interfaces.msg import Duration as DurationMsg
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

INIT_NS = ('init_free_area', 'init_candidates', 'init_chosen', 'init_band', 'init_route', 'init_route_line',
           'init_trajectory', 'init_obstacles', 'init_status')
ESCAPE_NS = ('escape_lethal', 'escape_start', 'escape_route', 'escape_path', 'escape_status')


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _pt(x, y, z=0.05):
    return Point(x=float(x), y=float(y), z=float(z))


def _marker(frame, stamp, ns, mtype, lifetime, mid=0):
    # stamp は 0 (最新の TF で描く) にする. RViz と waypoint_manager で時計 (実時刻 / シミュレーション時刻) が
    # 違っても、TF を引けずにマーカーが捨てられないように
    m = Marker()
    m.header.frame_id = frame
    m.header.stamp = TimeMsg()
    m.ns = ns
    m.id = mid
    m.type = mtype
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    sec = int(lifetime)
    m.lifetime = DurationMsg(sec=sec, nanosec=int((lifetime - sec) * 1e9))
    return m


def _rect_lines(m, x, y, yaw, x0, x1, hw, z=0.05):
    """姿勢 (x, y, yaw) の矩形 [x0, x1] x [-hw, hw] を LINE_LIST に足す"""
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x0, -hw), (x1, -hw), (x1, hw), (x0, hw)]
    pts = [_pt(x + c * a - s * b, y + s * a + c * b, z) for a, b in corners]
    for i in range(4):
        m.points += [pts[i], pts[(i + 1) % 4]]


def _text(frame, stamp, ns, x, y, z, text, color, lifetime):
    m = _marker(frame, stamp, ns, Marker.TEXT_VIEW_FACING, lifetime)
    m.pose.position = _pt(x, y, z)
    m.scale.z = 0.25
    m.color = color
    m.text = text
    return m


def delete_markers(frame, stamp, namespaces):
    arr = MarkerArray()
    for ns in namespaces:
        m = _marker(frame, stamp, ns, Marker.CUBE, 0.0)
        m.action = Marker.DELETE
        arr.markers.append(m)
    return arr


def _ribbon(m, poses, x0, x1, hw, z=0.03):
    """姿勢の列に沿って、車体の幅 (横 -hw〜hw) の帯を TRIANGLE_LIST で塗る. 最初の姿勢では後端 x0 から、
    最後の姿勢では前端 x1 まで延ばす"""
    if len(poses) < 2:
        return
    def edge(p, ax):
        x, y, yaw = p
        c, s = math.cos(yaw), math.sin(yaw)
        return (_pt(x + c * ax + s * hw, y + s * ax - c * hw, z), _pt(x + c * ax - s * hw, y + s * ax + c * hw, z))
    edges = [edge(poses[0], x0)] + [edge(p, 0.0) for p in poses[1:-1]] + [edge(poses[-1], x1)]
    for (ar, al), (br, bl) in zip(edges[:-1], edges[1:]):
        m.points += [ar, al, bl, ar, bl, br]


def init_markers(planner, frame, stamp, status, lifetime=0.5, label="INIT", route_length=4.0):
    """初期化中の判断 (planner.debug) を MarkerArray にする. frame はロボットの座標系 (base_link)."""
    import numpy as np
    d = getattr(planner, 'debug', None)
    arr = MarkerArray()
    fx = planner.max_x  # 車体の前端
    green, yellow, red = _color(0.2, 0.9, 0.3, 0.8), _color(1.0, 0.85, 0.1, 0.8), _color(1.0, 0.2, 0.2, 0.8)
    if d is not None and d.get('free') is not None:
        free = d['free']
        heads = d['headings']
        cols = [green if f >= planner.slow_distance else yellow if f >= planner.stop_distance else red for f in free]
        # 空いている範囲 (扇形を塗る). 隣り合う候補の空き距離の短い方まで
        area = _marker(frame, stamp, 'init_free_area', Marker.TRIANGLE_LIST, lifetime)
        area.scale.x = area.scale.y = area.scale.z = 1.0
        for k in range(len(heads) - 1):
            f = min(free[k], free[k + 1])
            c = cols[k] if free[k] <= free[k + 1] else cols[k + 1]
            c = _color(c.r, c.g, c.b, 0.18)
            area.points += [_pt(fx, 0.0, 0.01), _pt(fx + f * math.cos(heads[k]), f * math.sin(heads[k]), 0.01),
                            _pt(fx + f * math.cos(heads[k + 1]), f * math.sin(heads[k + 1]), 0.01)]
            area.colors += [c, c, c]
        arr.markers.append(area)
        # 候補の向きごとの空き距離 (線)
        cand = _marker(frame, stamp, 'init_candidates', Marker.LINE_LIST, lifetime)
        cand.scale.x = 0.015
        for th, f, c in zip(heads, free, cols):
            cand.points += [_pt(fx, 0.0, 0.02), _pt(fx + f * math.cos(th), f * math.sin(th), 0.02)]
            cand.colors += [c, c]
        arr.markers.append(cand)
        i = d.get('chosen')
        chosen = _marker(frame, stamp, 'init_chosen', Marker.ARROW, lifetime)
        band = _marker(frame, stamp, 'init_band', Marker.LINE_LIST, lifetime)
        if i is not None:
            th, f = float(heads[i]), float(free[i])
            chosen.points = [_pt(fx, 0.0, 0.15), _pt(fx + f * math.cos(th), f * math.sin(th), 0.15)]
            chosen.scale.x, chosen.scale.y, chosen.scale.z = 0.05, 0.15, 0.2
            chosen.color = _color(0.1, 0.8, 1.0, 0.7)
            # 選んだ向きの帯: 車体の幅 + 左右の余裕. この中に障害物が入らないように進む
            band.scale.x = 0.02
            band.color = _color(0.1, 0.8, 1.0, 0.6)
            _rect_lines(band, 0.0, 0.0, th, 0.0, fx + f, planner.half_width + d['margin'])
        else:
            chosen.action = Marker.DELETE
            band.action = Marker.DELETE
        arr.markers += [chosen, band]
    # 通ろうとしている経路: 選んだ向きへ向きを合わせながら (planner と同じ角速度の決め方で) 進んだときの経路を、
    # 選んだ向きの空き距離 (最大 route_length m) まで. 車体の幅の帯で塗り、中心線と 0.5 m ごとの車体を描く.
    # 進む向きがない (その場で旋回 / 止まる) ときは、いまの指令で 4 秒分
    v, w = d['cmd'] if d is not None else (0.0, 0.0)
    route = _marker(frame, stamp, 'init_route', Marker.TRIANGLE_LIST, lifetime)
    route.scale.x = route.scale.y = route.scale.z = 1.0
    route.color = _color(0.1, 0.8, 1.0, 0.35)
    line = _marker(frame, stamp, 'init_route_line', Marker.LINE_STRIP, lifetime)
    line.scale.x = 0.05
    line.color = _color(0.1, 0.9, 1.0, 1.0)
    traj = _marker(frame, stamp, 'init_trajectory', Marker.LINE_LIST, lifetime)
    traj.scale.x = 0.02
    traj.color = _color(1.0, 1.0, 1.0, 0.8)
    poses = []
    if d is not None and d.get('chosen') is not None and abs(v) > 1e-3:
        target = float(d['headings'][d['chosen']])
        length = min(route_length, max(0.5, float(d['free'][d['chosen']])))
        x = y = yaw = 0.0
        step = 0.05  # [m]
        poses.append((x, y, yaw))
        for _ in range(int(length / step)):
            wk = max(-planner.max_angular, min(planner.max_angular, planner.heading_gain * (target - yaw)))
            yaw += wk * step / abs(v)
            x += step * math.cos(yaw)
            y += step * math.sin(yaw)
            poses.append((x, y, yaw))
        stride = int(round(0.5 / step))
    elif abs(v) > 1e-3 or abs(w) > 1e-3:
        poses = planner.predict(v, w, horizon=4.0, step=planner.sim_dt)
        stride = max(1, int(round(1.0 / planner.sim_dt)))
    if poses:
        _ribbon(route, poses, planner.min_x, planner.max_x, planner.half_width)
        line.points = [_pt(x, y, 0.05) for x, y, _ in poses]
        for k in range(stride, len(poses), stride):
            x, y, yaw = poses[k]
            _rect_lines(traj, x, y, yaw, planner.min_x, planner.max_x, planner.half_width, 0.06)
    for m in (route, line, traj):
        if not m.points:
            m.action = Marker.DELETE
        arr.markers.append(m)
    # 検出している障害物: 0.1 m のセルごとに柱で描く. 車体からの距離で色分け (赤 0.6 m 未満 / 橙 1.5 m 未満 / 黄)
    obst = _marker(frame, stamp, 'init_obstacles', Marker.CUBE_LIST, lifetime)
    obst.scale.x = obst.scale.y = 0.1
    obst.scale.z = 0.4
    if d is not None and len(d['points']):
        p = np.asarray(d['points'])[:, :2]
        keys = np.unique(np.floor(p / 0.1).astype(np.int64), axis=0)[:4000]
        cx, cy = (keys[:, 0] + 0.5) * 0.1, (keys[:, 1] + 0.5) * 0.1
        dx = np.maximum(np.maximum(planner.min_x - cx, cx - planner.max_x), 0.0)
        dy = np.maximum(np.abs(cy) - planner.half_width, 0.0)
        dist = np.hypot(dx, dy)
        for x, y, dd in zip(cx, cy, dist):
            obst.points.append(_pt(x, y, 0.2))
            obst.colors.append(_color(1.0, 0.15, 0.15, 0.95) if dd < planner.stop_distance else
                               _color(1.0, 0.55, 0.0, 0.9) if dd < 1.5 else _color(1.0, 0.9, 0.2, 0.8))
    else:
        obst.action = Marker.DELETE
    arr.markers.append(obst)
    mode = d['mode'] if d is not None else 'waiting'
    color = {'forward': _color(0.3, 1.0, 0.4), 'turn': _color(1.0, 0.85, 0.1)}.get(mode, _color(1.0, 0.3, 0.3))
    arr.markers.append(_text(frame, stamp, 'init_status', 0.0, 0.0, 1.4,
                             f"[{label}] {status}\nv={v:.2f} m/s  w={w:+.2f} rad/s", color, lifetime))
    return arr


def escape_markers(planner, frame, stamp, pose, seq, status, stuck, lifetime=10.0, radius=3.0):
    """初期化後の抜け出し (CostmapEscapePlanner) を MarkerArray にする. frame は global_costmap の frame."""
    x, y, yaw = pose
    arr = MarkerArray()
    # ロボットの周りの lethal セル
    cells = _marker(frame, stamp, 'escape_lethal', Marker.CUBE_LIST, lifetime)
    cells.scale.x = cells.scale.y = planner.res
    cells.scale.z = 0.05
    cells.color = _color(1.0, 0.1, 0.1, 0.6)
    for a, b in _lethal_xy(planner, pose, radius):
        cells.points.append(_pt(a, b, 0.03))
    if not cells.points:
        cells.action = Marker.DELETE
    arr.markers.append(cells)
    # いまの footprint (+ padding)
    start = _marker(frame, stamp, 'escape_start', Marker.LINE_LIST, lifetime)
    start.scale.x = 0.03
    start.color = _color(1.0, 0.2, 0.2) if stuck else _color(0.3, 1.0, 0.4)
    p = planner.padding
    _rect_lines(start, x, y, yaw, planner.min_x - p, planner.max_x + p, planner.half_width + p, 0.08)
    arr.markers.append(start)
    # 抜け出すときに車体が通る範囲 (塗る)
    route = _marker(frame, stamp, 'escape_route', Marker.TRIANGLE_LIST, lifetime)
    route.scale.x = route.scale.y = route.scale.z = 1.0
    route.color = _color(0.3, 0.6, 1.0, 0.3)
    if seq:
        c0, s0 = math.cos(yaw), math.sin(yaw)
        moving = [(x + c0 * dx - s0 * dy, y + s0 * dx + c0 * dy, yaw + dth) for dx, dy, dth, dist in seq if dist > 0.0]
        _ribbon(route, [(x, y, moving[0][2] if moving else yaw)] + moving,
                planner.min_x, planner.max_x, planner.half_width)
    if not route.points:
        route.action = Marker.DELETE
    arr.markers.append(route)
    # 抜け出す経路と、抜け出した先
    path = _marker(frame, stamp, 'escape_path', Marker.LINE_LIST, lifetime)
    path.scale.x = 0.02
    if seq:
        c, s = math.cos(yaw), math.sin(yaw)
        poses = [(x + c * dx - s * dy, y + s * dx + c * dy, yaw + dth) for dx, dy, dth, _ in seq]
        step = max(1, len(poses) // 6)
        for k, (px, py, pth) in enumerate(poses):
            last = k == len(poses) - 1
            if not last and k % step:
                continue
            col = _color(0.3, 1.0, 0.4, 0.9) if last else _color(0.3, 0.6, 1.0, 0.6)
            n0 = len(path.points)
            _rect_lines(path, px, py, pth, planner.min_x, planner.max_x, planner.half_width, 0.06)
            if last:  # 抜け出した先では padding + goal_margin の余裕を取る
                q = p + planner.goal_margin
                _rect_lines(path, px, py, pth, planner.min_x - q, planner.max_x + q, planner.half_width + q, 0.06)
            path.colors += [col] * (len(path.points) - n0)
        # 中心の軌跡
        for a, b in zip(poses[:-1], poses[1:]):
            path.points += [_pt(a[0], a[1], 0.07), _pt(b[0], b[1], 0.07)]
            path.colors += [_color(0.3, 0.6, 1.0, 1.0)] * 2
    else:
        path.action = Marker.DELETE
    arr.markers.append(path)
    color = _color(0.3, 1.0, 0.4) if not stuck else _color(1.0, 0.85, 0.1) if seq else _color(1.0, 0.3, 0.3)
    arr.markers.append(_text(frame, stamp, 'escape_status', x, y, 1.4, f"[ESCAPE] {status}", color, lifetime))
    return arr


# ---------------------------------------------------------------- vizanti 用
# vizanti の MarkerArray は LINE_LIST / POINTS を描けず、LINE_STRIP は 1 本 1 色 (colors[0])、ARROW は points を使わず
# pose の向きに scale.x の長さで描く. CUBE_LIST は大きさ 0.5 m 以外で位置がずれる. そのため
#   - LINE_LIST はつながっている線分ごとに LINE_STRIP にまとめる (色が変わるところでも分ける)
#   - ARROW は始点の pose と長さで表す
#   - POINTS / CUBE_LIST (点・lethal セル) は GridCells で別に出す (points_cells / lethal_cells)
# 線の太さは画面のピクセル数に切り捨てられるため、細すぎると消える. VIZANTI_MIN_WIDTH 以上にする.
VIZANTI_MIN_WIDTH = 0.04


def to_vizanti(arr):
    """RViz 用の MarkerArray を vizanti で描ける形に直す"""
    out = MarkerArray()
    next_id = {}

    def new_id(ns):
        next_id[ns] = next_id.get(ns, -1) + 1
        return next_id[ns]

    for m in arr.markers:
        if m.action != Marker.ADD:
            continue  # 消すときは呼び出し側で DELETEALL を送る
        if m.type == Marker.LINE_LIST:
            strips = []  # [(色, [点...])]
            for k in range(0, len(m.points) - 1, 2):
                a, b = m.points[k], m.points[k + 1]
                col = m.colors[k] if m.colors else m.color
                last = strips[-1] if strips else None
                if (last is not None and last[0] == col and
                        abs(last[1][-1].x - a.x) < 1e-6 and abs(last[1][-1].y - a.y) < 1e-6):
                    last[1].append(b)
                else:
                    strips.append((col, [a, b]))
            for col, pts in strips:
                s = Marker()
                s.header, s.ns, s.id = m.header, m.ns, new_id(m.ns)
                s.type, s.action, s.lifetime = Marker.LINE_STRIP, Marker.ADD, m.lifetime
                s.pose.orientation.w = 1.0
                s.scale.x = max(VIZANTI_MIN_WIDTH, m.scale.x * 2.0)
                s.color = col
                s.points = pts
                out.markers.append(s)
        elif m.type == Marker.ARROW and len(m.points) == 2:
            a, b = m.points
            yaw = math.atan2(b.y - a.y, b.x - a.x)
            s = Marker()
            s.header, s.ns, s.id = m.header, m.ns, new_id(m.ns)
            s.type, s.action, s.lifetime, s.color = Marker.ARROW, Marker.ADD, m.lifetime, m.color
            s.pose.position = _pt(a.x, a.y, a.z)
            s.pose.orientation.z = math.sin(yaw / 2.0)
            s.pose.orientation.w = math.cos(yaw / 2.0)
            s.scale.x = max(0.1, math.hypot(b.x - a.x, b.y - a.y))
            s.scale.y = 0.4
            s.scale.z = 0.1
            out.markers.append(s)
        elif m.type in (Marker.TEXT_VIEW_FACING, Marker.LINE_STRIP, Marker.ARROW, Marker.CUBE, Marker.SPHERE,
                        Marker.CYLINDER):
            s = Marker()
            s.header, s.ns, s.id, s.type, s.action = m.header, m.ns, new_id(m.ns), m.type, Marker.ADD
            s.pose, s.scale, s.color, s.lifetime, s.text, s.points = m.pose, m.scale, m.color, m.lifetime, m.text, m.points
            if m.type == Marker.LINE_STRIP:
                s.scale.x = max(VIZANTI_MIN_WIDTH, m.scale.x)
            out.markers.append(s)
        # POINTS / CUBE_LIST は GridCells で出す
    return out


def delete_all(frame, stamp):
    m = _marker(frame, stamp, 'all', Marker.CUBE, 0.0)
    m.action = Marker.DELETEALL
    return MarkerArray(markers=[m])


def _grid_cells(frame, stamp, xy, cell):
    from nav_msgs.msg import GridCells
    g = GridCells()
    g.header.frame_id = frame
    g.header.stamp = TimeMsg()  # 最新の TF で描く
    g.cell_width = g.cell_height = float(cell)
    g.cells = [_pt(x, y, 0.0) for x, y in xy]
    return g


def points_cells(planner, frame, stamp, cell=0.1, limit=3000):
    """初期化中に判断に使った障害物の点 (base_link) を cell 刻みにまとめた GridCells"""
    import numpy as np
    d = getattr(planner, 'debug', None)
    xy = []
    pts = np.asarray(d['points']).reshape(-1, 2) if d is not None else None
    if pts is not None and len(pts):
        keys = np.unique(np.floor(pts / cell).astype(np.int64), axis=0)[:limit]
        xy = [((k[0] + 0.5) * cell, (k[1] + 0.5) * cell) for k in keys]
    return _grid_cells(frame, stamp, xy, cell)


def lethal_cells(planner, frame, stamp, pose, radius=3.0):
    """抜け出しのときの、ロボットの周りの lethal セル (global_costmap の frame) の GridCells"""
    return _grid_cells(frame, stamp, _lethal_xy(planner, pose, radius), planner.res)


def _lethal_xy(planner, pose, radius):
    import numpy as np
    x, y, _ = pose
    h, w = planner.grid.shape
    r = int(math.ceil(radius / planner.res))
    cx = int(math.floor((x - planner.ox) / planner.res))
    cy = int(math.floor((y - planner.oy) / planner.res))
    x0, y0 = max(0, cx - r), max(0, cy - r)
    sub = planner.grid[y0:min(h, cy + r + 1), x0:min(w, cx + r + 1)]
    iy, ix = np.nonzero(sub >= planner.LETHAL)
    return [(planner.ox + (a + x0 + 0.5) * planner.res, planner.oy + (b + y0 + 0.5) * planner.res)
            for a, b in zip(ix, iy)]
