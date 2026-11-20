"""
Plasma CAM - Gコードジェネレーター
切断順序: Point-in-polygon で階層検出 → 内側から外側
リードイン: 接線の法線ベクトルで正確な方向を計算
"""
import math
import re
from shapely.geometry import Polygon, Point
from kerf_offset import compute_offset_points, compute_path_types, signed_area
from dxf_reader import Path, reverse_segment

# A軸をX軸に連動させる機能(main.py)がON のとき、円弧(G2/G3)だと追加軸(A)が
# 始点→終点を直線的にしか追従できずガントリーが歪むため、円弧を直線近似に
# 強制変換する。generate_gcode/generate_from_plan の先頭で設定される。
_FORCE_ARC_AS_LINES = False

# トーチ着火コマンド。
# GRBL 1.1(可変スピンドル)ではS値が無いとPWM出力(D11/Z+端子)が0Vのままで
# トーチが着火しない。S1000は $30(最大回転数, 既定1000) に対する100%出力。
TORCH_ON = 'M3 S1000'

# ─────────────────────────────────────────────────────────────
# 切断終了(M5)〜次の発火(M3)の冷却インターバル
# ─────────────────────────────────────────────────────────────
# 切断が終わってから次の穴を発火するまでの「合計時間」を一律に保つ設定。
# その場で待つのではなく、次の加工位置への移動時間を差し引いた残り秒数だけを
# 移動後に G4 で待つ（移動中も冷却が進む前提にしてタイムロスを減らす）。
#   残り待機 = COOL_TOTAL_SEC − 移動時間
#   移動時間 = 前の切断終了位置から次の発火位置までの距離 ÷ COOL_G0_SPEED
# 残りが 0 以下（移動だけで合計時間を使い切った）なら待機は入れない。
# 合計秒数 cool_sec を 0 にするとこの機能はオフ（待機を挿入しない）＝
# 物理スイッチでトーチを手動発火するときは、余計な冷却待ちが不要なのでオフにする。
# 実際の秒数は設定 'cool_total_sec' で渡され、既定は下記 COOL_TOTAL_SEC。
COOL_TOTAL_SEC = 8.0      # ← 合計インターバル秒数の既定値
COOL_G0_SPEED  = 2000.0   # ← 移動時間の計算に使うG0速度 mm/min（実機 $110/$111 に合わせる）


def _cool_dwell_sec(prev_end, next_target, cool_sec):
    """前の切断終了位置 prev_end から次の発火位置 next_target への移動時間を
    差し引いた「残り冷却秒数」を返す。cool_sec が合計インターバル秒数。
    最初のパス(prev_end=None)・機能オフ(cool_sec<=0)・目標不明のときは 0。"""
    if prev_end is None or next_target is None or cool_sec <= 0:
        return 0.0
    dist = math.hypot(next_target[0] - prev_end[0],
                      next_target[1] - prev_end[1])
    speed_mm_s = COOL_G0_SPEED / 60.0          # mm/min → mm/秒
    travel = dist / speed_mm_s if speed_mm_s > 0 else 0.0
    return max(0.0, cool_sec - travel)


def _emit_cool_dwell(lines, prev_end, g0_target, cool_sec):
    """移動(G0)直後に、残り冷却秒数ぶんの G4 待機を必要なら挿入する。"""
    sec = _cool_dwell_sec(prev_end, g0_target, cool_sec)
    if sec > 0.0005:
        lines.append(f'G4 P{sec:.3f}')


# ======================================================================
# メインエントリ
# ======================================================================

def _common_settings(settings):
    """設定dictから共通パラメータを取り出す"""
    return {
        'fr':             int(settings.get('feed_rate', 3000)),
        'lead_in_length': float(settings.get('lead_in_length', 5.0)),
        'lead_out_length':float(settings.get('lead_out_length', 0.0)),
        'kerf_width':     float(settings.get('kerf_width', 0.0)),
        # pierce_delay がなければ cold_pierce_ms(ms→s) を流用、それもなければ 0.5s
        'pierce_delay':   float(settings.get('pierce_delay',
                              settings.get('cold_pierce_ms', 500) / 1000.0)),
        'post_cut_delay': float(settings.get('post_cut_delay', 0.0)),
        'pierce_z_height':  float(settings.get('pierce_z_height', 0.0)),
        'cut_z_height':     float(settings.get('cut_z_height', 0.0)),
        'home_z_clearance': float(settings.get('home_z_clearance', 0.0)),
        'stencil':          _parse_bool(settings.get('stencil_mode', False)),
        # 切断間の最短間隔(秒)。M5→次のM3をこの秒数以上に保つ（移動時間を差し引く）。
        # プラズマが次の発火準備にかかる時間。0で無効。
        'cool_total_sec':   float(settings.get('cool_total_sec', COOL_TOTAL_SEC)),
        # 初回発火の待ち(秒)。最初の穴だけ、エアが出て実際に着火するまでの時間を
        # ピアス待機として確保する。0で無効（通常のピアス待機のみ）。
        'first_fire_sec':   float(settings.get('first_fire_sec', 0.0)),
        # A軸をX軸に連動させる場合、円弧は直線近似に強制変換する必要がある
        'force_arc_as_lines': _parse_bool(settings.get('sync_a_to_x', False)),
        # リードイン種別。'arc' のとき、円（円に近い輪郭）は円弧リードイン＋重ね切りにする
        'lead_in_type':     str(settings.get('lead_in_type', 'line')),
        # 円の重ね切り長さ(mm)。始点を一周して越えたあと、さらに円周に沿って切る長さ。0で無効
        'circle_overcut':   float(settings.get('circle_overcut', 3.0)),
        # 切る向き。'ccw'=反時計回り / 'cw'=時計回り / 'asis'=そのまま
        'hole_dir':         str(settings.get('hole_direction', 'asis')),
        'outer_dir':        str(settings.get('outer_direction', 'asis')),
        # コーナー減速（厚板用）。通常のカット速度に対する割合(%)。0なら無効。
        'corner_percent':   float(settings.get('corner_percent', 0.0)),
        'corner_angle':     float(settings.get('corner_angle', 30.0)),
        'corner_dist':      float(settings.get('corner_dist', 3.0)),
        'corner_small_r':   float(settings.get('corner_small_r', 0.0)),
    }


def _want_ccw(is_inner, p):
    """穴/外形の設定から「反時計回りにしたいか」を返す。True=反時計, False=時計,
    None=そのまま（向きを変えない）。"""
    d = p['hole_dir'] if is_inner else p['outer_dir']
    return {'ccw': True, 'cw': False}.get(d)


def _orient_path(path, want_ccw):
    """閉じたパスを指定の向きにそろえた Path を返す（既にその向きなら同じものを返す）。
    逆向きにするときは線分の順番と各線分の向きを反転する。閉じた輪郭なので
    始点は変わらない（リードインの位置は動かない）。"""
    if want_ccw is None or not path.closed or not path.segments:
        return path
    area = signed_area(path.get_display_points())
    if abs(area) < 1e-9 or (area > 0) == want_ccw:
        return path
    return Path([reverse_segment(s) for s in reversed(path.segments)], closed=True)


def _orient_pts(pts, want_ccw):
    """カーフ補正後の点列（閉じた輪郭）を指定の向きにそろえる。始点は変わらない。"""
    if want_ccw is None or not pts or len(pts) < 4:
        return pts
    area = signed_area(pts)
    if abs(area) < 1e-9 or (area > 0) == want_ccw:
        return pts
    return list(reversed(pts))


def _parse_bool(v) -> bool:
    """設定値のbool解釈（JSON保存で文字列化された 'True'/'1' も受ける）"""
    if isinstance(v, bool):
        return v
    return str(v).strip().lower() in ('1', 'true', 'on', 'yes')


def generate_gcode(dxf_entries: list, settings: dict) -> str:
    global _FORCE_ARC_AS_LINES
    p = _common_settings(settings)
    _FORCE_ARC_AS_LINES = p['force_arc_as_lines']
    fr             = p['fr']
    lead_in_length = p['lead_in_length']
    lead_out_length= p['lead_out_length']
    kerf_width     = p['kerf_width']
    pierce_delay   = p['pierce_delay']
    post_cut_delay = p['post_cut_delay']

    pierce_z_height  = p['pierce_z_height']
    cut_z_height     = p['cut_z_height']
    home_z_clearance = p['home_z_clearance']
    use_z = pierce_z_height > 0 or cut_z_height > 0

    lines = [
        '; Plasma CAM G-code',
        f'; Feed: {fr} mm/min  Lead-in: {lead_in_length}mm  Kerf: {kerf_width}mm',
        f'; Pierce: {pierce_delay}s  Post-cut: {post_cut_delay}s',
        f'; Pierce Z: {pierce_z_height}mm  Home clearance: {home_z_clearance}mm',
        '', 'G21', 'G90', 'G94', 'M5', '',
    ]
    if use_z:
        _z_up(lines, pierce_z_height)   # 開始時に1回だけ移動高さへ上昇
        lines.append('')

    path_global_idx = 0
    for entry in dxf_entries:
        ox = entry.get('offset_x', 0.0)
        oy = entry.get('offset_y', 0.0)
        paths = entry['paths']

        def px(x): return x + ox
        def py(y): return y + oy

        order, inner_flags = _hierarchical_order(paths, ox, oy,
                                                 stencil=p['stencil'])

        for idx in order:
            is_inner = inner_flags[idx]
            want_ccw = _want_ccw(is_inner, p)
            path     = _orient_path(paths[idx], want_ccw)
            if not path.segments:
                path_global_idx += 1
                continue

            ptype = '穴' if is_inner else '外形'
            lines.append(f'; --- Path {path_global_idx+1}  {ptype} ---')
            path_global_idx += 1

            circle_plan = _try_circle_plan(
                path, is_inner, 'inside' if is_inner else 'outside', p)
            if circle_plan:
                # 円: 円弧リードイン → 一周 → 始点を越えて重ね切り
                _write_circle_path(lines, circle_plan, fr, pierce_delay,
                                   px, py, pierce_z_height)
            elif kerf_width > 0 and _path_all_arcs(path):
                # アーク専用: 半径を解析的に補正 → G2/G3 で滑らか
                kd = _arc_kerf_delta(kerf_width, is_inner)
                lead_start = _calc_lead_start_arc_kerf(
                    path, kd, is_inner, lead_in_length, ox, oy)
                side = 'inside' if is_inner else 'outside'
                _write_arc_kerf_path(lines, path, fr, pierce_delay,
                                     lead_in_length, lead_out_length,
                                     is_inner, px, py, lead_start,
                                     pierce_z_height, kd,
                                     lead_arc=make_lead_arc(path, None, side, p, kd),
                                     overcut=p['circle_overcut'])
            else:
                offset_pts = None
                if kerf_width > 0 and path.closed:
                    offset_pts = _orient_pts(
                        compute_offset_points(path, kerf_width, is_inner=is_inner),
                        want_ccw)
                lead_start = _calc_lead_start(path, offset_pts, is_inner, lead_in_length, ox, oy)
                side = 'inside' if is_inner else 'outside'
                lead_arc = make_lead_arc(path, offset_pts, side, p)
                ovc = p['circle_overcut'] if path.closed else 0.0
                if offset_pts and len(offset_pts) >= 2:
                    _write_offset_path(lines, offset_pts, fr, pierce_delay,
                                       lead_in_length, lead_out_length,
                                       is_inner, px, py, lead_start,
                                       pierce_z_height, cut_z_height,
                                       lead_arc=lead_arc, overcut=ovc)
                else:
                    _write_original_path(lines, path, fr, pierce_delay,
                                         lead_in_length, lead_out_length,
                                         is_inner, px, py, lead_start,
                                         pierce_z_height, cut_z_height,
                                         lead_arc=lead_arc, overcut=ovc)

            lines.append('M5')
            if use_z:
                _z_up(lines, pierce_z_height)   # 次の移動のため安全高さへ上昇
            if post_cut_delay > 0:
                lines.append(f'G4 P{post_cut_delay:.3f}')
            lines.append('')

    # ホーム退避: ループ終了時点ではすでに pierce_z_height 分上昇済み。
    # home_z_clearance が0でも、この上昇分は必ず元の高さまで戻す
    # （戻さないとジョブを実行するたびにZが上昇し続けてしまうバグになる）。
    # home_z_clearance は「原点移動時にさらに余裕を持たせたい追加分」として扱う。
    current_up = pierce_z_height if use_z else 0.0
    target_up = max(home_z_clearance, current_up)
    extra = target_up - current_up
    if extra > 0.001:
        _z_up(lines, extra)
    lines.append('G0 X0 Y0')
    if target_up > 0.001:
        _z_down(lines, target_up)
    lines += ['M30']
    lines = _apply_corner_slowdown(lines, p)
    return '\n'.join(lines)


# ======================================================================
# cam_plan からGコード生成 (手動順序・リードイン方向対応)
# ======================================================================

def generate_from_plan(plan: list, settings: dict) -> str:
    """
    plan: list of {
        'entry': dxf_entry,
        'path': Path,
        'is_inner': bool,
        'leadin': 'inside' | 'outside',
    }
    """
    global _FORCE_ARC_AS_LINES
    p = _common_settings(settings)
    _FORCE_ARC_AS_LINES = p['force_arc_as_lines']
    fr             = p['fr']
    lead_in_length = p['lead_in_length']
    lead_out_length= p['lead_out_length']
    kerf_width     = p['kerf_width']
    pierce_delay   = p['pierce_delay']
    post_cut_delay = p['post_cut_delay']

    pierce_z_height  = p['pierce_z_height']
    cut_z_height     = p['cut_z_height']
    home_z_clearance = p['home_z_clearance']
    use_z = pierce_z_height > 0 or cut_z_height > 0

    lines = [
        '; Plasma CAM G-code',
        f'; Feed: {fr} mm/min  Lead-in: {lead_in_length}mm  Kerf: {kerf_width}mm',
        f'; Pierce: {pierce_delay}s  Post-cut: {post_cut_delay}s',
        f'; Pierce Z: {pierce_z_height}mm  Home clearance: {home_z_clearance}mm',
        '', 'G21', 'G90', 'G94', 'M5', '',
    ]
    if use_z:
        _z_up(lines, pierce_z_height)   # 開始時に1回だけ移動高さへ上昇
        lines.append('')

    cool_sec  = p['cool_total_sec']   # 切断間の最短間隔。0なら無効（手動発火モード）
    first_fire = p['first_fire_sec']  # 初回発火の待ち。最初の穴だけ長めに待つ
    prev_end = None   # 直前の切断終了位置（切断間隔の移動時間計算に使う）
    for i, item in enumerate(plan):
        # 最初の穴は「エアが出て着火するまで」時間がかかるため、初回発火待ちと
        # 通常ピアス待機の長い方を使う。2つ目以降は通常のピアス待機。
        this_pierce = max(pierce_delay, first_fire) if i == 0 else pierce_delay
        entry    = item['entry']
        is_inner = item['is_inner']
        want_ccw = _want_ccw(is_inner, p)
        path     = _orient_path(item['path'], want_ccw)
        leadin   = item.get('leadin', 'inside')
        ox = entry.get('offset_x', 0.0)
        oy = entry.get('offset_y', 0.0)

        def px(x): return x + ox
        def py(y): return y + oy

        ptype = '穴' if is_inner else '外形'
        lines.append(f'; --- Path {i+1}  {ptype}  リードイン:{leadin} ---')

        circle_plan = _try_circle_plan(path, is_inner, leadin, p)
        if circle_plan:
            # 円: 円弧リードイン → 一周 → 始点を越えて重ね切り
            prev_end = _write_circle_path(lines, circle_plan, fr, this_pierce,
                                          px, py, pierce_z_height,
                                          cool_prev_end=prev_end, cool_sec=cool_sec)
        elif kerf_width > 0 and _path_all_arcs(path):
            # アーク専用: 半径を解析的に補正 → G2/G3 で滑らか
            kd = _arc_kerf_delta(kerf_width, is_inner)
            lead_start = _calc_lead_start_arc_kerf(
                path, kd, is_inner, lead_in_length, ox, oy)
            prev_end = _write_arc_kerf_path(lines, path, fr, this_pierce,
                                 lead_in_length, lead_out_length,
                                 is_inner, px, py, lead_start,
                                 pierce_z_height, kd,
                                 cool_prev_end=prev_end, cool_sec=cool_sec,
                                 lead_arc=make_lead_arc(path, None, leadin, p, kd),
                                 overcut=p['circle_overcut'])
        else:
            offset_pts = None
            if kerf_width > 0 and path.closed:
                offset_pts = _orient_pts(
                    compute_offset_points(path, kerf_width, is_inner=is_inner),
                    want_ccw)
            lead_start = _calc_lead_start_dir(
                path, offset_pts, leadin, lead_in_length, ox, oy)
            lead_arc = make_lead_arc(path, offset_pts, leadin, p)
            ovc = p['circle_overcut'] if path.closed else 0.0
            if offset_pts and len(offset_pts) >= 2:
                prev_end = _write_offset_path(lines, offset_pts, fr, this_pierce,
                                   lead_in_length, lead_out_length,
                                   is_inner, px, py, lead_start,
                                   pierce_z_height, cut_z_height,
                                   cool_prev_end=prev_end, cool_sec=cool_sec,
                                   lead_arc=lead_arc, overcut=ovc)
            else:
                prev_end = _write_original_path(lines, path, fr, this_pierce,
                                     lead_in_length, lead_out_length,
                                     is_inner, px, py, lead_start,
                                     pierce_z_height, cut_z_height,
                                     cool_prev_end=prev_end, cool_sec=cool_sec,
                                     lead_arc=lead_arc, overcut=ovc)

        lines.append('M5')
        if use_z:
            _z_up(lines, pierce_z_height)   # 次の移動のため安全高さへ上昇
        if post_cut_delay > 0:
            lines.append(f'G4 P{post_cut_delay:.3f}')
        lines.append('')

    # home_z_clearance が0でも、pierce_z_height分の上昇は必ず戻す
    # （戻さないと実行するたびにZが上昇し続けてしまうバグになるため）。
    # home_z_clearance は「原点移動時にさらに余裕を持たせたい追加分」として扱う。
    current_up = pierce_z_height if use_z else 0.0
    target_up = max(home_z_clearance, current_up)
    extra = target_up - current_up
    if extra > 0.001:
        _z_up(lines, extra)
    lines.append('G0 X0 Y0')
    if target_up > 0.001:
        _z_down(lines, target_up)
    lines += ['M30']
    lines = _apply_corner_slowdown(lines, p)
    return '\n'.join(lines)


# ======================================================================
# コーナー減速（厚板用）
# ======================================================================
# 厚板はコーナーで速度が落ちないと、切り口のテーパーやドロス（かす）が出やすい。
# 出来上がったGコードの切断区間（M3〜M5）だけを後から走査し、
#   ① 向きが corner_angle 度以上変わる「角」の前後 corner_dist mm
#   ② 半径が corner_small_r 以下の小さい円弧（小径の穴など）
# の速度だけを通常のカット速度の corner_percent % に落とす。直線の途中で速度が切り替わるよう、
# 必要ならG1を分割する（円弧は分割せず、まるごと減速する）。

_WORD_RE = re.compile(r'([XYIJF])(-?\d+(?:\.\d+)?)')


def _parse_cut_move(line):
    """G1/G2/G3 のXY移動行を解析して dict にする。該当しなければ None。"""
    s = line.strip()
    head = s.split(' ', 1)[0]
    if head not in ('G1', 'G2', 'G3'):
        return None
    vals = {k: float(v) for k, v in _WORD_RE.findall(s)}
    if 'X' not in vals or 'Y' not in vals:
        return None
    return {'text': line, 'type': head, 'v': vals}


def _apply_corner_slowdown(lines, p):
    percent = p.get('corner_percent', 0.0)
    fr = p.get('fr', 0)
    if percent <= 0 or percent >= 100:
        return lines
    speed = fr * percent / 100.0
    angle_th = p.get('corner_angle', 30.0)
    dist = max(p.get('corner_dist', 3.0), 0.0)
    small_r = p.get('corner_small_r', 0.0)
    slow_f = int(round(speed))
    # 丸まった角（半径=カーフ/2の円弧）の長さを十分含む範囲
    window = max(1.0, p.get('kerf_width', 0.0))

    result = []
    buf = None          # 切断中(M3〜M5)の行。None なら切断外
    pos = (0.0, 0.0)    # 直前までのXY位置

    for line in lines:
        s = line.strip()
        if buf is None:
            result.append(line)
            if s == TORCH_ON:
                buf = []
            else:
                head = s.split(' ', 1)[0]
                if head in ('G0', 'G1', 'G2', 'G3'):
                    vals = {k: float(v) for k, v in _WORD_RE.findall(s)}
                    if 'X' in vals and 'Y' in vals:
                        pos = (vals['X'], vals['Y'])
            continue
        if s == 'M5':
            moves, pos = _slow_cut_run(buf, pos, angle_th, dist, small_r, slow_f, window)
            result.extend(moves)
            result.append(line)
            buf = None
            continue
        buf.append(line)
    if buf is not None:            # M5 なしで終わった場合の保険
        result.extend(buf)
    return result


def _slow_cut_run(buf, pos, angle_th, dist, small_r, slow_f, window=1.0):
    """1回の切断区間(M3〜M5)の行を処理し、(出力行リスト, 終了位置)を返す。"""
    items = []
    cur = pos
    for line in buf:
        m = _parse_cut_move(line)
        if m is None:
            items.append(line)
            continue
        v = m['v']
        m['p0'] = cur
        m['p1'] = (v['X'], v['Y'])
        m['f'] = int(v['F']) if 'F' in v else None
        if m['type'] == 'G1':
            m['len'] = math.hypot(m['p1'][0] - cur[0], m['p1'][1] - cur[1])
        else:
            cx, cy = cur[0] + v.get('I', 0.0), cur[1] + v.get('J', 0.0)
            m['c'] = (cx, cy)
            m['r'] = math.hypot(cur[0] - cx, cur[1] - cy)
            a0 = math.atan2(cur[1] - cy, cur[0] - cx)
            a1 = math.atan2(m['p1'][1] - cy, m['p1'][0] - cx)
            sweep = (a1 - a0) % (2 * math.pi) if m['type'] == 'G3' \
                else (a0 - a1) % (2 * math.pi)
            if sweep < 1e-9:       # 始点=終点は1周
                sweep = 2 * math.pi
            m['len'] = m['r'] * sweep
        m['zones'] = []
        m['whole'] = False
        cur = m['p1']
        items.append(m)

    moves = [it for it in items if isinstance(it, dict)]

    def tangent(m, at_end):
        if m['type'] == 'G1':
            return (m['p1'][0] - m['p0'][0], m['p1'][1] - m['p0'][1])
        pt = m['p1'] if at_end else m['p0']
        rx, ry = pt[0] - m['c'][0], pt[1] - m['c'][1]
        return (-ry, rx) if m['type'] == 'G3' else (ry, -rx)

    def mark(m, at_end):
        if m['len'] < 1e-9:
            return
        if m['type'] != 'G1':
            if m['len'] <= 2 * dist:
                m['whole'] = True
        elif at_end:
            m['zones'].append((max(0.0, m['len'] - dist), m['len']))
        else:
            m['zones'].append((0.0, min(m['len'], dist)))

    for m in moves:
        if m['type'] != 'G1' and small_r > 0 and m['r'] <= small_r:
            m['whole'] = True

    # 各つなぎ目の曲がり角（符号付き）と、パス上の位置を求める
    seq = [m for m in moves if m['len'] >= 1e-9]
    junctions = []      # (つなぎ目の直後の線分の番号, 曲がり角°, 位置mm)
    pos_s = 0.0
    for i in range(1, len(seq)):
        pos_s += seq[i - 1]['len']
        t0, t1 = tangent(seq[i - 1], True), tangent(seq[i], False)
        n0, n1 = math.hypot(*t0), math.hypot(*t1)
        turn = 0.0
        if n0 > 1e-9 and n1 > 1e-9:
            cross = t0[0] * t1[1] - t0[1] * t1[0]
            dot = t0[0] * t1[0] + t0[1] * t1[1]
            turn = math.degrees(math.atan2(cross, dot))
        junctions.append((i, turn, pos_s))

    # カーフ補正で外形の角が丸まると、1か所の曲がりは小さい折れ線の連続になる。
    # 1か所ずつでは angle_th に届かないため、window mm以内の曲がりを合計して判定する。
    j = 0
    while j < len(junctions):
        total = 0.0
        hit = None
        for k in range(j, len(junctions)):
            if junctions[k][2] - junctions[j][2] > window + 1e-9:
                break
            total += junctions[k][1]
            if abs(total) >= angle_th:
                hit = k
                break
        if hit is None:
            j += 1
            continue
        # 同じ向きに曲がり続けている間は、丸みの最後まで角の範囲に含める
        while (hit + 1 < len(junctions)
               and junctions[hit + 1][2] - junctions[j][2] <= window + 1e-9
               and junctions[hit + 1][1] * total > 0):
            hit += 1
        first, last = junctions[j][0], junctions[hit][0]
        mark(seq[first - 1], True)
        mark(seq[last], False)
        for idx in range(first, last):      # 角の途中の短い線分はまるごと減速
            seq[idx]['whole'] = True
        j = hit + 1

    out = []
    for it in items:
        if not isinstance(it, dict):
            out.append(it)
            continue
        out.extend(_emit_slowed_move(it, slow_f))
    return out, cur


def _emit_slowed_move(m, slow_f):
    """減速区間を反映した行（1行または分割した複数行）を返す。"""
    if m['f'] is None:
        return [m['text']]
    if m['type'] != 'G1':
        if m['whole']:
            return [re.sub(r'F-?\d+(?:\.\d+)?', f'F{slow_f}', m['text'])]
        return [m['text']]
    L = m['len']
    zones = [(0.0, L)] if m['whole'] else m['zones']
    if not zones or L < 1e-9:
        return [m['text']]
    cuts = sorted({0.0, L, *[min(max(z, 0.0), L) for zn in zones for z in zn]})
    (x0, y0), (x1, y1) = m['p0'], m['p1']
    out = []
    for a, b in zip(cuts, cuts[1:]):
        if b - a < 0.001:
            continue
        mid = (a + b) / 2
        f = slow_f if any(z0 <= mid <= z1 for z0, z1 in zones) else m['f']
        if b >= L - 1e-9:
            ex, ey = x1, y1
        else:
            ex, ey = x0 + (x1 - x0) * b / L, y0 + (y1 - y0) * b / L
        out.append(f'G1 X{ex:.3f} Y{ey:.3f} F{f}')
    return out or [m['text']]


def _calc_lead_start_dir(path, offset_pts, leadin, lead_len, ox, oy):
    """
    leadin='inside'  → lead_start が輪郭の内側（重心方向）
    leadin='outside' → lead_start が輪郭の外側（重心逆方向）
    """
    if lead_len <= 0:
        return None

    if offset_pts and len(offset_pts) >= 2:
        sx, sy  = offset_pts[0]
        all_pts = offset_pts
    else:
        sx, sy  = path.segments[0].start
        all_pts = path.get_display_points()

    if not all_pts:
        return (sx + ox, sy + oy)

    if leadin == 'inside':
        # 輪郭の内側（捨て材）。凹形状でも外れないよう検証付き
        qx, qy = _find_inside_point(sx, sy, all_pts, lead_len)
        return (qx + ox, qy + oy)

    cx = sum(p[0] for p in all_pts) / len(all_pts)
    cy = sum(p[1] for p in all_pts) / len(all_pts)
    dx, dy = cx - sx, cy - sy
    d = math.hypot(dx, dy)
    if d < 1e-10:
        return (sx + ox, sy + oy)
    # 重心逆方向（外側）
    nx, ny = -dx/d * lead_len, -dy/d * lead_len
    return (sx + nx + ox, sy + ny + oy)


# ======================================================================
# 切断順序: 階層検出 + 最近隣
# ======================================================================

def _hierarchical_order(paths, ox, oy, stencil=False):
    """
    ポリゴン同士の包含関係で入れ子の深さを判定する。
    深い(内側に多く包まれている)ものほど先に切断。
    同じ深さは最近隣法で並べる。

    stencil=True はステンシル用: 板そのものが製品で、全ての輪郭は
    「板に開ける穴」の一部になるため、穴/外形の判定を反転させる
    （最外周の輪郭 → 穴として内側の捨て材にピアス、
      島の輪郭 → 外形として島の外側の捨て材にピアス）。

    深さは「パスiの重心を、自分より面積の大きい他のポリゴンjが
    含むか」で判定する。重心だけで判定すると同心円のように複数の
    パスの重心が一致するケースで大小関係を区別できず、逆にポリゴン
    全体の厳密な内包(contains)だけで判定すると、円弧を線分近似した
    際の微小な誤差で角付近の穴が「内包されていない」と誤判定される
    ことがあるため、面積比較を組み合わせて両方の問題を回避する。
    """
    polys = []
    for p in paths:
        pts = p.get_display_points()
        if len(pts) < 3:
            polys.append(None)
            continue
        try:
            shifted = [(x+ox, y+oy) for x,y in pts]
            poly = Polygon(shifted)
            if not poly.is_valid:
                poly = poly.buffer(0)
            polys.append(poly if not poly.is_empty else None)
        except Exception:
            polys.append(None)

    areas = [poly.area if poly is not None else 0.0 for poly in polys]

    # 閉じているのに面積が実質ゼロの退化パス（DXFのゴミや、線つなぎ処理が
    # 尖った先端で作ってしまうカケラ）は切断対象から除外する。
    # 退化ポリゴンは buffer(0) で空になり polys が None になるため、
    # 「閉じているのにポリゴン化できない」ものも対象。開いた線分は切る。
    MIN_AREA = 0.05
    skip = set()
    for i, pa in enumerate(paths):
        if pa.closed and (polys[i] is None or areas[i] < MIN_AREA):
            skip.add(i)
            polys[i] = None
            areas[i] = 0.0

    n = len(paths)
    depths = []
    for i in range(n):
        if polys[i] is None:
            depths.append(0)
            continue
        centroid = polys[i].centroid
        depth = sum(
            1 for j in range(n)
            if j != i and polys[j] is not None
            and areas[j] > areas[i]
            and polys[j].contains(centroid)
        )
        depths.append(depth)

    # is_inner: 奇数深さ = 穴, 偶数(1以上) = 外形内ネスト
    # ステンシルでは全体が板の穴なので偶奇が1つずれる → 反転
    inner_flags = [(d % 2 == 1) != stencil for d in depths]

    def centroid_xy(idx):
        pts = paths[idx].get_display_points()
        if not pts:
            return (0.0, 0.0)
        return (sum(x for x,y in pts)/len(pts) + ox,
                sum(y for x,y in pts)/len(pts) + oy)

    def nearest_neighbor(idxs, start_pos=None):
        if not idxs:
            return []
        rem = list(idxs)
        if start_pos is None:
            result = [rem.pop(0)]
        else:
            best = min(rem, key=lambda i: math.hypot(
                centroid_xy(i)[0]-start_pos[0],
                centroid_xy(i)[1]-start_pos[1]))
            result = [best]
            rem.remove(best)
        while rem:
            last = centroid_xy(result[-1])
            best = min(rem, key=lambda i: math.hypot(
                centroid_xy(i)[0]-last[0],
                centroid_xy(i)[1]-last[1]))
            result.append(best)
            rem.remove(best)
        return result

    max_depth = max(depths) if depths else 0
    order = []
    last_pos = None
    for depth in range(max_depth, -1, -1):
        group = [i for i,d in enumerate(depths) if d == depth and i not in skip]
        if not group:
            continue
        ordered = nearest_neighbor(group, last_pos)
        order.extend(ordered)
        if ordered:
            last_pos = centroid_xy(ordered[-1])

    return order, inner_flags


# ======================================================================
# リードイン始点: 法線ベクトル方式
# ======================================================================

def _find_inside_point(sx, sy, all_pts, lead_len):
    """開始点(sx,sy)から輪郭の「内側」に確実に入るリードイン始点を探す。

    重心方向や法線方向の推測では、C字形など凹んだ輪郭や角の始点で
    外れることがある。そこで始点を中心とする半径 lead_len の円と
    輪郭内部の交わりのうち始点に接する部分を取り、その内部点
    （representative_point ＝ 必ずポリゴン内部にある点）を返す。
    どんな形状でも内側であることが保証される。"""
    try:
        poly = Polygon(all_pts)
        if not poly.is_valid:
            poly = poly.buffer(0)
        if poly.is_empty:
            return (sx, sy)
    except Exception:
        return (sx, sy)

    start = Point(sx, sy)
    for r in (lead_len, lead_len * 0.5, lead_len * 0.25, 0.5):
        if r <= 0:
            continue
        try:
            region = poly.intersection(start.buffer(r))
        except Exception:
            continue
        comps = list(region.geoms) if hasattr(region, "geoms") else [region]
        # 始点に接している内部領域だけが対象（離れた領域へは飛ばない）
        comps = [c for c in comps
                 if c.geom_type == "Polygon" and c.area > 1e-6
                 and c.distance(start) < 1e-6]
        if comps:
            q = max(comps, key=lambda c: c.area).representative_point()
            return (q.x, q.y)
    return (sx, sy)


def _calc_lead_start(path, offset_pts, is_inner, lead_len, ox, oy):
    """
    リードイン始点を計算する。

    【ルール】全パス共通:
      lead_start = カット開始点 + 重心方向(内向き) * lead_len

    ・穴  → 穴の内側(捨て材)に pierce → エッジが綺麗
    ・外形 → 製品内側に pierce → 外周エッジに傷なし
    """
    if lead_len <= 0:
        return None

    # カット開始点
    if offset_pts and len(offset_pts) >= 2:
        sx, sy  = offset_pts[0]
        all_pts = offset_pts
    else:
        sx, sy  = path.segments[0].start
        all_pts = path.get_display_points()

    # 重心を計算
    if all_pts:
        cx = sum(p[0] for p in all_pts) / len(all_pts)
        cy = sum(p[1] for p in all_pts) / len(all_pts)
    else:
        return (sx + ox, sy + oy)

    if is_inner:
        # 穴: 輪郭の内側（捨て材）にピアス。凹形状でも外れないよう検証付き
        qx, qy = _find_inside_point(sx, sy, all_pts, lead_len)
        return (qx + ox, qy + oy)

    # 外形: 重心の逆方向（ワーク外側にピアス）
    dx = cx - sx
    dy = cy - sy
    d  = math.hypot(dx, dy)
    if d < 1e-10:
        return (sx + ox, sy + oy)
    nx, ny = -dx / d * lead_len, -dy / d * lead_len
    return (sx + nx + ox, sy + ny + oy)


# ======================================================================
# 円の切り抜き: 円弧リードイン＋重ね切り
# ======================================================================

def _detect_circle(path):
    """閉じた輪郭が円（または円に近い多角形）なら
    (中心x, 中心y, 半径, 反時計回りか, 始点の角度[度]) を返す。円でなければ None。
    最小二乗で円を当てはめ、全点のズレと面積の両方が小さいときだけ円とみなす
    （D字形など円弧＋弦の形は面積が合わないので除外される）。"""
    if not path.closed or not path.segments:
        return None
    pts = path.get_display_points()
    if len(pts) < 12:
        return None
    try:
        import numpy as np
        arr = np.array(pts, dtype=float)
        if math.hypot(*(arr[0] - arr[-1])) < 1e-9:
            arr = arr[:-1]
        a = np.column_stack([2 * arr[:, 0], 2 * arr[:, 1], np.ones(len(arr))])
        b = arr[:, 0] ** 2 + arr[:, 1] ** 2
        (cx, cy, c), *_ = np.linalg.lstsq(a, b, rcond=None)
        r2 = c + cx * cx + cy * cy
        if r2 <= 0:
            return None
        r = math.sqrt(r2)
        dev = np.abs(np.hypot(arr[:, 0] - cx, arr[:, 1] - cy) - r).max()
    except Exception:
        return None
    if r < 0.5 or dev > 0.01 * r + 0.02:
        return None
    area = signed_area(pts)
    if not (0.9 <= abs(area) / (math.pi * r * r) <= 1.05):
        return None
    sx, sy = path.segments[0].start
    th0 = math.degrees(math.atan2(sy - cy, sx - cx))
    return (float(cx), float(cy), r, area > 0, th0)


def _circle_cut_plan(circ, side, kerf_delta, lead_len, overcut):
    """円の切り方を円弧の並びで作る。
    side: 'inside'=円の内側（捨て材）から入る / 'outside'=円の外側から入る
    戻り値: {'pierce': ピアス位置(x,y), 'segs': [(cx,cy,r,開始角,終了角,反時計か), ...]}
    ・リードインは接線でつながる1/4円弧（半径=lead_len）
      内側: 本体と同じ回りで内側に収まる円弧（半径は円の半分まで）
      外側: 逆回りの外側の円弧（S字で本体につながる）
    ・本体は半周×2で一周し、始点を越えたあと overcut(mm) ぶん円周に沿って重ね切り"""
    cx, cy, r, ccw, th0 = circ
    rc = r + kerf_delta
    if rc <= 0.05:
        return None
    s = 1 if ccw else -1
    t0 = math.radians(th0)
    ux, uy = math.cos(t0), math.sin(t0)        # 中心から始点へ向かう向き
    sx, sy = cx + rc * ux, cy + rc * uy
    pierce = (sx, sy)
    segs = []

    if lead_len > 0:
        if side == 'inside':
            a = min(lead_len, rc * 0.5)
            lcx, lcy = sx - ux * a, sy - uy * a
            ls, phi_s = s, th0
        else:
            a = lead_len
            lcx, lcy = sx + ux * a, sy + uy * a
            ls, phi_s = -s, th0 + 180.0
        phi_p = phi_s - 90.0 * ls               # 1/4円弧の手前側の端がピアス位置
        segs.append((lcx, lcy, a, phi_p, phi_s, ls > 0))
        pierce = (lcx + a * math.cos(math.radians(phi_p)),
                  lcy + a * math.sin(math.radians(phi_p)))

    # 半周ずつに分ける（G2/G3は始点と終点が同じだと全周か0周か曖昧になるため）
    segs.append((cx, cy, rc, th0, th0 + s * 180.0, ccw))
    segs.append((cx, cy, rc, th0 + s * 180.0, th0 + s * 360.0, ccw))
    if overcut > 0:
        ang = min(math.degrees(overcut / rc), 180.0)
        segs.append((cx, cy, rc, th0 + s * 360.0, th0 + s * (360.0 + ang), ccw))
    return {'pierce': pierce, 'segs': segs}


def _try_circle_plan(path, is_inner, side, p):
    """設定が円弧リードインで、かつパスが円なら円の切り方を返す。それ以外は None。"""
    if p.get('lead_in_type', 'line') != 'arc':
        return None
    circ = _detect_circle(path)
    if circ is None:
        return None
    kerf = p.get('kerf_width', 0.0)
    kd = _arc_kerf_delta(kerf, is_inner) if kerf > 0 else 0.0
    return _circle_cut_plan(circ, side, kd, p.get('lead_in_length', 0.0),
                            p.get('circle_overcut', 0.0))


def _lead_arc_from(S, T, pts, side, a0):
    """始点S・切る向きT(単位ベクトル)の輪郭に、接線でつながる1/4円弧のリードインを作る。
    pts: 輪郭の点列（向きの判定と、円弧が輪郭を横切らない確認に使う）
    side: 'inside'=輪郭の内側(捨て材) / 'outside'=外側 から入る。
    半径は a0 から始め、輪郭にぶつかるなら半分ずつ小さくする。作れなければ None。"""
    if a0 <= 0 or len(pts) < 3:
        return None
    ccw_contour = signed_area(pts) > 0
    left = (-T[1], T[0])                        # 切る向きの左側
    inside_left = ccw_contour                   # 反時計回りなら内側は左
    want_left = inside_left if side == 'inside' else (not inside_left)
    n = left if want_left else (-left[0], -left[1])
    try:
        from shapely.geometry import LineString
        poly = Polygon(pts)
        if not poly.is_valid:
            poly = poly.buffer(0)
    except Exception:
        return None
    # 円弧の向き: 中心は n 側。n が切る向きの左なら反時計回り
    arc_ccw = want_left
    a = a0
    for _ in range(4):
        cx, cy = S[0] + n[0] * a, S[1] + n[1] * a
        px_, py_ = S[0] + (n[0] - T[0]) * a, S[1] + (n[1] - T[1]) * a   # ピアス位置
        sa = math.degrees(math.atan2(py_ - cy, px_ - cx))
        ea = sa + (90.0 if arc_ccw else -90.0)
        arc = [(cx + a * math.cos(math.radians(sa + (ea - sa) * k / 18)),
                cy + a * math.sin(math.radians(sa + (ea - sa) * k / 18)))
               for k in range(0, 17)]           # 終端(始点S)の手前まで確認
        try:
            ls = LineString(arc)
            ok = poly.contains(ls) if side == 'inside' else not poly.intersects(ls)
        except Exception:
            ok = False
        if ok:
            return {'pierce': (px_, py_), 'cx': cx, 'cy': cy, 'r': a,
                    'sa': sa, 'ea': ea, 'ccw': arc_ccw}
        a *= 0.5
        if a < 0.5:
            break
    return None


def make_lead_arc(path, off_pts, side, p, kerf_delta=None):
    """リードイン「円弧」設定のとき、輪郭の始点に接する円弧リードインを返す。
    off_pts: カーフ補正後の点列（あれば、その始点・向きで作る）
    kerf_delta: 「アークだけの輪郭に解析的カーフ補正」する場合の半径の増減量
    設定が円弧でない・開いた輪郭・作れない場合は None（従来の直線リードイン）。"""
    if p.get('lead_in_type', 'line') != 'arc':
        return None
    a0 = p.get('lead_in_length', 0.0)
    if a0 <= 0 or not path.closed or not path.segments:
        return None
    seg0 = path.segments[0]
    tx, ty = _tangent_at_start(seg0)
    d = math.hypot(tx, ty)
    if kerf_delta is not None and seg0.type == 'arc':
        cx, cy, r, sa, _ea, _ccw = seg0.data
        r2 = r + kerf_delta
        if r2 <= 0:
            return None
        S = (cx + r2 * math.cos(math.radians(sa)), cy + r2 * math.sin(math.radians(sa)))
        pts = path.get_display_points()
    elif off_pts and len(off_pts) >= 3:
        pts = list(off_pts)
        S = pts[0]
        d = 0.0
        for q in pts[1:]:
            dx, dy = q[0] - S[0], q[1] - S[1]
            d = math.hypot(dx, dy)
            if d > 1e-6:
                tx, ty = dx, dy
                break
    else:
        S = seg0.start
        pts = path.get_display_points()
    if d < 1e-9:
        return None
    return _lead_arc_from(S, (tx / d, ty / d), pts, side, a0)


def lead_arc_points(la, step_deg=5.0):
    """リードイン円弧の点列（プレビュー用）。先頭がピアス位置、末尾が輪郭の始点。"""
    n = max(2, int(math.ceil(abs(la['ea'] - la['sa']) / step_deg)))
    out = []
    for i in range(n + 1):
        t = math.radians(la['sa'] + (la['ea'] - la['sa']) * i / n)
        out.append((la['cx'] + la['r'] * math.cos(t), la['cy'] + la['r'] * math.sin(t)))
    return out


def _overcut_points(pts, dist):
    """閉じた点列の始点から、輪郭に沿って dist(mm) 進んだ分の点列を返す（重ね切り用）。"""
    out = []
    rem = dist
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-9:
            continue
        if rem >= L - 1e-9:
            out.append((x1, y1))
            rem -= L
        else:
            t = rem / L
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            rem = 0.0
        if rem <= 1e-9:
            break
    return out


def _emit_overcut_segments(lines, path, cur_pos, overcut, fr, px, py, kd=0.0):
    """閉じた輪郭を一周し終えたあと、始点を越えて overcut(mm) だけ輪郭に沿って重ねて切る。"""
    rem = overcut
    for seg in path.segments:
        if rem <= 1e-6:
            break
        if seg.type == 'line':
            x0, y0 = seg.start
            x1, y1 = seg.end
            L = math.hypot(x1 - x0, y1 - y0)
            if L < 1e-9:
                continue
            if rem >= L:
                ex, ey = x1, y1
                rem -= L
            else:
                t = rem / L
                ex, ey = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
                rem = 0.0
            ex, ey = round(px(ex), 3), round(py(ey), 3)
            lines.append(f'G1 X{ex:.3f} Y{ey:.3f} F{fr}')
            cur_pos = (ex, ey)
        else:
            cx, cy, r, sa, ea, ccw = seg.data
            r += kd
            if r <= 1e-9:
                continue
            dth = ((ea - sa) if ccw else (sa - ea)) % 360.0
            if dth < 1e-9:
                dth = 360.0
            L = r * math.radians(dth)
            if rem >= L:
                new_ea = ea
                rem -= L
            else:
                ang = math.degrees(rem / r)
                new_ea = sa + ang if ccw else sa - ang
                rem = 0.0
            cur_pos = _emit_arc_segment(lines, cur_pos, cx, cy, r, sa, new_ea,
                                        ccw, fr, px, py)
    return cur_pos


def _emit_lead_arc_start(lines, la, fr, pierce, px, py, pierce_z,
                         cool_prev_end, cool_sec):
    """円弧リードインで切り始める（ピアス位置へ移動→着火→円弧で輪郭の始点へ）。
    戻り値は輪郭の始点（丸め済み）。"""
    tx = round(px(la['pierce'][0]), 3)
    ty = round(py(la['pierce'][1]), 3)
    lines.append(f'G0 X{tx:.3f} Y{ty:.3f}')
    _emit_cool_dwell(lines, cool_prev_end, (tx, ty), cool_sec)
    lines.append(TORCH_ON)
    lines.append(f'G4 P{pierce:.3f}')
    if pierce_z > 0:
        _z_down(lines, pierce_z)
    return _emit_arc_segment(lines, (tx, ty), la['cx'], la['cy'], la['r'],
                             la['sa'], la['ea'], la['ccw'], fr, px, py)


def circle_plan_points(plan, step_deg=3.0):
    """円の切り方（_circle_cut_plan の結果）を点列にする（プレビュー用）。
    先頭がピアス位置。"""
    pts = [plan['pierce']]
    for cx, cy, r, sa, ea, _ccw in plan['segs']:
        n = max(2, int(math.ceil(abs(ea - sa) / step_deg)))
        for i in range(1, n + 1):
            t = math.radians(sa + (ea - sa) * i / n)
            pts.append((cx + r * math.cos(t), cy + r * math.sin(t)))
    return pts


def _write_circle_path(lines, plan, fr, pierce, px, py, pierce_z=0.0,
                       cool_prev_end=None, cool_sec=0.0):
    """円の切り方をGコードにする。戻り値は切り終わりの位置。"""
    tx = round(px(plan['pierce'][0]), 3)
    ty = round(py(plan['pierce'][1]), 3)
    lines.append(f'G0 X{tx:.3f} Y{ty:.3f}')
    _emit_cool_dwell(lines, cool_prev_end, (tx, ty), cool_sec)
    lines.append(TORCH_ON)
    lines.append(f'G4 P{pierce:.3f}')
    if pierce_z > 0:
        _z_down(lines, pierce_z)
    cur = (tx, ty)
    for cx, cy, r, sa, ea, ccw in plan['segs']:
        cur = _emit_arc_segment(lines, cur, cx, cy, r, sa, ea, ccw, fr, px, py)
    return cur


def _path_all_arcs(path) -> bool:
    """パスが全てアークセグメントで構成されているか（円・円弧など）"""
    return path.closed and bool(path.segments) and all(
        seg.type == 'arc' for seg in path.segments)


def _arc_kerf_delta(kerf_width: float, is_inner: bool) -> float:
    """アーク用カーフ補正量: 内側(穴)なら縮小、外側なら拡大"""
    return -(kerf_width / 2) if is_inner else (kerf_width / 2)


def _calc_lead_start_arc_kerf(path, kerf_delta: float, is_inner: bool,
                               lead_len: float, ox: float, oy: float):
    """アークカーフ補正パス用のリードイン始点を計算"""
    if lead_len <= 0 or not path.segments:
        return None
    seg0 = path.segments[0]
    cx, cy, r, sa, ea, ccw = seg0.data
    r_new = r + kerf_delta
    if r_new <= 0:
        return None
    sa_r = math.radians(sa)
    sx = cx + r_new * math.cos(sa_r)
    sy = cy + r_new * math.sin(sa_r)
    # 重心 = アーク中心に近似
    dx, dy = cx - sx, cy - sy
    d = math.hypot(dx, dy)
    if d < 1e-10:
        return (sx + ox, sy + oy)
    if is_inner:
        eff = min(lead_len, d * 0.85)
        nx, ny = dx / d * eff, dy / d * eff
    else:
        nx, ny = -dx / d * lead_len, -dy / d * lead_len
    return (sx + nx + ox, sy + ny + oy)


def _emit_arc_segment(lines, cur_pos, cx, cy, r, sa, ea, ccw, fr, px, py,
                       tol=0.001):
    """
    1個のアークセグメントをG2/G3で出力する。
    cur_pos: 直前に実際に出力した(オフセット適用後・丸め済み)座標 (cur_x, cur_y)。
    cx, cy, r, sa, ea: オフセット適用前のローカル円弧パラメータ（角度は度）。
    始点〜中心の距離と終点〜中心の距離の差が tol(mm) を超える場合は
    GRBLのerror:8(円弧誤差超過)を避けるため、G1直線近似にフォールバックする。
    戻り値: 新しい cur_pos
    """
    cur_x, cur_y = cur_pos
    if r <= 1e-9:
        return cur_pos

    if _FORCE_ARC_AS_LINES:
        # A軸をX軸に連動させている場合、G2/G3では追加軸(A)が始点→終点を
        # 直線的にしか追従できずガントリーが歪むため、必ず直線近似にする
        return _emit_arc_as_lines(lines, cur_x, cur_y, cx, cy, r, sa, ea, ccw,
                                   fr, px, py, tol)

    ea_r = math.radians(ea)
    end_x = px(cx + r * math.cos(ea_r))
    end_y = py(cy + r * math.sin(ea_r))
    center_x = px(cx)
    center_y = py(cy)

    # GRBLに実際に送る値（.3fで丸めた値）でI/Jを計算し検証する。
    # GRBLはこの丸め後の値を使って始点〜中心と終点〜中心の距離を比較するため、
    # 丸め前の浮動小数で検証すると誤判定が起きる。
    ix_g = round(center_x - cur_x, 3)
    iy_g = round(center_y - cur_y, 3)
    ex_r = round(end_x, 3)
    ey_r = round(end_y, 3)

    r1 = math.hypot(ix_g, iy_g)                                 # GRBLが計算する始点〜中心
    r2 = math.hypot(ex_r - (cur_x + ix_g), ey_r - (cur_y + iy_g))  # GRBLが計算する終点〜中心

    if r1 > 1e-6 and abs(r1 - r2) <= tol:
        cmd = 'G3' if ccw else 'G2'
        lines.append(
            f'{cmd} X{ex_r:.3f} Y{ey_r:.3f} I{ix_g:.3f} J{iy_g:.3f} F{fr}')
        return (ex_r, ey_r)

    # フォールバック: 円弧誤差が許容値を超えるためG1で細分化して近似する
    return _emit_arc_as_lines(lines, cur_x, cur_y, cx, cy, r, sa, ea, ccw,
                               fr, px, py, tol)


def _emit_arc_as_lines(lines, cur_x, cur_y, cx, cy, r, sa, ea, ccw, fr,
                        px, py, tol=0.001):
    """円弧をG1直線近似に分割して出力するフォールバック処理"""
    sa_r = math.radians(sa)
    ea_r = math.radians(ea)
    if ccw:
        dtheta = ea_r - sa_r
        if dtheta <= 0:
            dtheta += 2 * math.pi
    else:
        dtheta = sa_r - ea_r
        if dtheta <= 0:
            dtheta += 2 * math.pi

    if r <= 1e-9 or dtheta <= 1e-9:
        return (cur_x, cur_y)

    # 弦のサジッタ(sagitta) <= tol になるよう分割数を決定
    ratio = max(0.0, min(1.0, 1 - tol / r))
    max_step = 2 * math.acos(ratio) if ratio < 1.0 else math.pi / 18
    if max_step <= 1e-6:
        max_step = math.pi / 18
    steps = max(2, int(math.ceil(dtheta / max_step)))

    last = (cur_x, cur_y)
    for i in range(1, steps + 1):
        t = sa_r + (dtheta * i / steps) * (1 if ccw else -1)
        x = round(px(cx + r * math.cos(t)), 3)
        y = round(py(cy + r * math.sin(t)), 3)
        lines.append(f'G1 X{x:.3f} Y{y:.3f} F{fr}')
        last = (x, y)
    return last


def _write_arc_kerf_path(lines, path, fr, pierce, lead_in, lead_out,
                          is_inner, px, py, lead_start,
                          pierce_z=0.0, kerf_delta=0.0, cool_prev_end=None, cool_sec=0.0,
                          lead_arc=None, overcut=0.0):
    """
    アークパス専用カーフ補正Gコード生成。
    半径を解析的に ±kerf/2 調整して G2/G3 コマンドを出力。
    Shapely 近似なし → 真円弧のまま滑らかに切断できる。
    円弧誤差がGRBLの許容値を超える場合はG1近似にフォールバックする。
    """
    use_z = pierce_z > 0

    # 最初のセグメントの補正済み始点
    seg0 = path.segments[0]
    cx0, cy0, r0, sa0, _, _ = seg0.data
    r_new0 = r0 + kerf_delta
    if r_new0 <= 0:
        return
    sa0_r = math.radians(sa0)
    start_x = cx0 + r_new0 * math.cos(sa0_r)
    start_y = cy0 + r_new0 * math.sin(sa0_r)

    if lead_arc:
        cur_pos = _emit_lead_arc_start(lines, lead_arc, fr, pierce, px, py,
                                       pierce_z, cool_prev_end, cool_sec)
    elif lead_start is not None:
        lines.append(f'G0 X{lead_start[0]:.3f} Y{lead_start[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, lead_start, cool_sec)  # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)
        lines.append(f'G1 X{px(start_x):.3f} Y{py(start_y):.3f} F{fr}')
    else:
        g0_target = (px(start_x), py(start_y))
        lines.append(f'G0 X{g0_target[0]:.3f} Y{g0_target[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, g0_target, cool_sec)   # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)

    if not lead_arc:
        cur_pos = (round(px(start_x), 3), round(py(start_y), 3))

    # 各アークセグメントを G2/G3 で出力（誤差超過時はG1にフォールバック）
    for seg in path.segments:
        cx, cy, r, sa, ea, ccw = seg.data
        r_new = r + kerf_delta
        if r_new <= 0:
            continue
        cur_pos = _emit_arc_segment(lines, cur_pos, cx, cy, r_new, sa, ea,
                                     ccw, fr, px, py)

    # 重ね切り（始点を越えて輪郭に沿って切る）。やったときはリードアウトは付けない
    if overcut > 0 and path.closed:
        return _emit_overcut_segments(lines, path, cur_pos, overcut, fr, px, py,
                                      kerf_delta)

    # リードアウト
    if lead_out > 0:
        last = path.segments[-1]
        dx, dy = _tangent_at_end(last)
        d = math.hypot(dx, dy)
        if d > 1e-10:
            last_x, last_y = cur_pos
            ex = last_x + dx/d*lead_out
            ey = last_y + dy/d*lead_out
            lines.append(f'G1 X{ex:.3f} Y{ey:.3f} F{fr}')
            return (ex, ey)

    return cur_pos


def _tangent_at_start(seg) -> tuple:
    """セグメント始点での接線ベクトル(未正規化)"""
    if seg.type == 'line':
        return (seg.end[0]-seg.start[0], seg.end[1]-seg.start[1])
    cx, cy, r, sa, ea, ccw = seg.data
    sa_r = math.radians(sa)
    if ccw:
        return (-math.sin(sa_r), math.cos(sa_r))
    else:
        return (math.sin(sa_r), -math.cos(sa_r))


# ======================================================================
# Gコード書き出し
# ======================================================================

def _z_up(lines, dz):
    """現在位置から相対的にZ軸を上昇させる"""
    lines.append('G91')
    lines.append(f'G0 Z{dz:.3f}')
    lines.append('G90')


def _z_down(lines, dz):
    """現在位置から相対的にZ軸を下降させる（切断高さに戻る）"""
    lines.append('G91')
    lines.append(f'G0 Z-{dz:.3f}')
    lines.append('G90')


def _write_offset_path(lines, offset_pts, fr, pierce,
                       lead_in, lead_out, is_inner, px, py, lead_start,
                       pierce_z=0.0, cut_z=0.0, cool_prev_end=None, cool_sec=0.0,
                       lead_arc=None, overcut=0.0):
    sx, sy = offset_pts[0]
    use_z = pierce_z > 0

    if lead_arc:
        _emit_lead_arc_start(lines, lead_arc, fr, pierce, px, py,
                             pierce_z, cool_prev_end, cool_sec)
    elif lead_start is not None:
        lines.append(f'G0 X{lead_start[0]:.3f} Y{lead_start[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, lead_start, cool_sec)  # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)      # 切断高さへ下降
        lines.append(f'G1 X{px(sx):.3f} Y{py(sy):.3f} F{fr}')
    else:
        g0_target = (px(sx), py(sy))
        lines.append(f'G0 X{g0_target[0]:.3f} Y{g0_target[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, g0_target, cool_sec)   # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)

    for pt in offset_pts[1:]:
        lines.append(f'G1 X{px(pt[0]):.3f} Y{py(pt[1]):.3f} F{fr}')

    # 重ね切り（始点を越えて輪郭に沿って切る）。やったときはリードアウトは付けない
    if overcut > 0:
        extra = _overcut_points(offset_pts, overcut)
        for pt in extra:
            lines.append(f'G1 X{px(pt[0]):.3f} Y{py(pt[1]):.3f} F{fr}')
        if extra:
            return (px(extra[-1][0]), py(extra[-1][1]))

    # リードアウト
    if lead_out > 0 and len(offset_pts) >= 2:
        dx = offset_pts[-1][0]-offset_pts[-2][0]
        dy = offset_pts[-1][1]-offset_pts[-2][1]
        d  = math.hypot(dx, dy)
        if d > 1e-10:
            ex = px(offset_pts[-1][0] + dx/d*lead_out)
            ey = py(offset_pts[-1][1] + dy/d*lead_out)
            lines.append(f'G1 X{ex:.3f} Y{ey:.3f} F{fr}')
            return (ex, ey)

    return (px(offset_pts[-1][0]), py(offset_pts[-1][1]))


def _write_original_path(lines, path, fr, pierce,
                         lead_in, lead_out, is_inner, px, py, lead_start,
                         pierce_z=0.0, cut_z=0.0, cool_prev_end=None, cool_sec=0.0,
                         lead_arc=None, overcut=0.0):
    start = path.segments[0].start
    use_z = pierce_z > 0

    if lead_arc:
        cur_pos = _emit_lead_arc_start(lines, lead_arc, fr, pierce, px, py,
                                       pierce_z, cool_prev_end, cool_sec)
    elif lead_start is not None:
        lines.append(f'G0 X{lead_start[0]:.3f} Y{lead_start[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, lead_start, cool_sec)  # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)      # 切断高さへ下降
        lines.append(f'G1 X{px(start[0]):.3f} Y{py(start[1]):.3f} F{fr}')
    else:
        g0_target = (px(start[0]), py(start[1]))
        lines.append(f'G0 X{g0_target[0]:.3f} Y{g0_target[1]:.3f}')
        _emit_cool_dwell(lines, cool_prev_end, g0_target, cool_sec)   # 移動後に残り冷却待機
        lines.append(TORCH_ON)
        lines.append(f'G4 P{pierce:.3f}')
        if use_z:
            _z_down(lines, pierce_z)

    if not lead_arc:
        cur_pos = (round(px(start[0]), 3), round(py(start[1]), 3))

    for seg in path.segments:
        if seg.type == 'line':
            ex = round(px(seg.end[0]), 3)
            ey = round(py(seg.end[1]), 3)
            lines.append(f'G1 X{ex:.3f} Y{ey:.3f} F{fr}')
            cur_pos = (ex, ey)
        elif seg.type == 'arc':
            cx, cy, r, sa, ea, ccw = seg.data
            cur_pos = _emit_arc_segment(lines, cur_pos, cx, cy, r, sa, ea,
                                         ccw, fr, px, py)

    # 重ね切り（始点を越えて輪郭に沿って切る）。やったときはリードアウトは付けない
    if overcut > 0 and path.closed:
        return _emit_overcut_segments(lines, path, cur_pos, overcut, fr, px, py)

    if lead_out > 0:
        dx, dy = _tangent_at_end(path.segments[-1])
        d = math.hypot(dx, dy)
        if d > 1e-10:
            last_x, last_y = cur_pos
            ex = last_x + dx/d*lead_out
            ey = last_y + dy/d*lead_out
            lines.append(f'G1 X{ex:.3f} Y{ey:.3f} F{fr}')
            return (ex, ey)

    return cur_pos


def _tangent_at_end(seg) -> tuple:
    if seg.type == 'line':
        return (seg.end[0]-seg.start[0], seg.end[1]-seg.start[1])
    cx, cy, r, sa, ea, ccw = seg.data
    ea_r = math.radians(ea)
    if ccw:
        return (-math.sin(ea_r), math.cos(ea_r))
    else:
        return (math.sin(ea_r), -math.cos(ea_r))
