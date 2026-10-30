"""
Kerf width compensation using polygon offsetting (Shapely).

outer contour (not nested inside another path): torch travels OUTSIDE → expand by kerf/2
inner contour / hole (nested inside another path): torch travels INSIDE → shrink by kerf/2

Nesting is determined spatially (centroid containment) rather than by winding direction,
because DXF files do not guarantee a consistent winding convention.
"""
from shapely.geometry import Polygon
from typing import List, Optional, Tuple

# オフセット(buffer)で角を丸める細かさ（1/4円あたりの分割数）。
# 128だと文字のような頂点の多い図形で0.01mm級の線分が大量にでき、シリアル送信が
# 追いつかず切断中にカクつく。16でも弦の誤差は約0.001mmで切断には影響しない。
BUFFER_RESOLUTION = 16


def _build_poly(path, resolution: int = 128) -> Optional[Polygon]:
    pts = path.get_display_points(resolution=resolution)
    if len(pts) < 3:
        return None
    if pts[0] != pts[-1]:
        pts = list(pts) + [pts[0]]
    try:
        poly = Polygon(pts)
    except Exception:
        return None
    if not poly.is_valid:
        poly = poly.buffer(0)
    if poly.is_empty or poly.area < 1e-6:
        return None
    return poly


def compute_path_types(paths) -> List[bool]:
    """
    Determine inner/outer for each path using spatial nesting.

    Returns a list of booleans: True = inner (hole), False = outer.

    Detection method:
    1. Centroid containment combined with area comparison (robust to both
       concentric shapes sharing the same centroid, and to floating-point
       imprecision near corners that breaks strict full-polygon containment)
    2. Bounding-box containment fallback (handles open/invalid outer boundary)
    """
    polys = [_build_poly(p, resolution=64) if p.closed else None for p in paths]
    areas = [poly.area if poly is not None else 0.0 for poly in polys]

    # バウンディングボックスを全パスで計算（open pathも含む）
    bboxes = []
    for path in paths:
        pts = path.get_display_points()
        if pts:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            bboxes.append((min(xs), min(ys), max(xs), max(ys)))
        else:
            bboxes.append(None)

    result = []
    for i, poly in enumerate(polys):
        if poly is None:
            result.append(False)
            continue

        # ── 方法1: 重心の内包チェック + 面積比較 ──────────────
        # 重心点だけで判定すると、同心円のように複数パスの重心が
        # 一致するケースで大小関係を区別できず深さが壊れる。
        # 一方、ポリゴン全体の厳密な内包だけで判定すると、円弧を
        # 線分近似した際の微小な誤差で角付近の穴を誤判定すること
        # があるため、自分より面積の大きいポリゴンに限定して
        # 重心が含まれるかで判定する。
        centroid = poly.centroid
        depth = sum(
            1 for j, other in enumerate(polys)
            if j != i and other is not None
            and areas[j] > areas[i] and other.contains(centroid)
        )

        # ── 方法2: バウンディングボックス内包フォールバック ───
        # 外枠が閉じていない・ポリゴン構築失敗の場合に使用
        if depth == 0 and bboxes[i] is not None:
            xi1, yi1, xi2, yi2 = bboxes[i]
            for j, bb in enumerate(bboxes):
                if j == i or bb is None:
                    continue
                # path j の bbox が path i の bbox を完全に包んでいるか
                if bb[0] < xi1 and bb[1] < yi1 and bb[2] > xi2 and bb[3] > yi2:
                    depth += 1

        result.append(depth % 2 == 1)
    return result


def compute_offset_points(
    path,
    kerf_width: float,
    is_inner: Optional[bool] = None,
    resolution: int = 128,
) -> Optional[List[Tuple[float, float]]]:
    """
    Compute kerf-compensated toolpath.

    is_inner: True = hole (shrink), False = outer (expand).
              If None, falls back to winding-direction detection.

    Returns list of (x, y) tuples for the offset path, or None if not
    applicable (open path, zero kerf, or degenerate geometry).
    """
    if not path.closed or kerf_width <= 0:
        return None

    poly = _build_poly(path, resolution=resolution)
    if poly is None:
        return None

    if is_inner is None:
        pts = path.get_display_points()
        is_inner = signed_area(pts) > 0

    offset_dist = -(kerf_width / 2) if is_inner else (kerf_width / 2)

    try:
        offset_poly = poly.buffer(
            offset_dist,
            resolution=min(resolution, BUFFER_RESOLUTION),
            join_style=1,       # round joins (アーク形状を保持)
        )
    except Exception:
        return None

    if offset_poly.is_empty:
        return None

    if offset_poly.geom_type == 'MultiPolygon':
        offset_poly = max(offset_poly.geoms, key=lambda g: g.area)

    if offset_poly.geom_type != 'Polygon':
        return None

    return list(offset_poly.exterior.coords)


def signed_area(pts: List[Tuple[float, float]]) -> float:
    """Shoelace formula. Positive = CCW, Negative = CW."""
    n = len(pts)
    if n < 3:
        return 0.0
    return sum(
        pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1]
        for i in range(n)
    ) / 2.0


def is_inner_contour(pts: List[Tuple[float, float]]) -> bool:
    """Winding-direction fallback (CCW = hole). Prefer compute_path_types() when possible."""
    return signed_area(pts) > 0


def contour_label(pts: List[Tuple[float, float]], closed: bool) -> str:
    if not closed:
        return '開路'
    return '内側(穴)' if is_inner_contour(pts) else '外側'
