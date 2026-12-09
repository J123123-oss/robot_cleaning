#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""画出 15:36:47 停机点为什么几何上无解。

用真实围栏与真实判定函数（geofence_geometry），不是示意图：
- 允许区 = 15-94-143-92 区域 + 各桥架走廊
- 0.15 m 余量带 = 区域多边形与其内缩 0.15 m 之间的环带
- 候选方向 = 以停机点为起点、2 m 长的 24 个方向，逐个用
  segment_allowed_with_clearance(..., 0.15) 判定
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.path import Path as MPath
from matplotlib.patches import PathPatch, Polygon as MplPolygon

for _font in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"):
    if Path(_font).exists():
        font_manager.fontManager.addfont(_font)
        plt.rcParams["font.sans-serif"] = [
            font_manager.FontProperties(fname=_font).get_name()
        ]
        break
plt.rcParams["axes.unicode_minus"] = False

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/rtk_nav"))
from rtk_nav.geofence_geometry import (  # noqa: E402
    expand_convex_polygon,
    load_geofence_payload,
    _point_has_union_clearance,
    segment_allowed_with_clearance,
)

FENCE = ROOT / "src/rtk_nav/rtk_nav/cleaning_path/010-Silo-Slope.fence.json"
OUT = ROOT / "docs/images/geofence_block_1537.png"
A_, F_, K0, E0 = 6378137.0, 1 / 298.257223563, 0.9996, 500000.0


def utm(lat, lon, zone=49):
    e2 = 2 * F_ - F_ * F_
    ep2 = e2 / (1 - e2)
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    phi, lam = math.radians(lat), math.radians(lon)
    N = A_ / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    T, C = math.tan(phi) ** 2, ep2 * math.cos(phi) ** 2
    A = math.cos(phi) * (lam - lon0)
    M = A_ * ((1 - e2/4 - 3*e2**2/64) * phi - (3*e2/8 + 3*e2**2/32) * math.sin(2*phi)
              + (15*e2**2/256) * math.sin(4*phi) - (35*e2**3/3072) * math.sin(6*phi))
    east = K0 * N * (A + (1-T+C)*A**3/6 + (5-18*T+T**2+72*C-58*ep2)*A**5/120) + E0
    north = K0 * (M + N*math.tan(phi)*(A**2/2 + (5-T+9*C+4*C**2)*A**4/24
                                       + (61-58*T+T**2+600*C-330*ep2)*A**6/720))
    return east, north


def signed_area(poly):
    return 0.5 * sum(poly[i][0]*poly[(i+1) % len(poly)][1]
                     - poly[(i+1) % len(poly)][0]*poly[i][1] for i in range(len(poly)))


def _line_intersection(p1, d1, p2, d2):
    den = d1[0]*d2[1] - d1[1]*d2[0]
    t = ((p2[0]-p1[0])*d2[1] - (p2[1]-p1[1])*d2[0]) / den
    return (p1[0] + d1[0]*t, p1[1] + d1[1]*t)


def inset_polygon(poly, dist):
    """凸多边形向内平行偏移 dist（米）。"""
    p = list(poly) if signed_area(poly) > 0 else list(reversed(poly))
    n = len(p)
    edges = []
    for i in range(n):
        a, b = p[i], p[(i+1) % n]
        dx, dy = b[0]-a[0], b[1]-a[1]
        L = math.hypot(dx, dy)
        nx, ny = -dy/L, dx/L          # CCW 多边形的内法向
        edges.append(((a[0]+nx*dist, a[1]+ny*dist), (dx, dy)))
    return [_line_intersection(edges[i-1][0], edges[i-1][1],
                               edges[i][0], edges[i][1]) for i in range(n)]


def band_patch(outer, inner, **kw):
    """外多边形与内缩多边形之间的环带（nonzero 填充规则挖洞）。"""
    o = list(outer) if signed_area(outer) > 0 else list(reversed(outer))
    i = list(inner) if signed_area(inner) < 0 else list(reversed(inner))
    verts = o + [o[0]] + i + [i[0]]
    codes = ([MPath.MOVETO] + [MPath.LINETO] * (len(o) - 1) + [MPath.CLOSEPOLY]
             + [MPath.MOVETO] + [MPath.LINETO] * (len(i) - 1) + [MPath.CLOSEPOLY])
    return PathPatch(MPath(verts, codes), **kw)


payload = load_geofence_payload(str(FENCE))
STOP = utm(35.6825694, 111.4711056)
WP12 = utm(35.68270216, 111.47111202)
WP13 = utm(35.68257701, 111.47109875)
WP104 = utm(35.68271607, 111.47098062)
REQ = 0.15


def clearance_level(point):
    lo, hi = 0.0, 2.0
    if not _point_has_union_clearance(point, payload, lo):
        return 0.0
    for _ in range(8):
        mid = (lo + hi) / 2.0
        lo, hi = (mid, hi) if _point_has_union_clearance(point, payload, mid) else (lo, mid)
    return lo


def fan(point, radius=2.0, step_deg=15):
    rows = []
    for deg in range(0, 360, step_deg):
        a = math.radians(deg)
        end = (point[0] + radius*math.sin(a), point[1] + radius*math.cos(a))
        rows.append((deg, end, segment_allowed_with_clearance(point, end, payload, REQ)))
    return rows


ux = WP13[0] - STOP[0]
uy = WP13[1] - STOP[1]
L = math.hypot(ux, uy)
REF = (STOP[0] + ux/L*0.9, STOP[1] + uy/L*0.9)   # 同一处向内 0.9 m
stop_clear, ref_clear = clearance_level(STOP), clearance_level(REF)
fan_stop, fan_ref = fan(STOP), fan(REF)
ok_stop = sum(1 for *_x, ok in fan_stop if ok)
ok_ref = sum(1 for *_x, ok in fan_ref if ok)
seg_target = segment_allowed_with_clearance(STOP, WP104, payload, REQ)
print(f"停机点余量 {stop_clear:.3f} m（需要 ≥{REQ:.2f} m）")
print(f"对照点余量 {ref_clear:.3f} m")
print(f"可行方向：停机点 {ok_stop}/{len(fan_stop)}，对照点 {ok_ref}/{len(fan_ref)}")
print(f"停机点→目标航点 直线可行={seg_target}")

fig, axes = plt.subplots(1, 2, figsize=(15.5, 7.4), dpi=150)


def draw(ax, title, point, rows, clear, okcount, note, zoom):
    for a in payload.get("areas", []):
        poly = [tuple(p) for p in a["boundary_utm"]]
        ax.add_patch(MplPolygon(poly, closed=True, facecolor="#dbe9ff",
                                edgecolor="#33506f", lw=1.6, alpha=1.0, zorder=1))
    for b in payload.get("bridges", []):
        for c in b.get("corridors_utm", []):
            ax.add_patch(MplPolygon([tuple(p) for p in c], closed=True,
                                    facecolor="#ffd9a8", edgecolor="#c07f2a",
                                    lw=0.8, alpha=0.5, zorder=2))
    for a in payload.get("areas", []):
        poly = [tuple(p) for p in a["boundary_utm"]]
        inner = inset_polygon(poly, REQ)
        ax.add_patch(band_patch(poly, inner, facecolor="#e8342a", alpha=0.42,
                                edgecolor="none", zorder=3))
        ax.plot([p[0] for p in inner] + [inner[0][0]],
                [p[1] for p in inner] + [inner[0][1]],
                color="#b00000", lw=1.2, ls="--", zorder=4)
    for deg, end, ok in rows:
        ax.plot([point[0], end[0]], [point[1], end[1]],
                color="#1f9d55" if ok else "#c00000",
                lw=2.4 if ok else 1.2, alpha=0.95 if ok else 0.6, zorder=4,
                solid_capstyle="round")
    ax.plot([WP12[0], WP13[0]], [WP12[1], WP13[1]], color="#111111", lw=2.4, zorder=5)
    ax.plot([point[0], WP104[0]], [point[1], WP104[1]], color="#7a00a8", lw=1.6,
            ls="-.", zorder=5)
    ax.plot(point[0], point[1], marker="X", ms=16, color="#c00000", mec="white",
            mew=1.6, zorder=7)
    ax.annotate(f"余量 {clear:.2f} m", (point[0], point[1]),
                textcoords="offset points", xytext=(10, -18), fontsize=10.5,
                color="#c00000", weight="bold")
    ax.set_xlim(point[0] - zoom, point[0] + zoom)
    ax.set_ylim(point[1] - zoom * 0.72, point[1] + zoom * 0.72)
    ax.set_aspect("equal")
    ax.set_title(f"{title}\n2 m 候选段可行 {okcount}/{len(rows)}", fontsize=12.5)
    ax.set_xlabel("UTM Easting (m)")
    ax.set_ylabel("UTM Northing (m)")
    ax.grid(alpha=0.25)
    ax.annotate(note, xy=(0.015, 0.03), xycoords="axes fraction", fontsize=9.5,
                bbox=dict(boxstyle="round,pad=0.4", fc="#fffbe6", ec="#c9a227"))


draw(axes[0], "A. 现场停机点（15:36:47，bridge-16-15-end_mid）", STOP, fan_stop,
     stop_clear, ok_stop,
     f"停机点在红色 0.15 m 余量带内（{stop_clear:.2f} m）\n"
     f"候选段的第一点就过不了余量判定\n→ 24 个方向全部被拒，与朝向无关",
     3.6)
draw(axes[1], "B. 同一点向内移 0.9 m（对照，仅用于说明）", REF, fan_ref,
     ref_clear, ok_ref,
     f"余量 {ref_clear:.2f} m ≥ 0.15 m\n同一套判定立刻出现可行方向\n"
     f"→ 卡死的是位置，不是算法找不到方向",
     3.6)

handles = [
    plt.Line2D([], [], color="#c00000", lw=1.2, label="被拒的 2 m 候选段"),
    plt.Line2D([], [], color="#1f9d55", lw=2.4, label="可行的 2 m 候选段"),
    plt.Rectangle((0, 0), 1, 1, fc="#e8342a", alpha=0.42, label="0.15 m 余量带（禁区）"),
    plt.Line2D([], [], color="#b00000", ls="--", lw=1.2, label="向内收 0.15 m 的判定线"),
    plt.Rectangle((0, 0), 1, 1, fc="#dbe9ff", ec="#33506f", label="15-94-143-92 允许区"),
    plt.Rectangle((0, 0), 1, 1, fc="#ffd9a8", ec="#c07f2a", label="桥架走廊"),
    plt.Line2D([], [], color="#111111", lw=2.4, label="已走的 12→13 航段"),
    plt.Line2D([], [], color="#7a00a8", ls="-.", lw=1.6, label="停机点→目标104（19.85 m，被判不可行）"),
]
fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=9.5, frameon=True)
fig.suptitle("为什么 15:36:47 之后所有恢复路线都不可行（真实围栏 + 真实判定函数）",
             fontsize=13.5)
fig.tight_layout(rect=(0, 0.09, 1, 0.94))
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, bbox_inches="tight")
print("wrote", OUT)
