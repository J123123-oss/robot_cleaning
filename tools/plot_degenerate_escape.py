#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""画退化退让：现场点 → 0.30 m 短退让 → 重新规划后的可行方向。

用真实围栏与真实判定：
- 退让段用 DEGENERATE_ESCAPE_CLEARANCE_M = 0.05 判定
- 退让终点必须恢复到 geofence_recovery_clearance_m = 0.15
- 重新规划阶段用 24 个方向 × 2 m 探测（2 m 只是探测/预算长度）
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon as MplPolygon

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
sys.path.insert(0, str(ROOT / "src/rtk_nav/test"))
import test_degenerate_escape as harness  # noqa: E402
from rtk_nav.geofence_geometry import (  # noqa: E402
    segment_allowed_with_clearance,
    utm_to_latlon,
)

OUT = ROOT / "docs/images/degenerate_escape_1537.png"
REQ = 0.15
SMALL = 0.05

node = harness._make_node()
plan = node._plan_degenerate_escape()
stop = node.latlon_to_utm(harness.STOP_LAT, harness.STOP_LON)
end_lon, end_lat = plan["latlon"]
end = node.latlon_to_utm(end_lat, end_lon)
payload = node.geofence_payload

print(f"退让：{plan['bearing']:.0f}° {plan['distance']:.2f} m")
print(f"起点余量 {harness._clearance(node, harness.STOP_LON, harness.STOP_LAT):.3f} m")
print(f"终点余量 {harness._clearance(node, end_lon, end_lat):.3f} m")


def fan(point, radius=2.0, step=15):
    rows = []
    for deg in range(0, 360, step):
        a = math.radians(deg)
        tgt = (point[0] + radius*math.sin(a), point[1] + radius*math.cos(a))
        rows.append((deg, tgt, segment_allowed_with_clearance(point, tgt, payload, REQ)))
    return rows


fan_stop = fan(stop)
fan_end = fan(end)
ok_stop = sum(1 for *_x, ok in fan_stop if ok)
ok_end = sum(1 for *_x, ok in fan_end if ok)

fig, axes = plt.subplots(1, 2, figsize=(15.4, 7.2), dpi=150)


def base(ax, center, zoom):
    for a in payload.get("areas", []):
        ax.add_patch(MplPolygon([tuple(p) for p in a["boundary_utm"]], closed=True,
                                facecolor="#dbe9ff", edgecolor="#33506f", lw=1.5, zorder=1))
    for b in payload.get("bridges", []):
        for c in b.get("corridors_utm", []):
            ax.add_patch(MplPolygon([tuple(p) for p in c], closed=True,
                                    facecolor="#ffd9a8", edgecolor="#c07f2a",
                                    lw=0.8, alpha=0.5, zorder=2))
    ax.set_xlim(center[0] - zoom, center[0] + zoom)
    ax.set_ylim(center[1] - zoom*0.72, center[1] + zoom*0.72)
    ax.set_aspect("equal")
    ax.grid(alpha=0.25)
    ax.set_xlabel("UTM Easting (m)")
    ax.set_ylabel("UTM Northing (m)")


# 左：退让动作
ax = axes[0]
base(ax, stop, 2.4)
ax.add_patch(plt.Circle(stop, REQ, facecolor="none", edgecolor="#b00000",
                        lw=1.4, ls="--", zorder=4))
ax.add_patch(plt.Circle(end, REQ, facecolor="none", edgecolor="#1f9d55",
                        lw=1.4, ls="--", zorder=4))
ax.annotate("", xy=end, xytext=stop,
            arrowprops=dict(arrowstyle="-|>", color="#1f9d55", lw=3.2), zorder=6)
ax.plot(*stop, marker="X", ms=15, color="#c00000", mec="white", mew=1.4, zorder=7)
ax.plot(*end, marker="o", ms=9, color="#1f9d55", mec="white", mew=1.2, zorder=7)
ax.annotate(f"退让 {plan['distance']:.2f} m\n方位 {plan['bearing']:.0f}°",
            xy=((stop[0]+end[0])/2, (stop[1]+end[1])/2), textcoords="offset points",
            xytext=(12, 14), fontsize=10.5, color="#137a3c", weight="bold")
ax.annotate(f"起点余量 {harness._clearance(node, harness.STOP_LON, harness.STOP_LAT):.2f} m\n"
            f"< 需要 {REQ:.2f} m",
            xy=stop, textcoords="offset points", xytext=(-118, -34), fontsize=9.5,
            color="#c00000")
ax.annotate(f"终点余量 {harness._clearance(node, end_lon, end_lat):.2f} m\n"
            f"≥ {REQ:.2f} m，可重新规划",
            xy=end, textcoords="offset points", xytext=(10, -40), fontsize=9.5,
            color="#137a3c")
ax.set_title("A. 退化退让：0.30~0.50 m 短退让（该段判定只用 0.05 m 余量）", fontsize=12)
ax.annotate("红色虚线圆 = 判定所需的 0.15 m 余量\n绿色虚线圆 = 退让后满足余量",
            xy=(0.015, 0.03), xycoords="axes fraction", fontsize=9,
            bbox=dict(boxstyle="round,pad=0.35", fc="#fffbe6", ec="#c9a227"))

# 右：退让前后可行方向对比
ax = axes[1]
base(ax, end, 4.2)
for deg, tgt, ok in fan_end:
    ax.plot([end[0], tgt[0]], [end[1], tgt[1]],
            color="#1f9d55" if ok else "#c00000", lw=2.2 if ok else 1.0,
            alpha=0.9 if ok else 0.5, zorder=5, solid_capstyle="round")
ax.plot(*end, marker="o", ms=10, color="#1f9d55", mec="white", mew=1.2, zorder=7)
ax.set_title(f"B. 从退让终点重新规划：24 个方向中 {ok_end} 个可行", fontsize=12)
ax.annotate(f"同一套判定：\n退让前 {ok_stop}/24 可行\n退让后 {ok_end}/24 可行\n"
            f"（2 m 只是探测/预算长度，真跑时按收敛即停）",
            xy=(0.015, 0.03), xycoords="axes fraction", fontsize=9.5,
            bbox=dict(boxstyle="round,pad=0.35", fc="#fffbe6", ec="#c9a227"))

fig.suptitle("2026-12-09 15:36 现场点：退让前 0/24 全被拒，短退让后重新具备可行方向",
             fontsize=13.5)
fig.tight_layout(rect=(0, 0, 1, 0.94))
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, bbox_inches="tight")
print("wrote", OUT)
print(f"可行方向：退让前 {ok_stop}/24，退让后 {ok_end}/24")
