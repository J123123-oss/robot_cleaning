#!/usr/bin/env python3
"""Generate an interactive HTML map from one or more robot run logs.

The page shows the recorded route points, the geofence, the travelled track,
and numbered PAUSE / fault markers.  Date and route filters are generated
from the logs.  The page uses UTM metres and shows only the track, expected
routes and geofence; no drawing background or affine calibration is used.

Leaflet is vendored under tools/nav_preview/vendor/leaflet so the page works
fully offline (including on static hosting with no external CDN); all log data
is embedded in the HTML file.  The generated page defaults to
tools/nav_preview/nav_track.html.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Iterable

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parent
CLEANING_PATH = REPO_ROOT / "src" / "rtk_nav" / "rtk_nav" / "cleaning_path"
DEFAULT_OUTPUT = TOOLS_DIR / "nav_preview" / "nav_track.html"
LEAFLET_DIR = TOOLS_DIR / "nav_preview" / "vendor" / "leaflet"
sys.path.insert(0, str(TOOLS_DIR))
sys.path.insert(0, str(REPO_ROOT / "src" / "rtk_nav"))
sys.path.insert(0, str(REPO_ROOT / "src" / "rtk_nav" / "rtk_nav"))

import geofence_geometry  # noqa: E402

LOCAL_TZ = timezone(timedelta(hours=8))
ZONE = 49
UNKNOWN_ROUTE = "未识别路线"
RUN_GAP_SEC = 300.0

ROUTE_PALETTE = [
    "#1d4ed8", "#b45309", "#047857", "#b91c1c", "#6d28d9", "#0e7490",
    "#a16207", "#be185d", "#4d7c0f", "#7c2d12", "#4338ca", "#065f46",
]

EPOCH_RE = re.compile(r"\[(\d{9,}(?:\.\d+)?)\]")
SNAPSHOT_RE = re.compile(
    r"\[状态快照\]\s+([A-Z_]+)/([A-Z_]+)(?:\(([^)]*)\))?.*?"
    r"pos=([\d.]+),([\d.]+)(?:\s+yaw=([-\d.]+))?"
)
NAV_HEARTBEAT_RE = re.compile(
    r"\[导航心跳\]\s+state=([A-Z_]+).*?pos=\(([\d.]+),([\d.]+)\)"
)
CHASSIS_HEARTBEAT_RE = re.compile(
    r"\[底盘心跳\]\s+([A-Z_]+)/([A-Z_]+)(?:\(([^)]*)\))?.*?pos=([\d.]+),([\d.]+)"
)
PAUSE_TRANSITION_RE = re.compile(
    r"\[RTKNavStatus\]\s+(自动恢复暂停|人工介入暂停):\s*([^，,\s]+)"
)
FENCE_LOAD_RE = re.compile(r"\[电子围栏\]\s+已加载\s+(\S+\.fence\.json)")
ROUTE_LOAD_RE = re.compile(r"成功加载路径文件:\s*(\S+\.txt)")
ROUTE_ID_RE = re.compile(r"已发布当前路径ID:\s*([^\s,，]+)")
ROUTE_CHANGE_RE = re.compile(r"已发布路径切换指令:\s*([^,\s]+)\s*->")
ROUTE_FIELD_RE = re.compile(r"(?:^|\s)route=([^:\s]+):")
OUTSIDE_RE = re.compile(
    r"新可信定位在允许区域外：.*?car_center=\(([\d.]+),([\d.]+)\)"
)
FAULT_RE = re.compile(r"(?:上报故障码|收到越界故障码):?\s*1024|收到越界故障码1024")


@dataclass
class Sample:
    t: float
    lon: float
    lat: float
    state: str = ""
    sub: str = ""
    reason: str = ""
    yaw: float | None = None
    source: str = ""
    route: str = ""
    date: str = ""
    log: str = ""


@dataclass
class Event:
    t: float
    kind: str
    reason: str = ""
    lon: float | None = None
    lat: float | None = None
    route: str = ""
    date: str = ""


@dataclass
class Pause:
    id: int
    reason: str
    start: float
    end: float
    lon: float
    lat: float
    state: str = ""
    reasons: list[str] = field(default_factory=list)
    route: str = ""
    date: str = ""


@dataclass
class ParsedLog:
    log_name: str = ""
    samples: list[Sample] = field(default_factory=list)
    transitions: list[Event] = field(default_factory=list)
    outside: list[Event] = field(default_factory=list)
    faults: list[Event] = field(default_factory=list)
    fence_loads: list[tuple[float, str]] = field(default_factory=list)
    route_loads: list[tuple[float, str]] = field(default_factory=list)


def parse_time_arg(value: str | None) -> float | None:
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        pass
    text = value.strip().replace("T", " ")
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M", "%m-%d %H:%M:%S"):
        try:
            dt = datetime.strptime(text, fmt)
            if fmt.startswith("%m"):
                dt = dt.replace(year=datetime.now(LOCAL_TZ).year)
            return dt.replace(tzinfo=LOCAL_TZ).timestamp()
        except ValueError:
            continue
    raise ValueError(f"无法解析时间: {value}")


def parse_log(path: Path, time_from: float | None, time_to: float | None) -> ParsedLog:
    parsed = ParsedLog(log_name=path.name)
    current_route = ""
    last_lon: float | None = None
    last_lat: float | None = None
    with path.open(encoding="utf-8", errors="ignore") as fh:
        for raw in fh:
            m_time = EPOCH_RE.search(raw)
            t = float(m_time.group(1)) if m_time else None
            if t is not None and not _in_range(t, time_from, time_to):
                continue

            line_route = ""
            m = ROUTE_ID_RE.search(raw) or ROUTE_CHANGE_RE.search(raw)
            if m:
                line_route = _clean_route_id(m.group(1))
            m = ROUTE_LOAD_RE.search(raw)
            if m:
                parsed.route_loads.append((float(t), m.group(1)))
                line_route = _clean_route_id(Path(m.group(1)).stem) or line_route
            m_field = ROUTE_FIELD_RE.search(raw)
            if m_field and not line_route:
                line_route = _clean_route_id(m_field.group(1))

            m = SNAPSHOT_RE.search(raw)
            if m:
                sample = Sample(
                    t=float(t),
                    state=m.group(1),
                    sub=m.group(2),
                    reason=(m.group(3) or "").strip(),
                    lon=float(m.group(4)),
                    lat=float(m.group(5)),
                    yaw=float(m.group(6)) if m.group(6) else None,
                    source="snapshot",
                    route=line_route or current_route,
                    date=format_date(float(t)),
                    log=path.name,
                )
                parsed.samples.append(sample)
                last_lon, last_lat = sample.lon, sample.lat
            else:
                m = NAV_HEARTBEAT_RE.search(raw)
                if m:
                    sample = Sample(
                        t=float(t), state=m.group(1), lon=float(m.group(2)),
                        lat=float(m.group(3)), source="nav_heartbeat",
                        route=line_route or current_route,
                        date=format_date(float(t)), log=path.name,
                    )
                    parsed.samples.append(sample)
                    last_lon, last_lat = sample.lon, sample.lat
                else:
                    m = CHASSIS_HEARTBEAT_RE.search(raw)
                    if m:
                        sample = Sample(
                            t=float(t), state=m.group(1), sub=m.group(2),
                            reason=(m.group(3) or "").strip(),
                            lon=float(m.group(4)), lat=float(m.group(5)),
                            source="chassis_heartbeat",
                            route=line_route or current_route,
                            date=format_date(float(t)), log=path.name,
                        )
                        parsed.samples.append(sample)
                        last_lon, last_lat = sample.lon, sample.lat

            if line_route:
                current_route = line_route

            event_route = line_route or current_route
            event_date = format_date(float(t)) if t is not None else ""
            m = PAUSE_TRANSITION_RE.search(raw)
            if m and t is not None:
                parsed.transitions.append(Event(
                    t=float(t), kind=m.group(1), reason=m.group(2),
                    lon=last_lon, lat=last_lat,
                    route=event_route, date=event_date,
                ))
            m = OUTSIDE_RE.search(raw)
            if m and t is not None:
                parsed.outside.append(Event(
                    t=float(t), kind="outside",
                    lon=float(m.group(1)), lat=float(m.group(2)),
                    route=event_route, date=event_date,
                ))
            if t is not None and FAULT_RE.search(raw):
                parsed.faults.append(Event(
                    t=float(t), kind="1024", lon=last_lon, lat=last_lat,
                    route=event_route, date=event_date,
                ))
            m = FENCE_LOAD_RE.search(raw)
            if m and t is not None:
                parsed.fence_loads.append((float(t), m.group(1)))

    parsed.samples = _dedupe_samples(parsed.samples)
    parsed.transitions = _dedupe_events(parsed.transitions)
    parsed.outside = _dedupe_events(parsed.outside)
    parsed.faults = _dedupe_events(parsed.faults)
    _backfill_route(parsed.samples)
    return parsed


def _clean_route_id(value: str) -> str:
    text = (value or "").strip().strip("\"'")
    if text.lower().endswith(".txt"):
        text = text[:-4]
    if text in ("", "-", "None", "none"):
        return ""
    return text


def _backfill_route(samples: list[Sample]) -> None:
    """Give leading samples the first route seen in the log.

    Logs may start with an idle snapshot before the route identifier is
    published; the vehicle is already parked on that route, so tagging the
    leading samples keeps the track and filters continuous.
    """
    first = next((sample.route for sample in samples if sample.route), "")
    if not first:
        return
    for sample in samples:
        if sample.route:
            break
        sample.route = first


def _in_range(t: float, start: float | None, end: float | None) -> bool:
    if start is not None and t < start:
        return False
    if end is not None and t > end:
        return False
    return True


def _dedupe_samples(samples: Iterable[Sample]) -> list[Sample]:
    priority = {"snapshot": 3, "chassis_heartbeat": 2, "nav_heartbeat": 1}
    best: dict[tuple, Sample] = {}
    for sample in samples:
        if not _valid_lonlat(sample.lon, sample.lat):
            continue
        key = (round(sample.t, 2), round(sample.lon, 7), round(sample.lat, 7))
        current = best.get(key)
        if current is None or priority.get(sample.source, 0) > priority.get(
            current.source, 0
        ):
            best[key] = sample
    return sorted(best.values(), key=lambda item: item.t)


def _dedupe_events(events: Iterable[Event]) -> list[Event]:
    best: dict[tuple, Event] = {}
    for event in events:
        key = (round(event.t, 1), event.kind, event.reason)
        best.setdefault(key, event)
    return sorted(best.values(), key=lambda item: item.t)


def _valid_lonlat(lon: float, lat: float) -> bool:
    return math.isfinite(lon) and math.isfinite(lat) and 100 < lon < 130 and 20 < lat < 50


def build_pauses(parsed: ParsedLog) -> list[Pause]:
    """Group consecutive PAUSE samples into one entry-position episode.

    State snapshots are sparse (typically 2s, sometimes 30s when only chassis
    heartbeats are logged), so a 35s gap is still treated as the same stop.
    A non-pause sample closes the episode.
    """
    episodes: list[dict] = []
    current: dict | None = None
    for sample in parsed.samples:
        is_pause = sample.sub == "PAUSE" or sample.state == "PAUSE"
        if is_pause:
            reason = sample.reason or ""
            if current is None or sample.t - current["last"] > 35.0:
                current = {
                    "start": sample.t,
                    "last": sample.t,
                    "lon": sample.lon,
                    "lat": sample.lat,
                    "state": f"{sample.state}/{sample.sub}",
                    "reasons": [],
                    "route": sample.route,
                    "date": sample.date,
                }
                episodes.append(current)
            current["last"] = sample.t
            if reason and reason not in current["reasons"]:
                current["reasons"].append(reason)
        else:
            current = None

    for transition in parsed.transitions:
        if transition.lon is None or transition.lat is None:
            continue
        covered = any(
            item["start"] - 5.0 <= transition.t <= item["last"] + 5.0
            for item in episodes
        )
        if covered:
            continue
        episodes.append({
            "start": transition.t,
            "last": transition.t + 1.0,
            "lon": transition.lon,
            "lat": transition.lat,
            "state": transition.kind,
            "reasons": [transition.reason],
            "route": transition.route,
            "date": transition.date,
        })

    episodes.sort(key=lambda item: item["start"])
    merged: list[dict] = []
    for item in episodes:
        if merged and item["start"] - merged[-1]["last"] <= 10.0:
            merged[-1]["last"] = max(merged[-1]["last"], item["last"])
            for reason in item["reasons"]:
                if reason not in merged[-1]["reasons"]:
                    merged[-1]["reasons"].append(reason)
        else:
            merged.append(item)

    pauses: list[Pause] = []
    for index, item in enumerate(merged, 1):
        reasons = item["reasons"]
        pauses.append(Pause(
            id=index,
            reason=reasons[0] if reasons else "PAUSE",
            start=item["start"],
            end=max(item["last"], item["start"] + 1.0),
            lon=item["lon"],
            lat=item["lat"],
            state=item["state"],
            reasons=list(reasons),
            route=item.get("route", ""),
            date=item.get("date", ""),
        ))
    return pauses


def parse_route(path: Path) -> list[tuple[int, float, float, float]]:
    return parse_route_text(path.read_text(encoding="utf-8", errors="ignore"))


def parse_route_text(text):
    points: list[tuple[int, float, float, float]] = []
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split(",")
        if len(fields) != 4:
            continue
        try:
            points.append((
                int(fields[0]), float(fields[1]), float(fields[2]), float(fields[3])
            ))
        except ValueError:
            continue
    return points


class Projector:
    """Convert WGS84 / UTM into Leaflet-friendly local coordinates."""

    def __init__(self, payload: dict | None):
        self.origin_e = 0.0
        self.origin_n = 0.0
        self.zone = ZONE
        if payload:
            zone = payload.get("utm_zone") or []
            if zone and isinstance(zone[0], (int, float)):
                self.zone = int(zone[0])
        try:
            from pyproj import Transformer
            self._transformer = Transformer.from_crs(
                "EPSG:4326", f"EPSG:{32600 + self.zone}", always_xy=True
            )
        except Exception:  # pragma: no cover - pyproj is a project dependency
            self._transformer = None

    def lonlat_to_utm(self, lon: float, lat: float) -> tuple[float, float]:
        if self._transformer is not None:
            return self._transformer.transform(lon, lat)
        return _utm_fallback(lon, lat, self.zone)

    def set_origin(self, east: float, north: float) -> None:
        self.origin_e = east
        self.origin_n = north

    def utm_to_map(self, east: float, north: float) -> tuple[float, float]:
        return east - self.origin_e, north - self.origin_n

    def lonlat_to_map(self, lon: float, lat: float) -> tuple[float, float]:
        return self.utm_to_map(*self.lonlat_to_utm(lon, lat))

    def utm_radius_to_map(self, east: float, north: float, radius: float) -> float:
        x0, y0 = self.utm_to_map(east, north)
        x1, y1 = self.utm_to_map(east + radius, north)
        return math.hypot(x1 - x0, y1 - y0)


def _utm_fallback(lon: float, lat: float, zone: int) -> tuple[float, float]:
    a = 6378137.0
    flattening = 1.0 / 298.257223563
    eccentricity = flattening * (2.0 - flattening)
    k0 = 0.9996
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)
    n = a / math.sqrt(1.0 - eccentricity * math.sin(lat_rad) ** 2)
    t = math.tan(lat_rad) ** 2
    c = eccentricity / (1.0 - eccentricity) * math.cos(lat_rad) ** 2
    aa = math.cos(lat_rad) * (lon_rad - lon0)
    m = a * (
        (1 - eccentricity / 4 - 3 * eccentricity ** 2 / 64 - 5 * eccentricity ** 3 / 256) * lat_rad
        - (3 * eccentricity / 8 + 3 * eccentricity ** 2 / 32 + 45 * eccentricity ** 3 / 1024) * math.sin(2 * lat_rad)
        + (15 * eccentricity ** 2 / 256 + 45 * eccentricity ** 3 / 1024) * math.sin(4 * lat_rad)
        - (35 * eccentricity ** 3 / 3072) * math.sin(6 * lat_rad)
    )
    easting = k0 * n * (aa + (1 - t + c) * aa ** 3 / 6
                        + (5 - 18 * t + t ** 2 + 72 * c - 58 * eccentricity) * aa ** 5 / 120) + 500000.0
    northing = k0 * (m + n * math.tan(lat_rad) * (aa ** 2 / 2
                     + (5 - t + 9 * c + 4 * c ** 2) * aa ** 4 / 24
                     + (61 - 58 * t + t ** 2 + 600 * c - 330 * eccentricity) * aa ** 6 / 720))
    return easting, northing


def choose_path(
    explicit: str | None,
    loads: list[tuple[float, str]],
    first_sample: float,
    kind: str,
) -> Path | None:
    if explicit:
        path = Path(explicit)
        if not path.is_file():
            raise SystemExit(f"{kind}文件不存在: {path}")
        return path
    if not loads:
        return None
    before = [item for item in loads if item[0] <= first_sample + 1.0]
    chosen = (before or loads)[-1]
    path = Path(chosen[1])
    if not path.is_file():
        local = CLEANING_PATH / path.name
        if local.is_file():
            path = local
        else:
            raise SystemExit(f"日志中的{kind}文件不存在: {path}")
    return path


def resolve_route_path(route_id: str, loads: list[tuple[float, str]]) -> Path | None:
    for _, raw in loads:
        candidate = Path(raw)
        if candidate.name == f"{route_id}.txt" and candidate.is_file():
            return candidate
    local = CLEANING_PATH / f"{route_id}.txt"
    return local if local.is_file() else None


def resolve_fence_path(route_id: str, loads: list[tuple[float, str]]) -> Path | None:
    for _, raw in loads:
        candidate = Path(raw)
        if candidate.name == f"{route_id}.fence.json" and candidate.is_file():
            return candidate
    local = CLEANING_PATH / f"{route_id}.fence.json"
    return local if local.is_file() else None


def default_log_paths() -> list[Path]:
    """Return logs from the newest 7 calendar days in rtklog/."""
    dated: list[tuple[str, Path]] = []
    for path in sorted((REPO_ROOT / "rtklog").glob("run*.log")):
        m = re.search(r"run(\d{8})(?:\.\d+)?\.log$", path.name, re.IGNORECASE)
        if m:
            dated.append((m.group(1), path))
    if not dated:
        return []
    newest = max(item[0] for item in dated)
    cutoff = datetime.strptime(newest, "%Y%m%d").date() - timedelta(days=6)
    return [
        path for date, path in dated
        if datetime.strptime(date, "%Y%m%d").date() >= cutoff
    ]


def project_fence(payload: dict | None, projector: Projector) -> dict | None:
    if not payload:
        return None
    areas = []
    for area in payload.get("areas", []):
        poly = [projector.utm_to_map(*point) for point in area.get("boundary_utm", [])]
        areas.append({"name": area.get("name", ""), "poly": poly})
    bridges = []
    default_pad_radius = payload.get("bridge_turn_pad_radius_m")
    for bridge in payload.get("bridges", []):
        corridors = [
            [projector.utm_to_map(*point) for point in corridor]
            for corridor in bridge.get("corridors_utm", [])
        ]
        center = [
            projector.utm_to_map(*point)
            for point in bridge.get("centerline_utm", [])
        ]
        pad_radius = bridge.get("turn_pad_radius_m") or default_pad_radius
        pads = []
        if pad_radius:
            for east, north in bridge.get("turn_pads_utm") or []:
                x, y = projector.utm_to_map(east, north)
                pads.append({
                    "x": x,
                    "y": y,
                    "r": projector.utm_radius_to_map(east, north, float(pad_radius)),
                })
        bridges.append({
            "name": bridge.get("name", ""),
            "radius": bridge.get("expansion_radius_m"),
            "pad_radius": pad_radius,
            "corridors": corridors,
            "center": center,
            "pads": pads,
        })
    return {"areas": areas, "bridges": bridges}


def build_payload(
    parsed_logs: list[ParsedLog],
    pauses: list[Pause],
    route_ids: list[str],
    route_paths: dict[str, Path | None],
    fence_entries: dict[str, tuple[dict | None, Path | None]],
    projector: Projector,
) -> dict:
    merged: list[Sample] = []
    for parsed in parsed_logs:
        merged.extend(parsed.samples)
    samples = _dedupe_samples(merged)

    colors = {
        route_id: ROUTE_PALETTE[index % len(ROUTE_PALETTE)]
        for index, route_id in enumerate(route_ids)
    }

    routes = []
    for route_id in route_ids:
        route_points = []
        route_path = route_paths.get(route_id)
        if route_path:
            for index, lon, lat, heading in parse_route(route_path):
                x, y = projector.lonlat_to_map(lon, lat)
                route_points.append({
                    "idx": index, "x": x, "y": y, "heading": heading,
                })
        raw_fence, fence_path = fence_entries.get(route_id, (None, None))
        routes.append({
            "id": route_id,
            "color": colors[route_id],
            "route_file": route_path.name if route_path else "",
            "fence_file": fence_path.name if fence_path else "",
            "points": route_points,
            "fence": project_fence(raw_fence, projector),
        })

    full_track = []
    prev_route: str | None = None
    prev_date: str | None = None
    last_t: float | None = None
    for sample in samples:
        x, y = projector.lonlat_to_map(sample.lon, sample.lat)
        if (
            full_track
            and sample.route == prev_route
            and sample.date == prev_date
            and last_t is not None
            and sample.t - last_t <= RUN_GAP_SEC
        ):
            full_track[-1]["points"].append([x, y])
            full_track[-1]["t1"] = sample.t
        else:
            full_track.append({
                "route": sample.route or None,
                "t0": sample.t,
                "t1": sample.t,
                "date": sample.date,
                "log": sample.log,
                "points": [[x, y]],
            })
        prev_route = sample.route
        prev_date = sample.date
        last_t = sample.t

    pause_rows = []
    for pause in pauses:
        x, y = projector.lonlat_to_map(pause.lon, pause.lat)
        pause_rows.append({
            "id": pause.id,
            "x": x,
            "y": y,
            "reason": pause.reason,
            "reasons": pause.reasons or [pause.reason],
            "state": pause.state,
            "start": format_time(pause.start),
            "end": format_time(pause.end),
            "start_ts": pause.start,
            "end_ts": pause.end,
            "duration": round(max(0.0, pause.end - pause.start), 1),
            "route": pause.route,
            "date": pause.date,
        })

    outside_rows = []
    for event in parsed_logs_events(parsed_logs, "outside"):
        if event.lon is None or event.lat is None:
            continue
        x, y = projector.lonlat_to_map(event.lon, event.lat)
        outside_rows.append({
            "x": x, "y": y, "time": format_time(event.t),
            "t": event.t,
            "route": event.route, "date": event.date,
        })

    fault_rows = []
    for event in parsed_logs_events(parsed_logs, "faults"):
        if event.lon is None or event.lat is None:
            continue
        x, y = projector.lonlat_to_map(event.lon, event.lat)
        fault_rows.append({
            "x": x, "y": y, "time": format_time(event.t),
            "t": event.t,
            "route": event.route, "date": event.date,
        })

    date_counts: dict[str, int] = {}
    route_counts: dict[str, int] = {}
    for sample in samples:
        date_counts[sample.date] = date_counts.get(sample.date, 0) + 1
        route_counts[sample.route] = route_counts.get(sample.route, 0) + 1

    date_rows = [
        {"date": date, "count": count}
        for date, count in sorted(date_counts.items())
    ]
    route_rows = [
        {
            "id": route_id,
            "color": colors[route_id],
            "count": route_counts.get(route_id, 0),
            "points": len(routes[index]["points"]),
            "has_fence": routes[index]["fence"] is not None,
        }
        for index, route_id in enumerate(route_ids)
    ]

    return {
        "mode": "utm",
        "origin": [projector.origin_e, projector.origin_n],
        "routes": routes,
        "full_track": full_track,
        "pauses": pause_rows,
        "outside": outside_rows,
        "faults": fault_rows,
        "summary": {
            "samples": len(samples),
            "pauses": len(pause_rows),
            "route_points": sum(len(route["points"]) for route in routes),
            "start": format_time(samples[0].t) if samples else "",
            "end": format_time(samples[-1].t) if samples else "",
            "time_min": samples[0].t if samples else None,
            "time_max": samples[-1].t if samples else None,
            "dates": date_rows,
            "routes": route_rows,
            "logs": [parsed.log_name for parsed in parsed_logs],
        },
    }


def parsed_logs_events(parsed_logs: list[ParsedLog], field_name: str) -> list[Event]:
    events: list[Event] = []
    for parsed in parsed_logs:
        events.extend(getattr(parsed, field_name))
    return _dedupe_events(events)


def format_time(epoch: float) -> str:
    return datetime.fromtimestamp(epoch, LOCAL_TZ).strftime("%m-%d %H:%M:%S")


def format_date(epoch: float) -> str:
    return datetime.fromtimestamp(epoch, LOCAL_TZ).strftime("%Y-%m-%d")


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<link rel="stylesheet" href="__LEAFLET_CSS__">
<style>
*{box-sizing:border-box}
html,body{height:100%;margin:0;font-family:"Microsoft YaHei",system-ui,sans-serif;color:#102a43}
#app{display:flex;height:100%}
#sidebar{width:380px;flex:0 0 380px;background:#f8fafc;border-right:1px solid #d9e2ec;padding:14px 16px;overflow-y:auto}
#sidebar h1{font-size:17px;margin:0 0 4px}
#sidebar .sub{font-size:12px;color:#627d98;margin-bottom:12px;word-break:break-all}
.card{background:#fff;border:1px solid #d9e2ec;border-radius:8px;padding:10px 12px;margin-bottom:10px}
.card h2{font-size:13px;margin:0 0 8px;color:#334e68}
.kv{display:flex;justify-content:space-between;gap:10px;font-size:12px;line-height:1.8}
.kv span:first-child{color:#627d98}
.kv span:last-child{font-weight:600;text-align:right;word-break:break-all}
.legend{display:flex;flex-wrap:wrap;gap:8px 12px;font-size:12px}
.legend i{display:inline-block;width:14px;height:4px;border-radius:2px;margin-right:5px;vertical-align:middle}
.pause-list{list-style:none;margin:0;padding:0;max-height:320px;overflow-y:auto}
.pause-list li{display:flex;gap:8px;align-items:flex-start;padding:7px 6px;border-bottom:1px solid #eef2f7;cursor:pointer;font-size:12px}
.pause-list li:hover{background:#eef2f7}
.pause-list li[hidden],#sidebar [hidden]{display:none}
.pause-list .num{flex:0 0 24px;height:24px;border-radius:50%;color:#fff;display:flex;align-items:center;justify-content:center;font-weight:700;font-size:11px}
.pause-list .meta{color:#627d98;font-size:11px;margin-top:2px}
.pause-filter{display:flex;gap:6px;margin-bottom:6px}
.pause-filter input{flex:1 1 auto;min-width:0;padding:4px 6px;border:1px solid #bcccdc;border-radius:4px;font-size:12px;color:#102a43;background:#fff}
.pause-filter select{flex:0 0 118px;padding:4px;border:1px solid #bcccdc;border-radius:4px;font-size:12px;color:#102a43;background:#fff}
.pause-hint{font-size:11px;color:#829ab1;margin-bottom:4px}
#map{flex:1 1 auto;min-width:0;background:#e5e7eb}
#sidebar-toggle{display:none;position:fixed;top:10px;right:10px;z-index:1300;width:42px;height:42px;border:1px solid #bcccdc;border-radius:8px;background:rgba(255,255,255,.96);color:#102a43;font-size:18px;line-height:1;box-shadow:0 2px 8px rgba(0,0,0,.18);cursor:pointer;align-items:center;justify-content:center}
#sidebar-backdrop{display:none}
@media (max-width:760px){
  #app{display:block}
  #sidebar{position:fixed;top:0;left:0;bottom:0;width:min(86vw,380px);z-index:1200;transform:translateX(-100%);transition:transform .2s ease;box-shadow:2px 0 14px rgba(0,0,0,.25);-webkit-overflow-scrolling:touch}
  #sidebar.open{transform:translateX(0)}
  #sidebar-toggle{display:flex}
  #map{width:100%;height:100vh}
  #sidebar-backdrop{display:block;position:fixed;inset:0;background:rgba(15,23,42,.35);z-index:1100;opacity:0;pointer-events:none;transition:opacity .2s ease}
  #sidebar-backdrop.open{opacity:1;pointer-events:auto}
}
.pause-pin{width:26px;height:26px;border-radius:50% 50% 50% 0;transform:rotate(-45deg);border:2px solid #fff;box-shadow:0 2px 6px rgba(0,0,0,.35);display:flex;align-items:center;justify-content:center}
.pause-pin span{transform:rotate(45deg);color:#fff;font:700 11px/1 monospace}
#live-heading{color:#b00053;font-size:13px;font-weight:600}
#map{--live-size:44px;--label-gap:calc(var(--live-size) / 2 + 10px)}
.live-position{width:var(--live-size);height:var(--live-size);margin:calc(var(--live-size) / -2);pointer-events:none;color:#e60068;filter:drop-shadow(0 1px 3px rgba(42,8,32,.55))}
.live-position svg{display:block;width:100%;height:auto}
.live-position .no-heading path{display:none}
.live-position .no-heading circle{r:10px;fill:currentColor;stroke:white;stroke-width:3px}
/* 实时事件与车头指针可在同一点，用引线把编号移到指针外。 */
.live-pause::before,.live-fault::before{content:"";position:absolute;background:#475569;box-shadow:0 0 0 1px white;pointer-events:none}
.live-pause{top:calc(-1 * var(--label-gap))}
.live-fault{left:var(--label-gap)}
.live-pause::before{left:12px;top:26px;width:2px;height:var(--label-gap)}
.live-fault::before{right:100%;top:8px;width:var(--label-gap);height:2px}
.fault-pin{background:#7f1d1d;color:#fff;border:2px solid #fff;border-radius:4px;padding:2px 4px;font:700 10px/1 monospace;box-shadow:0 2px 6px rgba(0,0,0,.35)}
.outside-pin{color:#d00000;font:700 16px/1 monospace;text-shadow:0 0 2px #fff}
.wp-label{background:#fff;border:1px solid #94a3b8;border-radius:3px;color:#0f172a;font:600 10px/1 monospace;padding:1px 3px;box-shadow:none}
.wp-label:before{display:none}
.leaflet-popup-content{font-size:12px;line-height:1.6;margin:10px 12px}
.popup-title{font-weight:700;margin-bottom:4px}
.filter-head{display:flex;justify-content:space-between;font-size:12px;color:#334e68;font-weight:600;margin-bottom:4px}
.filter-head a{color:#1d4ed8;cursor:pointer;font-weight:400;margin-left:4px}
.filter-row{display:flex;align-items:center;gap:6px;font-size:12px;padding:2px 0;color:#243b53;cursor:pointer}
.filter-row input{margin:0;flex:0 0 auto}
.filter-row .cnt{margin-left:auto;color:#829ab1;font-size:11px}
.time-filter{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:6px}
.time-filter label{font-size:11px;color:#627d98}
.time-filter input{width:100%;margin-top:2px;padding:4px;border:1px solid #bcccdc;border-radius:4px;font-size:11px;color:#102a43;background:#fff}
.time-filter button{grid-column:1 / -1;padding:5px;border:1px solid #9fb3c8;border-radius:4px;background:#fff;color:#102a43;cursor:pointer}
.swatch{display:inline-block;width:10px;height:10px;border-radius:2px;flex:0 0 10px}
.hint{font-size:11px;color:#829ab1;margin-top:6px}
</style>
</head>
<body>
<div id="app">
<button id="sidebar-toggle" type="button" aria-label="收起或展开侧栏" aria-expanded="false">☰</button>
<div id="sidebar-backdrop"></div>
<aside id="sidebar">
  <h1>__TITLE__</h1>
  <div class="sub">__LOG_NAME__</div>

  <div class="card">
    <h2>筛选</h2>
    <div class="filter-head"><span>日期</span><span><a id="date-all">全选</a>/<a id="date-none">清空</a></span></div>
    <div id="date-filters"></div>
    <div class="filter-head" style="margin-top:10px"><span>路线</span><span><a id="route-all">全选</a>/<a id="route-none">清空</a></span></div>
    <div id="route-filters"></div>
    <div class="filter-head" style="margin-top:10px"><span>运行时段</span><span>默认全部</span></div>
    <div class="time-filter">
      <label>开始<input id="time-from" type="datetime-local" step="1"></label>
      <label>结束<input id="time-to" type="datetime-local" step="1"></label>
      <button id="time-apply" type="button">应用时间筛选</button>
    </div>
    <div class="hint" id="filter-hint"></div>
  </div>

  <div class="card">
    <h2>数据概览</h2>
    <div class="kv"><span>时间范围</span><span id="time-range"></span></div>
    <div class="kv"><span>轨迹样本</span><span id="sample-count"></span></div>
    <div class="kv"><span>PAUSE 次数</span><span id="pause-count"></span></div>
    <div class="kv"><span>路线航点</span><span id="route-count"></span></div>
    <div class="kv"><span>围栏</span><span id="fence-name"></span></div>
    <div class="kv"><span>路线</span><span id="route-name"></span></div>
  </div>

  <div class="card">
    <h2>图层</h2>
    <label><input type="checkbox" id="live-follow"> 实时跟随（MQTT）</label>
    <span id="live-heading" hidden></span>
    <div class="hint" id="live-status" role="status"></div>
    <label><input type="checkbox" id="show-full-track" checked> 完整轨迹（含心跳采样）</label><br>
    <label><input type="checkbox" id="show-fence" checked> 电子围栏</label><br>
    <label><input type="checkbox" id="show-route" checked> 期望轨迹（路线航点）</label><br>
    <label><input type="checkbox" id="show-pause" checked> PAUSE 标记</label><br>
    <label><input type="checkbox" id="show-fault" checked> 1024 / 越界点</label>
    <button id="fit-track" style="margin-top:8px;width:100%;padding:6px;border:1px solid #9fb3c8;border-radius:4px;background:#fff;cursor:pointer">定位到完整轨迹</button>
  </div>

  <div class="card">
    <h2>图例</h2>
    <div class="legend">
      <span><i style="background:#0f172a"></i>完整轨迹（实线）</span>
      <span><i style="background:#12752f"></i>期望轨迹（路线，虚线）</span>
      <span><i style="background:#ff6b35"></i>桥架走廊</span>
      <span><i style="background:#ff6b35;border-radius:50%"></i>桥架转向垫</span>
      <span><i style="background:#3a86ff"></i>清扫区域</span>
    </div>
    <div id="route-legend" class="legend" style="margin-top:8px"></div>
  </div>

  <div class="card">
    <h2>PAUSE 记录</h2>
    <div class="pause-filter">
      <input id="pause-search" type="search" placeholder="搜索原因/路线/编号">
      <select id="pause-reason"><option value="">全部原因</option></select>
    </div>
    <div class="pause-hint" id="pause-filter-hint"></div>
    <ul id="pause-list" class="pause-list"></ul>
  </div>

  <div class="card" style="font-size:11px;color:#627d98">
    完整轨迹为深色实线（含导航心跳采样）；期望轨迹为彩色虚线叠加在上层；PAUSE 以编号标记显示。
  </div>
</aside>
<div id="map"></div>
</div>

<script src="__LEAFLET_JS__"></script>
<script>
const DATA = __DATA__;
const PAUSE_COLORS = {
  rtk:'#d97706', geofence:'#dc2626', post_calib:'#7c3aed',
  boundary:'#0891b2', other:'#6b7280'
};
function pauseColor(reason){
  const r = (reason || '').toLowerCase();
  if (r.includes('rtk')) return PAUSE_COLORS.rtk;
  if (r.includes('geofence') || r.includes('outside')) return PAUSE_COLORS.geofence;
  if (r.includes('post_calib')) return PAUSE_COLORS.post_calib;
  if (r.includes('boundary') || r.includes('io')) return PAUSE_COLORS.boundary;
  return PAUSE_COLORS.other;
}
function pt(p){ return [p[1], p[0]]; }
function fmt(ts){
  if (ts == null) return '';
  const d = new Date((ts + 8 * 3600) * 1000);
  return d.toISOString().slice(5, 19).replace('T', ' ');
}

const state = {
  dates: new Set(),
  routes: new Set(),
  timeFrom: null,
  timeTo: null,
  show: {full:true, fence:true, route:true, pause:true, fault:true}
};
DATA.summary.dates.forEach(item => state.dates.add(item.date));
DATA.summary.routes.forEach(item => state.routes.add(item.id));

const map = L.map('map', {crs:L.CRS.Simple, minZoom:-6, maxZoom:12, zoomControl:true, attributionControl:false});
const fullTrackLayer = L.layerGroup().addTo(map);
const fenceLayer = L.layerGroup().addTo(map);
const routeLayer = L.layerGroup().addTo(map);
const pauseLayer = L.layerGroup().addTo(map);
const faultLayer = L.layerGroup().addTo(map);
const layerPaneNames = new Map([
  [fullTrackLayer, 'fullTrackPane'],
  [fenceLayer, 'fencePane'],
  [routeLayer, 'routePane'],
  [pauseLayer, 'pausePane'],
  [faultLayer, 'faultPane']
]);
layerPaneNames.forEach(paneName => {
  const pane = map.createPane(paneName);
  pane.style.zIndex = paneName === 'fullTrackPane' ? 410 : 420;
});

function setLayerPaneVisible(group, visible){
  const paneName = layerPaneNames.get(group);
  if (paneName) map.getPane(paneName).style.display = visible ? '' : 'none';
}

const sidebar = document.getElementById('sidebar');
const sidebarToggle = document.getElementById('sidebar-toggle');
const sidebarBackdrop = document.getElementById('sidebar-backdrop');
function setSidebarOpen(open){
  sidebar.classList.toggle('open', open);
  sidebarBackdrop.classList.toggle('open', open);
  sidebarToggle.textContent = open ? '✕' : '☰';
  sidebarToggle.setAttribute('aria-expanded', open ? 'true' : 'false');
  setTimeout(() => map.invalidateSize(), 220);
}
sidebarToggle.addEventListener('click', () => setSidebarOpen(!sidebar.classList.contains('open')));
sidebarBackdrop.addEventListener('click', () => setSidebarOpen(false));
if (window.matchMedia('(max-width: 760px)').matches) setSidebarOpen(false);
window.addEventListener('resize', () => map.invalidateSize());

const fullTrackItems = [];
(DATA.full_track || []).forEach(seg => {
  const line = L.polyline(seg.points.map(pt), {
    color:'#0f172a', weight:2, opacity:0.55, pane:'fullTrackPane'
  }).bindTooltip(`${seg.route || '未知路线'}<br>${seg.date} · 完整轨迹`, {sticky:true});
  fullTrackItems.push({
    layer: line, route: seg.route || null, date: seg.date,
    t0: seg.t0, t1: seg.t1, count: seg.points.length, points: seg.points
  });
});

const routeItems = [];
const fenceItems = [];
function makeReference(route, routeItems, fenceItems, pt){
  if (route.points.length) {
    const latlngs = route.points.map(p => pt([p.x, p.y]));
    const casing = L.polyline(latlngs, {
      color:'#ffffff', weight:4.5, opacity:0.85, pane:'routePane'
    });
    routeItems.push({layer: casing, route: route.id});
    const line = L.polyline(latlngs, {
      color: route.color, weight:2.2, opacity:0.95, dashArray:'7 5', pane:'routePane'
    }).bindTooltip(`${route.id}${route.route_file ? ' · ' + route.route_file : ''}`, {sticky:true});
    routeItems.push({layer: line, route: route.id});
    route.points.forEach(wp => {
      const marker = L.circleMarker(pt([wp.x, wp.y]), {
        radius:3.5, color:route.color, weight:1, fillColor:'#fff', fillOpacity:1, pane:'routePane'
      }).bindTooltip(String(wp.idx), {permanent:true, direction:'top', className:'wp-label', offset:[0,-4], pane:'routePane'});
      routeItems.push({layer: marker, route: route.id});
    });
  }
  if (route.fence) {
    const suffix = route.fence_file ? ` · ${route.fence_file}` : '';
    route.fence.areas.forEach(area => {
      if (!area.poly.length) return;
      const poly = L.polygon(area.poly.map(pt), {
        color:'#3a86ff', weight:1, opacity:0.55, fillColor:'#3a86ff', fillOpacity:0.10, pane:'fencePane'
      }).bindTooltip(`${route.id}${suffix} · ${area.name}`, {sticky:true});
      fenceItems.push({layer: poly, route: route.id});
    });
    route.fence.bridges.forEach(bridge => {
      const padText = bridge.pad_radius != null
        ? ` · 转向垫 ${bridge.pad_radius}m` : '';
      bridge.corridors.forEach(corridor => {
        if (!corridor.length) return;
        const poly = L.polygon(corridor.map(pt), {
          color:'#e76f51', weight:1, opacity:0.55, fillColor:'#ff6b35', fillOpacity:0.18, pane:'fencePane'
        }).bindTooltip(`${route.id}${suffix} · ${bridge.name} · 走廊 ${bridge.radius}m${padText}`, {sticky:true});
        fenceItems.push({layer: poly, route: route.id});
      });
      (bridge.pads || []).forEach(pad => {
        const circle = L.circle(pt([pad.x, pad.y]), {
          radius: pad.r, color:'#b23a1d', weight:1.2, opacity:0.7,
          fillColor:'#ff6b35', fillOpacity:0.22, pane:'fencePane'
        }).bindTooltip(`${route.id}${suffix} · ${bridge.name} · 转向垫 ${bridge.pad_radius}m`, {sticky:true});
        fenceItems.push({layer: circle, route: route.id});
      });
      if (bridge.center.length >= 2) {
        const line = L.polyline(bridge.center.map(pt), {
          color:'#b23a1d', weight:1.2, opacity:0.8, dashArray:'4 3', pane:'fencePane'
        });
        fenceItems.push({layer: line, route: route.id});
      }
    });
  }
}
DATA.routes.forEach(route => makeReference(route, routeItems, fenceItems, pt));

const pauseMarkers = {};
const pauseItems = [];
DATA.pauses.forEach(p => {
  const color = pauseColor(p.reason);
  const icon = L.divIcon({
    className:'',
    html:`<div class="pause-pin" style="background:${color}"><span>${p.id}</span></div>`,
    iconSize:[26,26], iconAnchor:[13,26]
  });
  const marker = L.marker(pt([p.x, p.y]), {icon, pane:'pausePane'});
  marker.bindPopup(
    `<div class="popup-title">#${p.id} ${(p.reasons || [p.reason]).join(' → ')}</div>` +
    `路线：${p.route}<br>日期：${p.date}<br>状态：${p.state}<br>` +
    `开始：${p.start}<br>结束：${p.end}<br>持续：${p.duration}s`
  );
  pauseMarkers[p.id] = marker;
  pauseItems.push({layer: marker, route: p.route, date: p.date, t0: p.start_ts, t1: p.end_ts});
});

const faultItems = [];
DATA.outside.forEach(item => {
  const icon = L.divIcon({className:'', html:'<div class="outside-pin">×</div>', iconSize:[14,14], iconAnchor:[7,7]});
  const marker = L.marker(pt([item.x, item.y]), {icon, pane:'faultPane'})
    .bindPopup(`越界样本<br>路线：${item.route}<br>${item.time}`);
  faultItems.push({layer: marker, route: item.route, date: item.date, t0: item.t, t1: item.t});
});
DATA.faults.forEach(item => {
  const icon = L.divIcon({className:'', html:'<div class="fault-pin">1024</div>', iconSize:[34,18], iconAnchor:[17,9]});
  const marker = L.marker(pt([item.x, item.y]), {icon, pane:'faultPane'})
    .bindPopup(`故障码 1024<br>路线：${item.route}<br>${item.time}`);
  faultItems.push({layer: marker, route: item.route, date: item.date, t0: item.t, t1: item.t});
});

function routeSelected(item){
  return item.route === null || state.routes.has(item.route);
}

function visible(item){
  if (!routeSelected(item) || !state.dates.has(item.date)) return false;
  if (state.timeFrom !== null && (item.t1 == null || item.t1 < state.timeFrom)) return false;
  // 结束时间精确到秒，保留该秒内带小数时间戳的样本。
  if (state.timeTo !== null && (item.t0 == null || item.t0 >= state.timeTo + 1)) return false;
  return true;
}

const pauseList = document.getElementById('pause-list');
const pauseRows = [];
DATA.pauses.forEach((p, index) => {
  const li = document.createElement('li');
  li.innerHTML = `<div class="num" style="background:${pauseColor(p.reason)}">${p.id}</div>` +
    `<div><div><b>${(p.reasons || [p.reason]).join(' → ')}</b></div>` +
    `<div class="meta">${p.date} · ${p.start} · ${p.duration}s</div>` +
    `<div class="meta">${p.route}</div></div>`;
  li.addEventListener('click', () => {
    map.setView(pt([p.x, p.y]), 3);
    const marker = pauseMarkers[p.id];
    if (marker) marker.openPopup();
  });
  pauseList.appendChild(li);
  pauseRows.push({
    el: li, item: pauseItems[index], reason: p.reason,
    searchText: `${p.id} ${(p.reasons || [p.reason]).join(' ')} ${p.route} ${p.date} ${p.start} ${p.duration}s`.toLowerCase()
  });
});

const pauseReasonSelect = document.getElementById('pause-reason');
const pauseReasonCounts = {};
DATA.pauses.forEach(p => {
  pauseReasonCounts[p.reason] = (pauseReasonCounts[p.reason] || 0) + 1;
});
Object.entries(pauseReasonCounts)
  .sort((a, b) => b[1] - a[1])
  .forEach(([reason, count]) => {
    const option = document.createElement('option');
    option.value = reason;
    option.textContent = `${reason} (${count})`;
    pauseReasonSelect.appendChild(option);
  });

const pauseFilter = {query: '', reason: ''};

function pauseRowMatches(row){
  if (!visible(row.item)) return false;
  if (pauseFilter.reason && row.reason !== pauseFilter.reason) return false;
  if (pauseFilter.query && !row.searchText.includes(pauseFilter.query)) return false;
  return true;
}

function applyPauseFilter(){
  let shown = 0;
  pauseRows.forEach(row => {
    const matched = pauseRowMatches(row);
    row.el.hidden = !matched;
    if (matched) shown += 1;
  });
  document.getElementById('pause-filter-hint').textContent =
    `显示 ${shown} / ${pauseRows.length} 条`;
}

document.getElementById('pause-search').addEventListener('input', e => {
  pauseFilter.query = e.target.value.trim().toLowerCase();
  applyPauseFilter();
});
pauseReasonSelect.addEventListener('change', e => {
  pauseFilter.reason = e.target.value;
  applyPauseFilter();
});

const dateChecks = {};
const routeChecks = {};
function addDateFilter(item){
  const label = document.createElement('label');
  label.className = 'filter-row';
  const input = document.createElement('input');
  input.type = 'checkbox';
  input.checked = true;
  const text = document.createElement('span');
  text.textContent = item.date;
  const count = document.createElement('span');
  count.className = 'cnt';
  count.textContent = `${item.count} 点`;
  label.append(input, text, count);
  document.getElementById('date-filters').appendChild(label);
  dateChecks[item.date] = input;
  input.addEventListener('change', () => {
    if (input.checked) state.dates.add(item.date); else state.dates.delete(item.date);
    refresh();
  });
}
function addRouteFilter(item){
  const label = document.createElement('label');
  label.className = 'filter-row';
  const input = document.createElement('input');
  input.type = 'checkbox';
  input.checked = true;
  const swatch = document.createElement('span');
  swatch.className = 'swatch';
  swatch.style.background = item.color;
  const text = document.createElement('span');
  text.textContent = item.id;
  const count = document.createElement('span');
  count.className = 'cnt';
  count.textContent = `${item.count} 点`;
  label.append(input, swatch, text, count);
  document.getElementById('route-filters').appendChild(label);
  routeChecks[item.id] = input;
  input.addEventListener('change', () => {
    if (input.checked) state.routes.add(item.id); else state.routes.delete(item.id);
    refresh();
  });
}
DATA.summary.dates.forEach(addDateFilter);
DATA.summary.routes.forEach(addRouteFilter);
const timeFromInput = document.getElementById('time-from');
const timeToInput = document.getElementById('time-to');
function toLocalInputValue(ts){
  if (ts == null) return '';
  const d = new Date(ts * 1000);
  const pad = value => String(value).padStart(2, '0');
  return `${d.getFullYear()}-${pad(d.getMonth()+1)}-${pad(d.getDate())}T${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}
function parseLocalInputValue(value){
  if (!value) return null;
  const ts = Date.parse(value);
  return Number.isFinite(ts) ? ts / 1000 : null;
}
timeFromInput.value = toLocalInputValue(DATA.summary.time_min);
timeToInput.value = toLocalInputValue(DATA.summary.time_max);
document.getElementById('time-apply').addEventListener('click', () => {
  const from = parseLocalInputValue(timeFromInput.value);
  const to = parseLocalInputValue(timeToInput.value);
  if (from !== null && to !== null && from > to) {
    timeFromInput.setCustomValidity('开始时间必须早于结束时间');
    timeFromInput.reportValidity();
    return;
  }
  timeFromInput.setCustomValidity('');
  state.timeFrom = from;
  state.timeTo = to;
  refresh();
});

const routeLegend = document.getElementById('route-legend');
DATA.summary.routes.forEach(item => {
  const span = document.createElement('span');
  span.innerHTML = `<i style="background:${item.color}"></i>${item.id}`;
  routeLegend.appendChild(span);
});

function setAll(kind, checked){
  const checks = kind === 'date' ? dateChecks : routeChecks;
  const values = kind === 'date' ? state.dates : state.routes;
  Object.keys(checks).forEach(key => {
    checks[key].checked = checked;
    if (checked) values.add(key); else values.delete(key);
  });
  refresh();
}
document.getElementById('date-all').addEventListener('click', () => setAll('date', true));
document.getElementById('date-none').addEventListener('click', () => setAll('date', false));
document.getElementById('route-all').addEventListener('click', () => setAll('route', true));
document.getElementById('route-none').addEventListener('click', () => setAll('route', false));

function fillLayer(group, items, matches){
  // 只更新可见性发生变化的图层，避免每次筛选都清空并重建整组图层。
  // 预览数据包含大量航点、围栏和标记，clearLayers/addLayer 会同步触发
  // 大量 SVG/DOM 操作，导致勾选筛选项时页面长时间无响应。
  items.forEach(item => {
    const shouldShow = matches(item);
    if (shouldShow === item._layerVisible) return;
    item._layerVisible = shouldShow;
    if (shouldShow) {
      group.addLayer(item.layer);
    }
    else group.removeLayer(item.layer);
  });
}

function refresh(){
  fillLayer(fullTrackLayer, fullTrackItems, visible);
  fillLayer(fenceLayer, fenceItems, routeSelected);
  fillLayer(routeLayer, routeItems, routeSelected);
  fillLayer(pauseLayer, pauseItems, visible);
  fillLayer(faultLayer, faultItems, visible);
  applyPauseFilter();
  updateSummary();
}

function updateSummary(){
  const visibleTrack = fullTrackItems.filter(visible);
  const visiblePauses = pauseItems.filter(visible);
  const visibleRoutes = DATA.summary.routes.filter(item => state.routes.has(item.id));
  const times = [];
  let samples = 0;
  visibleTrack.forEach(item => {
    samples += item.count;
    if (item.t0 != null) times.push(item.t0);
    if (item.t1 != null) times.push(item.t1);
  });
  document.getElementById('time-range').textContent = times.length
    ? `${fmt(Math.min(...times))} → ${fmt(Math.max(...times))}` : '—';
  document.getElementById('sample-count').textContent = samples;
  document.getElementById('pause-count').textContent = visiblePauses.length;
  document.getElementById('route-count').textContent =
    visibleRoutes.reduce((total, item) => total + item.points, 0);
  const fences = visibleRoutes.filter(item => item.has_fence).map(item => item.id);
  document.getElementById('fence-name').textContent = fences.length
    ? (fences.length > 2 ? `${fences.length} 条围栏` : fences.join('、')) : '未加载';
  document.getElementById('route-name').textContent = visibleRoutes.length
    ? (visibleRoutes.length > 2 ? `${visibleRoutes.length} 条路线` : visibleRoutes.map(item => item.id).join('、'))
    : '未加载';
  document.getElementById('filter-hint').textContent =
    `显示 ${state.dates.size}/${DATA.summary.dates.length} 天 · ${state.routes.size}/${DATA.summary.routes.length} 条路线` +
    (state.timeFrom !== null || state.timeTo !== null ? ' · 已按运行时段筛选' : '');
}

document.getElementById('show-full-track').addEventListener('change', e => { state.show.full = e.target.checked; setLayerPaneVisible(fullTrackLayer, state.show.full); });
document.getElementById('show-fence').addEventListener('change', e => { state.show.fence = e.target.checked; setLayerPaneVisible(fenceLayer, state.show.fence); });
document.getElementById('show-route').addEventListener('change', e => { state.show.route = e.target.checked; setLayerPaneVisible(routeLayer, state.show.route); });
document.getElementById('show-pause').addEventListener('change', e => { state.show.pause = e.target.checked; setLayerPaneVisible(pauseLayer, state.show.pause); });
document.getElementById('show-fault').addEventListener('change', e => { state.show.fault = e.target.checked; setLayerPaneVisible(faultLayer, state.show.fault); });


const liveToggle = document.getElementById('live-follow');
const liveStatus = document.getElementById('live-status');
const liveHeading = document.getElementById('live-heading');
const livePointer = document.createElement('div');
livePointer.setAttribute('role', 'img');
livePointer.innerHTML = `<svg viewBox="0 0 44 44" width="44" height="44">
  <path d="M22 2 L39 39 L22 31 L5 39 Z" fill="currentColor" stroke="white" stroke-width="3" stroke-linejoin="round"/>
  <circle cx="22" cy="22" r="3" fill="white"/>
</svg>`;
let liveSource = null;
let liveCursor = '';
let liveLine = null;
let lastLiveTime = null;
let liveMarker = null;

let liveStore;
let liveSession;
let liveEnabledKey;

const remoteLayers = L.featureGroup();
const remoteReference = L.featureGroup().addTo(remoteLayers);
let remoteRoute = '', referenceRequest = 0, requestedRoute = null;
let liveSamples = 0, firstLiveTime = null, livePauses = 0, pauseTime = null;
let remoteGeometry = null;
const liveList = document.createElement('ul');
liveList.className = 'pause-list';
liveList.hidden = true;
pauseList.after(liveList);
const remotePos = pair => pt([pair[0] - DATA.origin[0], pair[1] - DATA.origin[1]]);

function liveSummary(){
  if (!liveToggle.checked) return;
  const values = {'sample-count':liveSamples, 'pause-count':livePauses,
    'time-range':firstLiveTime === null ? '—' : fmt(firstLiveTime)+' → '+fmt(lastLiveTime),
    'route-name':remoteGeometry?.id || '等待远端路线',
    'route-count':remoteGeometry?.points.length || 0,
    'fence-name':remoteGeometry?.fence ? remoteGeometry.id : '未加载'};
  for (const [id,value] of Object.entries(values)) document.getElementById(id).textContent = value;
}

async function loadReference(route){
  if (!liveToggle.checked || requestedRoute === route) return;
  requestedRoute = route;
  const request = ++referenceRequest;
  remoteReference.clearLayers();
  remoteGeometry = null;
  liveSummary();
  try {
    const response = await fetch('reference?route='+encodeURIComponent(route));
    if (!response.ok) throw Error();
    const data = await response.json();
    if (request !== referenceRequest) return;
    const routes = [], fences = [];
    makeReference(data, routes, fences, remotePos);
    for (const item of [...fences,...routes]) remoteReference.addLayer(item.layer);
    remoteGeometry = data;
    requestedRoute = data.id;
    liveSummary();
    if (!liveSamples && data.points.length) map.fitBounds(remoteReference.getBounds());
  } catch {
    if (request !== referenceRequest) return;
    requestedRoute = null;
    document.getElementById('route-name').textContent = '远端路线读取失败，等待重试';
  }
}

function liveMode(on){
  const groups = [fullTrackLayer, routeLayer, fenceLayer, pauseLayer, faultLayer];
  for (const group of groups) on ? map.removeLayer(group) : group.addTo(map);
  on ? remoteLayers.addTo(map) : map.removeLayer(remoteLayers);
  document.getElementById('filter-hint').closest('.card').hidden = on;
  document.getElementById('route-legend').hidden = on;
  document.querySelector('.pause-filter').hidden = on;
  document.getElementById('pause-filter-hint').hidden = on;
  pauseList.hidden = on;
  liveList.hidden = !on;
  liveHeading.hidden = !on;
  if (on) {
    liveSummary();
    loadReference('');
  } else {
    referenceRequest++;
    requestedRoute = null;
    updateSummary();
  }
}

// 比例尺每级翻倍，指针只增减 4 像素，兼顾全图辨识和近距离航点阅读。
map.on('zoom zoomanim', event => {
  const zoom = event.zoom ?? map.getZoom();
  const size = Math.max(24, Math.min(56, 20 + 4 * zoom));
  map.getContainer().style.setProperty('--live-size', size + 'px');
});

function updateLiveMarker(pos, yaw){
  // 地图上北下南，车头航向从北顺时针计。只旋转内层图形，保留 Leaflet 的定位变换。
  const heading = Number.isFinite(yaw) ? (yaw + 360) % 360 : null;
  liveHeading.textContent = heading === null ? '暂无航向' : `车头 ${heading.toFixed(1)}°`;
  livePointer.setAttribute('aria-label', '当前位置，' + liveHeading.textContent);
  livePointer.classList.toggle('no-heading', heading === null);
  livePointer.style.transform = `rotate(${heading ?? 0}deg)`;
  if (liveMarker) {
    liveMarker.setLatLng(pos);
  } else {
    const icon = L.divIcon({className:'live-position',html:livePointer,iconSize:null});
    liveMarker = L.marker(pos,{icon,interactive:false,keyboard:false}).addTo(remoteLayers);
  }
}

function drawLivePoints(points){
  for (const [time, east, north, kind='sample', reason='', yaw] of points) {
    if (kind === 'route') {
      if (remoteRoute !== reason) {
        remoteRoute = reason;
        liveLine = null;
        pauseTime = null;
      }
      continue;
    }
    const pos = east == null ? liveMarker?.getLatLng() : remotePos([east,north]);
    if (!pos) continue;
    if (kind === 'sample' || kind === 'pause') {
      if (!liveLine || time < lastLiveTime || time - lastLiveTime > 60) {
        liveLine = L.polyline([], {color:'#0f172a',weight:2,pane:'fullTrackPane'}).addTo(remoteLayers);
      }
      liveLine.addLatLng(pos);
      updateLiveMarker(pos, yaw);
      lastLiveTime = time;
      firstLiveTime ??= time;
      liveSamples++;
    }
    if (kind === 'sample') pauseTime = null;
    if (kind === 'pause' || kind === 'transition') {
      if (pauseTime === null || time - pauseTime > 35) {
        const label = '#' + (++livePauses) + ' ' + fmt(time) + ' ' + remoteRoute + ' ' + (reason || 'PAUSE');
        const icon = L.divIcon({className:'live-pause',html:'<div class="pause-pin" style="background:'+pauseColor(reason)+'"><span>'+livePauses+'</span></div>',iconSize:[26,26],iconAnchor:[13,26]});
        const row = document.createElement('li');
        row.textContent = label;
        const marker = L.marker(pos,{icon,pane:'pausePane'}).addTo(remoteLayers);
        const popup = document.createElement('span');
        popup.textContent = label;
        marker.bindPopup(popup);
        row.onclick = () => { map.setView(pos,3); marker.openPopup(); };
        liveList.appendChild(row);
      }
      pauseTime = time;
    } else if (kind === 'outside' || kind === 'fault') {
      const outside = kind === 'outside';
      const icon = L.divIcon(outside
        ? {className:'',html:'<div class="outside-pin">×</div>',iconSize:[14,14],iconAnchor:[7,7]}
        : {className:'live-fault',html:'<div class="fault-pin">1024</div>',iconSize:[38,18],iconAnchor:[0,9]});
      L.marker(pos,{icon,pane:'faultPane'}).bindPopup(fmt(time)+' '+(outside?'越界点':'故障码 1024')).addTo(remoteLayers);
    }
  }
  liveSummary();
}

function connectLive(){
  liveStatus.textContent = '正在连接机器人 MQTT 状态…';
  const source = new EventSource('live?cursor=' + encodeURIComponent(liveCursor));
  liveSource = source;
  source.onerror = () => {
    if (source !== liveSource) return;
    liveStatus.textContent = source.readyState === EventSource.CLOSED
      ? '请使用本地实时预览服务打开页面' : 'MQTT 连接中断，正在重连…';
  };
  source.addEventListener('status', event => {
    if (source !== liveSource) return;
    const status = JSON.parse(event.data);
    if (status.event === 'starting') {
      liveStatus.textContent = '正在初始化机器人 MQTT 订阅…';
    } else if (status.event === 'configuration_loaded') {
      liveStatus.textContent = 'MQTT 参数已读取，正在连接…';
    } else if (status.event === 'connection') {
      liveStatus.textContent = status.connected
        ? 'MQTT已连接，等待主题订阅…' : 'MQTT连接失败：' + status.reason;
    } else if (status.event === 'subscription') {
      liveStatus.textContent = status.accepted
        ? 'MQTT主题已订阅，等待状态消息…' : 'MQTT主题订阅失败';
    }
  });
  source.onmessage = event => {
    if (source !== liveSource) return;
    const points = JSON.parse(event.data);
    if (requestedRoute === null) loadReference(remoteRoute);
    const cursor = event.lastEventId;
    if (!cursor || cursor === source.pendingCursor || cursor === liveCursor) return;
    source.pendingCursor = cursor;
    // 先更新地图与读取游标，IndexedDB 后台保存成功后再确认断线续读位置。
    drawLivePoints(points);
    if (points.some(point => point[3] === 'route')) loadReference(remoteRoute);
    if (source === liveSource) liveStatus.textContent = lastLiveTime === null
      ? '已连接，等待新定位' : '最新定位 ' + fmt(lastLiveTime);
    // 定位批次与读取位置同时提交，刷新时只恢复已经完整写入的批次。
    const tx = liveStore.transaction(['points', 'cursor'], 'readwrite');
    if (points.length) tx.objectStore('points').add({session:liveSession, points});
    tx.objectStore('cursor').put(cursor, liveSession);
    tx.oncomplete = () => {
      liveCursor = cursor;
    };
    tx.onabort = () => {
      stopLive();
      liveStatus.textContent = '保存实时轨迹失败，请检查浏览器存储空间后重新开启';
    };
  };
}

function stopLive(){
  if (liveSource) liveSource.close();
  liveSource = null;
  liveToggle.checked = false;
  liveMode(false);
  sessionStorage.removeItem(liveEnabledKey);
}

liveToggle.addEventListener('change', () => {
  if (liveToggle.checked) {
    liveMode(true);
    sessionStorage.setItem(liveEnabledKey, '1');
    // 先等上一条连接已收取的批次写完，再用最新位置续连。
    const saved = liveStore.transaction('cursor').objectStore('cursor').get(liveSession);
    saved.onsuccess = () => {
      if (!liveToggle.checked || liveSource) return;
      liveCursor = saved.result || '';
      connectLive();
    };
  } else {
    stopLive();
    liveStatus.textContent = '已暂停接收';
  }
});

function restoreLive(){
  liveToggle.disabled = true;
  const key = 'nav-live:' + location.pathname;
  liveSession = sessionStorage.getItem(key) || crypto.getRandomValues(new Uint32Array(4)).join('-');
  sessionStorage.setItem(key, liveSession);
  liveEnabledKey = key + ':enabled';
  const open = indexedDB.open('nav-live-log', 1);
  open.onupgradeneeded = () => {
    const points = open.result.createObjectStore('points', {autoIncrement:true});
    points.createIndex('session', 'session');
    open.result.createObjectStore('cursor');
  };
  open.onerror = () => { liveStatus.textContent = '无法打开浏览器实时轨迹存储'; };
  open.onsuccess = () => {
    liveStore = open.result;
    const tx = liveStore.transaction(['points', 'cursor']);
    const batches = tx.objectStore('points').index('session').openCursor(liveSession);
    batches.onsuccess = () => {
      const batch = batches.result;
      if (batch) {
        drawLivePoints(batch.value.points);
        batch.continue();
      }
    };
    const saved = tx.objectStore('cursor').get(liveSession);
    tx.oncomplete = () => {
      liveCursor = saved.result || '';
      liveToggle.disabled = false;
      liveToggle.checked = sessionStorage.getItem(liveEnabledKey) === '1';
      if (liveToggle.checked) { liveMode(true); connectLive(); }
      else if (liveCursor) liveStatus.textContent = '已暂停接收';
    };
    tx.onabort = () => { liveStatus.textContent = '读取已保存的实时轨迹失败'; };
  };
}
try { restoreLive(); }
catch { liveStatus.textContent = '浏览器不支持保存实时轨迹'; }

function fitTrack(){
  if (liveToggle.checked) {
    const bounds = remoteLayers.getBounds();
    if (bounds.isValid()) map.fitBounds(bounds, {padding:[40,40]});
    return;
  }
  const all = [];
  fullTrackItems.forEach(item => {
    if (!state.show.full || !visible(item)) return;
    item.points.forEach(point => all.push(pt(point)));
  });
  DATA.routes.forEach(route => {
    if (!state.show.route || !state.routes.has(route.id)) return;
    route.points.forEach(point => all.push(pt([point.x, point.y])));
  });
  pauseItems.forEach(item => {
    if (!state.show.pause || !visible(item)) return;
    all.push(item.layer.getLatLng());
  });
  faultItems.forEach(item => {
    if (!state.show.fault || !visible(item)) return;
    all.push(item.layer.getLatLng());
  });
  if (all.length) {
    map.fitBounds(L.latLngBounds(all), {padding:[40,40]});
  } else {
    map.setView([0,0], 0);
  }
}
document.getElementById('fit-track').addEventListener('click', fitTrack);
refresh();
fitTrack();
</script>
</body>
</html>
"""


def write_html(
    output: Path,
    payload: dict,
    title: str,
    log_label: str,
) -> None:
    data_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    # Leaflet 资源按输出文件位置计算相对路径，保证 rtklog/ 与 tools/nav_preview/ 下都能离线打开。
    try:
        rel_leaflet = Path(os.path.relpath(LEAFLET_DIR, output.parent)).as_posix()
    except ValueError:  # Windows 下跨盘符，退回绝对路径
        rel_leaflet = LEAFLET_DIR.as_posix()
    html = (
        HTML_TEMPLATE
        .replace("__TITLE__", title)
        .replace("__LOG_NAME__", log_label)
        .replace("__LEAFLET_CSS__", f"{rel_leaflet}/leaflet.css")
        .replace("__LEAFLET_JS__", f"{rel_leaflet}/leaflet.js")
        .replace("__DATA__", data_json)
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(html, encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", nargs="+", type=Path,
                        help="运行日志路径，可指定多个；默认使用 rtklog 下最近 7 天日志")
    parser.add_argument("--fence", type=Path, help="围栏 JSON；单路线时覆盖自动识别")
    parser.add_argument("--route", type=Path, help="路线 TXT；单路线时覆盖自动识别")
    parser.add_argument("--from", dest="time_from", help="起始时间（epoch 或本地时间）")
    parser.add_argument("--to", dest="time_to", help="结束时间（epoch 或本地时间）")
    parser.add_argument("--output", type=Path,
                        help="输出 HTML；默认 tools/nav_preview/nav_track.html")
    parser.add_argument("--title", default="RTK 运行轨迹分析")
    args = parser.parse_args(argv)

    log_paths = args.log or default_log_paths()
    if not log_paths:
        raise SystemExit("未找到运行日志，请用 --log 指定")
    for path in log_paths:
        if not path.is_file():
            raise SystemExit(f"日志不存在: {path}")
    time_from = parse_time_arg(args.time_from)
    time_to = parse_time_arg(args.time_to)
    if time_from is not None and time_to is not None and time_from > time_to:
        raise SystemExit("--from 必须早于 --to")
    if args.route and not args.route.is_file():
        raise SystemExit(f"路线文件不存在: {args.route}")
    if args.fence and not args.fence.is_file():
        raise SystemExit(f"围栏文件不存在: {args.fence}")

    parsed_logs = []
    for path in log_paths:
        parsed = parse_log(path, time_from, time_to)
        if parsed.samples:
            parsed_logs.append(parsed)
    if not parsed_logs:
        raise SystemExit("日志中没有可用的定位样本")

    for parsed in parsed_logs:
        for sample in parsed.samples:
            if not sample.route:
                sample.route = UNKNOWN_ROUTE
        for event in parsed.transitions + parsed.outside + parsed.faults:
            if not event.route:
                event.route = UNKNOWN_ROUTE

    pauses: list[Pause] = []
    for parsed in parsed_logs:
        pauses.extend(build_pauses(parsed))
    pauses.sort(key=lambda item: item.start)
    for index, pause in enumerate(pauses, 1):
        pause.id = index
        if not pause.route:
            pause.route = UNKNOWN_ROUTE

    route_ids: list[str] = []
    for parsed in sorted(parsed_logs, key=lambda item: item.samples[0].t):
        for sample in parsed.samples:
            if sample.route not in route_ids:
                route_ids.append(sample.route)

    if (args.fence or args.route) and len(route_ids) > 1:
        raise SystemExit("使用 --fence/--route 时只能有一条路线；多路线会按日志自动识别")

    all_route_loads: list[tuple[float, str]] = []
    all_fence_loads: list[tuple[float, str]] = []
    for parsed in parsed_logs:
        all_route_loads.extend(parsed.route_loads)
        all_fence_loads.extend(parsed.fence_loads)
    first_sample = min(parsed.samples[0].t for parsed in parsed_logs)

    route_paths: dict[str, Path | None] = {}
    fence_entries: dict[str, tuple[dict | None, Path | None]] = {}
    for route_id in route_ids:
        if args.route:
            route_path = args.route if args.route.is_file() else None
        else:
            route_path = resolve_route_path(route_id, all_route_loads)
        if route_path is None and len(route_ids) == 1 and not args.route:
            route_path = choose_path(None, all_route_loads, first_sample, "路线")
        route_paths[route_id] = route_path

        fence_path: Path | None
        if args.fence:
            fence_path = args.fence if args.fence.is_file() else None
        else:
            fence_path = resolve_fence_path(route_id, all_fence_loads)
        if fence_path is None and len(route_ids) == 1 and not args.fence:
            fence_path = choose_path(None, all_fence_loads, first_sample, "围栏")
        fence_payload = (
            geofence_geometry.load_geofence_payload(str(fence_path))
            if fence_path else None
        )
        fence_entries[route_id] = (fence_payload, fence_path)

    zone_payload = next(
        (entry[0] for entry in fence_entries.values() if entry[0]), None
    )
    projector = Projector(zone_payload)
    eastings = []
    northings = []
    for parsed in parsed_logs:
        for sample in parsed.samples:
            east, north = projector.lonlat_to_utm(sample.lon, sample.lat)
            eastings.append(east)
            northings.append(north)
    if eastings:
        projector.set_origin(min(eastings) - 5.0, min(northings) - 5.0)

    data = build_payload(
        parsed_logs, pauses, route_ids, route_paths, fence_entries, projector,
    )

    log_names = [path.name for path in log_paths]
    log_label = (
        "、".join(log_names) if len(log_names) <= 3
        else f"{log_names[0]} 等 {len(log_names)} 个日志"
    )
    output = args.output or DEFAULT_OUTPUT
    write_html(
        output,
        data,
        args.title,
        log_label,
    )
    print(f"已生成: {output}")
    print(
        f"日志 {len(parsed_logs)} 个，样本 {data['summary']['samples']}，"
        f"PAUSE {len(pauses)}，路线 {len(route_ids)} 条，"
        f"路线点 {data['summary']['route_points']}"
    )
    for route in data["routes"]:
        state = "路线+围栏" if route["points"] and route["fence"] else (
            "仅路线" if route["points"] else ("仅围栏" if route["fence"] else "无文件")
        )
        print(f"  {route['id']}: {state}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
