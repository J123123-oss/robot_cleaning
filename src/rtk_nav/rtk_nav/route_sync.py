"""Helpers for assembling the full route from generated component routes."""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
from pathlib import Path
from typing import Iterable


_COMPONENT_CONFIG_RE = re.compile(r"^(?P<number>0\d{2})(?:[-_].*)?$")
_ROUTE_HEADER = "序号,经度,纬度,航向角(度)"
_SUPPRESSION_PREFIX = "#@ultrasonic_suppression="


def component_config_files(config_dir: str | os.PathLike[str]) -> list[Path]:
    """Return three-digit route configs in numeric and filename order."""
    directory = Path(config_dir)
    candidates = [
        path
        for suffix in ("*.yaml", "*.yml")
        for path in directory.glob(suffix)
        if path.is_file() and _COMPONENT_CONFIG_RE.fullmatch(path.stem)
    ]
    return sorted(
        candidates,
        key=lambda path: (
            int(_COMPONENT_CONFIG_RE.fullmatch(path.stem).group("number")),
            path.name.casefold(),
        ),
    )


def _read_route_file(path: Path) -> tuple[list[tuple[str, object]], set[str]]:
    tokens: list[tuple[str, object]] = []
    suppression_areas: set[str] = set()

    for line_number, raw_line in enumerate(
        path.read_text(encoding="utf-8-sig").splitlines(), start=1
    ):
        line = raw_line.strip()
        if not line:
            continue
        if line.startswith("#"):
            if line.startswith(_SUPPRESSION_PREFIX):
                raw_metadata = line[len(_SUPPRESSION_PREFIX):]
                try:
                    metadata = json.loads(raw_metadata)
                except json.JSONDecodeError as exc:
                    raise ValueError(
                        f"{path.name}:{line_number} 的滚刷屏蔽元数据不是有效 JSON"
                    ) from exc
                if not isinstance(metadata, dict):
                    raise ValueError(
                        f"{path.name}:{line_number} 的滚刷屏蔽元数据必须是对象"
                    )
                areas = metadata.get("areas", [])
                if not isinstance(areas, list):
                    raise ValueError(
                        f"{path.name}:{line_number} 的滚刷屏蔽 areas 必须是列表"
                    )
                suppression_areas.update(
                    str(area).strip() for area in areas if str(area).strip()
                )
            else:
                tokens.append(("section", line))
            continue
        if line == _ROUTE_HEADER:
            continue

        fields = [field.strip() for field in line.split(",")]
        if len(fields) != 4:
            raise ValueError(
                f"{path.name}:{line_number} 点位应包含序号、经度、纬度和航向角四列"
            )
        try:
            int(fields[0])
            coordinates = [float(value) for value in fields[1:]]
        except ValueError as exc:
            raise ValueError(f"{path.name}:{line_number} 点位不是有效数字") from exc
        if not all(math.isfinite(value) for value in coordinates):
            raise ValueError(f"{path.name}:{line_number} 点位包含非有限数字")
        tokens.append(("point", fields[1:]))

    if not any(kind == "point" for kind, _ in tokens):
        raise ValueError(f"{path.name} 不包含有效点位")
    return tokens, suppression_areas


def merge_route_files(
    route_files: Iterable[str | os.PathLike[str]],
    output_path: str | os.PathLike[str],
) -> int:
    """Merge route files atomically and return the total point count."""
    parsed_routes: list[tuple[list[tuple[str, object]], set[str]]] = []
    all_suppression_areas: set[str] = set()
    all_points: list[list[str]] = []

    for route_file in route_files:
        path = Path(route_file)
        if not path.is_file():
            raise FileNotFoundError(f"缺少路线点位文件: {path}")
        parsed_route = _read_route_file(path)
        parsed_routes.append(parsed_route)
        tokens, suppression_areas = parsed_route
        all_suppression_areas.update(suppression_areas)
        all_points.extend(
            value for kind, value in tokens if kind == "point"
        )

    if not all_points:
        raise ValueError("没有可汇总的路线点位")

    lines = [
        _ROUTE_HEADER,
        _SUPPRESSION_PREFIX
        + json.dumps(
            {"areas": sorted(all_suppression_areas)},
            ensure_ascii=False,
            separators=(",", ":"),
        ),
    ]
    point_index = 0
    for tokens, _ in parsed_routes:
        for kind, value in tokens:
            if kind == "section":
                lines.append(value)
                continue
            fields = value
            point_index += 1
            lines.append(f"{point_index},{','.join(fields)}")

    destination = Path(output_path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=destination.parent,
            prefix=f".{destination.name}.",
            suffix=".tmp",
            delete=False,
        ) as temporary_file:
            temporary_path = Path(temporary_file.name)
            temporary_file.write("\n".join(lines) + "\n")
        os.replace(temporary_path, destination)
    finally:
        if temporary_path is not None and temporary_path.exists():
            temporary_path.unlink()
    return point_index
