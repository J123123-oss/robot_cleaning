from pathlib import Path
import importlib.util
import sys

import pytest

PACKAGE_ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from rtk_nav.route_sync import (
    component_config_files,
    merge_route_files,
)


def write_route(path: Path, body: str) -> None:
    path.write_text(
        "序号,经度,纬度,航向角(度)\n"
        "#@ultrasonic_suppression={\"areas\":[\"bridge-a\"]}\n"
        + body,
        encoding="utf-8",
    )


def test_component_config_files_sort_three_digit_routes_and_skip_full(tmp_path):
    for name in (
        "010-15.yaml",
        "001.yaml",
        "full.yaml",
        "005-8-7.yaml",
        "test.yaml",
        "111.yaml",
        "002.yaml",
    ):
        (tmp_path / name).write_text("areas: []\n", encoding="utf-8")

    assert [path.name for path in component_config_files(tmp_path)] == [
        "001.yaml",
        "002.yaml",
        "005-8-7.yaml",
        "010-15.yaml",
    ]


def test_merge_route_files_preserves_sections_and_renumbers_points(tmp_path):
    first = tmp_path / "001.txt"
    second = tmp_path / "002.txt"
    output = tmp_path / "full.txt"
    write_route(first, "#area-1\n1,111.1,35.1,90.0\n2,111.2,35.2,91.0\n")
    write_route(second, "#area-2\n1,112.1,36.1,180.0\n")
    second.write_text(
        second.read_text(encoding="utf-8").replace(
            '"areas":["bridge-a"]', '"areas":["bridge-b"]'
        ),
        encoding="utf-8",
    )

    point_count = merge_route_files([first, second], output)

    assert point_count == 3
    assert output.read_text(encoding="utf-8").splitlines() == [
        "序号,经度,纬度,航向角(度)",
        '#@ultrasonic_suppression={"areas":["bridge-a","bridge-b"]}',
        "#area-1",
        "1,111.1,35.1,90.0",
        "2,111.2,35.2,91.0",
        "#area-2",
        "3,112.1,36.1,180.0",
    ]


def test_batch_generator_reads_and_writes_post_calib_trigger_metadata():
    source = (Path(__file__).parents[3] / "batch_generate_paths.py").read_text(
        encoding="utf-8"
    )
    assert "post_calib_lateral_recovery_trigger_m" in source
    assert "#@post_calib_lateral_recovery_trigger_m=" in source


def test_merge_route_files_preserves_post_calib_area_trigger_metadata(tmp_path):
    source = tmp_path / "010-Silo-Slope.txt"
    output = tmp_path / "full.txt"
    source.write_text(
        "序号,经度,纬度,航向角(度)\n"
        "#@post_calib_lateral_recovery_trigger_m="
        '{"areas":{"bridge-16-15-end":0.5}}\n'
        "#bridge-16-15-end\n"
        "1,111.1,35.1,180.0\n",
        encoding="utf-8",
    )

    merge_route_files([source], output)

    lines = output.read_text(encoding="utf-8").splitlines()
    assert (
        '#@post_calib_lateral_recovery_trigger_m='
        '{"areas":{"bridge-16-15-end":0.5}}'
    ) in lines


def test_merge_route_files_does_not_replace_previous_output_on_invalid_input(tmp_path):
    source = tmp_path / "001.txt"
    output = tmp_path / "full.txt"
    write_route(source, "#area-1\n1,111.1,35.1,90.0\n")
    output.write_text("previous\n", encoding="utf-8")
    invalid = tmp_path / "002.txt"
    invalid.write_text("序号,经度,纬度,航向角(度)\nnot,a,point,row\n", encoding="utf-8")

    with pytest.raises(ValueError, match="002.txt"):
        merge_route_files([source, invalid], output)

    assert output.read_text(encoding="utf-8") == "previous\n"


def test_merge_preserves_multiple_region_boundaries_in_each_route(tmp_path):
    source = tmp_path / "001.txt"
    output = tmp_path / "full.txt"
    write_route(
        source,
        "#first\n1,111.1,35.1,90.0\n#second\n2,111.2,35.2,91.0\n",
    )

    merge_route_files(iter([source]), output)

    assert output.read_text(encoding="utf-8").splitlines()[2:] == [
        "#first",
        "1,111.1,35.1,90.0",
        "#second",
        "2,111.2,35.2,91.0",
    ]


def test_merge_rejects_non_object_suppression_metadata(tmp_path):
    source = tmp_path / "001.txt"
    output = tmp_path / "full.txt"
    source.write_text(
        "序号,经度,纬度,航向角(度)\n"
        "#@ultrasonic_suppression=[]\n"
        "1,111.1,35.1,90.0\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="滚刷屏蔽元数据必须是对象"):
        merge_route_files([source], output)


def test_map_refresh_launcher_runs_route_sync_before_rendering():
    launcher = PACKAGE_ROOT.parents[1] / "start_rtk_preview.bat"
    source = launcher.read_text(encoding="utf-8")

    assert "batch_generate_paths.py" in source
    assert "common_entry_area.fence.json" in source


def test_batch_main_merges_00x_outputs_and_refreshes_common_fence(tmp_path, monkeypatch):
    script_path = PACKAGE_ROOT.parents[1] / "batch_generate_paths.py"
    spec = importlib.util.spec_from_file_location("batch_generate_paths_test", script_path)
    batch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(batch)

    config_dir = tmp_path / "config"
    output_dir = tmp_path / "cleaning_path"
    config_dir.mkdir()
    output_dir.mkdir()
    for name in ("002.yaml", "001.yaml", "full.yaml", "111.yaml"):
        (config_dir / name).write_text("areas: []\n", encoding="utf-8")

    generated = []

    def fake_process(config_file, destination):
        generated.append(Path(config_file).name)
        route_name = Path(config_file).stem
        (Path(destination) / f"{route_name}.txt").write_text(
            "序号,经度,纬度,航向角(度)\n"
            f"#route-{route_name}\n1,111.{route_name[-1]},35.1,90.0\n",
            encoding="utf-8",
        )

    refreshed = []
    monkeypatch.setattr(batch, "process_config", fake_process)
    monkeypatch.setattr(
        batch,
        "refresh_common_entry_area",
        lambda config, output: refreshed.append((Path(config), Path(output)))
        or (1, 2),
    )

    full_path = output_dir / "full.txt"
    common_path = output_dir / "common_entry_area.fence.json"
    assert batch.main(
        [
            "--config-dir",
            str(config_dir),
            "--output-dir",
            str(output_dir),
            "--full-output",
            str(full_path),
            "--common-entry-config",
            str(config_dir / "full.yaml"),
            "--common-entry-output",
            str(common_path),
        ]
    ) == 0

    assert generated == ["001.yaml", "002.yaml", "111.yaml"]
    assert "#route-001" in full_path.read_text(encoding="utf-8")
    assert "#route-002" in full_path.read_text(encoding="utf-8")
    assert "#route-111" not in full_path.read_text(encoding="utf-8")
    assert refreshed == [(config_dir / "full.yaml", common_path)]


def test_invalid_non_route_template_does_not_block_route_refresh(tmp_path, monkeypatch):
    script_path = PACKAGE_ROOT.parents[1] / "batch_generate_paths.py"
    spec = importlib.util.spec_from_file_location("batch_generate_paths_template_test", script_path)
    batch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(batch)

    config_dir = tmp_path / "config"
    output_dir = tmp_path / "cleaning_path"
    config_dir.mkdir()
    output_dir.mkdir()
    for name in ("001.yaml", "fuyu_slopes_template.yaml", "full.yaml"):
        (config_dir / name).write_text("areas: []\n", encoding="utf-8")

    def fake_process(config_file, destination):
        if Path(config_file).stem == "fuyu_slopes_template":
            raise ValueError("template contains unconfigured coordinates")
        write_route(Path(destination) / "001.txt", "#area\n1,111.1,35.1,90.0\n")

    monkeypatch.setattr(batch, "process_config", fake_process)
    monkeypatch.setattr(batch, "refresh_common_entry_area", lambda config, output: (1, 0))

    assert batch.main(["--config-dir", str(config_dir), "--output-dir", str(output_dir)]) == 0
    assert (output_dir / "full.txt").is_file()


def test_batch_main_keeps_existing_full_when_component_output_is_missing(tmp_path, monkeypatch):
    script_path = PACKAGE_ROOT.parents[1] / "batch_generate_paths.py"
    spec = importlib.util.spec_from_file_location("batch_generate_paths_missing_test", script_path)
    batch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(batch)

    config_dir = tmp_path / "config"
    output_dir = tmp_path / "cleaning_path"
    config_dir.mkdir()
    output_dir.mkdir()
    for name in ("001.yaml", "002.yaml", "full.yaml"):
        (config_dir / name).write_text("areas: []\n", encoding="utf-8")
    full_path = output_dir / "full.txt"
    full_path.write_text("old full\n", encoding="utf-8")

    monkeypatch.setattr(
        batch,
        "process_config",
        lambda config_file, destination: write_route(
            Path(destination) / "001.txt", "#area\n1,111.1,35.1,90.0\n"
        ),
    )

    assert batch.main(
        [
            "--config-dir",
            str(config_dir),
            "--output-dir",
            str(output_dir),
            "--full-output",
            str(full_path),
            "--skip-common-entry-area",
        ]
    ) == 1
    assert full_path.read_text(encoding="utf-8") == "old full\n"
