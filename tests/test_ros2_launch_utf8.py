import codecs
import importlib.util
from pathlib import Path


MODULE_PATH = Path(__file__).parents[1] / "tools" / "ros2_launch_utf8.py"
SPEC = importlib.util.spec_from_file_location("ros2_launch_utf8_test", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_incremental_decoder_preserves_split_utf8_character():
    decoder = codecs.getincrementaldecoder("utf-8")("replace")
    encoded = "航向校准回位".encode("utf-8")
    split = encoded.index("校".encode("utf-8")) + 1

    assert decoder.decode(encoded[:split], final=False) == "航向"
    assert decoder.decode(encoded[split:], final=False) == "校准回位"


def test_decoder_only_replaces_actual_invalid_bytes():
    decoder = codecs.getincrementaldecoder("utf-8")("replace")

    assert decoder.decode(b"ok\xff", final=False) == "ok�"


def test_wrapper_targets_ros2_cli():
    source = (Path(__file__).parents[1] / "tools" / "ros2_utf8_wrapper.py").read_text(
        encoding="utf-8"
    )

    assert 'install()' in source
    assert 'runpy.run_path(ROS2_CLI, run_name="__main__")' in source
