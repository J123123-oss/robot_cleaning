from base64 import b64decode
from contextlib import closing

from nav_log_follow import follow


def test_resume_across_numbered_parts_and_midnight(tmp_path):
    first = tmp_path / "run20261215.9.log"
    first.write_bytes(b"old\n")
    with closing(follow(tmp_path, ("", 0))) as initial:
        assert next(initial) == [first.name, 4, ""]
    with first.open("ab") as stream:
        stream.write(b"late\n")
    (tmp_path / "run20261215.10.log").write_bytes(b"part\n")
    (tmp_path / "run20261216.log").write_bytes(b"day\n")
    with closing(follow(tmp_path, (first.name, 4))) as resumed:
        assert [b64decode(next(resumed)[2]) for _ in range(3)] == [
            b"late\n", b"part\n", b"day\n"
        ]
