"""Run the ROS 2 CLI after installing the local launch UTF-8 patch."""

from __future__ import annotations

import runpy
import sys

from ros2_launch_utf8 import install


ROS2_CLI = "/opt/ros/jazzy/bin/ros2"


def main() -> None:
    install()
    sys.argv[0] = ROS2_CLI
    runpy.run_path(ROS2_CLI, run_name="__main__")


if __name__ == "__main__":
    main()
