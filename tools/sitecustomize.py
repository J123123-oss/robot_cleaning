"""Install local runtime patches for the ROS 2 launch process."""

try:
    from ros2_launch_utf8 import install
    install()
except (ImportError, ModuleNotFoundError):
    # Non-ROS Python tools share this PYTHONPATH and do not need the patch.
    pass
