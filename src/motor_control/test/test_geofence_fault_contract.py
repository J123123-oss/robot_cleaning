from pathlib import Path


def test_motor_control_latches_geofence_fault_and_reports_error_bit():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert "ERROR_GEOFENCE_OUTSIDE = 1024" in source
    assert '"/rtk/geofence_fault_code"' in source
    assert "def geofence_fault_callback" in source
    assert "self.geofence_fault_latched = True" in source
    assert 'self.switch_state("h")' in source
    assert "error |= ERROR_GEOFENCE_OUTSIDE" in source


def test_geofence_fault_bit_follows_existing_bitmask():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert "ERROR_AUTO_CLEANING_LOW_BATTERY = 512" in source
    assert "ERROR_GEOFENCE_OUTSIDE = 1024" in source


def test_auto_entry_is_gated_by_fence_and_recovery_readiness():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert "def geofence_recovery_ready_callback" in source
    assert "self.geofence_recovery_ready" in source
    assert "def _check_auto_cleaning_entry" in source
    assert "self._check_auto_cleaning_entry" in source
    switch_source = source[source.index("def switch_state"):source.index("def _check_auto_cleaning_entry")]
    assert switch_source.index("self._check_auto_cleaning_entry") < switch_source.index(
        "self.current_status = new_state"
    )


def test_auto_entry_can_start_rtk_geofence_recovery():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert "def geofence_recovery_active_callback" in source
    assert "self.geofence_recovery_active" in source
    callback = source[source.index("def rtk_speed_callback"):source.index("def _service_legacy_rtk_motion")]
    assert 'getattr(self, "geofence_recovery_active", False)' in callback


def test_geofence_fault_keeps_nav_status_pause():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    callback = source[source.index("def geofence_fault_callback"):source.index("def cleaning_area_callback")]
    assert 'self.nav_status = "PAUSE"' in callback


def test_geofence_auto_recovery_request_accepts_paused_auto_or_stopped_hold():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert '"/rtk/geofence_auto_recovery_request"' in source
    assert "def geofence_auto_recovery_request_callback" in source
    callback = source[
        source.index("def geofence_auto_recovery_request_callback"):
        source.index("def geofence_recovery_active_callback")
    ]
    assert 'self.current_status not in ("HOLD", "AUTO_CLEANING")' in callback
    assert "_manual_takeover_chassis_stopped" in callback
    assert 'self.switch_state("r")' in callback


def test_post_calib_recovery_exhausted_rejects_auto_entry():
    source = (
        Path(__file__).parents[1] / "motor_control" / "motor_control.py"
    ).read_text(encoding="utf-8")
    assert "def _check_post_calib_recovery_auto_entry" in source
    switch_source = source[
        source.index("def switch_state"):
        source.index("def _check_auto_cleaning_entry")
    ]
    assert "_check_post_calib_recovery_auto_entry" in switch_source
    gate = source[
        source.index("def _check_post_calib_recovery_auto_entry"):
        source.index("def _reject_auto_cleaning_entry")
    ]
    assert "_rtk_post_calib_recovery_terminal" in gate
    assert "_rtk_post_calib_recovery_retry_count" in gate
    callback = source[
        source.index("def rtk_nav_status_callback"):
        source.index("def rtk_error_callback")
    ]
    assert '"post_calib_recovery_terminal"' in callback
    assert '"post_calib_recovery_retry_count"' in callback
