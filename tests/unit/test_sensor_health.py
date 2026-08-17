from core.sensor_health import SensorHealthConfig, SensorHealthMonitor
from core.safety_reasons import SafetyReason


def monitor(**overrides):
    values = {
        "scan_timeout_sec": 1.1,
        "scan_recovery_frames": 3,
        "odom_timeout_sec": 0.3,
        "tf_timeout_sec": 0.3,
        "sensor_startup_grace_sec": 0.0,
    }
    values.update(overrides)
    return SensorHealthMonitor(SensorHealthConfig(**values), start_time=0.0)


def ready(monitor_instance, start=0.0):
    for index in range(3):
        now = start + index * 0.1
        monitor_instance.mark_scan(now, True)
        monitor_instance.mark_odom(now, True)
        monitor_instance.mark_tf(now, True)


def test_scan_stale_causes_recoverable_stop():
    health = monitor()
    ready(health)
    snapshot = health.snapshot(1.5)
    assert SafetyReason.SCAN_STALE.value in snapshot.reasons


def test_scan_timeout_respects_low_scan_rate():
    health = monitor(scan_timeout_sec=1.1)
    ready(health)
    health.mark_odom(1.05, True)
    health.mark_tf(1.05, True)
    assert health.snapshot(1.05).scan_ready
    assert SafetyReason.SCAN_STALE.value not in health.snapshot(1.05).reasons


def test_scan_recovery_requires_multiple_frames():
    health = monitor()
    for now in (0.0, 0.1):
        health.mark_scan(now, True)
    assert not health.snapshot(0.1).scan_ready
    health.mark_scan(0.2, True)
    assert health.snapshot(0.2).scan_ready


def test_odom_stale_causes_stop():
    health = monitor()
    ready(health)
    assert SafetyReason.ODOM_STALE.value in health.snapshot(0.7).reasons


def test_tf_unavailable_causes_stop():
    health = monitor()
    ready(health)
    health.mark_tf(0.2, False)
    assert SafetyReason.TF_UNAVAILABLE.value in health.snapshot(0.7).reasons


def test_sensor_recovery_does_not_clear_other_stop_reason():
    health = monitor()
    ready(health)
    health.mark_scan(0.5, False)
    health.mark_scan(0.6, True)
    health.mark_scan(0.7, True)
    health.mark_scan(0.8, True)
    snapshot = health.snapshot(0.8)
    assert snapshot.scan_ready
    assert SafetyReason.ODOM_STALE.value in snapshot.reasons
