from core.safety_reasons import SafetyReason, SafetyReasonRegistry


def test_multiple_stop_reasons_are_preserved():
    registry = SafetyReasonRegistry()
    registry.activate(SafetyReason.SCAN_STALE, 1.0, source="scan")
    registry.activate(SafetyReason.EXTERNAL_RECOVERABLE_STOP, 1.1, source="operator")
    assert {record.reason for record in registry.active_records} == {
        SafetyReason.SCAN_STALE.value,
        SafetyReason.EXTERNAL_RECOVERABLE_STOP.value,
    }


def test_reason_priority_is_deterministic():
    registry = SafetyReasonRegistry()
    registry.activate(SafetyReason.COMMAND_TIMEOUT, 1.0)
    registry.activate(SafetyReason.SCAN_STALE, 1.1)
    assert registry.active_reason.reason == SafetyReason.SCAN_STALE.value


def test_clearing_one_reason_keeps_other_reason():
    registry = SafetyReasonRegistry()
    registry.activate(SafetyReason.SCAN_STALE, 1.0)
    registry.activate(SafetyReason.EXTERNAL_RECOVERABLE_STOP, 1.0)
    registry.clear(SafetyReason.SCAN_STALE, 2.0)
    assert registry.active_reason.reason == SafetyReason.EXTERNAL_RECOVERABLE_STOP.value


def test_latched_stop_has_highest_priority():
    registry = SafetyReasonRegistry()
    registry.activate(SafetyReason.SCAN_STALE, 1.0)
    registry.activate(SafetyReason.DANGER_LATCHED, 2.0)
    assert registry.active_reason.reason == SafetyReason.DANGER_LATCHED.value

