"""Boot continuity: same boot, reboot, wrap, uuid change, missing record (the cases Zach's re-home decision rests on)."""

import pytest

from robot_diagnostics import evaluate
from robot_diagnostics.stock.boot import (BootContinuityConfig, BootStamp, BootToleranceConfig, BootVerdict,
                                          classify_boot)

UUID = "e68d08fb0123456789abcdef00112233"
HOST = "host-boot-a"


def stamp(uptime_ms, at_s, *, board=UUID, host=HOST, wall_offset=1_764_000_000.0, rtt=0.002, bits=32):
    return BootStamp(board_id=board, uptime_ms=uptime_ms, host_wall_s=wall_offset + at_s, host_boottime_s=at_s,
                     host_boot_id=host, round_trip_s=rtt, counter_bits=bits)


def test_same_boot_after_an_adapter_replug():
    last = stamp(3_600_000, 100.0)  # board up an hour at the last read
    now = stamp(3_600_000 + 600_000 + 3, 700.0)  # ten minutes later, 3 ms of jitter
    d = classify_boot(last, now)
    assert d.verdict is BootVerdict.SAME_BOOT and d.kept_power
    assert d.residual_ms == pytest.approx(3.0)
    assert d.clock == "boottime"


def test_reboot_counter_dropped():
    d = classify_boot(stamp(3_600_000, 100.0), stamp(5_000, 700.0))
    assert d.verdict is BootVerdict.REBOOTED and d.code == "CounterDropped"


def test_reboot_counter_behind_but_not_dropped():
    # last read 10 s after power-on; cut at once; back on; read 60 s later -> counter ~55 s > 10 s, yet 15 s short
    d = classify_boot(stamp(10_000, 0.0), stamp(55_000, 60.0))
    assert d.verdict is BootVerdict.REBOOTED and d.code == "CounterBehind"
    assert d.residual_ms == pytest.approx(-15_000.0)


def test_counter_ahead_of_host_is_unknown():
    d = classify_boot(stamp(10_000, 0.0), stamp(80_000, 60.0))
    assert d.verdict is BootVerdict.UNKNOWN and d.code == "CounterAhead"


def test_wrap_is_unknown():
    top = 2**32
    last = stamp(top - 5_000, 0.0)
    assert classify_boot(last, stamp(5_000, 10.0)).verdict is BootVerdict.UNKNOWN  # wrapped: dropped but explainable
    assert classify_boot(last, stamp(5_000, 10.0)).code == "CounterWrap"
    assert classify_boot(stamp(top - 60_000, 0.0), stamp(top - 50_000, 10.0)).verdict is BootVerdict.SAME_BOOT


def test_uuid_change_is_a_different_board():
    d = classify_boot(stamp(3_600_000, 0.0), stamp(3_610_000, 10.0, board="ffffffff" + UUID[8:]))
    assert d.verdict is BootVerdict.DIFFERENT_BOARD


def test_uuid_compare_ignores_case():
    assert classify_boot(stamp(1_000, 0.0), stamp(11_000, 10.0, board=UUID.upper())).kept_power


@pytest.mark.parametrize("last,now,code", [
    (None, stamp(1_000, 0.0), "NoRecord"),
    (stamp(None, 0.0), stamp(1_000, 1.0), "NoCounter"),
    (stamp(1_000, 0.0), stamp(None, 1.0), "NoCounter"),
    (stamp(1_000, 0.0, board=""), stamp(2_000, 1.0), "NoBoardId"),
    (stamp(1_000, 5.0, host="other"), stamp(2_000, 6.0, wall_offset=1_763_000_000.0), "HostClockBackwards"),
])
def test_missing_evidence_is_unknown(last, now, code):
    d = classify_boot(last, now)
    assert d.verdict is BootVerdict.UNKNOWN and not d.kept_power and d.code == code


def test_other_host_boot_uses_wall_clock():
    last = stamp(1_000_000, 5000.0, host="before-reboot")
    now = stamp(1_000_000 + 7_200_000, 30.0, host="after-reboot", wall_offset=1_764_000_000.0 + 5000.0 + 7200.0 - 30.0)
    d = classify_boot(last, now)
    assert d.clock == "wall" and d.verdict is BootVerdict.SAME_BOOT


def test_tolerance_grows_with_elapsed_and_round_trip():
    cfg = BootToleranceConfig(abs_ms=10.0, drift_ppm=100.0)
    d = classify_boot(stamp(0, 0.0, rtt=0.004), stamp(3_600_000, 3600.0, rtt=0.006), cfg)
    assert d.tolerance_ms == pytest.approx(10.0 + 360.0 + 5.0)
    # just outside it is a reboot, just inside the same boot
    assert classify_boot(stamp(0, 0.0), stamp(3_600_000 - 400, 3600.0), cfg).verdict is BootVerdict.REBOOTED
    assert classify_boot(stamp(0, 0.0), stamp(3_600_000 - 350, 3600.0), cfg).verdict is BootVerdict.SAME_BOOT


def test_record_round_trips():
    s = stamp(123, 4.5)
    assert BootStamp.from_dict(s.to_dict()) == s
    with pytest.raises(ValueError):
        BootStamp.from_dict({**s.to_dict(), "schema": "other/1"})


def test_registered_diagnostic():
    cfg = BootContinuityConfig()
    same = evaluate("stock.boot_continuity", cfg, (stamp(1_000, 0.0), stamp(11_002, 10.0)), subject="rack/can11")
    assert same.verdict == "pass" and same.unit == "ms" and same.value == pytest.approx(2.0)
    rebooted = evaluate("stock.boot_continuity", cfg, (stamp(10_000, 0.0).to_dict(), stamp(500, 10.0).to_dict()),
                        subject="rack/can11")
    assert rebooted.verdict == "fail" and rebooted.code == "CounterDropped"
    unknown = evaluate("stock.boot_continuity", cfg, (None, stamp(500, 10.0)), subject="rack/can11")
    assert unknown.verdict == "not_run" and unknown.code == "NoRecord"
