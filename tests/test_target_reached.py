"""Status word bit 10 "Target reached" (ATV340 manual: "Reference value
reached"): set only in OPERATION_ENABLED once the output frequency has
reached its target, which is 0 while Halt is set."""

from modbus_simulator.drive_state import Drive, DriveState
from modbus_simulator.registers import StatusBits

SHUTDOWN = 0x0006
SWITCH_ON = 0x0007
ENABLE_OPERATION = 0x000F
HALT = 0x0100


def _enabled(speed_hz: float) -> Drive:
    drive = Drive(ramp_hz_per_s=10.0)
    drive.set_speed_reference(speed_hz)
    for word in (SHUTDOWN, SWITCH_ON, ENABLE_OPERATION):
        drive.apply_command_word(word)
    assert drive.state == DriveState.OPERATION_ENABLED
    return drive


def _target_reached(drive: Drive) -> bool:
    return bool(drive.status_word & StatusBits.TARGET_REACHED)


def test_clear_while_ramping_up_and_set_once_at_reference():
    drive = _enabled(20.0)
    assert not _target_reached(drive)
    drive.tick(1.0)  # 10 Hz
    assert not _target_reached(drive)
    drive.tick(1.0)  # 20 Hz
    assert _target_reached(drive)


def test_clears_immediately_when_reference_changes():
    drive = _enabled(20.0)
    drive.tick(2.0)
    assert _target_reached(drive)

    drive.set_speed_reference(30.0)  # no tick yet
    assert not _target_reached(drive)
    drive.tick(1.0)
    assert _target_reached(drive)


def test_set_immediately_with_zero_reference():
    drive = _enabled(0.0)
    assert _target_reached(drive)


def test_halt_clears_while_stopping_and_sets_once_stopped():
    drive = _enabled(20.0)
    drive.tick(2.0)

    drive.apply_command_word(ENABLE_OPERATION | HALT)
    assert not _target_reached(drive)
    drive.tick(1.0)  # 10 Hz
    assert not _target_reached(drive)
    drive.tick(1.0)  # 0 Hz: halt complete
    assert _target_reached(drive)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_never_set_outside_operation_enabled():
    drive = Drive()
    assert not _target_reached(drive)  # SWITCH_ON_DISABLED, output 0

    drive = _enabled(20.0)
    drive.tick(2.0)
    drive.apply_command_word(SWITCH_ON)  # disable operation, ramps down
    drive.tick(5.0)
    assert drive.state == DriveState.SWITCHED_ON
    assert drive.output_freq_hz == 0.0
    assert not _target_reached(drive)

    drive.inject_fault(9)
    assert not _target_reached(drive)
