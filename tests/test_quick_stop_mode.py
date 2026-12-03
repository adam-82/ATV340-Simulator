"""Quick stop mode (QStd) behaviour, per the ATV340 Modbus manual (NVE61654).

FST2: fast stop, then change to SWITCH_ON_DISABLED automatically.
FST6: fast stop, then remain in QUICK_STOP_ACTIVE until disable voltage.
"""

import pytest

from modbus_simulator import cli
from modbus_simulator.drive_state import Drive, DriveState, QuickStopMode
from modbus_simulator.registers import StatusBits

SHUTDOWN = 0x0006
SWITCH_ON = 0x0007
ENABLE_OPERATION = 0x000F
DISABLE_VOLTAGE = 0x0000
QUICK_STOP = 0x0002


def _running_drive(mode: QuickStopMode, speed_hz: float = 20.0) -> Drive:
    drive = Drive(ramp_hz_per_s=10.0, quick_stop_mode=mode)
    for word in (SHUTDOWN, SWITCH_ON, ENABLE_OPERATION):
        drive.apply_command_word(word)
    drive.set_speed_reference(speed_hz)
    drive.tick(speed_hz / 10.0)
    assert drive.output_freq_hz == speed_hz
    return drive


def test_default_mode_is_fst6():
    assert Drive().quick_stop_mode == QuickStopMode.FST6


def test_fst2_goes_to_switch_on_disabled_once_stopped():
    drive = _running_drive(QuickStopMode.FST2)
    drive.apply_command_word(QUICK_STOP)
    assert drive.state == DriveState.QUICK_STOP_ACTIVE

    drive.tick(1.0)  # 20 -> 10 Hz, still stopping
    assert drive.state == DriveState.QUICK_STOP_ACTIVE
    assert not (drive.status_word & StatusBits.QUICK_STOP)

    drive.tick(1.0)  # reaches 0 Hz
    assert drive.output_freq_hz == 0.0
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    assert drive.status_word & StatusBits.SWITCHED_ON_DISABLED


def test_fst2_restarts_with_standard_sequence_after_stop():
    drive = _running_drive(QuickStopMode.FST2)
    drive.apply_command_word(QUICK_STOP)
    drive.tick(5.0)
    assert drive.state == DriveState.SWITCH_ON_DISABLED

    # Quick-stop bit still 0 in the held command word: no further change.
    drive.apply_command_word(QUICK_STOP)
    assert drive.state == DriveState.SWITCH_ON_DISABLED

    for word in (SHUTDOWN, SWITCH_ON, ENABLE_OPERATION):
        drive.apply_command_word(word)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_fst2_disable_voltage_during_stop_still_allowed():
    drive = _running_drive(QuickStopMode.FST2)
    drive.apply_command_word(QUICK_STOP)
    drive.apply_command_word(DISABLE_VOLTAGE)
    assert drive.state == DriveState.SWITCH_ON_DISABLED


def test_fst6_stays_in_quick_stop_active_after_stop():
    drive = _running_drive(QuickStopMode.FST6)
    drive.apply_command_word(QUICK_STOP)
    drive.tick(5.0)
    assert drive.output_freq_hz == 0.0
    assert drive.state == DriveState.QUICK_STOP_ACTIVE

    drive.apply_command_word(DISABLE_VOLTAGE)
    assert drive.state == DriveState.SWITCH_ON_DISABLED


@pytest.mark.parametrize(
    ("argv", "expected"),
    [([], QuickStopMode.FST6), (["--quick-stop-mode", "fst2"], QuickStopMode.FST2)],
)
def test_cli_quick_stop_mode_flag(argv, expected):
    args = cli.build_parser().parse_args(argv)
    assert args.quick_stop_mode == expected


def test_cli_rejects_unknown_quick_stop_mode(capsys):
    with pytest.raises(SystemExit):
        cli.build_parser().parse_args(["--quick-stop-mode", "fst9"])
