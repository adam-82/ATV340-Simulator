"""Speed-reference-received check and Halt bit, per the ATV340 Modbus manual
(NVE61654).

- Transition 4 (to OPERATION_ENABLED) is only possible once the speed
  reference has been received at least once.
- Halt (control word bit 8) stops the motor without leaving
  OPERATION_ENABLED.
"""

from modbus_simulator.drive_state import Drive, DriveState

SHUTDOWN = 0x0006
SWITCH_ON = 0x0007
ENABLE_OPERATION = 0x000F
HALT = 0x0100


def _sequence(drive: Drive, *words: int) -> None:
    for word in words:
        drive.apply_command_word(word)


# --- Reference received ------------------------------------------------------


def test_enable_operation_blocked_until_reference_received():
    drive = Drive()
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    assert drive.state == DriveState.SWITCHED_ON


def test_switch_on_plus_enable_from_ready_stops_at_switched_on_without_reference():
    # 0x000F from READY_TO_SWITCH_ON still performs transition 3; only 4 waits.
    drive = Drive()
    _sequence(drive, SHUTDOWN, ENABLE_OPERATION)
    assert drive.state == DriveState.SWITCHED_ON


def test_reference_written_before_sequence_allows_enable_operation():
    drive = Drive()
    drive.set_speed_reference(0.0)  # any received value counts, including 0
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_held_enable_operation_completes_when_reference_arrives():
    drive = Drive(ramp_hz_per_s=10.0)
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    assert drive.state == DriveState.SWITCHED_ON

    drive.set_speed_reference(15.0)
    assert drive.state == DriveState.OPERATION_ENABLED
    drive.tick(1.0)
    assert drive.output_freq_hz == 10.0


def test_reference_only_needs_to_be_received_once():
    drive = Drive()
    drive.set_speed_reference(10.0)
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    _sequence(drive, SHUTDOWN)
    _sequence(drive, SWITCH_ON, ENABLE_OPERATION)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_initial_reference_from_constructor_does_not_count_as_received():
    drive = Drive(speed_ref_hz=25.0)
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    assert drive.state == DriveState.SWITCHED_ON
    assert drive.speed_ref_hz == 25.0


# --- Halt -----------------------------------------------------------------------


def _running(speed_hz: float = 20.0) -> Drive:
    drive = Drive(ramp_hz_per_s=10.0)
    drive.set_speed_reference(speed_hz)
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)
    drive.tick(speed_hz / 10.0)
    assert drive.output_freq_hz == speed_hz
    return drive


def test_halt_ramps_to_zero_and_stays_in_operation_enabled():
    drive = _running()
    drive.apply_command_word(ENABLE_OPERATION | HALT)
    assert drive.state == DriveState.OPERATION_ENABLED

    drive.tick(1.0)
    assert drive.output_freq_hz == 10.0
    drive.tick(1.0)
    assert drive.output_freq_hz == 0.0
    assert drive.state == DriveState.OPERATION_ENABLED


def test_releasing_halt_ramps_back_to_reference():
    drive = _running()
    drive.apply_command_word(ENABLE_OPERATION | HALT)
    drive.tick(5.0)

    drive.apply_command_word(ENABLE_OPERATION)
    drive.tick(1.0)
    assert drive.output_freq_hz == 10.0
    drive.tick(1.0)
    assert drive.output_freq_hz == 20.0


def test_enable_operation_with_halt_set_holds_motor_at_zero():
    drive = Drive(ramp_hz_per_s=10.0)
    drive.set_speed_reference(20.0)
    _sequence(drive, SHUTDOWN, SWITCH_ON, ENABLE_OPERATION | HALT)
    assert drive.state == DriveState.OPERATION_ENABLED

    drive.tick(2.0)
    assert drive.output_freq_hz == 0.0
