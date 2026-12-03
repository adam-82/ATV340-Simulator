from modbus_simulator.drive_state import Drive, DriveState
from modbus_simulator.registers import CmdBits, StatusBits


def cmd(*bits: CmdBits) -> int:
    value = 0
    for bit in bits:
        value |= bit
    return value


SHUTDOWN = 0x0006
SWITCH_ON = 0x0007
ENABLE_OPERATION = 0x000F
DISABLE_VOLTAGE = 0x0000
QUICK_STOP = 0x0002


def test_default_power_up_state():
    drive = Drive()
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    assert drive.status_word & StatusBits.SWITCHED_ON_DISABLED
    assert not (drive.status_word & StatusBits.VOLTAGE_ENABLED)


def test_cia402_bring_up_sequence_reaches_operation_enabled():
    drive = Drive()
    drive.set_speed_reference(0.0)  # transition 4 needs a received reference

    # Shutdown: enable voltage + quick stop normal, switch-on still 0.
    drive.apply_command_word(cmd(CmdBits.ENABLE_VOLTAGE, CmdBits.QUICK_STOP))
    assert drive.state == DriveState.READY_TO_SWITCH_ON

    # Switch on.
    drive.apply_command_word(
        cmd(CmdBits.SWITCH_ON, CmdBits.ENABLE_VOLTAGE, CmdBits.QUICK_STOP)
    )
    assert drive.state == DriveState.SWITCHED_ON

    # Enable operation.
    drive.apply_command_word(
        cmd(
            CmdBits.SWITCH_ON,
            CmdBits.ENABLE_VOLTAGE,
            CmdBits.QUICK_STOP,
            CmdBits.ENABLE_OPERATION,
        )
    )
    assert drive.state == DriveState.OPERATION_ENABLED
    assert drive.status_word & StatusBits.OPERATION_ENABLED


def _bring_up(drive: Drive) -> None:
    if not drive.speed_ref_received:
        drive.set_speed_reference(0.0)
    for word in (SHUTDOWN, SWITCH_ON, ENABLE_OPERATION):
        drive.apply_command_word(word)


def test_speed_ramps_toward_setpoint_over_multiple_ticks():
    drive = Drive(ramp_hz_per_s=10.0)
    _bring_up(drive)
    drive.set_speed_reference(25.0)

    drive.tick(1.0)
    assert drive.output_freq_hz == 10.0
    drive.tick(1.0)
    assert drive.output_freq_hz == 20.0
    drive.tick(1.0)
    assert drive.output_freq_hz == 25.0  # clamps at setpoint, doesn't overshoot
    drive.tick(1.0)
    assert drive.output_freq_hz == 25.0


def test_fault_injection_forces_fault_state_and_zeroes_output():
    drive = Drive()
    _bring_up(drive)
    drive.set_speed_reference(30.0)
    drive.tick(5.0)
    assert drive.output_freq_hz > 0

    drive.inject_fault(9)  # OCF
    assert drive.state == DriveState.FAULT
    assert drive.fault_code == 9
    assert drive.output_freq_hz == 0.0
    assert drive.status_word & StatusBits.FAULT

    drive.tick(1.0)
    assert drive.output_freq_hz == 0.0  # stays at zero while faulted


def test_fault_reset_gated_on_reset_bit():
    drive = Drive()
    _bring_up(drive)
    drive.inject_fault(9)

    # A command word without the fault-reset bit must not clear the fault.
    drive.apply_command_word(cmd(CmdBits.ENABLE_VOLTAGE, CmdBits.QUICK_STOP))
    assert drive.state == DriveState.FAULT

    # 0 -> 1 transition on the fault-reset bit clears it.
    drive.apply_command_word(
        cmd(CmdBits.ENABLE_VOLTAGE, CmdBits.QUICK_STOP, CmdBits.FAULT_RESET)
    )
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    assert drive.fault_code == 0


def test_console_reset_fault_helper():
    drive = Drive()
    _bring_up(drive)
    drive.inject_fault(17)
    drive.reset_fault()
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    assert drive.fault_code == 0


def test_digital_input_bit_set_and_read():
    drive = Drive()
    drive.set_digital_input(0, True)
    assert drive.digital_inputs == 0b1
    drive.set_digital_input(2, True)
    assert drive.digital_inputs == 0b101
    drive.set_digital_input(0, False)
    assert drive.digital_inputs == 0b100


def test_digital_output_write_reflected():
    drive = Drive()
    drive.set_digital_output(0b11)
    assert drive.digital_outputs == 0b11


def test_analog_input_output_round_trip():
    drive = Drive()
    drive.set_analog_input(0, 2500)
    drive.set_analog_input(1, -100)
    assert drive.analog_inputs == [2500, -100]

    drive.set_analog_output(0, 1234)
    assert drive.analog_outputs == [1234]


def test_enable_operation_from_power_up_is_rejected():
    drive = Drive()
    drive.apply_command_word(ENABLE_OPERATION)
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    assert drive.status_word & StatusBits.SWITCHED_ON_DISABLED

    drive.apply_command_word(SWITCH_ON)
    assert drive.state == DriveState.SWITCH_ON_DISABLED


def test_switch_on_plus_enable_operation_from_ready_to_switch_on():
    # CiA 402 transitions 3 + 4 in one command.
    drive = Drive()
    drive.set_speed_reference(0.0)
    drive.apply_command_word(SHUTDOWN)
    drive.apply_command_word(ENABLE_OPERATION)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_disable_operation_returns_to_switched_on():
    drive = Drive()
    _bring_up(drive)
    drive.apply_command_word(SWITCH_ON)
    assert drive.state == DriveState.SWITCHED_ON


def test_shutdown_from_operation_enabled():
    drive = Drive()
    _bring_up(drive)
    drive.apply_command_word(SHUTDOWN)
    assert drive.state == DriveState.READY_TO_SWITCH_ON


def test_quick_stop_only_from_operation_enabled():
    drive = Drive()
    drive.apply_command_word(QUICK_STOP)
    assert drive.state == DriveState.SWITCH_ON_DISABLED

    drive.apply_command_word(SHUTDOWN)
    drive.apply_command_word(QUICK_STOP)
    assert drive.state == DriveState.SWITCH_ON_DISABLED  # transition 7

    _bring_up(drive)
    drive.apply_command_word(QUICK_STOP)
    assert drive.state == DriveState.QUICK_STOP_ACTIVE  # transition 11


def test_quick_stop_active_needs_disable_voltage_and_full_restart():
    drive = Drive(ramp_hz_per_s=10.0)
    _bring_up(drive)
    drive.set_speed_reference(20.0)
    drive.tick(2.0)
    drive.apply_command_word(QUICK_STOP)

    # Enable operation / shutdown are not valid from QUICK_STOP_ACTIVE.
    drive.apply_command_word(ENABLE_OPERATION)
    assert drive.state == DriveState.QUICK_STOP_ACTIVE
    drive.apply_command_word(SHUTDOWN)
    assert drive.state == DriveState.QUICK_STOP_ACTIVE
    drive.tick(1.0)
    assert drive.output_freq_hz == 10.0  # still ramping down

    drive.apply_command_word(DISABLE_VOLTAGE)
    assert drive.state == DriveState.SWITCH_ON_DISABLED
    _bring_up(drive)
    assert drive.state == DriveState.OPERATION_ENABLED


def test_disable_voltage_from_any_powered_state():
    for setup in ((SHUTDOWN,), (SHUTDOWN, SWITCH_ON), (SHUTDOWN, SWITCH_ON, ENABLE_OPERATION)):
        drive = Drive()
        for word in setup:
            drive.apply_command_word(word)
        drive.apply_command_word(DISABLE_VOLTAGE)
        assert drive.state == DriveState.SWITCH_ON_DISABLED
