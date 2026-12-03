"""Pure drive-state logic for the ATV340 simulator (no Modbus/I-O dependencies).

Models the CiA 402 state machine used by Schneider Altivar drives, plus
speed ramping, fault handling, and the digital/analog I/O the simulator
exposes over Modbus.
"""

import time
from dataclasses import dataclass, field
from enum import Enum, auto

from .registers import CmdBits, StatusBits


class DriveState(Enum):
    SWITCH_ON_DISABLED = auto()
    READY_TO_SWITCH_ON = auto()
    SWITCHED_ON = auto()
    OPERATION_ENABLED = auto()
    QUICK_STOP_ACTIVE = auto()
    FAULT = auto()


class QuickStopMode(Enum):
    """[Quick stop mode] QStd: what the drive does once a quick stop completes."""

    FST2 = "fst2"  # fast stop, then change to SWITCH_ON_DISABLED
    FST6 = "fst6"  # fast stop, then stay in QUICK_STOP_ACTIVE until disable voltage


class Command(Enum):
    """CiA 402 device-control commands, decoded from control word bits 0-3."""

    DISABLE_VOLTAGE = auto()
    QUICK_STOP = auto()
    SHUTDOWN = auto()
    SWITCH_ON = auto()  # also "disable operation" from OPERATION_ENABLED
    ENABLE_OPERATION = auto()  # also "switch on + enable operation"


def _decode_command(
    switch_on: bool, enable_voltage: bool, quick_stop: bool, enable_operation: bool
) -> Command:
    if not enable_voltage:
        return Command.DISABLE_VOLTAGE
    if not quick_stop:
        return Command.QUICK_STOP
    if not switch_on:
        return Command.SHUTDOWN
    if not enable_operation:
        return Command.SWITCH_ON
    return Command.ENABLE_OPERATION


# CiA 402 (IEC 61800-7-201) state transitions; the comments give the
# standard transition numbers. A command with no entry for the current state
# is not a valid transition from it and leaves the state unchanged, as on a
# real drive. FAULT is handled separately (only a fault reset leaves it), and
# the optional transition 16 (QUICK_STOP_ACTIVE -> OPERATION_ENABLED) is not
# supported, so recovering from a quick stop means re-running the sequence.
_TRANSITIONS: dict[DriveState, dict[Command, DriveState]] = {
    DriveState.SWITCH_ON_DISABLED: {
        Command.SHUTDOWN: DriveState.READY_TO_SWITCH_ON,  # 2
    },
    DriveState.READY_TO_SWITCH_ON: {
        Command.DISABLE_VOLTAGE: DriveState.SWITCH_ON_DISABLED,  # 7
        Command.QUICK_STOP: DriveState.SWITCH_ON_DISABLED,  # 7
        Command.SWITCH_ON: DriveState.SWITCHED_ON,  # 3
        Command.ENABLE_OPERATION: DriveState.OPERATION_ENABLED,  # 3 + 4
    },
    DriveState.SWITCHED_ON: {
        Command.DISABLE_VOLTAGE: DriveState.SWITCH_ON_DISABLED,  # 10
        Command.QUICK_STOP: DriveState.SWITCH_ON_DISABLED,  # 10
        Command.SHUTDOWN: DriveState.READY_TO_SWITCH_ON,  # 6
        Command.ENABLE_OPERATION: DriveState.OPERATION_ENABLED,  # 4
    },
    DriveState.OPERATION_ENABLED: {
        Command.DISABLE_VOLTAGE: DriveState.SWITCH_ON_DISABLED,  # 9
        Command.QUICK_STOP: DriveState.QUICK_STOP_ACTIVE,  # 11
        Command.SHUTDOWN: DriveState.READY_TO_SWITCH_ON,  # 8
        Command.SWITCH_ON: DriveState.SWITCHED_ON,  # 5
    },
    DriveState.QUICK_STOP_ACTIVE: {
        Command.DISABLE_VOLTAGE: DriveState.SWITCH_ON_DISABLED,  # 12
    },
}


def _next_state(state: DriveState, command: Command) -> DriveState:
    return _TRANSITIONS.get(state, {}).get(command, state)


def _status_word_for_state(state: DriveState) -> int:
    bits = StatusBits(0)
    if state in (
        DriveState.READY_TO_SWITCH_ON,
        DriveState.SWITCHED_ON,
        DriveState.OPERATION_ENABLED,
        DriveState.QUICK_STOP_ACTIVE,
    ):
        bits |= StatusBits.READY_TO_SWITCH_ON
    if state in (DriveState.SWITCHED_ON, DriveState.OPERATION_ENABLED):
        bits |= StatusBits.SWITCHED_ON
    if state == DriveState.OPERATION_ENABLED:
        bits |= StatusBits.OPERATION_ENABLED
    if state == DriveState.FAULT:
        bits |= StatusBits.FAULT
    if state != DriveState.SWITCH_ON_DISABLED:
        bits |= StatusBits.VOLTAGE_ENABLED
    if state != DriveState.QUICK_STOP_ACTIVE:
        bits |= StatusBits.QUICK_STOP
    if state == DriveState.SWITCH_ON_DISABLED:
        bits |= StatusBits.SWITCHED_ON_DISABLED
    bits |= StatusBits.REMOTE
    return int(bits)


@dataclass
class Drive:
    ramp_hz_per_s: float = 10.0
    quick_stop_mode: QuickStopMode = QuickStopMode.FST6

    state: DriveState = DriveState.SWITCH_ON_DISABLED
    command_word: int = 0
    speed_ref_hz: float = 0.0
    output_freq_hz: float = 0.0
    fault_code: int = 0

    digital_inputs: int = 0
    digital_outputs: int = 0
    analog_inputs: list[int] = field(default_factory=lambda: [0, 0])
    analog_outputs: list[int] = field(default_factory=lambda: [0])

    # The drive refuses transition 4 (-> OPERATION_ENABLED) until a speed
    # reference has been received at least once. An initial `speed_ref_hz`
    # passed to the constructor doesn't count; only `set_speed_reference()`.
    speed_ref_received: bool = field(default=False, init=False)

    _prev_fault_reset_bit: bool = field(default=False, repr=False)
    _last_update: float = field(default_factory=time.monotonic, repr=False)

    @property
    def status_word(self) -> int:
        """The status word, derived from the current state and output.

        Bit 10 "Target reached" is only set in OPERATION_ENABLED, once the
        output has reached its target (0 while Halt is set).
        """
        word = _status_word_for_state(self.state)
        if (
            self.state == DriveState.OPERATION_ENABLED
            and self.output_freq_hz == self._target_hz()
        ):
            word |= StatusBits.TARGET_REACHED
        return int(word)

    def _target_hz(self) -> float:
        # Halt (bit 8) stops the motor on the ramp but stays in
        # OPERATION_ENABLED; clearing it ramps back up to the reference.
        running = self.state == DriveState.OPERATION_ENABLED and not (
            self.command_word & CmdBits.HALT
        )
        return self.speed_ref_hz if running else 0.0

    def apply_command_word(self, cmd: int) -> None:
        cmd &= 0xFFFF
        self.command_word = cmd
        switch_on = bool(cmd & CmdBits.SWITCH_ON)
        enable_voltage = bool(cmd & CmdBits.ENABLE_VOLTAGE)
        quick_stop = bool(cmd & CmdBits.QUICK_STOP)
        enable_operation = bool(cmd & CmdBits.ENABLE_OPERATION)
        fault_reset = bool(cmd & CmdBits.FAULT_RESET)

        if self.state == DriveState.FAULT:
            if fault_reset and not self._prev_fault_reset_bit:
                self.state = DriveState.SWITCH_ON_DISABLED
                self.fault_code = 0
        else:
            command = _decode_command(
                switch_on, enable_voltage, quick_stop, enable_operation
            )
            next_state = _next_state(self.state, command)
            if (
                next_state == DriveState.OPERATION_ENABLED
                and self.state != DriveState.OPERATION_ENABLED
                and not self.speed_ref_received
            ):
                # Transition 4 must wait for the reference. From
                # READY_TO_SWITCH_ON, transition 3 still happens.
                next_state = DriveState.SWITCHED_ON
            self.state = next_state

        self._prev_fault_reset_bit = fault_reset

    def set_speed_reference(self, hz: float) -> None:
        self.speed_ref_hz = hz
        if not self.speed_ref_received:
            self.speed_ref_received = True
            # The control word is level-triggered: an enable operation that
            # was held back waiting for the reference completes now.
            if self.state == DriveState.SWITCHED_ON:
                self.apply_command_word(self.command_word)

    def tick(self, dt: float) -> None:
        if self.state == DriveState.FAULT:
            self.output_freq_hz = 0.0
            return
        target = self._target_hz()
        max_step = self.ramp_hz_per_s * dt
        delta = target - self.output_freq_hz
        if abs(delta) <= max_step:
            self.output_freq_hz = target
        else:
            self.output_freq_hz += max_step if delta > 0 else -max_step

        # FST2: once the quick stop has brought the motor to rest, the drive
        # leaves QUICK_STOP_ACTIVE on its own (transition 12).
        if (
            self.state == DriveState.QUICK_STOP_ACTIVE
            and self.quick_stop_mode == QuickStopMode.FST2
            and self.output_freq_hz == 0.0
        ):
            self.state = DriveState.SWITCH_ON_DISABLED

    def tick_realtime(self) -> None:
        now = time.monotonic()
        dt = now - self._last_update
        self._last_update = now
        if dt > 0:
            self.tick(dt)

    def inject_fault(self, code: int) -> None:
        self.fault_code = code
        self.output_freq_hz = 0.0
        self.state = DriveState.FAULT

    def reset_fault(self) -> None:
        if self.state == DriveState.FAULT:
            self.state = DriveState.SWITCH_ON_DISABLED
            self.fault_code = 0

    def set_digital_input(self, bit: int, value: bool) -> None:
        if value:
            self.digital_inputs |= 1 << bit
        else:
            self.digital_inputs &= ~(1 << bit)

    def set_analog_input(self, index: int, value: int) -> None:
        self.analog_inputs[index] = value

    def set_digital_output(self, word: int) -> None:
        self.digital_outputs = word & 0xFFFF

    def set_analog_output(self, index: int, value: int) -> None:
        self.analog_outputs[index] = value
