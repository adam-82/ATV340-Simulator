import asyncio

import pytest

from modbus_simulator import drive_state
from modbus_simulator import registers as regs
from modbus_simulator.drive_state import Drive
from modbus_simulator.mbclient import parse_value, resolve_register
from modbus_simulator.server import _make_action


def test_write_after_idle_ramps_instead_of_jumping(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(drive_state.time, "monotonic", lambda: clock[0])
    drive = Drive(ramp_hz_per_s=10.0)
    for word in (0x0006, 0x0007, 0x000F):
        drive.apply_command_word(word)
    action = _make_action(drive)

    base = min(r.address for r in regs.ALL_REGISTERS)
    block = [0] * (max(r.address for r in regs.ALL_REGISTERS) - base + 1)

    # 5 s of idle time, then a speed write. The idle time happened at a
    # setpoint of 0, so output must still be 0 right after the write.
    clock[0] += 5.0
    asyncio.run(action(6, base, regs.SPEED_REF.address, 1, block, [250]))
    assert drive.output_freq_hz == 0.0

    clock[0] += 1.0
    asyncio.run(action(3, base, regs.OUTPUT_FREQ.address, 1, block, None))
    assert drive.output_freq_hz == 10.0


def test_raw_address_resolves_to_known_register():
    assert resolve_register("8502") is regs.SPEED_REF
    assert resolve_register("0x2136") is regs.SPEED_REF
    assert resolve_register("9999") == 9999


@pytest.mark.parametrize(
    ("register", "text"),
    [(regs.SPEED_REF, "4000"), (regs.CMD_WORD, "0x1000F"), (regs.CMD_WORD, "-40000")],
)
def test_parse_value_rejects_out_of_range(register, text):
    with pytest.raises(ValueError, match="out of range"):
        parse_value(register, text)


def test_parse_value_accepts_signed_and_unsigned_extremes():
    assert parse_value(regs.SPEED_REF, "-3276.8") == 0x8000
    assert parse_value(regs.CMD_WORD, "0xFFFF") == 0xFFFF
    assert parse_value(regs.ANALOG_OUTPUT_1, "-1") == 0xFFFF
