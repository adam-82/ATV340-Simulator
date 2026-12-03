# Architecture

How the ATV340 simulator is put together, and why a couple of things aren't
quite what the original plan (`plan.md`) described.

## Overview

One plain Python object, `Drive` (`drive_state.py`), holds all simulated
state: CiA 402 drive state, command/status words, speed reference, output
frequency, fault code, and digital/analog I/O. Everything else reads or
writes that single object:

```
                  ┌─────────┐
  Modbus client ─►│  Drive  │◄─ console commands
  (PLC/SCADA)     │ (state) │   (you, typing)
                  └─────────┘
                    ▲     ▲
            server.py     console.py
```

Nothing is persisted — state lives in memory for the life of the process.

## `registers.py` — the register map

Static data: Modbus addresses (`CMD_WORD = 8501`, `STATUS_WORD = 3201`, ...)
extracted from Schneider's "ATV340 Communication Parameters" spreadsheet
(doc ref NVE61728, v4.6 — not included in this repo), plus `IntFlag` enums
(`CmdBits`, `StatusBits`, `DigitalInputBits`, `DigitalOutputBits`) so the
rest of the code can write `CmdBits.SWITCH_ON` instead of a bare `1`.

`to_u16`/`from_u16` convert between Python's signed ints and the raw
unsigned 16-bit values a Modbus register actually carries on the wire —
needed because speed/frequency can go negative (reverse direction) but a
register is just an unsigned word.

## `drive_state.py` — the state machine

Pure logic, no Modbus/async imports, so it's fully testable in isolation.

- `DriveState`: the CiA 402 states (`SWITCH_ON_DISABLED`,
  `READY_TO_SWITCH_ON`, `SWITCHED_ON`, `OPERATION_ENABLED`,
  `QUICK_STOP_ACTIVE`, `FAULT`).
- `_decode_command()` + `_TRANSITIONS`: decode the four control bits
  (switch-on, enable-voltage, quick-stop, enable-operation) into a CiA 402
  command, then look up the next state from the *current* state using the
  standard transition table. A command that isn't a valid transition from
  the current state is ignored, as on a real drive. For example, `0x000F`
  from `SWITCH_ON_DISABLED` does nothing; you need `0x0006` first. From
  `READY_TO_SWITCH_ON`, `0x000F` is the standard "switch on + enable
  operation" command and goes straight to `OPERATION_ENABLED`.
  There is no direct return from `QUICK_STOP_ACTIVE` to
  `OPERATION_ENABLED`; the ATV340 Modbus manual (NVE61654) requires going
  through `SWITCH_ON_DISABLED` first. How the drive gets there depends on
  `quick_stop_mode`, which models the drive's [Quick stop mode] `QStd`
  parameter (`--quick-stop-mode` on the CLI):
  - `FST6` (default): stays in `QUICK_STOP_ACTIVE` after stopping, until
    a disable voltage command (`0x0000`).
  - `FST2`: `tick()` moves the drive to `SWITCH_ON_DISABLED` as soon as
    output reaches 0.

  The quick stop uses the normal `ramp_hz_per_s`; a separate fast-stop
  ramp is not modelled.
- `speed_ref_received`: the manual says transition 4 (to
  `OPERATION_ENABLED`) "is possible only after the reference value has been
  received once". `apply_command_word()` holds the drive in `SWITCHED_ON`
  until `set_speed_reference()` has been called at least once. A
  `speed_ref_hz` passed to the constructor (the CLI's `--initial-speed-ref`)
  deliberately doesn't count. Because a real drive evaluates the control
  word continuously rather than on writes, the first
  `set_speed_reference()` re-applies the current command word, so a held
  `0x000F` completes as soon as the reference arrives.
- `_status_word_for_state()`: the reverse — builds the status-word bits a
  real drive would report for a given state.
- `Drive.status_word`: a read-only property, computed on every read from
  the state bits plus bit 10 "Target reached". That bit is set only in
  `OPERATION_ENABLED` once `output_freq_hz` has reached its target: the
  speed reference, or 0 while Halt is set. Because it's computed, it can't
  go stale when the reference changes between ticks.
- `Drive.tick(dt)`: the one bit of "physics". Nudges `output_freq_hz`
  toward a target by at most `ramp_hz_per_s * dt`, so speed changes ramp
  instead of snapping instantly. The target is `speed_ref_hz` only in
  `OPERATION_ENABLED` with the Halt bit (bit 8) clear; otherwise it is 0, so
  the motor ramps down. Halt doesn't change the state: the drive stays in
  `OPERATION_ENABLED` and ramps back up when the bit is cleared. In
  `FAULT`, output drops to 0 immediately.
- `Drive.tick_realtime()`: wraps `tick()` using an internal monotonic
  clock, so callers don't have to track elapsed time themselves.

## `server.py` — Modbus wiring (and a plan deviation)

The original plan assumed pymodbus's classic API: subclass a data block
and override `setValues`/`getValues` to intercept writes. **pymodbus 3.15
(the version that resolved via `uv add pymodbus`) removed that API
entirely.** It's replaced with a declarative `SimData`/`SimDevice` model
plus a single `action` callback per device, invoked on *every* register
access (read or write, any address) with the device's *entire* register
block passed in (not just the addresses touched by that request).

The `action` callback (`_make_action` in `server.py`) does three things on
every access:

1. Call `drive.tick_realtime()` to advance the ramp by the real time
   elapsed since the last access, using the setpoint and state that were
   in effect during that time.
2. If the access is a write to `CMD_WORD`, `SPEED_REF`, `DIGITAL_OUTPUTS`,
   or `ANALOG_OUTPUT_1`, decode the value and call the matching `Drive`
   method. A write that touches any other address (a read-only register
   or an unmapped one) is rejected as a whole, before any of it is
   applied, by returning `ExcCodes.ILLEGAL_ADDRESS` from the callback.
   The client gets a Modbus exception response (code 0x02), as it would
   from a real drive. The writable set is `WRITABLE_REGISTERS` in
   `registers.py`.
3. Write `Drive`'s current values into every register slot, so whatever
   was just read comes back fresh.

Consequence: there's no background thread doing periodic ticking — state
only advances when something touches the device. For a simulator that a
PLC polls continuously, that's indistinguishable from true real-time
ticking; the console also calls `tick_realtime()` before printing
`status` so it stays current even with no Modbus traffic.

The server runs in a background thread with its own asyncio event loop
(`start_server_thread`), leaving the main thread free for the console.
`stop()` shuts it down cleanly via `asyncio.run_coroutine_threadsafe`.

## `cli.py` — entry point

Parses flags (`--host`, `--port` default `5020`, `--slave-id` default `0`,
`--speed-ramp-hz-per-s`, `--initial-speed-ref`, `--log-level`,
`--no-console` for headless/CI use), builds one `Drive`, starts the server
thread, then either runs the console or blocks on Ctrl+C.

## `console.py` — interactive REPL

A thin `cmd.Cmd` subclass. Every command translates directly into a
`Drive` method call: `status`, `set speed_ref <hz>`, `set di<n> <0|1>`,
`set ai<n> <value>`, `fault <code_or_name>`, `reset`, `quit`/`exit`.

Deliberately *not* supported: `set command_word <value>`. The command
word is only reachable the "real" way — an actual Modbus write — the same
path a PLC would use. `fault`/`reset` are console-only shortcuts that
bypass the command word entirely, for quick manual testing.

## `mbclient.py`, `poll.py`, `set_register.py` — commissioning CLI tools

Unlike `console.py`, these are real Modbus TCP *clients* — separate
processes that talk to the server over the wire, exactly like a PLC or a
commissioning laptop would, so they also work unmodified against a real
ATV340 drive (not just this simulator).

`mbclient.py` holds everything the two tools share, deliberately kept out
of `registers.py` so the register map itself stays pure vendor data with
no CLI/UX concerns mixed in:

- `REGISTER_ALIASES` — maps both each register's vendor code (`lfr`, `eta`,
  ...) and a hand-written snake_case alias (`speed_ref`, `status_word`,
  ...) to its `Register`, both case-insensitive.
- `resolve_register()` — alias lookup, falling back to `int(token, 0)` so a
  raw address (`8502`, `0x2136`) works too. A raw address that matches a
  mapped register resolves to that `Register`, so it is scaled and decoded
  the same way as its name.
- `format_value()`/`parse_value()` — display/parse a register's raw 16-bit
  value using the existing conversion helpers (`to_u16`/`from_u16`,
  `CmdBits`/`StatusBits`/`DigitalInputBits`/`DigitalOutputBits`,
  `FAULT_CODES`) rather than new conversion logic. `parse_value()` also
  refuses known read-only registers, so `modbus-set` fails before sending
  anything. Note:
  `IntFlag.__str__` just prints the bare int as of Python 3.11+, so display
  uses `.name` (pipe-joined member names, e.g.
  `QUICK_STOP|SWITCHED_ON_DISABLED|REMOTE`) instead.
- `connect()` — wraps `ModbusTcpClient(...).connect()`, raising
  `ConnectionError` instead of returning a half-connected client.

`poll.py` (`modbus-poll`) reads one or more registers once and exits by
default; `--watch`/`--interval` repeats the read loop until Ctrl+C.
`set_register.py` (`modbus-set`, module named to avoid shadowing the
builtin `set`) writes a single register per invocation. Both report
connection failures, unknown registers, and Modbus errors as a one-line
`error: ...` on stderr with a non-zero exit code — no raw tracebacks.

## Tests

- `tests/test_drive_state.py` — pure unit tests of the state machine,
  ramping, faults and I/O, no networking.
- `tests/test_quick_stop_mode.py` — FST2/FST6 quick stop behaviour and
  the `--quick-stop-mode` flag.
- `tests/test_reference_and_halt.py` — the reference-received check and
  the Halt bit.
- `tests/test_target_reached.py` — status word bit 10 while ramping, at
  speed, halted, and outside `OPERATION_ENABLED`.
- `tests/test_regressions.py` — regression tests for the ramp ordering
  on writes and for register/value parsing in the CLI tools.
- `tests/test_server_integration.py` — tests that spin up a real server
  on a loopback port and drive it with an actual `pymodbus` client,
  exercising the full path end to end.
- `tests/test_poll_set_tools.py` — tests covering `poll.py`/
  `set_register.py` against a real server: reads by friendly name, vendor
  code, and raw address; a write followed by a read-back; and the clean
  failure paths (unknown register, connection refused).

## Known gaps / v1 scope cuts

- Halt always stops on the ramp. A real drive stops according to its
  `[Type of stop]` `Stt` parameter (ramp, fast stop, freewheel or DC
  injection).
- Only a representative subset of real I/O is modeled: digital inputs
  LI1–LI6, digital outputs R1/R2/DO1, analog inputs AI1/AI2, analog output
  AO1 — not the full ATV340 register spread (LI1–LI16, R1–R6, DO1–DO12,
  AI1–AI5, AO1–AO2).
- Single drive/slave only, Modbus TCP only (no RTU), no persistence, no
  config file — all deliberate scope cuts documented in `plan.md`.
