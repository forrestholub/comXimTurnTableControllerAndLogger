# ADR-0001: Use 1° software steps instead of single-command sweeps for cycle time control

## Status
Accepted

## Context
The turntable hardware exposes a speed level (0–127 via `CT+SETSPEED`). The minimum hardware speed was tested using the manufacturer's built-in app and found to be too fast for the intended use. A single `CT+TURNSINGLE(direction, 180)` sweep therefore cannot be slowed below the hardware floor.

## Decision
Each 180° pendulum leg is broken into 180 individual `CT+TURNSINGLE(direction, 1)` steps. A software-controlled pause is inserted between each step. Cycle time is configured in seconds; the pause per step is calculated as `(cycle_time_seconds / 2) / 180`. Step size is fixed at 1° and not exposed to the user.

## Consequences
- Cycle time is fully software-controlled and not bounded by the hardware speed floor.
- Motion has slight discrete stepping (1° per command) rather than a continuous sweep.
- Serial traffic is higher (~180 commands per leg vs. 1), but at typical cycle times (30s+) the inter-step pause dwarfs command latency.
- `position_sw` is trivially accurate: each dispatched command contributes exactly ±1°.
