# Glossary

## position_sw
Software-tracked turntable angle. Computed by the host by summing the signed degrees of every `CT+TURNSINGLE` command dispatched. Positive = clockwise, negative = counterclockwise. Range: -180 to +180.

## position_getoffset
Device-reported turntable angle. Polled each second via `CT+GETOFFSETANGLE();`. The device returns a signed float relative to the stored zero point. Range: -180 to +180.

## degrees_signed
The position value expressed as a signed float in the range -180 to +180. Applies to both `position_sw` and `position_getoffset`.

## degrees_0_360
The position value remapped to 0–360. Conversion: if `degrees_signed >= 0`, value is unchanged; if `degrees_signed < 0`, value = 360 + degrees_signed. Example: -90° → 270°, -180° → 180°.

## quadrant
Rotational quadrant derived from `degrees_0_360`:
- Q1: 0° – 90°
- Q2: 90° – 180°
- Q3: 180° – 270°
- Q4: 270° – 360°

## rotation_profile
The movement pattern the turntable executes. One of: Pendulum, CW-360, CCW-360, Half-Pendulum. All profiles use 1° software steps with a software-controlled inter-step pause for cycle time control (see ADR-0001).

## pendulum
Primary rotation profile. Sequence: 0° → +180° (CW) → 0° → -180° (CCW) → 0°. Repeats until stopped.

## cycle_time
The wall-clock duration of one full pendulum cycle (or one full 360° rotation for the other profiles), in seconds. Controlled entirely by the inter-step pause: `pause_per_step = (cycle_time / 2) / 180`.

## stop
Immediate hardware halt. Sends `CT+SETSTOP();` at the current step position without waiting for the current leg to finish. Logger stops. Software position counter is frozen at last known value.

## reset
Physical return to zero. Sends `CT+TOZERO();` to drive the turntable back to its stored zero point, then zeroes the `position_sw` counter. Keeps hardware and software positions in sync.

## zero_point
The turntable's reference position. Set automatically on connect via `CT+SETZERO();`. The assumption is the turntable is physically positioned at the desired 0° point before the app connects (e.g. freshly powered on). No manual zero-setting UI is provided.

## baud_rate
Serial port speed. User-selectable via GUI dropdown. Common options offered: 9600, 19200, 38400, 57600, 115200, 230400. No default enforced — user must confirm before connecting.

## heartbeat
The device's serial keepalive mechanism (`#` byte every second). Disabled on connect via `CT+HEARTBEAT(0);`. The app manages its own connection status indicator independently.

## log_directory
Folder where CSV session files are saved. User-selectable via a folder picker button in the GUI. Defaults to a `logs/` subfolder next to the script. Each session file is named `YYYY-MM-DD_HH-MM-SS.csv` based on the time Start is pressed.
