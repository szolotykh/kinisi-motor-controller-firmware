# Client board profiles

The board JSON files are the source for both the firmware C configuration and
the public client profiles. Running `python tools/board_config_generator/generator.py`
generates `include/board_profiles.json` alongside the C headers. PlatformIO's
pre-build generation and the generator's `--check` option cover all three outputs.
The firmware does not parse or transmit the JSON at runtime.

## Public format

The bundle has `schema_version: 1` and a `boards` array. Each profile contains:

- `board`: model number and complete hardware revision.
- `resources`: motor, encoder, GPIO and status LED counts.
- `power.driver_sleep`: whether every motor driver has supported explicit sleep control.
  Treat an absent flag as unavailable. The public commands require a ready session
  on protocol 2.15 or later for model 1 v0.4.0, or 2.17 or later for model 1
  v0.3.0 and Nano v0.3.1. These gates apply within protocol major 2.
- `power.board_idle`: support for communication-preserving idle. Require a true flag
  on the exact model 1 profile and a READY connection. The minimum 2.x minor is
  18 on original v0.3.0 and Nano v0.3.1, and 16 on v0.4.0.
  Earlier bundles may omit this field. See [board idle](board-idle.md).
- `capabilities.fusion_experiment`: volatile encoder/IMU experiment support.
  Requires READY, exact model 1 v0.4.0 and protocol 2.19+. Missing is false.
  See [fusion experiment](fusion-experiment.md).
- `motor_features`: per-motor IDs, current-sense/current-limit/fault-reporting flags,
  and optional `current_limit_options` with discrete thresholds in milliamps and `can_disable`.
- `sensors`: temperature sensor IDs and IMU IDs with accelerometer/gyroscope flags.

IDs match the corresponding board resource IDs used by protocol commands.
The bundle intentionally excludes MCU/build selectors, control models, pins,
peripherals, addresses, timers and electrical component values. Sensor chip types
and internal driver settings are firmware implementation details.

Current-sense and current-limit flags describe fitted hardware. They do not claim
that measurement or adjustable-current commands exist in a particular firmware.
Current readings require protocol 2.7, fault reporting requires 2.8, and current-limit
configuration requires 2.11. Applications must check firmware command availability
before exposing a control. See [current-limit configuration](motor-current-limit.md).

The currently generated resource counts are:

| Board | Motors | Encoders | GPIO | Status LEDs | Temperature sensors | IMUs |
| --- | --- | --- | --- | --- | --- | --- |
| 0.1.0 | 4 | 1 | 4 | 1 | 0 | 0 |
| 0.2.0 | 4 | 4 | 4 | 1 | 0 | 0 |
| 0.3.0 | 4 | 4 | 10 | 1 | 0 | 0 |
| 0.3.1 (Nano) | 4 | 4 | 10 | 1 | 0 | 0 |
| 0.4.0 | 4 | 4 | 8 | 1 | 1 | 1 |

## Library integration

Libraries bundle this public JSON with their releases or generate an equivalent
module at build time. After INIT, they select an exact match using `board_model`
and `board_major.board_minor.board_patch`. Selection is independent of firmware
protocol and client package versions. The same format can be consumed by
JavaScript, Python or other languages.

The JavaScript SDK imports the bundle using:

```sh
python tools/update-board-profiles.py --profiles ../kinisi-motor-controller-firmware/include/board_profiles.json
```

Its automatically selected `controller.boardProfile` and
`controller.supportsSensor(kind, index)` are available in both transport clients.
The latter combines fitted hardware with firmware protocol support. The Sensors
UI uses the same profiles to show the sensors fitted to each board. A fitted
sensor with older firmware shows an update message.

An unknown identity has no selected profile. Clients must not borrow a different
board revision's profile. The current JavaScript SDK keeps compatible unknown
boards connected for existing commands but does not claim sensor availability;
its UI asks for a client update. Low-level sensor requests on unknown boards
still rely on firmware availability errors. Known absent sensors are rejected
locally before I/O. Disconnecting clears the selected identity and profile.

The Python SDK imports the same public JSON using
`python tools/update-board-profiles.py --profiles ../kinisi-motor-controller-firmware/include/board_profiles.json`
from its project root. It packages `pykinisi/board_profiles.json` in wheels and
source releases. `controller.board_profile` selects the profile automatically;
`controller.supports_sensor(kind, index)` combines hardware and protocol support.
Its `get_temperature(index)` and `get_imu(index)` commands use the same sensor IDs
and units as JavaScript. Both SDKs support explicit branch imports and `--check`.

Only bundled profiles and automatic lookup are supported. Custom profile loading
is reserved for future work.

Arduino uses the same explicit profile import script to generate
`kinisi_board_profiles.h/.cpp` and retain `tools/board_profiles.json`. The library
stores the tables in flash on AVR and selects an exact profile after `begin()`.
`boardProfile()` exposes the selected hardware metadata and
`supportsSensor(KinisiSensor::TEMPERATURE/IMU, index)` combines hardware,
protocol and Wire capacity. Temperature and IMU replies need 12 and 52 bytes
respectively; a default 32-byte AVR Wire buffer supports temperature only.

Board-wide `pwm_frequency` exposes `default_hz` and `supported_hz`. See
[motor PWM frequency](motor-pwm-frequency.md) for command behavior and lifetime.
See [motor-driver sleep](driver-sleep.md) for the board-wide inhibit and wake behavior.

## Configuration persistence

`capabilities.configuration_persistence` is true for Mini v0.4 and Nano 1.0
(model 1, board 0.3.1). After INIT, require protocol 2.14+ for Mini or 2.27+
for Nano before enabling explicit Save and complete configuration readback.
Earlier v0.3.0 boards have no configuration storage. The profile describes the
fitted hardware. An unresponsive Nano storage device returns
`SENSOR_NOT_AVAILABLE` when saving an initialized platform.

## Mini IMU geometry

The Mini v0.4 public profile includes `imu_geometry.underside_center_to_imu_um`, a three-element signed array in board X, Y, Z order. Its values come from the Mini board configuration. Applications can rotate this vector to display U601 relative to the center of the PCB underside. Protocol 2.24 installers supply the board-center pose through the board-mount commands. [Installation reference](imu-mounting.md)
