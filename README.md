# framework

Robot-level API on top of [`engine`](https://github.com/timroboticus/engine): how robots are
defined and controlled. This is what users build their robots with.

## Public API

Everything other modules and users may rely on. If it's not listed here, it's internal.
`framework::prelude::*` brings in all of it.

Two kinds of robot:
- **Robots built from parts** (`robot`, `firmware`): real components from a catalog, wired
  together, powered by a battery and run by firmware on their microcontroller. Use these.
- **Simple diff drive** (`diff_drive`, `control`): wheel speeds set directly, no electronics.

### Robots from parts (`robot`)
- `RobotDesign` (RON, `RobotDesign::from_ron`): `name`; `base: BaseDesign` (chassis size and
  material, wheel radius/width/mass/material, track width, axle offset, caster radius);
  `electronics: Assembly` (engine's parts + wires); `mounts`; optional `drive_pins`.
  See [`examples/robots/rover.ron`](examples/robots/rover.ron).
- `Mount`: `Chassis { part, position_m, yaw_deg, pitch_deg }` (sensors look along −Z, turned left
  by yaw, tilted up by pitch), `LeftWheel { motor }` / `RightWheel { motor }` (the motor drives
  that wheel; its shaft points outward, so a positive voltage turns the left wheel forward and the
  right one backward, like a real mirrored pair), `Shaft { encoder, motor }`.
- `build_robot(&RobotDesign, &PartCatalog) -> Result<RobotBuild, Report>`: engine's wiring and
  power validation plus mount checks. `RobotBuild.report` keeps the warnings.
- `spawn_robot(&mut Commands, &RobotBuild, Transform, controller) -> Entity`: spawns the robot
  standing on the ground; returns the chassis, which carries the `Circuit` (running
  `controller` on the MCU), the simulated `Wheels` and a `Radio`. Part masses and materials come
  from the catalog.

### Firmware (`firmware`)
Building blocks for `engine::Controller`s, like the libraries real firmware uses.
- `HBridgePins { in1, in2, pwm, reversed }`: one IN1/IN2/PWM channel (e.g. TB6612FNG);
  `write(io, command, max_duty)`, 0 brakes.
- `DrivePins { left, right, max_duty, ramp_s }`: a differential base; `drive(io, left, right)`
  with soft start (`ramp_s` seconds from 0 to full). Without it, geared motors on a light robot
  spin the wheels and flip the chassis, as on a real one.
- `RadioDrive { pins }`: drives from radio channels `THROTTLE` and `STEER`.
- `AvoidObstacles::new(pins, &[sensors], stop_distance_m)`: drives forward, turns in place
  while a range sensor sees something closer.
- `KeyboardRadioPlugin`: WASD / arrows set the radio channels of `PlayerControlled` robots.

### Simple diff drive (`diff_drive`)
- `DiffDriveSpec`: chassis size/mass, wheel radius/width/mass, track width, axle offset, caster,
  max wheel speed (rad/s) and torque, color. `Default` is a small, stable robot.
- `spawn_diff_drive(&mut Commands, &DiffDriveSpec, Transform) -> Entity`: spawns chassis, two
  motored wheels on revolute joints and a caster, standing on the ground at the transform.
  Returns the root (chassis) entity, which carries `DiffDrive` and `DriveCommand`.
- `DiffDrive`: on the root; wheel joint entities and limits.
- `RobotPlugin`: needed for this kind; turns `DriveCommand`s into wheel speed targets.

### Control (`control`)
- `DriveCommand { left, right }`: each in [-1, 1], fraction of max wheel speed, positive = forward.
  The control interface for humans and (later) policies.
- `PlayerControlled` + `KeyboardDrivePlugin`: WASD / arrow keys drive marked robots.

## Conventions

- Robot forward is −Z of the chassis; units are SI (see engine).

## Usage

```toml
[dependencies]
framework = { git = "https://github.com/timroboticus/framework", tag = "v0.2.0" }
engine = { git = "https://github.com/timroboticus/engine", tag = "v0.3.1" }
parts = { git = "https://github.com/timroboticus/parts", tag = "v0.2.1" }  # real parts catalog
bevy = "0.20.1"
```

Use the same `engine` tag as `framework` and `parts`: different tags are different crates to
Cargo, and their types don't mix.

```sh
task rover -- --controller avoid --seed 7   # parts-built rover; keyboard (default) or avoid
task drive -- --seed 7                      # simple diff drive, WASD / arrows
```

## Development

```sh
task check   # fmt, clippy, tests
```
