# framework

Robot-level API on top of [`engine`](https://github.com/timroboticus/engine): how robots are
defined and controlled. This is what users build their robots with.

## Public API

Everything other modules and users may rely on. If it's not listed here, it's internal.
`framework::prelude::*` brings in all of it.

- `RobotPlugin`: add next to `engine`'s `SimPlugin`; turns robot commands into actuator targets.

### Differential drive (`diff_drive`)
- `DiffDriveSpec`: chassis size/mass, wheel radius/width/mass, track width, axle offset, caster,
  max wheel speed (rad/s) and torque, color. `Default` is a small, stable robot.
- `spawn_diff_drive(&mut Commands, &DiffDriveSpec, Transform) -> Entity`: spawns chassis, two
  motored wheels on revolute joints and a caster, standing on the ground at the transform.
  Returns the root (chassis) entity, which carries `DiffDrive` and `DriveCommand`.
- `DiffDrive`: on the root; wheel joint entities and limits.

### Control (`control`)
- `DriveCommand { left, right }`: each in [-1, 1], fraction of max wheel speed, positive = forward.
  The control interface for humans and (later) policies.
- `PlayerControlled` + `KeyboardDrivePlugin`: WASD / arrow keys drive marked robots.

## Conventions

- Robot forward is −Z of the chassis; units are SI (see engine).

## Usage

```toml
[dependencies]
framework = { git = "https://github.com/timroboticus/framework", tag = "v0.1.0" }
engine = { git = "https://github.com/timroboticus/engine", tag = "v0.1.1" }
bevy = "0.20.1"
```

```sh
task drive -- --seed 7   # WASD / arrows to drive
```

## Development

```sh
task check   # fmt, clippy, tests
```
