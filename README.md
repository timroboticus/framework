# framework

Robot-level API on top of [`engine`](https://github.com/timroboticus/engine): how robots are
defined and controlled. This is what users build their robots with.

## Public API

Everything other modules and users may rely on. If it's not listed here, it's internal.
`framework::prelude::*` brings in all of it.

Robots are built from parts (`robot`, `firmware`): real components from a catalog, wired
together, powered by a battery and run by firmware on their microcontroller. They are simulated as
real bodies on real joints (engine's `scene`), so they balance, tip and slip as built.

### Robots from parts (`robot`)
- `RobotDesign` (RON, `RobotDesign::from_ron`): `name`; `base: BaseDesign` (chassis plate size and
  material, wheel radius/width/mass/material, track width, axle offset). The motors bolt under
  the plate with the axle at their center, so the ride height follows from the parts;
  `electronics: Assembly` (engine's parts + wires); `mounts`; optional `drive_pins`.
  See [`examples/robots/rover.ron`](examples/robots/rover.ron).
- `Mount`: `Chassis { part, position_m, yaw_deg, pitch_deg }` (sensors, cameras and lamps look along −Z, turned left
  by yaw, tilted up by pitch), `LeftWheel { motor }` / `RightWheel { motor }` (the motor drives
  that wheel; its shaft points outward, so a positive voltage turns the left wheel forward and the
  right one backward, like a real mirrored pair), `Shaft { encoder, motor }`, `Caster { part,
  position_m: (x, z), spacer_m }` (a `BallCaster` from the catalog under the plate, raised by
  spacers/standoffs; it is not part of the electronics).
- `build_robot(&RobotDesign, &PartCatalog) -> Result<RobotBuild, Report>`: engine's wiring and
  power validation plus mount checks, and that the pins of `drive_pins` and `headlight` exist, are wired
  to the driver of that wheel (or a lamp) and are used once. `RobotBuild.report` keeps the warnings, including how far
  the chassis will tilt if the caster height doesn't match the wheels, that it has no caster, or that parts overlap.
- `RobotBuild::wheel_base() -> Option<WheelBase>`: encoders, counts per radian (negative on the
  mirrored right side, so forward is positive for both) and wheel radius, for odometry.
- `spawn_robot(&mut Commands, &RobotBuild, Transform, controller) -> Entity`: spawns the robot
  just above the ground at the transform, to settle under gravity. Returns the chassis: the
  root of a `BodyTree` (plate, parts and motors as geoms with catalog mass; a free joint), which
  carries the `Circuit` (running `controller` on the MCU) and a `Radio`. Each wheel is a body
  `"{motor} wheel"` on a hinge driven by its motor; casters are housings with a rolling ball.

### Robots with limbs (`jointed`)
For a body that somebody designed, with a drive on every joint and a program on the onboard computer.
- `Link` (RON): the body as a tree: `name`, `position_m`, `rotation`, `joint` (`name`, `axis`,
  `limits_rad`, or none for a wheel, `frictionloss_nm`), `inertial` (`mass_kg`, `center_m`, `inertia_kg_m2` as xx, yy, zz, xy,
  xz, yz), `shapes` that collide (`Box`, `Cylinder`), `looks` (names of `Meshes`, with a `color`) and `children`. Its masses
  include the parts inside. With `skin: true`, the looks are only looks and the shapes collide unseen. A shape with
  `collides: false` is inside a cover. `Link::find(name)` is the first link of that name in the tree,
  `with_additions(&[Addition], &mut errors)` a copy with additions hung on (naming in `errors` those whose link is
  missing), and `without_looks()` the same tree without looks.
- Something has to hold every joint. `build_jointed` refuses a body if either link of a joint has no material (shapes, parts or
  looks) within 60 mm of it, or if there is a gap of over 8 mm between them. `build_plain` builds the same robot
  without its looks and doesn't check. Whether the material is strong enough isn't checked.
- `JointedDesign` (RON): `name`, `body` (a name, for whoever loads it), `material`, `electronics`,
  `actuators`, `joints`, and `mounts` of sensors on links. An `Actuator` is a motor, drive, encoder, gears
  and their wires, described once; each `DrivenJoint` gets its own, named `"{joint} motor"` and so on, with
  a CAN bus and number, gains, a torque limit and `start_rad`. See
  [robots-gym's humanoid](https://github.com/timroboticus/robots-gym/blob/main/src/robots_gym/robots/humanoid.ron).
- `build_jointed(&JointedDesign, &Link, &Meshes, &PartCatalog) -> Result<JointedBuild, Report>`: engine's
  wiring validation, and that design and body have the same joints. `JointedBuild::drive(joint)` is the name
  of a joint's drive, and `link(joint)` that of the link it turns. `total_mass()` is the robot's in kg.
- `spawn_jointed(&mut Commands, &JointedBuild, Transform, program) -> Entity`: stands it on the ground with
  its joints at `start_rad`, running an engine `Program`. Number *i* of its command is the angle of joint *i*.
  While number `PEAK_CHANNEL` (the last) is above 0, joints may use their `peak_torque_nm`.
- `spawn_posed(&mut Commands, &JointedBuild, &Posture { trunk, angles_rad }, program) -> Entity`: the same in any
  pose, such as falling. `JointedBuild::lowest(&Posture)` is the height of its lowest point that collides in that
  pose, to start it clear of the floor.
- `servos` are kinds of servos (`part`, `wires` from the electronics to its pins), which a joint names like an
  actuator. Only the part `"{joint} drive"` is added, on the bus and with the number of the joint.
- `additions`: `(on: LINK, link: Link)`, what you built onto the body, such as a head. A link without
  `inertial` weighs what its `parts` (from the catalog: `part`, `position_m`, `rotation`) and its shapes weigh
  that are `made_of` a material, where `fill` is the share of a shape that is not hollow. A part with `carried: true`,
  such as a bearing, is carried by the link rather than holding it together: damage judges the link by its other
  shapes (engine's `GeomDef.carried`).
- `bolted: true` fixes the first link to what it stands on, for an arm on a table.
- `JointedBuild::spread() -> BuildSpread` (ADR 0039): how much robots of this build differ, as engine's `Spread` of 1 draws
  them, by the names that its MJCF gives: `shapes` (`ShapeSpread { friction, mass_kg }`, low and high, by `link/shape`),
  `bodies` (mass, low and high) and `joints` (`JointSpread { strength, friction, zero_offset_rad }`, by the link that a
  joint turns: factors on its torque per current and its motor's friction, and how far off its zero may be).
- `roles` (`framework::roles::Roles`) say what the parts are for, so that programs and training find them by role and
  never by name (ADR 0035):
  - `legs` and `arms`, left first: the `joints` of each, from the body out. A leg has its `foot`, the link whose shapes
    are the sole, and may have a `knee`, the link it kneels on. `bends` are its joints that bend it ahead and back at the
    hip, the knee and the ankle, which have to turn about an axis across the robot. An arm may have a `hand` (`Hand`): the `joint` that
    opens it towards its upper limit, the place between the fingers (`link`, `at_m`), which way they point (`points`)
    and close (`across`), both `fingers` (fixed, then moving) and, for a jaw that turns towards a fixed one, its
    `width` (`Width`): between the faces of the pads at angle a, `pad_m.0` sin(a) + `pad_m.1` cos(a) + `face_m`.
  - `head`: the joints that turn it (`pan`, left; `tilt`, up) and the mounted `camera`.
  - `roles::pads(body, finger)` are a finger's shapes that collide and grip, with those of links welded to it, and
    `roles::shapes(body, link)` all of a link's that collide; `roles::shape_name` is what the engine calls a shape.
    `Roles::mirrors()` pairs each joint of a left limb with the right one's.
    `JointedBuild::links()` is the body with its additions, to look them up in.
  - Building the robot checks them, and fails if: something named isn't there, a joint has two roles, a foot or knee has no
    shapes, a finger no pad, a hand closed leaves its pads over 1 cm apart or doesn't open, its `width` is
    over 5 mm from what its body measures, the joints of a pair don't turn about mirrored axes, or, standing as it
    starts, its feet aren't its lowest shapes.
- Shapes with `grips: true` hold
  things without creeping (engine's `GeomDef.grips`). `pad_m: 0.004` makes a shape a finger pad that touches in a patch of that
  radius (engine's `GeomDef.pad`): its own material's friction counts alone, and it doesn't creep at all.
  `touches_parent: true` on shapes of a link and of its parent lets them touch, such as a finger that closes on a fixed one.
  `max_speed_rad_s` of a joint is for programs, which have to keep to it.
  `clutch: Some((slip_nm: 1.5, life_turns: 2e7))` puts a slip clutch between a joint's actuator and the joint (engine's
  `Clutch`).
- A wheel is a joint without limits whose `DrivenJoint` has `by_speed: true`: its number of the command is a speed in rad/s. An
  `OmniWheel` among the `parts` of a link brings its rollers, and turns about the local Y axis.
- A mount with `outside: (position_m, pitch_deg, yaw_deg)` puts a part on the outside of its link, where it adds
  its mass and can be hit. Without it, the part is inside and its mass counts as the link's.

### Checking a robot (`check`)
- `RobotFile::read(file, body, carried)`: a robot file, with its body if it has joints: `body/body.ron`, by default
  in the folder beside the file with its name, and its looks from `body/meshes/` (without all of them, it is checked
  without looks). `carried: [Carried { folder, at_m }]` puts other bodies on its first link, named
  `"{folder name}_base"`, such as an arm on a base. `RobotFile::jointed(design, body, looks, carried)` does the same
  from texts. `is_jointed(text)`; `read_meshes(link, folder, &mut meshes)`.
- `check(&RobotFile, &PartCatalog) -> Check`: builds it as `build_robot` or `build_jointed` do, and gives `errors`,
  `warnings`, `mass` (what each body weighs, and the parts of one without an `inertial`) and `total_kg`, `power`
  (each supply: `typical_a`, `peak_a`, `limit_a`, from engine's `Netlist::supplies`), `overlaps` (shapes or parts
  inside each other by over 1 mm as it starts, as boxes, other than a link's and the one it hangs on), `joints`
  (`holds`: for each joint the shapes, parts and looks of both links that hold it, or its `problem`) and `roles`.
  `passed()` is true without errors and overlaps; `reason()` is the first thing wrong. It prints as text and
  serializes as JSON.
- `cargo run --example check -- ROBOT.ron [--parts DIR]... [--body DIR] [--carry DIR@X,Y,Z]... [--json]` prints
  it, and exits with 1 if it fails.

### Robots that come with it (`robots`)
- `robots/`: the SO-101 arm, LeKiwi (that arm on a base with three omni wheels) and the Open Duck Mini, each a
  `<name>.ron` with its body in `<name>/body.ron`; `check` passes on all three. `robots::NAMES` lists them,
  and `robots::design(name)` and `robots::body(name)` are their texts, which are in the program itself. `robots::folder()`
  is where they were on the computer that compiled: for tools and tests there, not for a program that goes to another
  computer. A build script of a crate that depends on framework gets the same folder in `DEP_FRAMEWORK_ROBOTS`
  (robots-gym ships its copies of them from there).

### Families of designs (`variants`)
- `Variants` (RON, `Variants::from_ron`, `read`): `choices`, each with a `name` and either `options` (`Pick { name,
  set: { PATH: value } }`, fields that change together) or a `range` (`paths`, `low`, `high`: one number for all of
  them; with `scale: true` a field is multiplied by it, a tuple in all its numbers). `count` (16) variants are drawn
  with `seed` (0).
  The original is always one option of a choice. A value is a number, a text or a tuple of numbers.
- A path names fields from the top of the robot file (`base.wheel_radius_m`, `joints.knee.torque_limit_nm`) or,
  after `body.`, of its body (`body.links.shin.position_m.y`). In a list a step is a number, the `name` or `part`
  of an element, or its kind (`mounts.Caster.position_m.1`). `links.NAME` finds a link anywhere. In a tuple a step
  is a number or `x`, `y`, `z`, `w`; the kind of an enum goes into it (`shapes.0.shape.Box.z`).
- `draw() -> Vec<Variant>`: the same every time. `pick(&[option of each choice])`, where 0 is the original and a
  range has `low` (1) and `high` (2), and `options()` (names, the original first) are for a search over designs.
- `Variant { label, edits }::apply(design, body) -> (design, body)`: the texts with the fields changed, without
  comments. Unknown paths are errors. Build and `check` each to keep only those that work.

### Firmware (`firmware`)
Building blocks for `engine::Controller`s, like the libraries real firmware uses.
- `HBridgePins { in1, in2, pwm, reversed }`: one IN1/IN2/PWM channel (e.g. TB6612FNG);
  `write(io, command, max_duty)`, 0 brakes.
- `DrivePins { left, right, max_duty, ramp_s }`: a differential base; `drive(io, left, right)`
  with soft start (`ramp_s` seconds from 0 to full), which keeps a light robot from wheel-spin
  and wheelies, as on a real one. Call `reset()` from your controller's `reset`.
- `RadioDrive { pins }`: drives from radio channels `THROTTLE` and `STEER`.
- `LightPin { pin, active_low }`: switches a lamp; `write(io, on)`. `RobotDesign::headlight` names
  the one of the headlight.
- `PolicyDrive { pins, computer, timeout_s, max_steer, headlight }`: drives from the `THROTTLE` and
  `STEER` channels of the commands that the onboard computer named `computer` sends, and switches the
  headlight on while `HEADLIGHT` is above 0. Stops the motors when
  no command has arrived for `timeout_s`, as when the computer overheats and shuts down.
- `AvoidObstacles::new(pins, &[sensors], stop_distance_m)`: drives forward, turns in place
  while a range sensor sees something closer.
- `PlayerControlled` + `KeyboardRadioPlugin`: WASD / arrows set the radio channels of marked
  robots.

## Conventions

- Robot forward is −Z of the chassis; units are SI (see engine).

## Usage

```toml
[dependencies]
framework = { git = "https://github.com/timroboticus/framework", tag = "v0.19.0" }
engine = { git = "https://github.com/timroboticus/engine", tag = "v0.21.0" }
parts = { git = "https://github.com/timroboticus/parts", tag = "v0.19.0" }  # real parts catalog
bevy = { version = "0.20.1", default-features = false }
```

Use the same `engine` tag as `framework` and `parts`: different tags are different crates to
Cargo, and their types don't mix.

```sh
task rover -- --controller avoid --seed 7   # keyboard (default) or avoid
```

## Development

```sh
task check   # fmt, clippy, tests
```

## License

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.
