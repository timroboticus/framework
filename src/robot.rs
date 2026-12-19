//! Robots described as data: a mechanical base, real parts from a catalog, their wiring and where
//! they are mounted.

use std::collections::BTreeMap;
use std::f32::consts::FRAC_PI_2;

use bevy::prelude::*;
use engine::assembly::InputSource;
use engine::catalog::{Model, PartCatalog};
use engine::prelude::*;
use serde::Deserialize;

/// A differential-drive robot built from catalog parts. Forward is −Z.
#[derive(Clone, Debug, Deserialize)]
pub struct RobotDesign {
    pub name: String,
    pub base: BaseDesign,
    pub electronics: Assembly,
    pub mounts: Vec<Mount>,
    /// Which controller pins drive the motors, for firmware such as [`crate::firmware::RadioDrive`].
    #[serde(default)]
    pub drive_pins: Option<crate::firmware::DrivePins>,
    /// Which controller pin switches the headlight.
    #[serde(default)]
    pub headlight: Option<crate::firmware::LightPin>,
}

/// The mechanical frame: a chassis plate with two wheels on the shafts of motors bolted under it.
/// The axles sit at the motors' center, so the ride height follows from the parts.
#[derive(Clone, Debug, Deserialize)]
pub struct BaseDesign {
    /// Width (X), thickness (Y), length (Z).
    pub chassis_size_m: (f32, f32, f32),
    pub chassis_material: String,
    pub wheel_radius_m: f32,
    pub wheel_width_m: f32,
    pub wheel_mass_kg: f32,
    pub wheel_material: String,
    /// Distance between the wheel centers.
    pub track_width_m: f32,
    /// Z of the axle relative to the chassis center (positive = toward the rear).
    pub axle_offset_m: f32,
}

#[derive(Clone, Debug, Deserialize)]
pub enum Mount {
    /// On the chassis, relative to its center. Sensors, cameras and lamps look along −Z, turned left by `yaw_deg`
    /// and tilted up by `pitch_deg` (tilt a low range sensor up by about half its field of view,
    /// or it sees the floor).
    Chassis {
        part: String,
        position_m: (f32, f32, f32),
        #[serde(default)]
        yaw_deg: f32,
        #[serde(default)]
        pitch_deg: f32,
    },
    /// A motor driving the left/right wheel. Its shaft points outward, so for a positive
    /// voltage the left wheel drives the robot forward and the right wheel backward,
    /// like a real mirrored pair.
    LeftWheel {
        motor: String,
    },
    RightWheel {
        motor: String,
    },
    /// An encoder on a motor's shaft.
    Shaft {
        encoder: String,
        motor: String,
    },
    /// A ball caster (a catalog part id, not part of the electronics) under the plate at
    /// `position_m` (X, Z), raised by `spacer_m` of spacers and standoffs.
    Caster {
        part: String,
        position_m: (f32, f32),
        #[serde(default)]
        spacer_m: f32,
    },
}

impl RobotDesign {
    pub fn from_ron(text: &str) -> Result<Self, String> {
        ron::Options::default()
            .with_default_extension(ron::extensions::Extensions::IMPLICIT_SOME)
            .from_str(text)
            .map_err(|e| e.to_string())
    }
}

/// A design that passed validation, ready to spawn.
#[derive(Clone, Debug)]
pub struct RobotBuild {
    pub design: RobotDesign,
    pub netlist: Netlist,
    /// Warnings from validation.
    pub report: Report,
    catalog: PartCatalog,
}

/// What odometry needs to know about a pair of wheels, left then right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelBase {
    /// Part indices of the encoders on the wheel motors.
    pub encoders: [usize; 2],
    /// Encoder counts per radian of driving forward. The motors are mirrored, so the right one
    /// counts backward and its value is negative.
    pub counts_per_rad: [f32; 2],
    pub wheel_radius_m: f32,
}

impl RobotBuild {
    /// `None` unless both wheel motors have an encoder.
    pub fn wheel_base(&self) -> Option<WheelBase> {
        let wheel = |want: fn(&Mount) -> Option<&String>| {
            let motor = self.design.mounts.iter().find_map(want)?;
            let encoder = self.design.mounts.iter().find_map(|m| match m {
                Mount::Shaft { encoder, motor: on } if on == motor => Some(encoder),
                _ => None,
            })?;
            let (index, encoder) = self.netlist.part(encoder)?;
            let (_, motor) = self.netlist.part(motor)?;
            Some((index, encoder_counts_per_rad(&encoder.model, &motor.model)?))
        };
        let left = wheel(|m| match m {
            Mount::LeftWheel { motor } => Some(motor),
            _ => None,
        })?;
        let right = wheel(|m| match m {
            Mount::RightWheel { motor } => Some(motor),
            _ => None,
        })?;
        Some(WheelBase {
            encoders: [left.0, right.0],
            counts_per_rad: [left.1, -right.1],
            wheel_radius_m: self.design.base.wheel_radius_m,
        })
    }
}

/// Validates the wiring and mounts, and once those are right, the pins that the firmware uses. On
/// failure, the report lists every problem.
pub fn build_robot(design: &RobotDesign, catalog: &PartCatalog) -> Result<RobotBuild, Report> {
    let mut electronics = design.electronics.clone();
    if let Some(pins) = &design.drive_pins {
        electronics.max_duty = electronics.max_duty.or(Some(pins.max_duty));
    }
    let (netlist, mut report) = Netlist::build(&electronics, catalog);
    let mut mount_errors = Vec::new();
    let mut mounted = std::collections::BTreeSet::new();
    let model_of = |name: &str| {
        design
            .electronics
            .parts
            .iter()
            .find(|p| p.name == name)
            .and_then(|p| catalog.parts.get(&p.part))
            .map(|s| &s.model)
    };
    let (mut left, mut right) = (0, 0);
    for mount in &design.mounts {
        if let Mount::Caster { part, .. } = mount {
            if catalog
                .parts
                .get(part)
                .and_then(|spec| ball_caster("caster", spec, &catalog.materials, 0.0))
                .is_none()
            {
                mount_errors.push(format!("`{part}` is not a ball caster in the catalog"));
            }
            continue;
        }
        let (name, ok) = match mount {
            Mount::Chassis { part, .. } => (part, model_of(part).is_some()),
            Mount::LeftWheel { motor } | Mount::RightWheel { motor } => {
                if matches!(mount, Mount::LeftWheel { .. }) {
                    left += 1;
                } else {
                    right += 1;
                }
                (
                    motor,
                    matches!(model_of(motor), Some(Model::DcMotor { .. })),
                )
            }
            Mount::Shaft { encoder, motor } => (
                encoder,
                matches!(model_of(encoder), Some(Model::Encoder { .. }))
                    && matches!(model_of(motor), Some(Model::DcMotor { .. })),
            ),
            Mount::Caster { .. } => unreachable!(),
        };
        if !ok {
            mount_errors.push(format!(
                "mount of `{name}` doesn't match a part of that kind"
            ));
        }
        if !mounted.insert(name.clone()) {
            mount_errors.push(format!("`{name}` is mounted twice"));
        }
    }
    if left != 1 || right != 1 {
        mount_errors
            .push("a differential drive needs exactly one left and one right wheel motor".into());
    }
    for part in &design.electronics.parts {
        if !mounted.contains(&part.name) {
            mount_errors.push(format!("`{}` is not mounted anywhere", part.name));
        }
    }
    for material in [&design.base.chassis_material, &design.base.wheel_material] {
        if !catalog.materials.contains_key(material) {
            mount_errors.push(format!("unknown material `{material}`"));
        }
    }
    if let Some(netlist) = netlist.as_ref().filter(|_| mount_errors.is_empty()) {
        mount_errors = pin_errors(design, netlist);
    }
    for message in mount_errors {
        report.issues.push(Issue {
            severity: IssueSeverity::Error,
            message,
        });
    }
    if !report.has_errors()
        && let Some(message) = stance_warning(design, catalog)
    {
        report.issues.push(Issue {
            severity: IssueSeverity::Warning,
            message,
        });
    }
    match netlist {
        Some(netlist) if !report.has_errors() => Ok(RobotBuild {
            design: design.clone(),
            netlist,
            report,
            catalog: catalog.clone(),
        }),
        _ => Err(report),
    }
}

/// Firmware pins that don't do what the design says, given how the parts are wired.
fn pin_errors(design: &RobotDesign, netlist: &Netlist) -> Vec<String> {
    let mut errors = Vec::new();
    let Some((mcu, spec)) = netlist.controller.map(|c| &netlist.parts[c]) else {
        errors.push("the robot has no microcontroller to run its firmware".into());
        return errors;
    };
    let mut used: BTreeMap<String, String> = BTreeMap::new();
    let mut check = |field: String, pin: &str, wired: Vec<(String, Option<&InputSource>)>| {
        let right = |source: &InputSource| matches!(source, InputSource::Controller(p) if p == pin);
        let problem = if !spec.pins.contains_key(pin) {
            format!("{mcu} ({}) has no pin `{pin}`", spec.id)
        } else if !wired.iter().any(|(_, source)| source.is_some_and(right)) {
            format!("{mcu}.{pin} is not wired to it")
        } else if let Some(other) = used.insert(pin.to_string(), field.clone()) {
            errors.push(format!("{field}: {mcu}.{pin} is already used by {other}"));
            return;
        } else {
            return;
        };
        let fixes = wired.iter().map(|(input, source)| match source {
            Some(InputSource::Controller(p)) => {
                format!("{input} is wired to {mcu}.{p}: use \"{p}\"")
            }
            _ => format!("wire {input} to an output pin of {mcu}"),
        });
        let fixes = fixes.collect::<Vec<_>>().join(", or ");
        errors.push(format!("{field}: {problem}; {fixes}"));
    };
    let input = |part: usize, pin: &String| {
        let source = netlist.driver_inputs.get(&(part, pin.clone()));
        (format!("{}.{pin}", netlist.name(part)), source)
    };

    if let Some(pins) = &design.drive_pins {
        for mount in &design.mounts {
            let (side, motor, pins) = match mount {
                Mount::LeftWheel { motor } => ("left", motor, &pins.left),
                Mount::RightWheel { motor } => ("right", motor, &pins.right),
                _ => continue,
            };
            let channel = netlist
                .part(motor)
                .and_then(|(m, _)| netlist.motor_channel.get(&m));
            let Some(&(driver, channel)) = channel else {
                continue;
            };
            let Model::MotorDriver { channels, .. } = &netlist.parts[driver].1.model else {
                continue;
            };
            let channel = &channels[channel];
            let field = |name: &str| format!("drive_pins.{side}.{name} (for {motor})");
            // Swapping in1 and in2 reverses the motor, which may be meant.
            let (in1, in2) = (
                || input(driver, &channel.in1),
                || input(driver, &channel.in2),
            );
            check(field("in1"), &pins.in1, vec![in1(), in2()]);
            check(field("in2"), &pins.in2, vec![in2(), in1()]);
            check(field("pwm"), &pins.pwm, vec![input(driver, &channel.pwm)]);
        }
    }
    if let Some(headlight) = &design.headlight {
        let lamps = netlist.parts.iter().enumerate();
        let inputs: Vec<_> = lamps
            .filter_map(|(i, (_, spec))| match &spec.model {
                Model::Lamp { control, .. } => Some(input(i, control.as_ref()?)),
                _ => None,
            })
            .collect();
        if inputs.is_empty() {
            errors.push("headlight: the robot has no lamp that a pin can switch".into());
        } else {
            check("headlight.pin".into(), &headlight.pin, inputs);
        }
    }
    errors
}

/// Height of the plate's bottom above flat ground when resting on the wheels.
fn plate_bottom_on_wheels(design: &RobotDesign, catalog: &PartCatalog) -> Option<f32> {
    let motor = design.mounts.iter().find_map(|m| match m {
        Mount::LeftWheel { motor } | Mount::RightWheel { motor } => Some(motor),
        _ => None,
    })?;
    let part = design.electronics.parts.iter().find(|p| &p.name == motor)?;
    let motor_height = catalog.parts.get(&part.part)?.size_m.1;
    Some(design.base.wheel_radius_m + motor_height / 2.0)
}

/// Warns when the casters won't hold the plate level on flat ground.
fn stance_warning(design: &RobotDesign, catalog: &PartCatalog) -> Option<String> {
    let on_wheels = plate_bottom_on_wheels(design, catalog)?;
    let casters: Vec<_> = design
        .mounts
        .iter()
        .filter_map(|m| match m {
            Mount::Caster {
                part,
                position_m,
                spacer_m,
            } => match catalog.parts.get(part)?.model {
                Model::BallCaster { height_m, .. } => Some((position_m.1, height_m + spacer_m)),
                _ => None,
            },
            _ => None,
        })
        .collect();
    if casters.is_empty() {
        return Some(
            "no caster: the chassis rests on its wheels and tips onto an edge of the plate".into(),
        );
    }
    casters.iter().find_map(|&(z, height)| {
        let tilt = (height - on_wheels)
            .atan2((z - design.base.axle_offset_m).abs())
            .to_degrees();
        (tilt.abs() > 1.0).then(|| {
            format!(
                "caster is {:.1} mm {} than the wheels: the chassis will tilt {:.1}°",
                (height - on_wheels).abs() * 1000.0,
                if tilt > 0.0 { "taller" } else { "shorter" },
                tilt.abs()
            )
        })
    })
}

/// Spawns the robot resting on flat ground at `at` (it drops a couple of millimetres and settles)
/// and returns the chassis entity: the root of its [`BodyTree`], carrying the [`Circuit`]
/// (running `controller`) and a [`Radio`]. Each wheel is a body named `"{motor} wheel"`.
pub fn spawn_robot(
    commands: &mut Commands,
    build: &RobotBuild,
    at: Transform,
    controller: impl Controller,
) -> Entity {
    let design = &build.design;
    let base = &design.base;
    let catalog = &build.catalog;
    let material = |id: &str| catalog.materials[id].clone();
    let (cw, ch, cl) = base.chassis_size_m;
    let plate_center =
        plate_bottom_on_wheels(design, catalog).expect("validated wheels") + ch / 2.0;
    let name = design.name.clone();

    let mut chassis = BodyDef::new(name.clone(), JointDef::Free)
        .at(at * Transform::from_xyz(0.0, plate_center + 0.002, 0.0));
    chassis.geoms.push(
        GeomDef::solid(
            "plate",
            Shape::Box(Vec3::new(cw, ch, cl)),
            material(&base.chassis_material),
        )
        .colored(Color::srgb(0.85, 0.85, 0.8)),
    );

    let part_spec = |name: &str| {
        build
            .netlist
            .part(name)
            .map(|(_, s)| s.clone())
            .expect("validated")
    };
    let mut circuit = Circuit::new(build.netlist.clone(), controller);

    for mount in &design.mounts {
        match mount {
            Mount::LeftWheel { motor } | Mount::RightWheel { motor } => {
                let side = if matches!(mount, Mount::LeftWheel { .. }) {
                    -1.0
                } else {
                    1.0
                };
                let spec = part_spec(motor);
                // Bolted under the plate, inboard of its wheel, shaft along X.
                let (sx, sy, sz) = spec.size_m;
                let motor_size = Vec3::new(sz, sy, sx);
                let axle = Vec3::new(
                    side * base.track_width_m / 2.0,
                    -ch / 2.0 - sy / 2.0,
                    base.axle_offset_m,
                );
                let housing =
                    axle - Vec3::X * side * (base.wheel_width_m / 2.0 + motor_size.x / 2.0 + 0.002);
                chassis.geoms.push(
                    GeomDef::new(
                        motor.clone(),
                        Shape::Box(motor_size),
                        spec.mass_kg,
                        material(&spec.material),
                    )
                    .at(Transform::from_translation(housing))
                    .colored(Color::srgb(0.6, 0.6, 0.65)),
                );

                let r = base.wheel_radius_m;
                let w = base.wheel_width_m;
                let wheel_name = format!("{motor} wheel");
                // The shaft points outward: a positive voltage turns the left wheel forward.
                let mut wheel = BodyDef::new(wheel_name.clone(), JointDef::hinge(Vec3::X * side))
                    .at(Transform::from_translation(axle));
                let across = Transform::from_rotation(Quat::from_rotation_z(FRAC_PI_2));
                wheel.geoms.push(
                    GeomDef::new(
                        "tire",
                        Shape::Cylinder {
                            radius: r,
                            length: w,
                        },
                        base.wheel_mass_kg,
                        material(&base.wheel_material),
                    )
                    .at(across)
                    .colored(Color::srgb(0.1, 0.1, 0.1)),
                );
                let mut stripe = GeomDef::new(
                    "stripe",
                    Shape::Box(Vec3::new(0.002, r * 1.6, r * 0.3)),
                    0.0,
                    material(&base.wheel_material),
                )
                .at(Transform::from_xyz(side * w * 0.55, 0.0, 0.0))
                .colored(Color::srgb(0.9, 0.8, 0.2));
                stripe.collides = false;
                wheel.geoms.push(stripe);
                chassis.children.push(wheel);
                circuit
                    .mount_motor(motor, &wheel_name)
                    .expect("validated motor");
            }
            Mount::Chassis {
                part,
                position_m,
                yaw_deg,
                pitch_deg,
            } => {
                let spec = part_spec(part);
                let size = Vec3::new(spec.size_m.0, spec.size_m.1, spec.size_m.2);
                let local = Transform::from_xyz(position_m.0, position_m.1, position_m.2)
                    .with_rotation(Quat::from_euler(
                        EulerRot::YXZ,
                        yaw_deg.to_radians(),
                        pitch_deg.to_radians(),
                        0.0,
                    ));
                chassis.geoms.push(
                    GeomDef::new(
                        part.clone(),
                        Shape::Box(size),
                        spec.mass_kg,
                        material(&spec.material),
                    )
                    .at(local)
                    .colored(part_color(&spec.model)),
                );
                circuit.mount(part, &name, local).expect("validated");
            }
            Mount::Shaft { encoder, motor } => {
                circuit.mount_encoder(encoder, motor).expect("validated");
            }
            Mount::Caster {
                part,
                position_m,
                spacer_m,
            } => {
                let index = chassis.children.len();
                let caster = ball_caster(
                    &format!("caster {index}"),
                    &catalog.parts[part],
                    &catalog.materials,
                    *spacer_m,
                )
                .expect("validated caster")
                .at(Transform::from_xyz(position_m.0, -ch / 2.0, position_m.1));
                chassis.children.push(caster);
            }
        }
    }

    commands
        .spawn((
            Name::new(name),
            BodyTree(chassis),
            circuit,
            Radio::default(),
        ))
        .id()
}

fn part_color(model: &Model) -> Color {
    match model {
        Model::Battery { .. } => Color::srgb(0.2, 0.5, 0.25),
        Model::Microcontroller { .. } => Color::srgb(0.1, 0.1, 0.12),
        Model::Computer { .. } => Color::srgb(0.1, 0.45, 0.2),
        Model::RangeSensor { .. } => Color::srgb(0.2, 0.4, 0.9),
        Model::Imu { .. } => Color::srgb(0.6, 0.2, 0.7),
        Model::Camera(_) => Color::srgb(0.05, 0.3, 0.1),
        Model::Lamp { .. } => Color::srgb(0.9, 0.9, 0.8),
        Model::MotorDriver { .. } => Color::srgb(0.8, 0.15, 0.15),
        _ => Color::srgb(0.15, 0.35, 0.2),
    }
}
