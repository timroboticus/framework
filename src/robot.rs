//! Robots described as data: a mechanical base, real parts from a catalog, their wiring and where
//! they are mounted.

use std::f32::consts::PI;

use bevy::prelude::*;
use engine::avian3d::prelude::*;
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
}

/// The mechanical frame: a chassis plate, two wheels on motor shafts and a ball caster.
#[derive(Clone, Debug, Deserialize)]
pub struct BaseDesign {
    /// Width (X), thickness (Y), length (Z).
    pub chassis_size_m: (f32, f32, f32),
    pub chassis_material: String,
    /// Height of the plate's center above the wheel axles.
    pub chassis_above_axle_m: f32,
    pub wheel_radius_m: f32,
    pub wheel_width_m: f32,
    pub wheel_mass_kg: f32,
    pub wheel_material: String,
    /// Distance between the wheel centers.
    pub track_width_m: f32,
    /// Z of the axle relative to the chassis center (positive = toward the rear).
    pub axle_offset_m: f32,
    pub caster_radius_m: f32,
}

#[derive(Clone, Debug, Deserialize)]
pub enum Mount {
    /// On the chassis, relative to its center. Sensors look along −Z, turned left by `yaw_deg`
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

/// Validates the wiring and mounts. On failure, the report lists every problem.
pub fn build_robot(design: &RobotDesign, catalog: &PartCatalog) -> Result<RobotBuild, Report> {
    let (netlist, mut report) = Netlist::build(&design.electronics, catalog);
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
    for message in mount_errors {
        report.issues.push(Issue {
            severity: IssueSeverity::Error,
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

/// Spawns the robot standing on the ground at `at` and returns the chassis entity, which carries
/// the [`Circuit`] (running `controller`) and a [`Radio`].
pub fn spawn_robot(
    commands: &mut Commands,
    build: &RobotBuild,
    at: Transform,
    controller: impl Controller,
) -> Entity {
    let base = &build.design.base;
    let catalog = &build.catalog;
    let material = |id: &str| catalog.materials[id].clone();
    let (cw, ch, cl) = base.chassis_size_m;
    let chassis_y = base.wheel_radius_m + base.chassis_above_axle_m;
    let chassis_material = material(&base.chassis_material);

    let chassis = commands
        .spawn((
            Name::new(build.design.name.clone()),
            RigidBody::Dynamic,
            SleepingDisabled,
            Collider::cuboid(cw, ch, cl),
            ColliderDensity(chassis_material.density_kg_m3),
            engine::arena::surface(&chassis_material),
            at * Transform::from_xyz(0.0, chassis_y, 0.0),
            ShapeVisual::new(
                VisualShape::Cuboid(Vec3::new(cw, ch, cl)),
                Color::srgb(0.85, 0.85, 0.8),
            ),
            Radio::default(),
        ))
        .id();

    commands.spawn((
        Name::new("caster"),
        ChildOf(chassis),
        Collider::sphere(base.caster_radius_m),
        ColliderDensity(7850.0),
        Friction::new(0.0).with_combine_rule(CoefficientCombine::Min),
        Transform::from_xyz(
            0.0,
            base.caster_radius_m - chassis_y,
            -(cl / 2.0 - base.caster_radius_m * 2.0),
        ),
        ShapeVisual::new(
            VisualShape::Sphere(base.caster_radius_m),
            Color::srgb(0.7, 0.7, 0.75),
        ),
    ));

    let part_spec = |name: &str| {
        build
            .netlist
            .part(name)
            .map(|(_, s)| s.clone())
            .expect("validated")
    };
    let mut circuit = Circuit::new(build.netlist.clone(), controller);
    let mut wheels = Vec::new();

    for mount in &build.design.mounts {
        let (Mount::LeftWheel { motor } | Mount::RightWheel { motor }) = mount else {
            continue;
        };
        let side = if matches!(mount, Mount::LeftWheel { .. }) {
            -1.0
        } else {
            1.0
        };
        let spec = part_spec(motor);
        let params = DcMotorParams::from_model(&spec.model).expect("validated motor");
        let axle = Vec3::new(
            side * base.track_width_m / 2.0,
            -base.chassis_above_axle_m,
            base.axle_offset_m,
        );

        // The motor body is bolted to the chassis, inboard of its wheel, shaft along X.
        let (sx, sy, sz) = spec.size_m;
        let motor_size = Vec3::new(sz, sy, sx);
        commands.spawn((
            Name::new(motor.clone()),
            ChildOf(chassis),
            Collider::cuboid(motor_size.x, motor_size.y, motor_size.z),
            ColliderDensity(spec.mass_kg / motor_size.element_product()),
            Transform::from_translation(
                axle - Vec3::X * side * (base.wheel_width_m / 2.0 + motor_size.x / 2.0 + 0.002),
            ),
            ShapeVisual::new(VisualShape::Cuboid(motor_size), Color::srgb(0.6, 0.6, 0.65)),
        ));

        let r = base.wheel_radius_m;
        let w = base.wheel_width_m;
        let m = base.wheel_mass_kg;
        let wheel_material = material(&base.wheel_material);
        // The engine simulates spin and tire grip; the collider only carries the load.
        let collider = commands
            .spawn((
                Name::new(format!("{motor} wheel")),
                ChildOf(chassis),
                Collider::sphere(r),
                ColliderDensity(m / (4.0 / 3.0 * PI * r * r * r)),
                Friction::new(0.0).with_combine_rule(CoefficientCombine::Min),
                Transform::from_translation(axle),
            ))
            .id();
        let index = wheels.len();
        wheels.push(Wheel::new(
            collider,
            axle,
            Vec3::X * side,
            r,
            wheel_material.friction,
            0.5 * m * r * r + params.reflected_inertia_kg_m2,
        ));
        commands
            .spawn((
                ChildOf(chassis),
                WheelVisual { index },
                Transform::from_translation(axle),
                Visibility::default(),
            ))
            .with_child(ShapeVisual::new(
                VisualShape::Cylinder {
                    radius: r,
                    height: w,
                },
                Color::srgb(0.1, 0.1, 0.1),
            ))
            .with_child((
                Transform::from_xyz(0.0, w * 0.55, 0.0),
                ShapeVisual::new(
                    VisualShape::Cuboid(Vec3::new(r * 0.3, 0.002, r * 1.6)),
                    Color::srgb(0.9, 0.8, 0.2),
                ),
            ));
        circuit
            .mount_motor_on_wheel(motor, index)
            .expect("validated motor");
    }

    for mount in &build.design.mounts {
        match mount {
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
                commands.spawn((
                    Name::new(part.clone()),
                    ChildOf(chassis),
                    Collider::cuboid(size.x, size.y, size.z),
                    ColliderDensity(spec.mass_kg / size.element_product()),
                    local,
                    ShapeVisual::new(VisualShape::Cuboid(size), part_color(&spec.model)),
                ));
                match spec.model {
                    Model::RangeSensor { .. } => {
                        let front = local * Transform::from_xyz(0.0, 0.0, -size.z / 2.0);
                        circuit.mount_range_sensor(part, front).expect("validated");
                    }
                    Model::Imu { .. } => circuit.mount_imu(part, local).expect("validated"),
                    _ => {}
                }
            }
            Mount::Shaft { encoder, motor } => {
                circuit.mount_encoder(encoder, motor).expect("validated");
            }
            Mount::LeftWheel { .. } | Mount::RightWheel { .. } => {}
        }
    }

    commands
        .entity(chassis)
        .insert((circuit, Wheels::new(wheels)));
    chassis
}

fn part_color(model: &Model) -> Color {
    match model {
        Model::Battery { .. } => Color::srgb(0.2, 0.5, 0.25),
        Model::Microcontroller { .. } => Color::srgb(0.1, 0.1, 0.12),
        Model::RangeSensor { .. } => Color::srgb(0.2, 0.4, 0.9),
        Model::Imu { .. } => Color::srgb(0.6, 0.2, 0.7),
        Model::MotorDriver { .. } => Color::srgb(0.8, 0.15, 0.15),
        _ => Color::srgb(0.15, 0.35, 0.2),
    }
}
