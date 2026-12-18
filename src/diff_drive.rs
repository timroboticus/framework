use std::f32::consts::FRAC_PI_2;

use bevy::prelude::*;
use engine::avian3d::prelude::*;
use engine::prelude::*;

use crate::control::DriveCommand;

/// A box chassis with two motored wheels at the rear and a passive caster at the front.
/// Forward is −Z of the chassis.
#[derive(Clone, Debug)]
pub struct DiffDriveSpec {
    /// Width (X), height (Y), length (Z), m.
    pub chassis_size: Vec3,
    pub chassis_mass: f32,
    pub wheel_radius: f32,
    pub wheel_width: f32,
    pub wheel_mass: f32,
    /// Distance between the wheel centers, m. Keep it wider than `chassis_size.x + 2 * wheel_radius`:
    /// the spherical wheel colliders must not overlap the chassis.
    pub track_width: f32,
    /// Z offset of the wheel axle from the chassis center (positive = rear), m.
    pub axle_offset: f32,
    pub caster_radius: f32,
    /// Wheel speed at a full command, rad/s.
    pub max_wheel_speed: f32,
    pub max_wheel_torque: f32,
    pub color: Color,
}

impl Default for DiffDriveSpec {
    fn default() -> Self {
        Self {
            chassis_size: Vec3::new(0.3, 0.12, 0.4),
            chassis_mass: 2.0,
            wheel_radius: 0.08,
            wheel_width: 0.04,
            wheel_mass: 1.0,
            track_width: 0.48,
            axle_offset: 0.1,
            caster_radius: 0.04,
            max_wheel_speed: 15.0,
            max_wheel_torque: 2.0,
            color: Color::srgb(0.2, 0.5, 0.9),
        }
    }
}

/// On the robot root (the chassis): its wheel joints and limits.
#[derive(Component, Clone, Copy, Debug)]
pub struct DiffDrive {
    pub left_joint: Entity,
    pub right_joint: Entity,
    pub max_wheel_speed: f32,
    pub max_wheel_torque: f32,
}

/// Spawns a differential-drive robot standing on the ground at `at` and returns its root entity,
/// which carries [`DiffDrive`] and [`DriveCommand`].
pub fn spawn_diff_drive(commands: &mut Commands, spec: &DiffDriveSpec, at: Transform) -> Entity {
    let chassis_y = spec.wheel_radius + 0.02;
    let size = spec.chassis_size;
    let chassis = commands
        .spawn((
            Name::new("chassis"),
            RigidBody::Dynamic,
            SleepingDisabled,
            Collider::cuboid(size.x, size.y, size.z),
            ColliderDensity(spec.chassis_mass / (size.x * size.y * size.z)),
            at * Transform::from_xyz(0.0, chassis_y, 0.0),
            ShapeVisual::new(VisualShape::Cuboid(size), spec.color),
            DriveCommand::default(),
        ))
        .with_child((
            Name::new("caster"),
            Collider::sphere(spec.caster_radius),
            ColliderDensity(1.0),
            Friction::new(0.0).with_combine_rule(CoefficientCombine::Min),
            Transform::from_xyz(
                0.0,
                spec.caster_radius - chassis_y,
                -(size.z / 2.0 - spec.caster_radius),
            ),
            ShapeVisual::new(
                VisualShape::Sphere(spec.caster_radius),
                Color::srgb(0.2, 0.2, 0.2),
            ),
        ))
        .id();

    let mut wheel = |side: f32, name: &'static str| {
        let anchor = Vec3::new(
            side * spec.track_width / 2.0,
            spec.wheel_radius - chassis_y,
            spec.axle_offset,
        );
        let volume = 4.0 / 3.0 * std::f32::consts::PI * spec.wheel_radius.powi(3);
        // Wheel colliders are spheres: cylinder contacts jitter. The body keeps the chassis
        // orientation so both joint frames share the X hinge axis; only the visual is rotated.
        // Heavy wheels relative to the chassis keep the XPBD joints from creeping.
        let body = commands
            .spawn((
                Name::new(name),
                RigidBody::Dynamic,
                SleepingDisabled,
                Visibility::default(),
                at * Transform::from_xyz(anchor.x, spec.wheel_radius, anchor.z),
            ))
            .with_child((
                Collider::sphere(spec.wheel_radius),
                ColliderDensity(spec.wheel_mass / volume),
                Friction::new(1.2),
            ))
            .with_child((
                Transform::from_rotation(Quat::from_rotation_z(FRAC_PI_2)),
                ShapeVisual::new(
                    VisualShape::Cylinder {
                        radius: spec.wheel_radius,
                        height: spec.wheel_width,
                    },
                    Color::srgb(0.1, 0.1, 0.1),
                ),
            ))
            .with_child((
                // A spoke, so wheel rotation is visible.
                Transform::from_xyz(side * spec.wheel_width * 0.6, 0.0, 0.0),
                ShapeVisual::new(
                    VisualShape::Cuboid(Vec3::new(0.005, spec.wheel_radius * 1.6, 0.02)),
                    Color::srgb(0.9, 0.8, 0.2),
                ),
            ))
            .id();
        commands
            .spawn((
                Name::new(format!("{name} joint")),
                RevoluteJoint::new(chassis, body)
                    .with_local_anchor1(anchor)
                    .with_hinge_axis(Vec3::X),
                JointCollisionDisabled,
                WheelMotor {
                    target_speed: 0.0,
                    max_torque: spec.max_wheel_torque,
                },
            ))
            .id()
    };
    let left_joint = wheel(-1.0, "left wheel");
    let right_joint = wheel(1.0, "right wheel");

    commands.entity(chassis).insert(DiffDrive {
        left_joint,
        right_joint,
        max_wheel_speed: spec.max_wheel_speed,
        max_wheel_torque: spec.max_wheel_torque,
    });
    chassis
}
