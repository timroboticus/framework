//! How much robots of one design differ (ADR 0039): the ranges within which engine's `Spread` draws them, for
//! training in other simulators.

use std::collections::BTreeMap;

use engine::catalog::DEFAULT_DENSITY_TOLERANCE;
use engine::prelude::*;

use crate::jointed::JointedBuild;

/// The ranges at a spread of 1, by the names that the robot's MJCF gives shapes, bodies and joints.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BuildSpread {
    /// By `link/shape`. A mesh's pieces are called so, with `/` and their number added.
    pub shapes: BTreeMap<String, ShapeSpread>,
    /// Mass of each body, with its shapes.
    pub bodies: BTreeMap<String, (f32, f32)>,
    /// By the link that a joint turns.
    pub joints: BTreeMap<String, JointSpread>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShapeSpread {
    pub friction: (f32, f32),
    pub mass_kg: (f32, f32),
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointSpread {
    /// Factors on its torque per current: of the motor's torque constant times the gears' efficiency.
    pub strength: (f32, f32),
    /// Factors on the friction that its motor adds.
    pub friction: (f32, f32),
    /// How far off its zero may be, either way.
    pub zero_offset_rad: f32,
}

fn around(value: f32, share: f32) -> (f32, f32) {
    (value * (1.0 - share), value * (1.0 + share))
}

fn add_body(body: &BodyDef, spread: &mut BuildSpread) {
    let mut total = (0.0, 0.0);
    for geom in &body.geoms {
        let mass_kg = around(geom.mass_kg, geom.material.density_tolerance());
        total = (total.0 + mass_kg.0, total.1 + mass_kg.1);
        let shape = ShapeSpread {
            friction: geom.material.friction_range(),
            mass_kg,
        };
        spread
            .shapes
            .insert(format!("{}/{}", body.name, geom.name), shape);
    }
    if let Some(inertial) = &body.inertial {
        let tolerance = body
            .geoms
            .iter()
            .find(|g| !g.carried)
            .map_or(DEFAULT_DENSITY_TOLERANCE, |g| {
                g.material.density_tolerance()
            });
        total = around(inertial.mass_kg, tolerance);
    }
    spread.bodies.insert(body.name.clone(), total);
    for child in &body.children {
        add_body(child, spread);
    }
}

impl JointedBuild {
    /// The ranges within which robots of this build differ, as engine's `Spread` of 1 draws them.
    pub fn spread(&self) -> BuildSpread {
        let mut spread = BuildSpread::default();
        add_body(&self.body, &mut spread);
        for joint in &self.design.joints {
            let drive_name = JointedBuild::drive(&joint.name);
            let part = |name: &str| self.netlist.part(name).map(|(_, spec)| spec.tolerance());
            let Some(drive) = part(&drive_name) else {
                continue;
            };
            let motor = part(&format!("{} motor", joint.name)).unwrap_or(drive);
            // The engine keeps an efficiency at most 1.
            let (_, efficiency) = self.motor(joint);
            let most = (efficiency * (1.0 + drive.gear_efficiency)).min(1.0) / efficiency;
            let (low, high) = (
                (1.0 - motor.torque_constant) * (1.0 - drive.gear_efficiency),
                (1.0 + motor.torque_constant) * most,
            );
            let joint_spread = JointSpread {
                strength: (low, high),
                friction: around(1.0, motor.friction),
                zero_offset_rad: drive.zero_offset_rad,
            };
            spread
                .joints
                .insert(self.link(&joint.name).to_string(), joint_spread);
        }
        spread
    }
}
