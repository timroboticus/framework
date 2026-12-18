//! Robot-level API on top of `engine`: robots assembled from catalog parts, firmware building
//! blocks, and the simple speed-controlled diff-drive robot.

pub mod control;
pub mod diff_drive;
pub mod firmware;
pub mod robot;

use bevy::prelude::*;

pub mod prelude {
    pub use crate::RobotPlugin;
    pub use crate::control::{DriveCommand, KeyboardDrivePlugin, PlayerControlled};
    pub use crate::diff_drive::{DiffDrive, DiffDriveSpec, spawn_diff_drive};
    pub use crate::firmware::{
        AvoidObstacles, DrivePins, HBridgePins, KeyboardRadioPlugin, RadioDrive, STEER, THROTTLE,
    };
    pub use crate::robot::{BaseDesign, Mount, RobotBuild, RobotDesign, build_robot, spawn_robot};
}

/// Systems that turn robot commands into actuator targets. Add next to `engine::SimPlugin`.
pub struct RobotPlugin;

impl Plugin for RobotPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(FixedUpdate, control::apply_drive_commands);
    }
}
