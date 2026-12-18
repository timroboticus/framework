//! Robot-level API on top of `engine`: robot definitions and their control interface.

pub mod control;
pub mod diff_drive;

use bevy::prelude::*;

pub mod prelude {
    pub use crate::RobotPlugin;
    pub use crate::control::{DriveCommand, KeyboardDrivePlugin, PlayerControlled};
    pub use crate::diff_drive::{DiffDrive, DiffDriveSpec, spawn_diff_drive};
}

/// Systems that turn robot commands into actuator targets. Add next to `engine::SimPlugin`.
pub struct RobotPlugin;

impl Plugin for RobotPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(FixedUpdate, control::apply_drive_commands);
    }
}
