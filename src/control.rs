use bevy::prelude::*;
use engine::prelude::*;

use crate::diff_drive::DiffDrive;

/// Wheel commands for a differential-drive robot, each in [-1, 1] (fraction of max wheel speed).
/// Positive drives that side forward. This is the control interface for humans and policies alike.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveCommand {
    pub left: f32,
    pub right: f32,
}

/// Marks robots that [`KeyboardDrivePlugin`] steers.
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct PlayerControlled;

pub(crate) fn apply_drive_commands(
    robots: Query<(&DriveCommand, &DiffDrive)>,
    mut motors: Query<&mut WheelMotor>,
) {
    for (command, drive) in &robots {
        for (joint, value) in [
            (drive.left_joint, command.left),
            (drive.right_joint, command.right),
        ] {
            let Ok(mut motor) = motors.get_mut(joint) else {
                continue;
            };
            // Forward is −Z, which is negative rotation about the +X hinge axis.
            let target = -value.clamp(-1.0, 1.0) * drive.max_wheel_speed;
            if motor.target_speed != target {
                motor.target_speed = target;
            }
        }
    }
}

/// WASD / arrow keys drive every [`PlayerControlled`] robot.
pub struct KeyboardDrivePlugin;

impl Plugin for KeyboardDrivePlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Update, keyboard_drive);
    }
}

fn keyboard_drive(
    keys: Res<ButtonInput<KeyCode>>,
    mut robots: Query<&mut DriveCommand, With<PlayerControlled>>,
) {
    let axis = |pos: [KeyCode; 2], neg: [KeyCode; 2]| {
        f32::from(keys.any_pressed(pos)) - f32::from(keys.any_pressed(neg))
    };
    let forward = axis(
        [KeyCode::KeyW, KeyCode::ArrowUp],
        [KeyCode::KeyS, KeyCode::ArrowDown],
    );
    let turn_right = axis(
        [KeyCode::KeyD, KeyCode::ArrowRight],
        [KeyCode::KeyA, KeyCode::ArrowLeft],
    );
    let command = DriveCommand {
        left: (forward + turn_right).clamp(-1.0, 1.0),
        right: (forward - turn_right).clamp(-1.0, 1.0),
    };
    for mut current in &mut robots {
        current.set_if_neq(command);
    }
}
