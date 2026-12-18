use bevy::prelude::*;
use engine::prelude::*;
use framework::prelude::*;

fn main() {
    let seed = std::env::args()
        .skip_while(|a| a != "--seed")
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    App::new()
        .add_plugins((
            DefaultPlugins,
            SimPlugin { seed },
            ArenaPlugin::default(),
            ViewerPlugin,
            RobotPlugin,
            KeyboardDrivePlugin,
        ))
        .add_systems(Startup, spawn_robot)
        .run();
}

fn spawn_robot(mut commands: Commands) {
    let robot = spawn_diff_drive(
        &mut commands,
        &DiffDriveSpec::default(),
        Transform::IDENTITY,
    );
    commands
        .entity(robot)
        .insert((PlayerControlled, CameraTarget));
}
