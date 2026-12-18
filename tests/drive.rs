use bevy::prelude::*;
use engine::avian3d::prelude::*;
use engine::prelude::*;
use framework::prelude::*;

fn run(command: DriveCommand, seconds: f64) -> Transform {
    let mut app = headless_app(0);
    app.add_plugins((
        RobotPlugin,
        ArenaPlugin {
            config: ArenaConfig {
                obstacle_count: 0,
                ..default()
            },
        },
    ));
    let robot = {
        let mut commands = app.world_mut().commands();
        spawn_diff_drive(
            &mut commands,
            &DiffDriveSpec::default(),
            Transform::IDENTITY,
        )
    };
    app.world_mut().flush();
    app.finish();
    app.cleanup();

    let steps = |s: f64| (s * TIMESTEP_HZ) as usize;
    for _ in 0..steps(0.5) {
        app.update();
    }
    *app.world_mut().get_mut::<DriveCommand>(robot).unwrap() = command;
    for _ in 0..steps(seconds) {
        app.update();
    }
    let world = app.world();
    Transform::from_translation(world.get::<Position>(robot).unwrap().0)
        .with_rotation(world.get::<Rotation>(robot).unwrap().0)
}

#[test]
fn drives_forward_and_stays_upright() {
    let pose = run(
        DriveCommand {
            left: 1.0,
            right: 1.0,
        },
        2.0,
    );
    assert!(
        pose.translation.z < -0.5,
        "should move toward -Z, at {}",
        pose.translation
    );
    assert!(
        pose.translation.x.abs() < 0.2,
        "should go straight, at {}",
        pose.translation
    );
    assert!(pose.up().y > 0.95, "should stay upright");
}

#[test]
fn faster_left_wheel_turns_clockwise() {
    let pose = run(
        DriveCommand {
            left: 1.0,
            right: 0.2,
        },
        1.0,
    );
    let (yaw, _, _) = pose.rotation.to_euler(EulerRot::YXZ);
    assert!(
        yaw < -0.3,
        "yaw should decrease (clockwise seen from above), got {yaw}"
    );
}

#[test]
fn zero_command_stays_put() {
    let pose = run(DriveCommand::default(), 2.0);
    assert!(
        pose.translation.xz().length() < 0.05,
        "drifted to {}",
        pose.translation
    );
}
