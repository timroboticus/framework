//! The parts-built rover in a generated arena.
//!
//! `--controller keyboard` (default): WASD feeds the radio the firmware reads.
//! `--controller avoid`: obstacle-avoiding firmware using the ToF and ultrasonic sensors.
//! `--seed N`: arena layout and sensor noise.

use bevy::prelude::*;
use engine::prelude::*;
use framework::prelude::*;

const ROVER: &str = include_str!("robots/rover.ron");

fn arg(name: &str) -> Option<String> {
    std::env::args().skip_while(|a| a != name).nth(1)
}

fn main() {
    let seed = arg("--seed").and_then(|s| s.parse().ok()).unwrap_or(0);
    let controller = arg("--controller").unwrap_or_else(|| "keyboard".into());

    let catalog = parts::catalog();
    let design = RobotDesign::from_ron(ROVER).expect("rover.ron parses");
    let build = match build_robot(&design, &catalog) {
        Ok(build) => build,
        Err(report) => {
            eprintln!("{} does not validate:\n{report}", design.name);
            std::process::exit(1);
        }
    };
    if !build.report.issues.is_empty() {
        println!(
            "{} validates, with warnings:\n{}",
            design.name, build.report
        );
    }

    App::new()
        .add_plugins((
            DefaultPlugins,
            SimPlugin { seed },
            ArenaPlugin {
                config: ArenaConfig {
                    size: 4.0,
                    wall_height: 0.2,
                    wall_thickness: 0.05,
                    obstacle_count: 14,
                    obstacle_min_size: 0.08,
                    obstacle_max_size: 0.35,
                    spawn_clearance: 0.4,
                    floor_material: catalog.materials.get("concrete").cloned(),
                    obstacle_material: catalog.materials.get("plywood").cloned(),
                },
            },
            ViewerPlugin,
            KeyboardRadioPlugin,
        ))
        .add_systems(Startup, move |mut commands: Commands| {
            let pins = design.drive_pins.clone().expect("rover.ron has drive_pins");
            let robot = match controller.as_str() {
                "avoid" => spawn_robot(
                    &mut commands,
                    &build,
                    Transform::IDENTITY,
                    AvoidObstacles::new(pins, &["front_tof", "sonar"], 0.3),
                ),
                _ => spawn_robot(
                    &mut commands,
                    &build,
                    Transform::IDENTITY,
                    RadioDrive { pins },
                ),
            };
            commands.entity(robot).insert((
                PlayerControlled,
                CameraTarget,
                ChaseCamera {
                    distance_m: 0.6,
                    height_m: 0.35,
                },
            ));
        })
        .run();
}
