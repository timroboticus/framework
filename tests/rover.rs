use bevy::prelude::*;
use engine::prelude::*;
use framework::prelude::*;

const ROVER: &str = include_str!("../examples/robots/rover.ron");

fn rover() -> RobotDesign {
    RobotDesign::from_ron(ROVER).unwrap()
}

#[test]
fn rover_validates_with_expected_warnings() {
    let warnings = |design| {
        let build = build_robot(&design, &parts::catalog()).unwrap_or_else(|r| panic!("{r}"));
        build.report.to_string()
    };
    let capped = warnings(rover());
    assert!(capped.contains("continuous rating"), "{capped}");
    assert!(!capped.contains("keep PWM below"), "{capped}");
    let mut design = rover();
    design.drive_pins.as_mut().unwrap().max_duty = 1.0;
    assert!(warnings(design).contains("keep PWM below 71%"));
}

#[test]
fn parts_in_the_same_place_are_reported() {
    let warnings = |design| {
        build_robot(&design, &parts::catalog())
            .unwrap()
            .report
            .to_string()
    };
    assert!(
        !warnings(rover()).contains("overlap"),
        "{}",
        warnings(rover())
    );
    let mut design = rover();
    for mount in &mut design.mounts {
        if let Mount::Chassis {
            part, position_m, ..
        } = mount
            && part == "battery"
        {
            position_m.1 -= 0.005;
        }
    }
    let report = warnings(design);
    assert!(
        report.contains("the plate and `battery` overlap by 5.0 mm"),
        "{report}"
    );
}

#[test]
fn miswired_rover_is_rejected() {
    let mut design = rover();
    let wires = &mut design.electronics.wires;
    wires.retain(|(a, b)| !b.starts_with("sonar.ECHO") && a != "driver.BOUT");
    wires.push(("sonar.ECHO".into(), "mcu.GPIO17".into()));
    for (_, b) in wires.iter_mut() {
        if b == "imu.VCC" {
            *b = "imu.VIN".into();
        }
    }
    for part in &mut design.electronics.parts {
        if part.name == "imu" {
            // A second ToF at the same address as front_tof.
            part.part = "vl53l0x-breakout".into();
        }
    }
    design
        .mounts
        .retain(|m| !matches!(m, Mount::Chassis { part, .. } if part == "imu"));
    design.mounts.push(Mount::Chassis {
        part: "imu".into(),
        position_m: (0.0, 0.0, 0.0),
        yaw_deg: 0.0,
        pitch_deg: 0.0,
    });
    let report = build_robot(&design, &parts::catalog())
        .unwrap_err()
        .to_string();
    for expected in [
        "sonar.ECHO drives 5.0 V into mcu.GPIO17",
        "I2C address 0x29",
        "motor right_motor is not connected to a motor driver",
    ] {
        assert!(
            report.contains(expected),
            "missing `{expected}` in:\n{report}"
        );
    }
}

#[test]
fn firmware_pins_must_match_the_wiring() {
    let errors = |from: &str, to: &str| {
        let (wiring, pins) = ROVER.split_once("drive_pins").unwrap();
        let text = format!("{wiring}drive_pins{}", pins.replacen(from, to, 1));
        let design = RobotDesign::from_ron(&text).unwrap();
        build_robot(&design, &parts::catalog()).map_or_else(|r| r.to_string(), |_| String::new())
    };
    let missing = errors("GPIO27", "GPIO99");
    assert!(missing.contains("has no pin `GPIO99`"), "{missing}");
    assert!(missing.contains(r#"use "GPIO27""#), "{missing}");
    let unwired = errors("GPIO27", "GPIO32");
    assert!(unwired.contains("mcu.GPIO32 is not wired"), "{unwired}");
    let twice = errors("GPIO26", "GPIO25");
    assert!(
        twice.contains("already used by drive_pins.left.in1"),
        "{twice}"
    );
    assert_eq!(errors("GPIO27", "GPIO27"), "");
}

fn run(
    controller: impl Controller,
    radio: [f32; 2],
    battery_soc: f32,
    arena_size: f32,
    seconds: f32,
) -> (Transform, f32, f32, f32) {
    run_design(rover(), controller, radio, battery_soc, arena_size, seconds)
}

fn run_design(
    design: RobotDesign,
    controller: impl Controller,
    radio: [f32; 2],
    battery_soc: f32,
    arena_size: f32,
    seconds: f32,
) -> (Transform, f32, f32, f32) {
    let mut app = headless_app(0);
    let catalog = parts::catalog();
    app.add_plugins(ArenaPlugin {
        config: ArenaConfig {
            size: arena_size,
            obstacle_count: 0,
            ..default()
        }
        .with_materials(&catalog, "concrete", "plywood")
        .unwrap(),
    });
    let build = build_robot(&design, &catalog).unwrap();
    let robot = {
        let mut commands = app.world_mut().commands();
        spawn_robot(&mut commands, &build, Transform::IDENTITY, controller)
    };
    app.world_mut().flush();
    let mut radio_channels = [0.0; 8];
    radio_channels[..2].copy_from_slice(&radio);
    app.world_mut().get_mut::<Radio>(robot).unwrap().channels = radio_channels;
    app.world_mut()
        .get_mut::<Circuit>(robot)
        .unwrap()
        .set_battery_soc("battery", battery_soc);
    app.finish();
    app.cleanup();
    let mut min_wall_gap = f32::INFINITY;
    let mut travelled = 0.0;
    let mut last = Vec3::ZERO;
    for _ in 0..(seconds * TIMESTEP_HZ as f32) as usize {
        app.update();
        let p = app.world().get::<Transform>(robot).unwrap().translation;
        min_wall_gap = min_wall_gap.min(arena_size / 2.0 - p.x.abs().max(p.z.abs()));
        travelled += p.xz().distance(last.xz());
        last = p;
    }
    let world = app.world();
    let pose = *world.get::<Transform>(robot).unwrap();
    let soc = world.get::<Circuit>(robot).unwrap().state.battery_soc[&0] as f32;
    (pose, soc, min_wall_gap, travelled)
}

#[test]
fn rests_level_on_its_caster() {
    let (pose, _, _, _) = run(radio_drive(), [0.0, 0.0], 1.0, 20.0, 1.0);
    let pitch = pose.forward().y.asin().to_degrees();
    assert!(pitch.abs() < 0.5, "pitch {pitch:.2}°");
}

#[test]
fn tips_onto_its_nose_without_a_caster() {
    let mut design = rover();
    design.mounts.retain(|m| !matches!(m, Mount::Caster { .. }));
    let build = build_robot(&design, &parts::catalog()).unwrap();
    assert!(build.report.to_string().contains("no caster"));
    let (pose, _, _, _) = run_design(design, radio_drive(), [0.0, 0.0], 1.0, 20.0, 1.0);
    let pitch = pose.forward().y.asin().to_degrees();
    // Nose on the floor: the plate front drops from 35 mm to 0 over about 110 mm.
    assert!(pitch < -15.0, "pitch {pitch:.2}°");
}

fn radio_drive() -> RadioDrive {
    RadioDrive {
        pins: rover().drive_pins.unwrap(),
    }
}

#[test]
fn drives_forward_on_battery_power() {
    let (pose, soc, _, _) = run(radio_drive(), [1.0, 0.0], 1.0, 20.0, 2.0);
    assert!(
        pose.translation.z < -0.8,
        "should drive toward -Z, at {}",
        pose.translation
    );
    assert!(
        pose.translation.x.abs() < 0.15,
        "should go straight, at {}",
        pose.translation
    );
    assert!(pose.up().y > 0.95, "should stay upright");
    assert!(soc < 1.0, "battery should drain");
}

#[test]
fn idle_rover_stays_put() {
    let (pose, _, _, _) = run(radio_drive(), [0.0, 0.0], 1.0, 20.0, 2.0);
    assert!(
        pose.translation.xz().length() < 0.02,
        "drifted to {}",
        pose.translation
    );
}

#[test]
fn flat_battery_runs_nothing() {
    let (pose, _, _, _) = run(radio_drive(), [1.0, 0.0], 0.0, 20.0, 2.0);
    assert!(
        pose.translation.xz().length() < 0.02,
        "moved to {}",
        pose.translation
    );
}

#[test]
fn avoider_does_not_hit_walls() {
    let pins = rover().drive_pins.unwrap();
    let controller = AvoidObstacles::new(pins, &["front_tof", "sonar"], 0.3);
    let (pose, _, min_wall_gap, travelled) = run(controller, [0.0, 0.0], 1.0, 3.0, 20.0);
    assert!(travelled > 5.0, "only travelled {travelled:.2} m");
    // The chassis center keeps clear of the walls (half the chassis length is 0.075 m).
    assert!(
        min_wall_gap > 0.1,
        "came within {min_wall_gap:.3} m of a wall"
    );
    assert!(pose.up().y > 0.9, "should stay upright");
}

#[test]
fn policy_drive_stops_when_commands_stop() {
    let with_computer = ROVER
        .replace("lm2596-buck-5v", "pololu-d24v50f5")
        .replace(
            r#"(name: "buck","#,
            r#"(name: "pi", part: "raspberry-pi-5"), (name: "buck","#,
        )
        .replace(
            r#"("buck.OUT", "mcu.5V"),"#,
            r#"("buck.OUT", "mcu.5V"), ("buck.OUT", "pi.5V"), ("pi.TX", "mcu.GPIO23"), ("mcu.GPIO5", "pi.RX"),"#,
        )
        .replace(
            "mounts: [",
            r#"mounts: [ Chassis(part: "pi", position_m: (0.0, 0.03, 0.0)),"#,
        );
    let build = build_robot(
        &RobotDesign::from_ron(&with_computer).unwrap(),
        &parts::catalog(),
    )
    .unwrap_or_else(|r| panic!("{r}"));
    let firmware = PolicyDrive {
        pins: rover().drive_pins.unwrap(),
        computer: "pi".into(),
        timeout_s: 0.3,
        max_steer: 0.3,
        headlight: None,
    };

    let mut app = headless_app(0);
    app.add_plugins(ArenaPlugin {
        config: ArenaConfig {
            size: 20.0,
            obstacle_count: 0,
            ..default()
        },
    });
    let robot = spawn_robot(
        &mut app.world_mut().commands(),
        &build,
        Transform::IDENTITY,
        firmware,
    );
    app.world_mut().flush();
    app.finish();
    app.cleanup();

    let mut command = PolicyCommand::default();
    command[THROTTLE] = 0.6;
    let mut positions = Vec::new();
    for update in 0..180 {
        if update < 60 {
            app.world_mut()
                .get_mut::<Circuit>(robot)
                .unwrap()
                .send_command(command);
        }
        app.update();
        positions.push(app.world().get::<Transform>(robot).unwrap().translation);
    }
    assert!(positions[59].z < -0.2, "should drive, at {}", positions[59]);
    let rolled = positions[179].distance(positions[120]);
    assert!(rolled < 0.02, "still moving {rolled} m after the timeout");
}
