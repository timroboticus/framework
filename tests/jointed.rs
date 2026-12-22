//! A lamp: a foot with one driven arm, in place of a body that others designed.

use bevy::prelude::*;
use engine::prelude::*;
use framework::prelude::*;

const BODY: &str = r#"(
    name: "foot", position_m: (0, 0, 0), rotation: (0, 0, 0, 1),
    inertial: (mass_kg: 3.0, center_m: (0, 0, 0), inertia_kg_m2: (0.02, 0.02, 0.02, 0, 0, 0)),
    shapes: [(position_m: (0, 0, 0), rotation: (0, 0, 0, 1), shape: Box((0.3, 0.1, 0.3))),
        (position_m: (0, 0.075, 0), shape: Box((0.04, 0.05, 0.04)))],
    children: [(
        name: "arm", position_m: (0, 0.1, 0), rotation: (0, 0, 0, 1),
        joint: (name: "elbow", axis: (1, 0, 0), limits_rad: (-1.5, 1.5), frictionloss_nm: 0.1),
        inertial: (mass_kg: 0.3, center_m: (0, 0.1, 0), inertia_kg_m2: (1e-3, 1e-3, 1e-3, 0, 0, 0)),
        shapes: [(position_m: (0, 0.1, 0), rotation: (0, 0, 0, 1),
            shape: Cylinder(radius_m: 0.02, length_m: 0.2))],
    )],
)"#;

const DESIGN: &str = r#"(
    name: "lamp", body: "lamp", material: "pla",
    electronics: (
        parts: [
            (name: "battery", part: "spektrum-6s-4000mah-30c"),
            (name: "supply", part: "dfrobot-fit0170-12v"),
            (name: "pc", part: "beelink-mini-s12-n95"),
            (name: "can", part: "waveshare-usb-can-a"),
            (name: "eye", part: "realsense-d435i"),
        ],
        wires: [("battery.+", "supply.VIN"), ("supply.OUT", "pc.12V"), ("pc.USB1", "can.USB"),
            ("pc.USB2", "eye.USB")],
    ),
    actuators: { "geared": (
        motor: "mad-m6c12-150kv", drive: "b-g431b-esc1", encoder: "as5600-breakout",
        gear_ratio: 15.0, gear_efficiency: 0.9,
        wires: [("battery.+", "drive.VIN"), ("drive.OUT", "motor.M"),
            ("drive.3V3", "encoder.VCC"), ("drive.I2C", "encoder.I2C")],
    ) },
    joints: [(name: "elbow", actuator: "geared", bus: "can.CAN", can_id: 1,
        stiffness_nm_per_rad: 20.0, damping_nm_s_per_rad: 2.0, torque_limit_nm: 6.0, start_rad: 0.5)],
    mounts: [(part: "eye", link: "arm", outside: (position_m: (0, 0.2125, 0), pitch_deg: -30))],
)"#;

struct Straighten;

impl Program for Straighten {
    fn rate_hz(&self) -> f32 {
        50.0
    }

    fn tick(&mut self, _: &ProgramIo) -> PolicyCommand {
        PolicyCommand::default()
    }
}

fn build(design: &str) -> Result<JointedBuild, Report> {
    let design = JointedDesign::from_ron(design).unwrap();
    let body = Link::from_ron(BODY).unwrap();
    build_jointed(&design, &body, &Meshes::new(), &parts::catalog())
}

#[test]
fn a_program_moves_a_joint() {
    let build = build(DESIGN).unwrap_or_else(|r| panic!("{r}"));
    let drive = build.netlist.part(&JointedBuild::drive("elbow")).unwrap().0;
    let mut app = headless_app(0);
    app.add_plugins(ArenaPlugin::default());
    let robot = spawn_jointed(
        &mut app.world_mut().commands(),
        &build,
        default(),
        Straighten,
    );
    app.finish();
    app.cleanup();
    let angle = |app: &App| {
        let circuit = app.world().get::<Circuit>(robot).unwrap();
        circuit.state.joints[&drive].angle_rad
    };
    app.update();
    assert!(angle(&app) > 0.4, "starts bent");
    for _ in 0..120 {
        app.update();
    }
    assert!(angle(&app).abs() < 0.05, "{}", angle(&app));
    // From 0.3625 m up, the middle of its depth picture meets the floor 30 degrees down.
    let eye = build.netlist.part("eye").unwrap().0;
    let circuit = app.world().get::<Circuit>(robot).unwrap();
    let depth = circuit.state.cameras[&eye].depth.clone().unwrap();
    let middle = depth.distances_m[depth.distances_m.len() / 2];
    assert!((middle - 0.725).abs() < 0.06, "{middle}");
    let height = app.world().get::<Transform>(robot).unwrap().translation.y;
    assert!(
        (height - 0.05).abs() < 0.003,
        "stands on its foot: {height}"
    );
}

#[test]
fn a_design_that_does_not_fit_the_body_is_an_error() {
    let report = build(&DESIGN.replace("\"elbow\"", "\"knee\""))
        .unwrap_err()
        .to_string();
    assert!(
        report.contains("no joint `knee`") && report.contains("`elbow` has no actuator"),
        "{report}"
    );
}

#[test]
fn a_joint_needs_something_that_holds_it() {
    let design = JointedDesign::from_ron(DESIGN).unwrap();
    let wrong = |from: &str, to: &str| {
        assert!(BODY.contains(from));
        let body = Link::from_ron(&BODY.replace(from, to)).unwrap();
        build_jointed(&design, &body, &Meshes::new(), &parts::catalog())
            .unwrap_err()
            .to_string()
    };
    let arm = r#"name: "arm", position_m: (0, 0.1, 0)"#;
    let far = wrong(arm, r#"name: "arm", position_m: (0, 10, 0)"#);
    assert!(
        far.contains("joint `elbow`: nothing holds it, `foot` doesn't have"),
        "{far}"
    );
    let above = wrong(arm, r#"name: "arm", position_m: (0, 0.12, 0)"#);
    assert!(above.contains("there is a gap of over 8 mm"), "{above}");
}

#[test]
fn an_addition_weighs_what_it_is_made_of() {
    const HEAD: &str = r#"additions: [(on: "arm", link: (
        name: "head", position_m: (0, 0.3, 0), rotation: (0, 0, 0, 1),
        shapes: [(position_m: (0, 0, 0), shape: Box((0.1, 0.1, 0.1)), made_of: "aluminium-6061", fill: 0.5)],
        parts: [(part: "nsk-6806zz", position_m: (0, 0.1, 0))],
    ))],
    joints:"#;
    let plain = build(DESIGN).unwrap_or_else(|r| panic!("{r}"));
    let more = build(&DESIGN.replace("joints:", HEAD)).unwrap_or_else(|r| panic!("{r}"));
    let catalog = parts::catalog();
    let bearing = catalog.parts["nsk-6806zz"].mass_kg;
    let block = 0.5 * 1e-3 * catalog.materials["aluminium-6061"].density_kg_m3;
    let added = more.total_mass() - plain.total_mass();
    assert!((added - block - bearing).abs() < 1e-3, "{added}");
}

#[test]
fn a_bolted_foot_stays_in_place() {
    // The foot alone would be too light to hold the arm.
    let bolted = DESIGN.replace("mounts:", "bolted: true, mounts:");
    let body = BODY.replace("mass_kg: 3.0", "mass_kg: 0.01");
    let design = JointedDesign::from_ron(&bolted).unwrap();
    let body = Link::from_ron(&body).unwrap();
    let build = build_jointed(&design, &body, &Meshes::new(), &parts::catalog());
    let build = build.unwrap_or_else(|r| panic!("{r}"));
    let drive = build.netlist.part(&JointedBuild::drive("elbow")).unwrap().0;
    let mut app = headless_app(0);
    let at = Transform::from_xyz(0.2, 0.7, 0.0);
    let robot = spawn_jointed(&mut app.world_mut().commands(), &build, at, Straighten);
    app.finish();
    app.cleanup();
    for _ in 0..60 {
        app.update();
    }
    let foot = app.world().get::<Transform>(robot).unwrap().translation;
    assert!(foot.abs_diff_eq(Vec3::new(0.2, 0.75, 0.0), 1e-5), "{foot}");
    let circuit = app.world().get::<Circuit>(robot).unwrap();
    assert!(circuit.state.joints[&drive].angle_rad.abs() < 0.05);
}

const GRIPPER: &str = r#"(
    name: "palm", position_m: (0, 0, 0), rotation: (0, 0, 0, 1),
    inertial: (mass_kg: 0.3, center_m: (0, 0, 0), inertia_kg_m2: (1e-3, 1e-3, 1e-3, 0, 0, 0)),
    shapes: [(position_m: (0, 0, 0), shape: Box((0.06, 0.02, 0.04))),
        (position_m: (0, 0.05, 0), shape: Box((0.004, 0.04, 0.02)), pad_m: 0.004)],
    children: [(
        name: "jaw", position_m: (0, 0, 0), rotation: (0, 0, 0, 1),
        joint: (name: "grip", axis: (0, 0, -1), limits_rad: (-0.4, 0.5), frictionloss_nm: 0.01),
        inertial: (mass_kg: 0.02, center_m: (0.03, 0.05, 0), inertia_kg_m2: (1e-5, 1e-5, 1e-5, 0, 0, 0)),
        shapes: [(position_m: (0, 0, 0.03), shape: Box((0.02, 0.02, 0.02))),
            (position_m: (0.03, 0.05, 0), shape: Box((0.004, 0.04, 0.02)), pad_m: 0.004)],
    )],
)"#;

fn gripper(roles: &str) -> Result<JointedBuild, Report> {
    let design = DESIGN
        .replace(r#"name: "elbow""#, r#"name: "grip""#)
        .replace("mounts: [", &format!("roles: {roles}, mounts: ["))
        .replace(r#"link: "arm""#, r#"link: "palm""#);
    let design = JointedDesign::from_ron(&design).unwrap();
    let body = Link::from_ron(GRIPPER).unwrap();
    build_jointed(&design, &body, &Meshes::new(), &parts::catalog())
}

const HAND: &str = r#"(arms: [(joints: [], hand: (joint: "grip", link: "palm", at_m: (0, 0.05, 0),
    points: (0, 1, 0), across: (1, 0, 0), fingers: ("palm", "jaw"), width: WIDTH))])"#;

#[test]
fn a_hand_has_to_fit_the_body() {
    let report = build(&DESIGN.replace(
        "mounts: [",
        r#"roles: (arms: [(joints: ["wrist"], hand: (joint: "elbow", link: "palm", at_m: (0, 0, 0),
            points: (0, 1, 0), across: (1, 0, 0), fingers: ("arm", "arm")))]), mounts: ["#,
    ))
    .unwrap_err()
    .to_string();
    assert!(
        report.contains("no driven joint `wrist`") && report.contains("no link `palm`"),
        "{report}"
    );
}

#[test]
fn a_hand_closes_its_pads_and_is_as_wide_as_it_says() {
    let right = "Some((pad_m: (0.05, 0.03), face_m: -0.004))";
    gripper(&HAND.replace("WIDTH", right)).unwrap();
    let wrong = "Some((pad_m: (0.05, 0.03), face_m: 0.02))";
    let report = gripper(&HAND.replace("WIDTH", wrong))
        .unwrap_err()
        .to_string();
    assert!(report.contains("its width says"), "{report}");
    let report = gripper(
        &HAND
            .replace("WIDTH", "None")
            .replace(r#""jaw")"#, r#""palm")"#),
    )
    .unwrap_err()
    .to_string();
    assert!(report.contains("doesn't open"), "{report}");
}

#[test]
fn feet_have_to_be_what_it_stands_on() {
    let roles = r#"roles: (legs: [(joints: ["elbow"], foot: "arm")]), mounts: ["#;
    let report = build(&DESIGN.replace("mounts: [", roles))
        .unwrap_err()
        .to_string();
    assert!(report.contains("its feet are"), "{report}");
    let roles = r#"roles: (legs: [(joints: ["elbow"], foot: "foot")]), mounts: ["#;
    build(&DESIGN.replace("mounts: [", roles)).unwrap();
}

struct Turn;

impl Program for Turn {
    fn rate_hz(&self) -> f32 {
        50.0
    }

    fn tick(&mut self, _: &ProgramIo) -> PolicyCommand {
        let mut command = PolicyCommand::default();
        command[0] = 2.0;
        command
    }
}

#[test]
fn a_joint_turns_a_wheel_by_speed() {
    let design = DESIGN.replace("can_id: 1,", "can_id: 1, by_speed: true,");
    let wheel = r#"parts: [(part: "vex-omni-wheel-4in", position_m: (0, 0, 0))], shapes: [(position_m: (0, 0, 0)"#;
    let body = BODY
        .replace("limits_rad: (-1.5, 1.5), ", "")
        .replace(
            "position_m: (0, 0.1, 0), rotation: (0, 0, 0, 1),\n        joint",
            "position_m: (0, 0.2, 0), rotation: (0, 0, 0, 1),\n        joint",
        )
        .replace(
            "(0, 0.075, 0), shape: Box((0.04, 0.05, 0.04))",
            "(0, 0.125, 0), shape: Box((0.04, 0.15, 0.04)), collides: false",
        )
        .replace("shapes: [(position_m: (0, 0.1, 0)", wheel)
        .replace("length_m: 0.2", "length_m: 0.05");
    let design = JointedDesign::from_ron(&design).unwrap();
    let body = Link::from_ron(&body).unwrap();
    let build = build_jointed(&design, &body, &Meshes::new(), &parts::catalog());
    let build = build.unwrap_or_else(|r| panic!("{r}"));
    let drive = build.netlist.part(&JointedBuild::drive("elbow")).unwrap().0;
    let mut app = headless_app(0);
    app.add_plugins(ArenaPlugin::default());
    let robot = spawn_jointed(&mut app.world_mut().commands(), &build, default(), Turn);
    app.finish();
    app.cleanup();
    for _ in 0..180 {
        app.update();
    }
    let state = &app.world().get::<Circuit>(robot).unwrap().state;
    let angle = state.joints[&drive].angle_rad;
    assert!((5.8..7.0).contains(&angle), "{angle}");
    let bodies = &app.world().get::<TreeBodies>(robot).unwrap().0;
    assert!(bodies.contains_key("arm part 0 roller 11"));
}

#[test]
fn the_lowest_point_of_a_posture() {
    let build = build(DESIGN).unwrap_or_else(|r| panic!("{r}"));
    let lowest = |angle: f32| {
        let trunk = Transform::from_xyz(0.0, 1.0, 0.0);
        build.lowest(&Posture {
            trunk,
            angles_rad: vec![angle],
        })
    };
    assert!(
        (lowest(0.0) - 0.95).abs() < 1e-4,
        "its foot: {}",
        lowest(0.0)
    );
    // Turned down, the arm and its camera reach below the foot.
    assert!(
        lowest(std::f32::consts::PI) < 0.9,
        "{}",
        lowest(std::f32::consts::PI)
    );
}

#[test]
fn a_link_does_not_overlap_the_one_it_is_joined_to() {
    let build = build(DESIGN).unwrap_or_else(|r| panic!("{r}"));
    let posture = |angle: f32| Posture {
        trunk: Transform::from_xyz(0.0, 1.0, 0.0),
        angles_rad: vec![angle],
    };
    assert!(!build.overlaps(&posture(0.0), &["arm"]));
    // Turned through its foot.
    assert!(!build.overlaps(&posture(std::f32::consts::PI), &["arm"]));
}

#[test]
fn the_spread_of_a_build_comes_from_its_parts_and_materials() {
    let build = build(DESIGN).unwrap_or_else(|r| panic!("{r}"));
    let spread = build.spread();
    let catalog = parts::catalog();
    let pla = &catalog.materials["pla"];
    assert_eq!(
        spread.shapes["foot/foot shape 0"].friction,
        pla.friction_range()
    );
    let (low, high) = spread.bodies["foot"];
    let share = pla.density_tolerance();
    assert!((low - 3.0 * (1.0 - share)).abs() < 1e-5 && (high - 3.0 * (1.0 + share)).abs() < 1e-5);
    let motor = catalog.parts["mad-m6c12-150kv"].tolerance();
    let drive = catalog.parts["b-g431b-esc1"].tolerance();
    let elbow = spread.joints["arm"];
    assert_eq!(elbow.zero_offset_rad, drive.zero_offset_rad);
    let weakest = (1.0 - motor.torque_constant) * (1.0 - drive.gear_efficiency);
    assert!((elbow.strength.0 - weakest).abs() < 1e-6, "{elbow:?}");
    assert!(elbow.strength.1 >= 1.0 && elbow.friction.0 <= 1.0 && elbow.friction.1 >= 1.0);
}

#[test]
fn additions_hang_on_the_link_they_name() {
    let body = Link::from_ron(BODY).unwrap();
    let addition = |on: &str| Addition {
        on: on.into(),
        link: Link {
            name: "lamp".into(),
            ..body.find("arm").unwrap().clone()
        },
    };
    let mut errors = Vec::new();
    let whole = body.with_additions(&[addition("arm"), addition("leg")], &mut errors);
    assert_eq!(errors, ["the body has no link `leg`"]);
    let arm = whole.find("arm").unwrap();
    assert_eq!(arm.children[0].name, "lamp");
    assert!(whole.find("lamp").is_some() && body.find("lamp").is_none());
    assert!(whole.without_looks().find("lamp").unwrap().looks.is_empty());
}
