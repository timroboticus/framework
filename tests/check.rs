//! The report of `check` on robots of every kind, against snapshots in `tests/snapshots/`. With
//! `UPDATE_SNAPSHOTS=1` it writes them anew.

use std::path::{Path, PathBuf};

use bevy::prelude::Vec3;
use framework::check::{Carried, Check, RobotFile, check};

fn here(path: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join(path)
}

fn snapshot(name: &str, check: &Check) {
    let text = format!(
        "{check}\n{}\n",
        serde_json::to_string_pretty(check).unwrap()
    );
    let file = here(&format!("tests/snapshots/{name}.txt"));
    if std::env::var_os("UPDATE_SNAPSHOTS").is_some() || !file.exists() {
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(&file, &text).unwrap();
    }
    let expected = std::fs::read_to_string(&file).unwrap();
    assert!(
        expected == text,
        "{name} differs from its snapshot; UPDATE_SNAPSHOTS=1 writes it anew:\n{text}"
    );
}

fn read(file: &str, carried: &[Carried]) -> RobotFile {
    RobotFile::read(&here(file), None, carried).unwrap()
}

/// A robot of `framework::robots` with `old` replaced by `new` in its body.
fn broken(name: &str, old: &str, new: &str) -> Check {
    let folder = framework::robots::folder().join(name);
    let design = std::fs::read_to_string(folder.with_extension("ron")).unwrap();
    let body = std::fs::read_to_string(folder.join("body.ron")).unwrap();
    assert!(body.contains(old), "{name} has no `{old}`");
    let robot = RobotFile::jointed(&design, &body.replacen(old, new, 1), &folder, Vec::new());
    check(&robot.unwrap(), &parts::catalog())
}

#[test]
fn robots_that_work_pass() {
    let lekiwi = [Carried {
        folder: framework::robots::folder().join("so101"),
        at_m: Vec3::new(0.0, 0.057, -0.067),
    }];
    for (name, file, carried) in [
        ("rover", "examples/robots/rover.ron", &[][..]),
        ("open-duck-mini", "robots/open-duck-mini.ron", &[]),
        ("so101", "robots/so101.ron", &[]),
        ("lekiwi", "robots/lekiwi.ron", &lekiwi),
    ] {
        let report = check(&read(file, carried), &parts::catalog());
        assert!(report.passed(), "{report}");
        snapshot(name, &report);
    }
}

#[test]
fn a_floating_joint_fails() {
    let report = broken(
        "so101",
        "position_m: (0.0202, -0.0234, -0.0188)",
        "position_m: (0.2202, -0.0234, -0.0188)",
    );
    assert!(!report.passed());
    let held = report.joints.iter().find(|h| h.joint == "gripper").unwrap();
    assert!(held.problem.is_some());
    snapshot("so101-floating-jaw", &report);
}

#[test]
fn a_finger_without_a_pad_fails() {
    let report = broken(
        "so101",
        "shape: Box((0.0096, 0.016, 0.012)), grips: true",
        "shape: Box((0.0096, 0.016, 0.012))",
    );
    assert!(!report.passed());
    snapshot("so101-no-pad", &report);
}

#[test]
fn an_unmirrored_leg_fails() {
    let report = broken(
        "open-duck-mini",
        "joint: (name: \"right_knee\", axis: (0, 1, 0)",
        "joint: (name: \"right_knee\", axis: (1, 0, 0)",
    );
    assert!(!report.passed());
    snapshot("open-duck-mini-unmirrored", &report);
}

#[test]
fn every_robot_is_in_the_program() {
    use framework::robots::{NAMES, body, design, folder};
    let mut on_disk: Vec<String> = std::fs::read_dir(folder())
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|e| e == "ron"))
        .map(|p| p.file_stem().unwrap().to_str().unwrap().to_string())
        .collect();
    on_disk.sort();
    let mut named = NAMES.map(String::from).to_vec();
    named.sort();
    assert_eq!(on_disk, named);
    for name in NAMES {
        let read = |file: String| std::fs::read_to_string(folder().join(file)).unwrap();
        assert_eq!(design(name).unwrap(), read(format!("{name}.ron")));
        assert_eq!(body(name).unwrap(), read(format!("{name}/body.ron")));
    }
    assert!(design("no such robot").is_none());
}
