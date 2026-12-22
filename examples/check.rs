//! Checks a robot as a whole: errors and warnings, mass and power budgets, overlapping parts, what holds each
//! joint and its roles. Exits with 1 if it fails.
//!
//! `cargo run --example check -- ROBOT.ron [--parts DIR]... [--body DIR] [--carry DIR@X,Y,Z]... [--json]`
//!
//! `--parts` adds a folder of your own parts to the catalog. A robot with joints finds its body in `--body`, by
//! default the folder beside its file with its name. `--carry` puts another body on its first link, such as an arm
//! on a base.

use std::path::PathBuf;

use bevy::prelude::Vec3;
use framework::check::{Carried, RobotFile, check};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (mut file, mut parts, mut body, mut carried, mut json) =
        (None, Vec::new(), None, Vec::new(), false);
    let mut words = args.iter();
    while let Some(word) = words.next() {
        let mut value = || {
            words
                .next()
                .cloned()
                .unwrap_or_else(|| fail(&format!("{word} needs a value")))
        };
        match word.as_str() {
            "--parts" => parts.push(PathBuf::from(value())),
            "--body" => body = Some(PathBuf::from(value())),
            "--carry" => carried.push(carry(&value())),
            "--json" => json = true,
            _ if file.is_none() && !word.starts_with('-') => file = Some(PathBuf::from(word)),
            _ => fail(&format!("unknown argument `{word}`")),
        }
    }
    let file = file.unwrap_or_else(|| fail("which robot file?"));
    let mut catalog = parts::catalog();
    for dir in &parts {
        if let Err(e) = catalog.load_dir(dir) {
            fail(&format!("{}: {e}", dir.display()));
        }
    }
    let robot = RobotFile::read(&file, body.as_deref(), &carried).unwrap_or_else(|e| fail(&e));
    let report = check(&robot, &catalog);
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).expect("serializable")
        );
    } else {
        print!("{report}");
    }
    if !report.passed() {
        std::process::exit(1);
    }
}

fn carry(text: &str) -> Carried {
    let parsed = text.split_once('@').and_then(|(folder, at)| {
        let numbers: Vec<f32> = at
            .split(',')
            .map(|n| n.trim().parse().ok())
            .collect::<Option<_>>()?;
        let [x, y, z] = numbers[..] else { return None };
        Some(Carried {
            folder: folder.into(),
            at_m: Vec3::new(x, y, z),
        })
    });
    parsed.unwrap_or_else(|| fail(&format!("--carry {text}: write it as FOLDER@X,Y,Z")))
}

fn fail(message: &str) -> ! {
    eprintln!("{message}");
    std::process::exit(2);
}
