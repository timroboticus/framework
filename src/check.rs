//! A robot checked as a whole: what `build_robot` or `build_jointed` say about it, what it weighs, what its
//! supplies have to deliver, which of its parts are inside each other, what holds each joint and its roles.

use std::fmt;
use std::path::{Path, PathBuf};

use bevy::prelude::*;
use engine::catalog::PartCatalog;
use engine::prelude::*;
use serde::{Deserialize, Serialize};

use crate::jointed::{JointedDesign, Link, Meshes, build_jointed, build_plain, with_additions};
use crate::robot::{RobotDesign, build_robot, overlap_message, overlaps};
use crate::roles::Roles;
pub use crate::support::{Held, holds};

/// A robot as its file describes it, with its body if it has joints.
#[derive(Clone, Debug)]
pub enum RobotFile {
    Wheeled(RobotDesign),
    Jointed {
        design: Box<JointedDesign>,
        body: Link,
        meshes: Meshes,
    },
}

/// Another body that the robot carries, such as an arm on a base: its folder (with `body.ron`), and where its
/// first link is on the robot's first link. That link is named `"{folder name}_base"`.
#[derive(Clone, Debug)]
pub struct Carried {
    pub folder: PathBuf,
    pub at_m: Vec3,
}

/// Only a design with joints names a body.
#[derive(Deserialize)]
struct Kind {
    #[serde(default)]
    body: Option<String>,
}

impl RobotFile {
    /// Reads a robot file. A design with joints finds its body in `body/body.ron`, by default in the folder beside
    /// the file with its name, and the looks of the body in `body/meshes/`. Without all of them, it is checked
    /// without looks.
    pub fn read(file: &Path, body: Option<&Path>, carried: &[Carried]) -> Result<Self, String> {
        let wrong = |e: String| format!("{}: {e}", file.display());
        let text = std::fs::read_to_string(file).map_err(|e| wrong(e.to_string()))?;
        if !is_jointed(&text) {
            return RobotDesign::from_ron(&text)
                .map(Self::Wheeled)
                .map_err(wrong);
        }
        let folder = body.map_or_else(|| file.with_extension(""), Path::to_path_buf);
        let read = |folder: &Path| {
            let path = folder.join("body.ron");
            std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))
        };
        let mut extra = Vec::new();
        for carry in carried {
            let mut link = Link::from_ron(&read(&carry.folder)?)?;
            let name = carry
                .folder
                .file_name()
                .unwrap_or_default()
                .to_string_lossy();
            link.name = format!("{name}_base");
            link.position_m = carry.at_m;
            extra.push((link, carry.folder.clone()));
        }
        Self::jointed(&text, &read(&folder)?, &folder, extra).map_err(wrong)
    }

    /// A design with joints and the text of its body, whose looks are in `looks/meshes/`, with what it carries
    /// (each with the folder of its looks) on its first link.
    pub fn jointed(
        design: &str,
        body: &str,
        looks: &Path,
        carried: Vec<(Link, PathBuf)>,
    ) -> Result<Self, String> {
        let design = JointedDesign::from_ron(design)?;
        let mut body = Link::from_ron(body).map_err(|e| format!("body.ron: {e}"))?;
        let mut meshes = Meshes::new();
        let mut complete = read_meshes(&body, looks, &mut meshes).is_ok();
        for (link, folder) in carried {
            complete &= read_meshes(&link, &folder, &mut meshes).is_ok();
            body.children.push(link);
        }
        if !complete {
            body = without_looks(body);
            meshes.clear();
        }
        Ok(Self::Jointed {
            design: Box::new(design),
            body,
            meshes,
        })
    }

    pub fn name(&self) -> &str {
        match self {
            Self::Wheeled(design) => &design.name,
            Self::Jointed { design, .. } => &design.name,
        }
    }
}

/// Whether the text of a robot file is a design with joints, which names its body.
pub fn is_jointed(text: &str) -> bool {
    let options =
        ron::Options::default().with_default_extension(ron::extensions::Extensions::IMPLICIT_SOME);
    options
        .from_str::<Kind>(text)
        .is_ok_and(|kind| kind.body.is_some())
}

fn without_looks(mut link: Link) -> Link {
    link.looks.clear();
    link.children = link.children.into_iter().map(without_looks).collect();
    link
}

/// Looks of a link and of what hangs on it, from `folder/meshes/{name}.mesh`: the numbers of corners and
/// triangles, the corners (x, y, z) and the triangles (three corners), all as 4 bytes, little-endian.
pub fn read_meshes(link: &Link, folder: &Path, meshes: &mut Meshes) -> Result<(), String> {
    for look in &link.looks {
        if meshes.contains_key(&look.mesh) {
            continue;
        }
        let path = folder.join("meshes").join(format!("{}.mesh", look.mesh));
        let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut words = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|w| u32::from_le_bytes(*w));
        let mut next = || words.next().ok_or(format!("{}: cut off", path.display()));
        let (corners, triangles) = (next()?, next()?);
        let corners = (0..corners)
            .map(|_| {
                Ok(Vec3::new(
                    f32::from_bits(next()?),
                    f32::from_bits(next()?),
                    f32::from_bits(next()?),
                ))
            })
            .collect::<Result<_, String>>()?;
        let triangles = (0..triangles)
            .map(|_| Ok([next()?, next()?, next()?]))
            .collect::<Result<_, String>>()?;
        meshes.insert(look.mesh.clone(), (corners, triangles));
    }
    for child in &link.children {
        read_meshes(child, folder, meshes)?;
    }
    Ok(())
}

/// What a robot weighs, body by body.
#[derive(Clone, Debug, Serialize)]
pub struct Mass {
    pub body: String,
    pub kg: f32,
    /// Of a body whose mass is that of its shapes and parts, those that weigh something.
    pub parts: Vec<(String, f32)>,
}

/// A power output, and what may be drawn from it (engine's `Supply`).
#[derive(Clone, Debug, Serialize)]
pub struct Power {
    pub output: String,
    pub typical_a: f32,
    pub peak_a: f32,
    pub limit_a: f32,
}

/// Two shapes or parts inside each other.
#[derive(Clone, Debug, Serialize)]
pub struct Overlap {
    pub a: String,
    pub b: String,
    pub depth_mm: f32,
}

/// Everything that [`check`] finds.
#[derive(Clone, Debug, Serialize)]
pub struct Check {
    pub name: String,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    /// Empty if it can't be built.
    pub mass: Vec<Mass>,
    pub total_kg: f32,
    /// Empty if it can't be built.
    pub power: Vec<Power>,
    pub overlaps: Vec<Overlap>,
    /// Of a robot with joints.
    pub joints: Vec<Held>,
    /// Of a robot with joints.
    pub roles: Option<Roles>,
}

impl Check {
    /// Without errors, and nothing solid inside anything else.
    pub fn passed(&self) -> bool {
        self.errors.is_empty() && self.overlaps.is_empty()
    }

    /// The first reason why it didn't pass.
    pub fn reason(&self) -> Option<String> {
        let overlap = self.overlaps.first();
        let overlap = overlap.map(|o| overlap_message(&o.a, &o.b, o.depth_mm));
        self.errors.first().cloned().or(overlap)
    }
}

/// Builds the robot as `build_robot` or `build_jointed` would, and measures it.
pub fn check(robot: &RobotFile, catalog: &PartCatalog) -> Check {
    let mut check = Check {
        name: robot.name().to_string(),
        errors: Vec::new(),
        warnings: Vec::new(),
        mass: Vec::new(),
        total_kg: 0.0,
        power: Vec::new(),
        overlaps: Vec::new(),
        joints: Vec::new(),
        roles: None,
    };
    let (report, built) = match robot {
        RobotFile::Wheeled(design) => {
            let built = build_robot(design, catalog);
            let found = overlaps(design, catalog);
            check.overlaps = found
                .into_iter()
                .map(|(a, b, deep)| Overlap {
                    a,
                    b,
                    depth_mm: deep * 1000.0,
                })
                .collect();
            match built {
                Ok(build) => {
                    let body = build.body(Transform::IDENTITY);
                    let wheels = |name: &str| name == design.name || !name.contains(" ball");
                    check.mass = masses(&body, &wheels);
                    (build.report, Some(build.netlist))
                }
                Err(report) => (report, None),
            }
        }
        RobotFile::Jointed {
            design,
            body,
            meshes,
        } => {
            let whole = with_additions(design, body, &mut Vec::new());
            check.joints = holds(&whole, meshes, catalog);
            check.roles = Some(design.roles.clone());
            match build_jointed(design, body, meshes, catalog) {
                Ok(build) => {
                    let mut links = Vec::new();
                    collect_names(&whole, &mut links);
                    links.extend(
                        design
                            .mounts
                            .iter()
                            .filter(|m| m.outside.is_some())
                            .map(|m| m.part.clone()),
                    );
                    check.mass = masses(build.body(), &|name| links.iter().any(|l| l == name));
                    // Looks collide only as the shapes, which the plain robot has as they are.
                    let plain =
                        build_plain(design, body, catalog).unwrap_or_else(|_| build.clone());
                    check.overlaps = plain
                        .overlapping()
                        .into_iter()
                        .map(|(a, b, deep)| Overlap {
                            a,
                            b,
                            depth_mm: deep * 1000.0,
                        })
                        .collect();
                    (build.report, Some(build.netlist))
                }
                Err(report) => (report, None),
            }
        }
    };
    let said: Vec<String> = check
        .overlaps
        .iter()
        .map(|o| overlap_message(&o.a, &o.b, o.depth_mm))
        .collect();
    for issue in report.issues {
        match issue.severity {
            IssueSeverity::Error => check.errors.push(issue.message),
            IssueSeverity::Warning if said.contains(&issue.message) => {}
            IssueSeverity::Warning => check.warnings.push(issue.message),
        }
    }
    check.total_kg = check.mass.iter().map(|m| m.kg).sum();
    if let Some(netlist) = built {
        check.power = netlist
            .supplies()
            .into_iter()
            .map(|s| Power {
                output: s.output,
                typical_a: s.typical_a,
                peak_a: s.peak_a,
                limit_a: s.limit_a,
            })
            .collect();
    }
    check
}

fn collect_names(link: &Link, names: &mut Vec<String>) {
    names.push(link.name.clone());
    for child in &link.children {
        collect_names(child, names);
    }
}

/// A line for every body that `own` names; the mass of others counts for the nearest of those that they hang on.
fn masses(body: &BodyDef, own: &dyn Fn(&str) -> bool) -> Vec<Mass> {
    fn visit(body: &BodyDef, own: &dyn Fn(&str) -> bool, into: Option<usize>, out: &mut Vec<Mass>) {
        let geoms = body.geoms.iter().filter(|g| g.mass_kg > 0.0);
        let kg = body.inertial.map_or_else(
            || geoms.clone().map(|g| g.mass_kg).sum::<f32>() + 0.0,
            |i| i.mass_kg,
        );
        let at = match into {
            Some(at) if !own(&body.name) => {
                out[at].kg += kg;
                at
            }
            _ => {
                let parts = match body.inertial {
                    None => geoms.map(|g| (g.name.clone(), g.mass_kg)).collect(),
                    Some(_) => Vec::new(),
                };
                out.push(Mass {
                    body: body.name.clone(),
                    kg,
                    parts,
                });
                out.len() - 1
            }
        };
        for child in &body.children {
            visit(child, own, Some(at), out);
        }
    }
    let mut out = Vec::new();
    visit(body, own, None, &mut out);
    out
}

impl fmt::Display for Check {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let verdict = if self.passed() { "passes" } else { "fails" };
        writeln!(f, "{}: {verdict}", self.name)?;
        for error in &self.errors {
            writeln!(f, "error: {error}")?;
        }
        for warning in &self.warnings {
            writeln!(f, "warning: {warning}")?;
        }
        if !self.mass.is_empty() {
            writeln!(f, "\nmass: {:.3} kg", self.total_kg)?;
            for mass in &self.mass {
                writeln!(f, "  {:<28} {:>7.3} kg", mass.body, mass.kg)?;
                if mass.parts.len() > 1 {
                    for (part, kg) in &mass.parts {
                        writeln!(f, "    {part:<26} {kg:>7.3} kg")?;
                    }
                }
            }
        }
        if !self.power.is_empty() {
            writeln!(f, "\npower: typical, peak and limit")?;
            for p in &self.power {
                let over = if p.peak_a > p.limit_a { "  over" } else { "" };
                writeln!(
                    f,
                    "  {:<28} {:>6.2} A {:>6.2} A {:>6.2} A{over}",
                    p.output, p.typical_a, p.peak_a, p.limit_a
                )?;
            }
        }
        writeln!(f, "\noverlaps: {}", self.overlaps.len())?;
        for o in &self.overlaps {
            writeln!(f, "  {}", overlap_message(&o.a, &o.b, o.depth_mm))?;
        }
        if !self.joints.is_empty() {
            writeln!(f, "\njoints, and what holds them")?;
            for held in &self.joints {
                writeln!(f, "  {}", held.joint)?;
                for (link, by) in [&held.link, &held.holder] {
                    let by = if by.is_empty() {
                        "nothing".to_string()
                    } else {
                        by.join(", ")
                    };
                    writeln!(f, "    {link}: {by}")?;
                }
                if let Some(problem) = &held.problem {
                    writeln!(f, "    {problem}")?;
                }
            }
        }
        if let Some(roles) = &self.roles {
            writeln!(f, "\nroles")?;
            write_roles(f, roles)?;
        }
        Ok(())
    }
}

fn write_roles(f: &mut fmt::Formatter<'_>, roles: &Roles) -> fmt::Result {
    let side = |i: usize, n: usize| match (n, i) {
        (2, 0) => "left ",
        (2, 1) => "right ",
        _ => "",
    };
    for (i, leg) in roles.legs.iter().enumerate() {
        write!(
            f,
            "  {}leg: {}; foot {}",
            side(i, roles.legs.len()),
            leg.joints.join(", "),
            leg.foot
        )?;
        if let Some(knee) = &leg.knee {
            write!(f, "; knee {knee}")?;
        }
        if let Some(bends) = &leg.bends {
            write!(f, "; bends {}", bends.join(", "))?;
        }
        writeln!(f)?;
    }
    for (i, arm) in roles.arms.iter().enumerate() {
        write!(
            f,
            "  {}arm: {}",
            side(i, roles.arms.len()),
            arm.joints.join(", ")
        )?;
        if let Some(hand) = &arm.hand {
            write!(
                f,
                "; hand {} on {}, fingers {}",
                hand.joint,
                hand.link,
                hand.fingers.join(" and ")
            )?;
        }
        writeln!(f)?;
    }
    if let Some(head) = &roles.head {
        let name = |n: &Option<String>| n.clone().unwrap_or_else(|| "-".into());
        writeln!(
            f,
            "  head: pan {}, tilt {}, camera {}",
            name(&head.pan),
            name(&head.tilt),
            name(&head.camera)
        )?;
    }
    let mirrors = roles.mirrors();
    if !mirrors.is_empty() {
        let pairs: Vec<String> = mirrors.iter().map(|(l, r)| format!("{l}/{r}")).collect();
        writeln!(f, "  mirrors: {}", pairs.join(", "))?;
    }
    if roles.legs.is_empty() && roles.arms.is_empty() && roles.head.is_none() {
        writeln!(f, "  none")?;
    }
    Ok(())
}
