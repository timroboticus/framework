//! Robots with limbs: a body that others designed, and a drive for every joint.

use crate::roles::Roles;
use crate::support::floating_joints;
use std::collections::{BTreeMap, BTreeSet};

use bevy::prelude::*;
use engine::catalog::{MaterialSpec, Model, PartCatalog};
use engine::prelude::*;
use serde::Deserialize;

/// A program sets this number of its command above 0 to allow every joint its peak torque.
pub const PEAK_CHANNEL: usize = COMMAND_CHANNELS - 1;

/// What is in the robot and how it is wired. Its shape is a [`Link`].
#[derive(Clone, Debug, Deserialize)]
pub struct JointedDesign {
    pub name: String,
    /// Name of the body that it is made for.
    pub body: String,
    /// What the links are made of.
    pub material: String,
    /// Everything except the actuators and servos.
    pub electronics: Assembly,
    /// Kinds of actuators, by name.
    pub actuators: BTreeMap<String, Actuator>,
    /// Kinds of servos, by name, to use like an actuator.
    #[serde(default)]
    pub servos: BTreeMap<String, Servo>,
    /// What was built onto the body.
    #[serde(default)]
    pub additions: Vec<Addition>,
    /// The order in which a program on the computer commands them.
    pub joints: Vec<DrivenJoint>,
    /// Sensors. Without a place of its own, one is inside the body at the center of its link. The
    /// body's mass and shape include what is inside.
    pub mounts: Vec<SensorMount>,
    /// Its first link is bolted to what it stands on.
    #[serde(default)]
    pub bolted: bool,
    /// What its parts are for: see [`crate::roles`].
    #[serde(default)]
    pub roles: Roles,
}

/// A motor with gears, an encoder on its shaft and a drive.
#[derive(Clone, Debug, Deserialize)]
pub struct Actuator {
    pub motor: String,
    pub drive: String,
    pub encoder: String,
    pub gear_ratio: f32,
    pub gear_efficiency: f32,
    /// Between its own parts (`motor`, `drive`, `encoder`) and to those of the electronics.
    pub wires: Vec<(String, String)>,
}

/// Motor, gears, encoder and drive in one part.
#[derive(Clone, Debug, Deserialize)]
pub struct Servo {
    pub part: String,
    /// From the electronics to its pins.
    pub wires: Vec<(String, String)>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct Addition {
    /// Link that it hangs on.
    pub on: String,
    pub link: Link,
}

#[derive(Clone, Debug, Deserialize)]
pub struct DrivenJoint {
    /// Name of the joint in the body.
    pub name: String,
    /// Or servo.
    pub actuator: String,
    /// A wheel: the program commands its speed (rad/s) instead of its angle.
    #[serde(default)]
    pub by_speed: bool,
    /// Pin of the bus that its drive is wired to, as `part.pin`.
    pub bus: String,
    pub can_id: u8,
    pub stiffness_nm_per_rad: f32,
    pub damping_nm_s_per_rad: f32,
    pub torque_limit_nm: f32,
    /// The limit while the program sets [`PEAK_CHANNEL`]. The same as `torque_limit_nm` if `None`.
    #[serde(default)]
    pub peak_torque_nm: Option<f32>,
    #[serde(default)]
    pub start_rad: f32,
    /// The fastest that a program should turn it, like the speed setting of a servo.
    #[serde(default)]
    pub max_speed_rad_s: Option<f32>,
    /// A slip clutch between its actuator and the joint, such as a clutch horn on a servo.
    #[serde(default)]
    pub clutch: Option<Clutch>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct SensorMount {
    pub part: String,
    pub link: String,
    /// For a part that was added to the body: it has a shape and mass of its own.
    #[serde(default)]
    pub outside: Option<Place>,
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub struct Place {
    /// Center of the part in the link's frame.
    pub position_m: Vec3,
    /// Positive looks up.
    #[serde(default)]
    pub pitch_deg: f32,
    /// Positive looks left.
    #[serde(default)]
    pub yaw_deg: f32,
}

impl Place {
    fn pose(&self) -> Transform {
        let (yaw, pitch) = (self.yaw_deg.to_radians(), self.pitch_deg.to_radians());
        Transform::from_translation(self.position_m).with_rotation(Quat::from_euler(
            EulerRot::YXZ,
            yaw,
            pitch,
            0.0,
        ))
    }
}

/// One rigid piece of a body and everything that hangs on it. Forward is −Z.
#[derive(Clone, Debug, Deserialize)]
pub struct Link {
    pub name: String,
    /// In the frame of the link that it hangs on.
    pub position_m: Vec3,
    pub rotation: Quat,
    /// Turns around the link's origin. Welded on if `None`.
    #[serde(default)]
    pub joint: Option<LinkJoint>,
    #[serde(default)]
    pub inertial: Option<LinkInertial>,
    /// What it collides with.
    #[serde(default)]
    pub shapes: Vec<LinkShape>,
    /// What it looks like.
    #[serde(default)]
    pub looks: Vec<LinkMesh>,
    /// The looks are only looks: the shapes collide just as they do without them, unseen.
    #[serde(default)]
    pub skin: bool,
    /// Products from the catalog that it holds. With `made_of` in its shapes, they give a link without
    /// `inertial` its mass. An omni wheel turns about its local Y axis and brings its rollers.
    #[serde(default)]
    pub parts: Vec<LinkPart>,
    #[serde(default)]
    pub children: Vec<Link>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkPart {
    /// In the catalog.
    pub part: String,
    /// Of its center.
    pub position_m: Vec3,
    #[serde(default)]
    pub rotation: Quat,
    /// Carried by the link rather than holding it together, such as a bearing: damage judges the link by its
    /// shapes. A servo whose case the link is bolted to does hold it together.
    #[serde(default)]
    pub carried: bool,
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkJoint {
    pub name: String,
    pub axis: Vec3,
    /// Turns without end if `None`, as wheels do.
    #[serde(default)]
    pub limits_rad: Option<(f32, f32)>,
    pub frictionloss_nm: f32,
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub struct LinkInertial {
    pub mass_kg: f32,
    pub center_m: Vec3,
    /// xx, yy, zz, xy, xz, yz.
    pub inertia_kg_m2: [f32; 6],
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkShape {
    pub position_m: Vec3,
    #[serde(default)]
    pub rotation: Quat,
    pub shape: Solid,
    /// A material, for a shape that has a mass of its own.
    #[serde(default)]
    pub made_of: Option<String>,
    /// Share of its volume that is material, such as of a print.
    #[serde(default = "solid")]
    pub fill: f32,
    /// For fingers, see [`GeomDef::grips`].
    #[serde(default)]
    pub grips: bool,
    /// A finger pad that touches in a patch of this radius, see [`GeomDef::pad`]. Its material's friction counts
    /// alone.
    #[serde(default)]
    pub pad_m: Option<f32>,
    /// Also touches the shapes of the parent link that say so, see [`GeomDef::touches_parent`].
    #[serde(default)]
    pub touches_parent: bool,
    /// False for what is inside the cover of another link. It still holds joints.
    #[serde(default = "yes")]
    pub collides: bool,
}

fn yes() -> bool {
    true
}

fn solid() -> f32 {
    1.0
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub enum Solid {
    Box(Vec3),
    /// Along Y.
    Cylinder {
        radius_m: f32,
        length_m: f32,
    },
}

impl Solid {
    pub(crate) fn corners(self) -> Vec<Vec3> {
        match self {
            Solid::Box(size) => (0..8)
                .map(|i| {
                    let side = |axis: i32| if i >> axis & 1 == 0 { -0.5 } else { 0.5 };
                    size * Vec3::new(side(0), side(1), side(2))
                })
                .collect(),
            Solid::Cylinder { radius_m, length_m } => (0..48)
                .map(|i| {
                    let (sin, cos) = ((i / 2) as f32 / 24.0 * std::f32::consts::TAU).sin_cos();
                    let y = if i % 2 == 0 { -0.5 } else { 0.5 } * length_m;
                    Vec3::new(radius_m * cos, y, radius_m * sin)
                })
                .collect(),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct LinkMesh {
    pub position_m: Vec3,
    #[serde(default)]
    pub rotation: Quat,
    pub mesh: String,
    /// Red, green and blue, from 0 to 1.
    #[serde(default)]
    pub color: Option<(f32, f32, f32)>,
}

/// Corners and triangles of the meshes that a body mentions, by name.
pub type Meshes = BTreeMap<String, (Vec<Vec3>, Vec<[u32; 3]>)>;

fn from_ron<T: for<'a> Deserialize<'a>>(text: &str) -> Result<T, String> {
    ron::Options::default()
        .with_default_extension(ron::extensions::Extensions::IMPLICIT_SOME)
        .from_str(text)
        .map_err(|e| e.to_string())
}

impl JointedDesign {
    pub fn from_ron(text: &str) -> Result<Self, String> {
        from_ron(text)
    }
}

impl Link {
    pub fn from_ron(text: &str) -> Result<Self, String> {
        from_ron(text)
    }

    pub(crate) fn pose(&self) -> Transform {
        Transform::from_translation(self.position_m).with_rotation(self.rotation.normalize())
    }

    /// This link or one that hangs on it, the first called `name`, depth first.
    pub fn find(&self, name: &str) -> Option<&Link> {
        if self.name == name {
            return Some(self);
        }
        self.children.iter().find_map(|c| c.find(name))
    }

    fn find_mut(&mut self, name: &str) -> Option<&mut Link> {
        if self.name == name {
            return Some(self);
        }
        self.children.iter_mut().find_map(|c| c.find_mut(name))
    }

    /// A copy with each of `additions` hung on the link it names. One whose link isn't there is left out, and said in
    /// `errors`.
    pub fn with_additions(&self, additions: &[Addition], errors: &mut Vec<String>) -> Link {
        let mut body = self.clone();
        for addition in additions {
            match body.find_mut(&addition.on) {
                Some(link) => link.children.push(addition.link.clone()),
                None => errors.push(format!("the body has no link `{}`", addition.on)),
            }
        }
        body
    }

    /// The same link and everything on it without looks, so that it is only its shapes.
    pub fn without_looks(mut self) -> Link {
        self.looks.clear();
        self.children = self.children.into_iter().map(Link::without_looks).collect();
        self
    }

    fn visit<'a>(&'a self, seen: &mut impl FnMut(&'a Link)) {
        seen(self);
        for child in &self.children {
            child.visit(seen);
        }
    }
}

/// A design that passed validation, ready to spawn. Cheap to clone.
#[derive(Clone, Debug)]
pub struct JointedBuild {
    pub design: JointedDesign,
    pub netlist: Netlist,
    /// Warnings from validation.
    pub report: Report,
    pub(crate) body: BodyDef,
    /// As the design describes it, with its additions.
    links_body: Link,
    /// The link that each joint turns.
    links: BTreeMap<String, String>,
    /// Height of the body's origin above the ground when it stands with its joints at the start.
    stand_m: f32,
}

impl JointedBuild {
    pub fn total_mass(&self) -> f32 {
        self.body.total_mass()
    }

    /// The body with its additions, as the design describes it: for [`crate::roles`].
    pub fn links(&self) -> &Link {
        &self.links_body
    }

    /// The link that a joint of the design turns.
    pub fn link(&self, joint: &str) -> &str {
        &self.links[joint]
    }

    /// The motor or servo that turns a joint, and the share of its torque that gets through the gears.
    pub fn motor(&self, joint: &DrivenJoint) -> (&str, f32) {
        match self.design.actuators.get(&joint.actuator) {
            Some(actuator) => (&actuator.motor, actuator.gear_efficiency),
            None => (&self.design.servos[&joint.actuator].part, 1.0),
        }
    }

    /// Height of the lowest point of what collides, in a posture.
    pub fn lowest(&self, posture: &Posture) -> f32 {
        let (_, boxes) = self.boxes(posture);
        boxes
            .iter()
            .flat_map(|b| b.corners().map(|c| c.y))
            .fold(f32::INFINITY, f32::min)
    }

    /// Whether, in a posture, a shape of one of `links` reaches into a shape of the robot's other links, other than
    /// those that it is joined to. Shapes count as the boxes around them.
    pub fn overlaps(&self, posture: &Posture, links: &[&str]) -> bool {
        let (names, boxes) = self.boxes(posture);
        let joined = |a: usize, b: usize| a == b || names[a].1 == Some(b) || names[b].1 == Some(a);
        let ours = |b: &PosedBox| links.contains(&names[b.link].0.as_str());
        boxes.iter().filter(|a| ours(a)).any(|a| {
            boxes
                .iter()
                .any(|b| !joined(a.link, b.link) && !(ours(b) && b.link < a.link) && a.overlaps(b))
        })
    }

    fn boxes(&self, posture: &Posture) -> (Vec<(String, Option<usize>)>, Vec<PosedBox>) {
        let mut body = self.body.clone();
        body.pose = posture.trunk;
        let links = self
            .design
            .joints
            .iter()
            .map(|j| self.links[&j.name].as_str());
        bend(
            &mut body,
            &links.zip(posture.angles_rad.iter().copied()).collect(),
        );
        let (mut names, mut boxes) = (Vec::new(), Vec::new());
        posed_boxes(&body, (Transform::IDENTITY, None), &mut names, &mut boxes);
        (names, boxes)
    }

    /// Shapes that collide and are inside each other by over 1 mm as the robot starts, other than those of links
    /// that are welded together or hang on each other, and how deep (m). See [`PosedBox::depth`].
    pub(crate) fn overlapping(&self) -> Vec<(String, String, f32)> {
        let posture = Posture {
            trunk: Transform::IDENTITY,
            angles_rad: self.design.joints.iter().map(|j| j.start_rad).collect(),
        };
        let (names, boxes) = self.boxes(&posture);
        let mut welded = Vec::new();
        rigid_groups(&self.body, None, &mut welded);
        let joined = |a: usize, b: usize| {
            welded[a] == welded[b] || names[a].1 == Some(b) || names[b].1 == Some(a)
        };
        let mut found = Vec::new();
        for (i, a) in boxes.iter().enumerate() {
            for b in boxes[i + 1..].iter().filter(|b| !joined(a.link, b.link)) {
                let deep = a.depth(b);
                if deep > 0.001 {
                    found.push((a.geom.clone(), b.geom.clone(), deep));
                }
            }
        }
        found
    }

    /// The bodies that it spawns as.
    pub(crate) fn body(&self) -> &BodyDef {
        &self.body
    }

    /// Name of the drive of a joint, for [`ProgramIo::joint`](engine::prelude::ProgramIo::joint).
    pub fn drive(joint: &str) -> String {
        format!("{joint} drive")
    }
}

/// The electronics with the parts and wires of every joint's actuator.
fn with_actuators(
    design: &JointedDesign,
    catalog: &PartCatalog,
    errors: &mut Vec<String>,
) -> Assembly {
    let mut all = design.electronics.clone();
    for joint in &design.joints {
        if let Some(servo) = design.servos.get(&joint.actuator) {
            let drive = JointedBuild::drive(&joint.name);
            let Some(Model::Servo { bus, .. }) = catalog.parts.get(&servo.part).map(|s| &s.model)
            else {
                errors.push(format!("`{}` is not a servo in the catalog", servo.part));
                continue;
            };
            let wires = servo.wires.iter();
            all.wires
                .extend(wires.map(|(from, pin)| (from.clone(), format!("{drive}.{pin}"))));
            all.wires
                .push((joint.bus.clone(), format!("{drive}.{bus}")));
            let part = servo.part.clone();
            all.parts.push(PartInstance {
                name: drive.clone(),
                part,
            });
            all.can_ids.insert(drive, joint.can_id);
            continue;
        }
        let Some(actuator) = design.actuators.get(&joint.actuator) else {
            errors.push(format!(
                "{}: unknown actuator `{}`",
                joint.name, joint.actuator
            ));
            continue;
        };
        let parts = [
            ("motor", &actuator.motor),
            ("drive", &actuator.drive),
            ("encoder", &actuator.encoder),
        ];
        for (role, part) in parts {
            let (name, part) = (format!("{} {role}", joint.name), part.clone());
            all.parts.push(PartInstance { name, part });
        }
        let endpoint = |end: &String| {
            let own = parts
                .iter()
                .any(|(role, _)| end.split('.').next() == Some(role));
            if own {
                format!("{} {end}", joint.name)
            } else {
                end.clone()
            }
        };
        let wires = actuator
            .wires
            .iter()
            .map(|(a, b)| (endpoint(a), endpoint(b)));
        all.wires.extend(wires);
        let drive = JointedBuild::drive(&joint.name);
        match catalog.parts.get(&actuator.drive).map(|s| &s.model) {
            Some(Model::JointDrive { bus, .. }) => {
                all.wires
                    .push((joint.bus.clone(), format!("{drive}.{bus}")));
            }
            _ => errors.push(format!(
                "`{}` is not a joint drive in the catalog",
                actuator.drive
            )),
        }
        all.can_ids.insert(drive, joint.can_id);
    }
    all
}

/// Validates the wiring, and that the design fits the body. On failure, the report lists every
/// problem.
pub fn build_jointed(
    design: &JointedDesign,
    body: &Link,
    meshes: &Meshes,
    catalog: &PartCatalog,
) -> Result<JointedBuild, Report> {
    assemble(design, body, meshes, catalog, true)
}

/// The same robot as [`build_jointed`] without its looks. Whether something holds its joints is only
/// visible with them, so build the whole robot as well.
pub fn build_plain(
    design: &JointedDesign,
    body: &Link,
    catalog: &PartCatalog,
) -> Result<JointedBuild, Report> {
    assemble(
        design,
        &body.clone().without_looks(),
        &Meshes::new(),
        catalog,
        false,
    )
}

fn assemble(
    design: &JointedDesign,
    body: &Link,
    meshes: &Meshes,
    catalog: &PartCatalog,
    check_joints: bool,
) -> Result<JointedBuild, Report> {
    let mut errors = Vec::new();
    let electronics = with_actuators(design, catalog, &mut errors);
    let body = &body.with_additions(&design.additions, &mut errors);
    let (netlist, mut report) = Netlist::build(&electronics, catalog);

    if check_joints {
        errors.extend(floating_joints(body, meshes, catalog));
    }

    let (mut links, mut joints, mut turns) = (BTreeSet::new(), BTreeSet::new(), BTreeMap::new());
    body.visit(&mut |link| {
        if !links.insert(&link.name) {
            errors.push(format!("the body has two links `{}`", link.name));
        }
        if let Some(joint) = &link.joint {
            joints.insert(&joint.name);
            turns.insert(joint.name.clone(), link.name.clone());
        }
    });
    let mut driven = BTreeSet::new();
    for joint in &design.joints {
        if !joints.contains(&joint.name) {
            errors.push(format!("the body has no joint `{}`", joint.name));
        }
        if !driven.insert(&joint.name) {
            errors.push(format!("joint `{}` is listed twice", joint.name));
        }
    }
    for joint in joints.difference(&driven) {
        errors.push(format!("joint `{joint}` has no actuator"));
    }
    if design.joints.len() > PEAK_CHANNEL {
        errors.push(format!(
            "a computer can command at most {PEAK_CHANNEL} joints"
        ));
    }
    for mount in &design.mounts {
        if !electronics.parts.iter().any(|p| p.name == mount.part) {
            errors.push(format!("no part named `{}` to mount", mount.part));
        }
        if !links.contains(&mount.link) {
            errors.push(format!("the body has no link `{}`", mount.link));
        }
    }
    errors.extend(crate::roles::check(design, body));
    let material = catalog.materials.get(&design.material);
    if material.is_none() {
        errors.push(format!("unknown material `{}`", design.material));
    }
    let root = material.and_then(|material| {
        let root = body_def(body, design, meshes, material, catalog);
        let mut root = root.map_err(|e| errors.push(e)).ok()?;
        for mount in &design.mounts {
            let part = electronics.parts.iter().find(|p| p.name == mount.part)?;
            if let (Some(place), Some(spec)) = (mount.outside, catalog.parts.get(&part.part)) {
                let material = catalog.materials.get(&spec.material)?.clone();
                let shape = Shape::Box(Vec3::from(spec.size_m));
                let mut added = BodyDef::new(&mount.part, JointDef::Fixed).at(place.pose());
                let solid = GeomDef::new(&mount.part, shape, spec.mass_kg, material);
                added.geoms.push(solid.colored(Color::srgb(0.6, 0.6, 0.65)));
                find_link(&mut root, &mount.link)?.children.push(added);
            }
        }
        Some(root)
    });
    for message in errors {
        let severity = IssueSeverity::Error;
        report.issues.push(Issue { severity, message });
    }
    match (netlist, root) {
        (Some(netlist), Some(mut root)) if !report.has_errors() => {
            // A hanging hand doesn't lift a bolted base.
            let mut standing = body.clone();
            if design.bolted {
                root.joint = JointDef::Fixed;
                standing.children.clear();
            } else {
                root.joint = JointDef::Free;
            }
            Ok(JointedBuild {
                design: design.clone(),
                netlist,
                report,
                stand_m: -lowest(&standing, design, catalog, Transform::IDENTITY),
                body: root,
                links_body: body.clone(),
                links: turns,
            })
        }
        _ => Err(report),
    }
}

fn find_link<'a>(body: &'a mut BodyDef, name: &str) -> Option<&'a mut BodyDef> {
    if body.name == name {
        return Some(body);
    }
    body.children.iter_mut().find_map(|c| find_link(c, name))
}

fn start_rad(design: &JointedDesign, joint: &LinkJoint) -> f32 {
    let driven = design.joints.iter().find(|j| j.name == joint.name);
    driven.map_or(0.0, |j| j.start_rad)
}

/// Lowest point of `link`, which is at `pose`, and everything on it, with bent joints.
fn lowest(link: &Link, design: &JointedDesign, catalog: &PartCatalog, pose: Transform) -> f32 {
    let wheels = link.parts.iter().filter_map(|held| {
        let Model::OmniWheel { diameter_m, .. } = catalog.parts.get(&held.part)?.model else {
            return None;
        };
        let at = pose
            * Transform::from_translation(held.position_m).with_rotation(held.rotation.normalize());
        // Of a disc, whose middle is here.
        let upright = (1.0 - at.up().y * at.up().y).max(0.0).sqrt();
        Some(at.translation.y - diameter_m / 2.0 * upright)
    });
    let corners = link.shapes.iter().flat_map(|s| {
        let at =
            pose * Transform::from_translation(s.position_m).with_rotation(s.rotation.normalize());
        s.shape
            .corners()
            .into_iter()
            .map(move |c| at.transform_point(c).y)
    });
    let children = link.children.iter().map(|child| {
        let bend = child.joint.as_ref().map_or(Quat::IDENTITY, |j| {
            Quat::from_axis_angle(j.axis.normalize(), start_rad(design, j))
        });
        lowest(
            child,
            design,
            catalog,
            pose * child.pose() * Transform::from_rotation(bend),
        )
    });
    corners
        .chain(wheels)
        .chain(children)
        .fold(f32::INFINITY, f32::min)
}

fn body_def(
    link: &Link,
    design: &JointedDesign,
    meshes: &Meshes,
    material: &MaterialSpec,
    catalog: &PartCatalog,
) -> Result<BodyDef, String> {
    let joint = link
        .joint
        .as_ref()
        .map_or(JointDef::Fixed, |j| JointDef::Hinge {
            axis: j.axis,
            armature: 0.0,
            damping: 0.0,
            frictionloss: j.frictionloss_nm,
            limits_rad: j.limits_rad,
            start_rad: start_rad(design, j),
        });
    let mut body = BodyDef::new(link.name.clone(), joint).at(link.pose());
    body.inertial = link.inertial.map(|i| {
        let [xx, yy, zz, xy, xz, yz] = i.inertia_kg_m2;
        Inertial {
            mass_kg: i.mass_kg,
            center: i.center_m,
            inertia_kg_m2: Mat3::from_cols_array(&[xx, xy, xz, xy, yy, yz, xz, yz, zz]),
        }
    });
    // The first mesh also collides, for all of the link, unless it is only a skin.
    let hidden = link.skin && !link.looks.is_empty();
    let mut shapes = &link.shapes[..];
    for look in &link.looks {
        let (corners, triangles) = meshes
            .get(&look.mesh)
            .ok_or_else(|| format!("{}: no mesh `{}`", link.name, look.mesh))?;
        let pose =
            Transform::from_translation(look.position_m).with_rotation(look.rotation.normalize());
        let into_mesh = pose.compute_affine().inverse();
        let colliding = if hidden {
            &[]
        } else {
            std::mem::take(&mut shapes)
        };
        let hulls = colliding.iter().map(|s| {
            let at =
                Transform::from_translation(s.position_m).with_rotation(s.rotation.normalize());
            let corners = s.shape.corners().into_iter();
            corners
                .map(|c| into_mesh.transform_point3(at.transform_point(c)))
                .collect()
        });
        let color = look.color.unwrap_or((0.72, 0.74, 0.78));
        let mesh = flat_mesh(corners, triangles, hulls.collect(), color)
            .map_err(|e| format!("{}: {e}", look.mesh))?;
        let shape = Shape::Mesh(std::sync::Arc::new(mesh));
        let mut geom = GeomDef::new(look.mesh.clone(), shape, 0.0, material.clone()).at(pose);
        geom.color = Color::WHITE;
        body.geoms.push(geom);
    }
    for (i, s) in shapes.iter().enumerate() {
        let shape = match s.shape {
            Solid::Box(size) => Shape::Box(size),
            Solid::Cylinder { radius_m, length_m } => Shape::Cylinder {
                radius: radius_m,
                length: length_m,
            },
        };
        let pose = Transform::from_translation(s.position_m).with_rotation(s.rotation.normalize());
        let name = format!("{} shape {i}", link.name);
        let geom = match &s.made_of {
            None => GeomDef::new(name, shape, 0.0, material.clone()),
            Some(id) => {
                let found = catalog.materials.get(id);
                let own = found.ok_or_else(|| format!("{name}: unknown material `{id}`"))?;
                let mut geom = GeomDef::solid(name, shape, own.clone());
                geom.mass_kg *= s.fill;
                geom
            }
        };
        let mut geom = geom.at(pose);
        geom.grips = s.grips;
        geom.pad = s.pad_m.map(|patch_radius_m| Pad { patch_radius_m });
        geom.touches_parent = s.touches_parent;
        geom.collides = s.collides;
        geom.hidden = hidden;
        body.geoms.push(geom);
    }
    for (i, held) in link.parts.iter().enumerate() {
        let name = format!("{} part {i}", link.name);
        let spec = catalog.parts.get(&held.part);
        let spec = spec.ok_or_else(|| format!("{name}: unknown part `{}`", held.part))?;
        let own = catalog.materials.get(&spec.material);
        let own = own.ok_or_else(|| format!("{}: unknown material", held.part))?;
        let pose =
            Transform::from_translation(held.position_m).with_rotation(held.rotation.normalize());
        if let Some((geoms, rollers)) = omni_wheel(&name, spec, &catalog.materials) {
            let placed = geoms.into_iter().map(|g| GeomDef {
                pose: pose * g.pose,
                ..g
            });
            body.geoms.extend(placed);
            let placed = rollers.into_iter().map(|r| BodyDef {
                pose: pose * r.pose,
                ..r
            });
            body.children.extend(placed);
            continue;
        }
        let shape = Shape::Box(Vec3::from(spec.size_m));
        let mut geom = GeomDef::new(name, shape, spec.mass_kg, own.clone()).at(pose);
        geom.carried = held.carried;
        body.geoms.push(geom.colored(Color::srgb(0.2, 0.2, 0.22)));
    }
    for child in &link.children {
        body.children
            .push(body_def(child, design, meshes, material, catalog)?);
    }
    Ok(body)
}

fn flat_mesh(
    corners: &[Vec3],
    triangles: &[[u32; 3]],
    hulls: Vec<Vec<Vec3>>,
    (red, green, blue): (f32, f32, f32),
) -> Result<MeshAsset, String> {
    let mut vertices = Vec::with_capacity(triangles.len() * 3);
    let mut flat = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        let [a, b, c] = triangle.map(|i| corners.get(i as usize).copied());
        let (Some(a), Some(b), Some(c)) = (a, b, c) else {
            return Err("a triangle refers to a corner that doesn't exist".into());
        };
        let normal = (b - a).cross(c - a).normalize_or_zero();
        let first = vertices.len() as u32;
        vertices.extend([a, b, c].map(|position| Vertex {
            position,
            normal,
            uv: Vec2::ZERO,
        }));
        flat.push(Triangle {
            vertices: [first, first + 1, first + 2],
            surface: 0,
        });
    }
    let surface = Surface {
        color: Color::srgb(red, green, blue),
        texture: None,
        roughness: None,
    };
    MeshAsset::new(vertices, flat, vec![surface], hulls)
}

/// Spawns the robot standing on flat ground at `at`, or bolted to it, with its joints at the start, and
/// returns the entity of its trunk, which carries the [`Circuit`]. Every joint's angle is the command channel
/// with the joint's place in [`JointedDesign::joints`].
pub fn spawn_jointed(
    commands: &mut Commands,
    build: &JointedBuild,
    at: Transform,
    program: impl Program,
) -> Entity {
    let gap_m = if build.design.bolted { 0.0 } else { 0.002 };
    let standing = Posture {
        trunk: at * Transform::from_xyz(0.0, build.stand_m + gap_m, 0.0),
        angles_rad: build.design.joints.iter().map(|j| j.start_rad).collect(),
    };
    spawn_posed(commands, build, &standing, program)
}

/// Where the trunk of a robot is, and how its joints are bent, in the order of
/// [`JointedDesign::joints`].
#[derive(Clone, Debug, PartialEq)]
pub struct Posture {
    pub trunk: Transform,
    pub angles_rad: Vec<f32>,
}

/// A box around a shape that collides, in the world: its pose (with the middle of the box) and half its size.
struct PosedBox {
    link: usize,
    geom: String,
    /// A sphere (radius) or a cylinder along Y (radius, half its length) that the box is around.
    round: Option<(f32, f32)>,
    pose: Transform,
    half: Vec3,
}

impl PosedBox {
    fn corners(&self) -> impl Iterator<Item = Vec3> + '_ {
        (0..8).map(|i: u32| {
            let sign = |bit: u32| if i & bit == 0 { -1.0 } else { 1.0 };
            self.pose
                .transform_point(Vec3::new(sign(1), sign(2), sign(4)) * self.half)
        })
    }

    fn axes(&self) -> [Vec3; 3] {
        let r = self.pose.rotation;
        [r * Vec3::X, r * Vec3::Y, r * Vec3::Z]
    }

    /// How far it is inside another: exactly for a sphere against anything but a box around a shape, otherwise
    /// as the boxes around them.
    fn depth(&self, other: &PosedBox) -> f32 {
        let sphere = |b: &PosedBox| match b.round {
            Some((r, 0.0)) => Some(r),
            _ => None,
        };
        let (ball, r, of) = match (sphere(self), sphere(other)) {
            (Some(r), _) => (self, r, other),
            (None, Some(r)) => (other, r, self),
            (None, None) => {
                return crate::robot::box_overlap((self.pose, self.half), (other.pose, other.half));
            }
        };
        let local = of.pose.rotation.inverse() * (ball.pose.translation - of.pose.translation);
        // Signed distance from the middle of the ball to the other shape.
        let distance = match of.round {
            Some((radius, 0.0)) => local.length() - radius,
            Some((radius, half)) => {
                let out = Vec2::new(local.xz().length() - radius, local.y.abs() - half);
                out.max(Vec2::ZERO).length() + out.max_element().min(0.0)
            }
            None => {
                let out = local.abs() - of.half;
                out.max(Vec3::ZERO).length() + out.max_element().min(0.0)
            }
        };
        r - distance
    }

    /// Separating axis test of two boxes.
    fn overlaps(&self, other: &PosedBox) -> bool {
        let (a, b) = (self.axes(), other.axes());
        let mut axes = a.to_vec();
        axes.extend(b);
        for u in a {
            for v in b {
                let cross = u.cross(v);
                if cross.length_squared() > 1e-8 {
                    axes.push(cross.normalize());
                }
            }
        }
        let between = other.pose.translation - self.pose.translation;
        let reach = |half: Vec3, own: &[Vec3; 3], axis: Vec3| {
            half.x * own[0].dot(axis).abs()
                + half.y * own[1].dot(axis).abs()
                + half.z * own[2].dot(axis).abs()
        };
        axes.into_iter().all(|axis| {
            between.dot(axis).abs() <= reach(self.half, &a, axis) + reach(other.half, &b, axis)
        })
    }
}

/// For each body, in the order of [`posed_boxes`], the first of the bodies welded to it.
fn rigid_groups(body: &BodyDef, parent: Option<usize>, groups: &mut Vec<usize>) {
    let own = groups.len();
    let group = match (parent, &body.joint) {
        (Some(parent), JointDef::Fixed) => parent,
        _ => own,
    };
    groups.push(group);
    for child in &body.children {
        rigid_groups(child, Some(group), groups);
    }
}

/// Boxes around what collides in `body` and its children, bent as their joints start, under `parent`, with the
/// links' names and their parents' places in `links`.
fn posed_boxes(
    body: &BodyDef,
    parent: (Transform, Option<usize>),
    links: &mut Vec<(String, Option<usize>)>,
    boxes: &mut Vec<PosedBox>,
) {
    let mut at = parent.0 * body.pose;
    if let JointDef::Hinge {
        axis, start_rad, ..
    } = body.joint
    {
        at = at * Transform::from_rotation(Quat::from_axis_angle(axis.normalize(), start_rad));
    }
    let link = links.len();
    links.push((body.name.clone(), parent.1));
    for geom in body.geoms.iter().filter(|g| g.collides) {
        let pose = at * geom.pose;
        let (middle, half) = match &geom.shape {
            Shape::Box(size) => (Vec3::ZERO, *size / 2.0),
            Shape::Sphere(r) => (Vec3::ZERO, Vec3::splat(*r)),
            Shape::Cylinder { radius, length } => {
                (Vec3::ZERO, Vec3::new(*radius, length / 2.0, *radius))
            }
            Shape::Mesh(mesh) => {
                let (low, high) = mesh.bounds();
                ((low + high) / 2.0, (high - low) / 2.0)
            }
            Shape::Heightfield(field) => {
                let (low, high) = field.bounds();
                ((low + high) / 2.0, (high - low) / 2.0)
            }
        };
        let pose = pose * Transform::from_translation(middle);
        let round = match geom.shape {
            Shape::Sphere(r) => Some((r, 0.0)),
            Shape::Cylinder { radius, length } => Some((radius, length / 2.0)),
            _ => None,
        };
        let geom = geom.name.clone();
        boxes.push(PosedBox {
            link,
            geom,
            round,
            pose,
            half,
        });
    }
    for child in &body.children {
        posed_boxes(child, (at, Some(link)), links, boxes);
    }
}

fn bend(body: &mut BodyDef, angles: &BTreeMap<&str, f32>) {
    if let (JointDef::Hinge { start_rad, .. }, Some(angle)) =
        (&mut body.joint, angles.get(body.name.as_str()))
    {
        *start_rad = *angle;
    }
    for child in &mut body.children {
        bend(child, angles);
    }
}

/// [`spawn_jointed`] in any other posture, such as in the air to drop it.
pub fn spawn_posed(
    commands: &mut Commands,
    build: &JointedBuild,
    posture: &Posture,
    program: impl Program,
) -> Entity {
    let design = &build.design;
    let mut body = build.body.clone();
    body.pose = posture.trunk;
    let links = design.joints.iter().map(|j| build.links[&j.name].as_str());
    bend(
        &mut body,
        &links.zip(posture.angles_rad.iter().copied()).collect(),
    );

    let mut circuit = Circuit::new(build.netlist.clone(), ());
    for (channel, joint) in design.joints.iter().enumerate() {
        let actuator = design.actuators.get(&joint.actuator);
        let control = JointControl {
            gear_ratio: actuator.map_or(1.0, |a| a.gear_ratio),
            gear_efficiency: actuator.map_or(1.0, |a| a.gear_efficiency),
            stiffness_nm_per_rad: joint.stiffness_nm_per_rad,
            damping_nm_s_per_rad: joint.damping_nm_s_per_rad,
            torque_limit_nm: joint.torque_limit_nm,
            peak_torque_nm: joint.peak_torque_nm.unwrap_or(joint.torque_limit_nm),
            peak_channel: Some(PEAK_CHANNEL),
            channel,
            by_speed: joint.by_speed,
            clutch: joint.clutch,
        };
        let drive = JointedBuild::drive(&joint.name);
        circuit
            .mount_joint(&drive, &build.links[&joint.name], control)
            .expect("validated");
    }
    for mount in &design.mounts {
        let on = mount.outside.map_or(&mount.link, |_| &mount.part);
        circuit
            .mount(&mount.part, on, Transform::IDENTITY)
            .expect("validated");
    }
    let computer = build
        .netlist
        .parts
        .iter()
        .find(|(_, s)| matches!(s.model, Model::Computer { .. }));
    let (computer, _) = computer.expect("validated: every drive is wired to one");
    circuit
        .set_program(computer, program)
        .expect("is a computer");
    commands
        .spawn((Name::new(design.name.clone()), BodyTree(body), circuit))
        .id()
}
