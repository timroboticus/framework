//! What a robot's parts are for: legs, arms, hands and head, so that programs and training find them by role and
//! never by the names that a body happens to have.

use std::collections::{BTreeMap, BTreeSet};

use bevy::prelude::*;
use serde::{Deserialize, Serialize};

use crate::jointed::{JointedDesign, Link, LinkShape};

/// Under this, closed, the nearest points of a hand's pads touch.
const CLOSED_M: f32 = 0.01;
/// How far a hand's [`Width`] may be from what its body measures.
const WIDTH_M: f32 = 0.005;
/// How far above the lowest point of the robot its feet may be, standing as it starts.
const FEET_M: f32 = 0.005;

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct Roles {
    /// Left first, if they come in pairs.
    #[serde(default)]
    pub legs: Vec<Leg>,
    /// Left first, if they come in pairs.
    #[serde(default)]
    pub arms: Vec<Arm>,
    #[serde(default)]
    pub head: Option<Head>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Leg {
    /// From the body out.
    pub joints: Vec<String>,
    /// The link whose shapes are the sole.
    pub foot: String,
    /// The link that it kneels on.
    #[serde(default)]
    pub knee: Option<String>,
    /// The joints among `joints` that bend it ahead and back, at the hip, the knee and the ankle.
    #[serde(default)]
    pub bends: Option<[String; 3]>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Arm {
    /// From the body out, without the hand's.
    pub joints: Vec<String>,
    #[serde(default)]
    pub hand: Option<Hand>,
}

/// Two fingers that hold things.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Hand {
    /// Opens towards its upper limit.
    pub joint: String,
    /// Link that the place between the fingers belongs to.
    pub link: String,
    /// Middle of a small thing in its grip, in that link's frame.
    pub at_m: Vec3,
    /// Out of the hand, in that link's frame.
    pub points: Vec3,
    /// From one finger to the other, in that link's frame.
    pub across: Vec3,
    /// The fixed finger and the one that moves. Their shapes that grip, with those of links welded to them, are its
    /// pads.
    pub fingers: [String; 2],
    /// For a jaw that turns towards a fixed one.
    #[serde(default)]
    pub width: Option<Width>,
}

/// Between the faces of the pads, at angle a of the hand's joint: `along` sin(a) + `across` cos(a) + `face_m`.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct Width {
    /// Along the fixed jaw and across it, from the hinge to the middle of the moving pad's face at 0.
    pub pad_m: (f32, f32),
    /// Across from the hinge to the face of the fixed pad.
    pub face_m: f32,
}

impl Width {
    pub fn width_m(&self, angle_rad: f32) -> f32 {
        let (along, across) = self.pad_m;
        along * angle_rad.sin() + across * angle_rad.cos() + self.face_m
    }
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct Head {
    /// Turns it left, positive.
    #[serde(default)]
    pub pan: Option<String>,
    /// Turns it up, positive.
    #[serde(default)]
    pub tilt: Option<String>,
    /// A mounted part.
    #[serde(default)]
    pub camera: Option<String>,
}

/// A shape of a link: the link's name and its place among the link's shapes. The engine calls it
/// [`shape_name`].
pub type ShapeRef = (String, usize);

pub fn shape_name(link: &str, index: usize) -> String {
    format!("{link} shape {index}")
}

impl Roles {
    /// Every joint that has a role, by limb.
    fn joints(&self) -> impl Iterator<Item = &String> {
        let legs = self.legs.iter().flat_map(|l| &l.joints);
        let arms = self
            .arms
            .iter()
            .flat_map(|a| a.joints.iter().chain(a.hand.as_ref().map(|h| &h.joint)));
        let head = self.head.iter().flat_map(|h| h.pan.iter().chain(&h.tilt));
        legs.chain(arms).chain(head)
    }

    /// Each joint and the one that mirrors it, from limbs in pairs.
    pub fn mirrors(&self) -> Vec<(String, String)> {
        let mut pairs = Vec::new();
        if let [left, right] = &self.legs[..] {
            pairs.extend(
                left.joints
                    .iter()
                    .cloned()
                    .zip(right.joints.iter().cloned()),
            );
        }
        if let [left, right] = &self.arms[..] {
            pairs.extend(
                left.joints
                    .iter()
                    .cloned()
                    .zip(right.joints.iter().cloned()),
            );
            if let (Some(l), Some(r)) = (&left.hand, &right.hand) {
                pairs.push((l.joint.clone(), r.joint.clone()));
            }
        }
        pairs
    }
}

/// The shapes of `finger` and the links welded to it that grip.
pub fn pads(body: &Link, finger: &str) -> Vec<ShapeRef> {
    fn welded(link: &Link, found: &mut Vec<ShapeRef>) {
        let grips = |s: &LinkShape| s.collides && (s.grips || s.pad_m.is_some());
        found.extend(
            link.shapes
                .iter()
                .enumerate()
                .filter(|(_, s)| grips(s))
                .map(|(i, _)| (link.name.clone(), i)),
        );
        for child in link.children.iter().filter(|c| c.joint.is_none()) {
            welded(child, found);
        }
    }
    let mut found = Vec::new();
    if let Some(link) = find(body, finger) {
        welded(link, &mut found);
    }
    found
}

/// The shapes of `link` and the links welded to it that collide.
pub fn shapes(body: &Link, link: &str) -> Vec<ShapeRef> {
    fn welded(link: &Link, found: &mut Vec<ShapeRef>) {
        let colliding = link.shapes.iter().enumerate().filter(|(_, s)| s.collides);
        found.extend(colliding.map(|(i, _)| (link.name.clone(), i)));
        for child in link.children.iter().filter(|c| c.joint.is_none()) {
            welded(child, found);
        }
    }
    let mut found = Vec::new();
    if let Some(link) = find(body, link) {
        welded(link, &mut found);
    }
    found
}

fn find<'a>(link: &'a Link, name: &str) -> Option<&'a Link> {
    if link.name == name {
        return Some(link);
    }
    link.children.iter().find_map(|c| find(c, name))
}

/// Where every link is, with its joints at `angles` (by joint) or else where they start.
fn poses(
    body: &Link,
    angles: &BTreeMap<String, f32>,
) -> BTreeMap<String, (Transform, Option<Vec3>)> {
    fn walk(
        link: &Link,
        at: Transform,
        angles: &BTreeMap<String, f32>,
        out: &mut BTreeMap<String, (Transform, Option<Vec3>)>,
    ) {
        let mut at = at;
        let mut axis = None;
        if let Some(joint) = &link.joint {
            let a = joint.axis.normalize();
            axis = Some(at.rotation * a);
            let angle = angles.get(&joint.name).copied().unwrap_or(0.0);
            at = at * Transform::from_rotation(Quat::from_axis_angle(a, angle));
        }
        out.insert(link.name.clone(), (at, axis));
        for child in &link.children {
            walk(child, at * child.pose(), angles, out);
        }
    }
    let mut out = BTreeMap::new();
    walk(body, Transform::IDENTITY, angles, &mut out);
    out
}

/// A shape's box, posed.
struct Posed {
    pose: Transform,
    half: Vec3,
}

impl Posed {
    /// How far the box reaches along `way`, from its middle.
    fn reach(&self, way: Vec3) -> f32 {
        let r = self.pose.rotation;
        [Vec3::X, Vec3::Y, Vec3::Z]
            .into_iter()
            .zip(self.half.to_array())
            .map(|(axis, half)| half * (r * axis).dot(way).abs())
            .sum()
    }
}

fn posed(
    body: &Link,
    links: &BTreeMap<String, (Transform, Option<Vec3>)>,
    (link, index): &ShapeRef,
) -> Option<Posed> {
    let shape = find(body, link)?.shapes.get(*index)?;
    let corners = shape.shape.corners();
    let low = corners.iter().fold(Vec3::INFINITY, |a, c| a.min(*c));
    let high = corners.iter().fold(Vec3::NEG_INFINITY, |a, c| a.max(*c));
    let at = links.get(link)?.0
        * Transform::from_translation(shape.position_m).with_rotation(shape.rotation.normalize());
    Some(Posed {
        pose: at * Transform::from_translation((low + high) / 2.0),
        half: (high - low) / 2.0,
    })
}

impl Posed {
    /// Its thinnest axis, and half its thickness.
    fn thin(&self) -> (Vec3, f32) {
        let half = self.half.to_array();
        let i = (0..3)
            .min_by(|&a, &b| half[a].total_cmp(&half[b]))
            .unwrap_or(0);
        (self.pose.rotation * Vec3::AXES[i], half[i])
    }
}

/// From the face of the fixed pads, across them, to the nearest point of the moving ones and to the middle of their
/// face: the least, of any two.
fn gap_m(
    body: &Link,
    links: &BTreeMap<String, (Transform, Option<Vec3>)>,
    hand: &[Vec<ShapeRef>; 2],
) -> (f32, f32) {
    let [fixed, moving] = hand.clone().map(|pads| {
        pads.iter()
            .filter_map(|p| posed(body, links, p))
            .collect::<Vec<_>>()
    });
    let (mut nearest, mut middle) = (f32::INFINITY, f32::INFINITY);
    for a in &fixed {
        let (across, half) = a.thin();
        for b in &moving {
            let apart = (b.pose.translation - a.pose.translation).dot(across).abs() - half;
            nearest = nearest.min(apart - b.reach(across));
            middle = middle.min(apart - b.thin().1);
        }
    }
    (nearest, middle)
}

/// What is wrong with the roles of `design`, whose body with its additions is `body`.
pub fn check(design: &JointedDesign, body: &Link) -> Vec<String> {
    let roles = &design.roles;
    let mut errors = Vec::new();
    let mut links = BTreeSet::new();
    let mut limits = BTreeMap::new();
    body_visit(body, &mut |link| {
        links.insert(link.name.clone());
        if let Some(joint) = &link.joint {
            limits.insert(joint.name.clone(), joint.limits_rad);
        }
    });
    let driven: BTreeSet<_> = design.joints.iter().map(|j| &j.name).collect();
    let mut seen = BTreeSet::new();
    for joint in roles.joints() {
        if !driven.contains(joint) {
            errors.push(format!("roles: no driven joint `{joint}`"));
        }
        if !seen.insert(joint) {
            errors.push(format!("roles: joint `{joint}` has two roles"));
        }
    }
    for leg in &roles.legs {
        for bend in leg.bends.iter().flatten() {
            if !leg.joints.contains(bend) {
                errors.push(format!(
                    "roles: `{bend}` bends a leg but isn't one of its joints"
                ));
            }
        }
    }
    let mut link_named = |what: &str, name: &str| {
        if !links.contains(name) {
            errors.push(format!("roles: the body has no link `{name}` for {what}"));
        }
    };
    for leg in &roles.legs {
        link_named("a foot", &leg.foot);
        if let Some(knee) = &leg.knee {
            link_named("a knee", knee);
        }
    }
    for hand in roles.arms.iter().filter_map(|a| a.hand.as_ref()) {
        link_named("a hand", &hand.link);
        for finger in &hand.fingers {
            link_named("a finger", finger);
        }
    }
    let lengths = [
        (
            "legs",
            roles
                .legs
                .iter()
                .map(|l| l.joints.len())
                .collect::<Vec<_>>(),
        ),
        ("arms", roles.arms.iter().map(|a| a.joints.len()).collect()),
    ];
    for (kind, counts) in lengths {
        match counts[..] {
            [left, right] if left != right => {
                errors.push(format!("roles: the {kind} have {left} and {right} joints"));
            }
            [_, _, _, ..] => errors.push(format!("roles: at most two {kind}, left and right")),
            _ => {}
        }
    }
    if let Some(camera) = roles.head.as_ref().and_then(|h| h.camera.as_ref())
        && !design.mounts.iter().any(|m| &m.part == camera)
    {
        errors.push(format!(
            "roles: no mounted part `{camera}` for the head's camera"
        ));
    }
    if !errors.is_empty() {
        return errors;
    }

    for leg in &roles.legs {
        if shapes(body, &leg.foot).is_empty() {
            errors.push(format!("roles: foot `{}` has no shapes", leg.foot));
        }
        if let Some(knee) = &leg.knee
            && shapes(body, knee).is_empty()
        {
            errors.push(format!("roles: knee `{knee}` has no shapes"));
        }
    }
    for hand in roles.arms.iter().filter_map(|a| a.hand.as_ref()) {
        let found = hand.fingers.clone().map(|f| pads(body, &f));
        if let Some(finger) = hand.fingers.iter().zip(&found).find(|(_, p)| p.is_empty()) {
            errors.push(format!(
                "roles: finger `{}` of hand `{}` has no shape that grips",
                finger.0, hand.joint
            ));
            continue;
        }
        let Some(Some((closed, open))) = limits.get(&hand.joint) else {
            errors.push(format!("roles: hand joint `{}` needs limits", hand.joint));
            continue;
        };
        let at = |angle: f32| {
            let angles = BTreeMap::from([(hand.joint.clone(), angle)]);
            gap_m(body, &poses(body, &angles), &found)
        };
        let ((shut, shut_middle), (_, wide)) = (at(*closed), at(*open));
        if shut > CLOSED_M {
            errors.push(format!(
                "roles: hand `{}` closed leaves its pads {shut:.3} m apart",
                hand.joint
            ));
        }
        if wide < shut_middle + CLOSED_M {
            errors.push(format!("roles: hand `{}` doesn't open", hand.joint));
        }
        if let Some(width) = hand.width {
            for (angle, measured) in [(*closed, shut_middle), (*open, wide)] {
                let said = width.width_m(angle);
                if (said - measured.max(0.0)).abs() > WIDTH_M && !(angle == *closed && said <= 0.0)
                {
                    errors.push(format!(
                        "roles: hand `{}` at {angle} rad is {measured:.3} m wide, its width says {said:.3} m",
                        hand.joint
                    ));
                }
            }
        }
    }

    let start = design
        .joints
        .iter()
        .map(|j| (j.name.clone(), j.start_rad))
        .collect();
    let at_start = poses(body, &start);
    let axis_of = |joint: &str| {
        let link = body_find_joint(body, joint)?;
        at_start.get(&link)?.1
    };
    for bend in roles.legs.iter().flat_map(|l| l.bends.iter().flatten()) {
        // Across the robot, as it starts.
        if axis_of(bend).is_some_and(|a| a.x.abs() < 0.9) {
            errors.push(format!(
                "roles: `{bend}` doesn't turn about an axis across the robot"
            ));
        }
    }
    for (left, right) in roles.mirrors() {
        // A turn seen in a mirror across x keeps its x part and reverses the rest.
        if let (Some(l), Some(r)) = (axis_of(&left), axis_of(&right))
            && (l * Vec3::new(1.0, -1.0, -1.0)).dot(r).abs() < 0.95
        {
            errors.push(format!(
                "roles: joints `{left}` and `{right}` don't mirror each other"
            ));
        }
    }
    if !roles.legs.is_empty() {
        let mut feet = Vec::new();
        for leg in &roles.legs {
            feet.extend(shapes(body, &leg.foot));
        }
        let lowest = |refs: &[ShapeRef]| {
            refs.iter()
                .filter_map(|r| posed(body, &at_start, r))
                .map(|p| p.pose.translation.y - p.reach(Vec3::Y))
                .fold(f32::INFINITY, f32::min)
        };
        let mut every = Vec::new();
        body_visit(body, &mut |link| {
            every.extend((0..link.shapes.len()).map(|i| (link.name.clone(), i)));
        });
        let (feet_y, all_y) = (lowest(&feet), lowest(&every));
        if feet_y > all_y + FEET_M {
            errors.push(format!(
                "roles: standing as it starts, its feet are {:.3} m above its lowest point",
                feet_y - all_y
            ));
        }
    }
    errors
}

fn body_visit(link: &Link, seen: &mut impl FnMut(&Link)) {
    seen(link);
    for child in &link.children {
        body_visit(child, seen);
    }
}

/// The link that a joint turns.
pub fn body_find_joint(body: &Link, joint: &str) -> Option<String> {
    if body.joint.as_ref().is_some_and(|j| j.name == joint) {
        return Some(body.name.clone());
    }
    body.children.iter().find_map(|c| body_find_joint(c, joint))
}
