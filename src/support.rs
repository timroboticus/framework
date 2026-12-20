//! Whether something holds a body together: a joint needs material of both links around it, close
//! enough for a bearing, a shaft or a servo's horn to join them.

use std::collections::HashSet;

use bevy::prelude::*;
use engine::prelude::*;

use crate::jointed::{Link, Meshes, Solid};

/// How far from a joint's middle its bearings can be.
const REACH_M: f32 = 0.06;
/// Material in the same or in neighbouring cells of this size counts as joined, so a gap may be up to
/// twice as wide.
const CELL_M: f32 = 0.004;
/// So that the grid doesn't miss thin plates.
const THIN_M: f32 = CELL_M / 2.0;

type Cells = HashSet<[i32; 3]>;

/// What is wrong with each joint that nothing holds.
pub(crate) fn floating_joints(body: &Link, meshes: &Meshes, parts: &PartCatalog) -> Vec<String> {
    let mut wrong = Vec::new();
    visit(body, body, meshes, parts, &mut wrong);
    wrong
}

/// `holder` is the link with the last joint before `link`, or the root.
fn visit(
    link: &Link,
    holder: &Link,
    meshes: &Meshes,
    parts: &PartCatalog,
    wrong: &mut Vec<String>,
) {
    for child in &link.children {
        let Some(joint) = &child.joint else {
            visit(child, holder, meshes, parts, wrong);
            continue;
        };
        let own = around(child, Transform::IDENTITY, meshes, parts);
        // Everything in the frame of the child, whose origin is the joint.
        let from_holder = way_to(holder, &child.name).expect("hangs on it");
        let to_child = Transform::from_matrix(from_holder.to_matrix().inverse());
        let other = around(holder, to_child, meshes, parts);
        let missing = match (own.is_empty(), other.is_empty()) {
            (true, true) => Some(format!(
                "neither `{}` nor `{}` has",
                child.name, holder.name
            )),
            (true, false) => Some(format!("`{}` doesn't have", child.name)),
            (false, true) => Some(format!("`{}` doesn't have", holder.name)),
            (false, false) => None,
        };
        let reach_mm = REACH_M * 1000.0;
        if let Some(who) = missing {
            wrong.push(format!(
                "joint `{}`: nothing holds it, {who} any material within {reach_mm:.0} mm of it",
                joint.name
            ));
        } else if !touch(&own, &other) {
            wrong.push(format!(
                "joint `{}`: nothing holds it, there is a gap of over {:.0} mm between `{}` and `{}`",
                joint.name,
                2000.0 * CELL_M,
                child.name,
                holder.name
            ));
        }
        visit(child, child, meshes, parts, wrong);
    }
}

/// From a link to one that hangs on it, over links that are welded on.
fn way_to(from: &Link, name: &str) -> Option<Transform> {
    from.children.iter().find_map(|child| {
        if child.name == name {
            return Some(child.pose());
        }
        if child.joint.is_some() {
            return None;
        }
        way_to(child, name).map(|rest| child.pose() * rest)
    })
}

fn touch(a: &Cells, b: &Cells) -> bool {
    let near = |c: &[i32; 3]| {
        (0..27).any(|i| b.contains(&[c[0] + i % 3 - 1, c[1] + i / 3 % 3 - 1, c[2] + i / 9 - 1]))
    };
    a.iter().any(near)
}

/// The cells around the origin in which a link, or what is welded to it, has material.
fn around(link: &Link, pose: Transform, meshes: &Meshes, parts: &PartCatalog) -> Cells {
    let mut cells = Cells::new();
    let mut add = |p: Vec3| {
        if p.length() < REACH_M {
            cells.insert((p / CELL_M).floor().to_array().map(|x| x as i32));
        }
    };
    let place = |at: Vec3, turn: Quat| {
        pose * Transform::from_translation(at).with_rotation(turn.normalize())
    };
    for shape in &link.shapes {
        let at = place(shape.position_m, shape.rotation);
        let inside: Box<dyn Fn(Vec3) -> bool> = match shape.shape {
            Solid::Box(size) => {
                Box::new(move |p: Vec3| (p.abs() - size / 2.0).max_element() <= THIN_M)
            }
            Solid::Cylinder { radius_m, length_m } => Box::new(move |p: Vec3| {
                p.xz().length() <= radius_m + THIN_M && p.y.abs() <= length_m / 2.0 + THIN_M
            }),
        };
        fill(at, inside, &mut add);
    }
    for part in &link.parts {
        if let Some(spec) = parts.parts.get(&part.part) {
            let half = Vec3::from(spec.size_m) / 2.0;
            let at = place(part.position_m, part.rotation);
            fill(
                at,
                move |p| (p.abs() - half).max_element() <= THIN_M,
                &mut add,
            );
        }
    }
    for look in &link.looks {
        let Some((corners, triangles)) = meshes.get(&look.mesh) else {
            continue;
        };
        let at = place(look.position_m, look.rotation);
        for triangle in triangles {
            let [a, b, c] = triangle.map(|i| {
                let corner = corners.get(i as usize).copied().unwrap_or_default();
                at.transform_point(corner)
            });
            let middle = (a + b + c) / 3.0;
            let size = (a - middle).length().max((b - middle).length());
            if middle.length() > REACH_M + size.max((c - middle).length()) {
                continue;
            }
            let longest = (b - a).length().max((c - a).length());
            let steps = (longest / CELL_M).ceil().clamp(1.0, 200.0) as i32;
            for i in 0..=steps {
                for j in 0..=steps - i {
                    let (u, v) = (i as f32 / steps as f32, j as f32 / steps as f32);
                    add(a + (b - a) * u + (c - a) * v);
                }
            }
        }
    }
    for child in link.children.iter().filter(|c| c.joint.is_none()) {
        cells.extend(around(child, pose * child.pose(), meshes, parts));
    }
    cells
}

/// Adds the points of a grid around the origin that are inside a solid.
fn fill(at: Transform, inside: impl Fn(Vec3) -> bool, add: &mut impl FnMut(Vec3)) {
    let steps = (REACH_M / CELL_M) as i32;
    let into = at.to_matrix().inverse();
    let line = || (-steps..=steps).map(|i| i as f32 * CELL_M);
    for x in line() {
        for y in line() {
            for z in line() {
                let p = Vec3::new(x, y, z);
                if inside(into.transform_point3(p)) {
                    add(p);
                }
            }
        }
    }
}
