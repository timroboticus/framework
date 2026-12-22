//! Whether something holds a body together: a joint needs material of both links around it, close
//! enough for a bearing, a shaft or a servo's horn to join them.

use std::collections::HashSet;

use bevy::prelude::*;
use engine::prelude::*;

use serde::Serialize;

use crate::jointed::{Link, Meshes, Solid};
use crate::roles::shape_name;

/// How far from a joint's middle its bearings can be.
const REACH_M: f32 = 0.06;
/// Material in the same or in neighbouring cells of this size counts as joined, so a gap may be up to
/// twice as wide.
const CELL_M: f32 = 0.004;
/// So that the grid doesn't miss thin plates.
const THIN_M: f32 = CELL_M / 2.0;

type Cells = HashSet<[i32; 3]>;

/// What holds a joint: the material of each of its links that is near it and touches the other's.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Held {
    pub joint: String,
    /// The link that it turns, and what of it holds the joint.
    pub link: (String, Vec<String>),
    /// The link that it hangs on, past welded ones, and what of that holds the joint.
    pub holder: (String, Vec<String>),
    /// Why nothing holds it, or `None`.
    pub problem: Option<String>,
}

/// What is wrong with each joint that nothing holds.
pub(crate) fn floating_joints(body: &Link, meshes: &Meshes, parts: &PartCatalog) -> Vec<String> {
    holds(body, meshes, parts)
        .into_iter()
        .filter_map(|held| held.problem)
        .collect()
}

/// Every joint of a body, and what holds it. Shapes are named as the engine names them, parts as
/// `"{link} part {i} ({id})"` and looks as `"{link} look {mesh}"`.
pub fn holds(body: &Link, meshes: &Meshes, parts: &PartCatalog) -> Vec<Held> {
    let mut held = Vec::new();
    visit(body, body, meshes, parts, &mut held);
    held
}

/// `holder` is the link with the last joint before `link`, or the root.
fn visit(link: &Link, holder: &Link, meshes: &Meshes, parts: &PartCatalog, held: &mut Vec<Held>) {
    for child in &link.children {
        let Some(joint) = &child.joint else {
            visit(child, holder, meshes, parts, held);
            continue;
        };
        let own = around(child, Transform::IDENTITY, meshes, parts);
        // Everything in the frame of the child, whose origin is the joint.
        let from_holder = way_to(holder, &child.name).expect("hangs on it");
        let to_child = Transform::from_matrix(from_holder.to_matrix().inverse());
        let other = around(holder, to_child, meshes, parts);
        let all = |pieces: &[(String, Cells)]| -> Cells {
            pieces.iter().flat_map(|(_, c)| c.iter().copied()).collect()
        };
        let (own_cells, other_cells) = (all(&own), all(&other));
        let missing = match (own_cells.is_empty(), other_cells.is_empty()) {
            (true, true) => Some(format!(
                "neither `{}` nor `{}` has",
                child.name, holder.name
            )),
            (true, false) => Some(format!("`{}` doesn't have", child.name)),
            (false, true) => Some(format!("`{}` doesn't have", holder.name)),
            (false, false) => None,
        };
        let reach_mm = REACH_M * 1000.0;
        let problem = if let Some(who) = missing {
            Some(format!(
                "joint `{}`: nothing holds it, {who} any material within {reach_mm:.0} mm of it",
                joint.name
            ))
        } else if !touch(&own_cells, &other_cells) {
            Some(format!(
                "joint `{}`: nothing holds it, there is a gap of over {:.0} mm between `{}` and `{}`",
                joint.name,
                2000.0 * CELL_M,
                child.name,
                holder.name
            ))
        } else {
            None
        };
        let touching = |pieces: Vec<(String, Cells)>, others: &Cells| {
            let mut names: Vec<String> = Vec::new();
            for (name, cells) in pieces {
                if touch(&cells, others) && !names.contains(&name) {
                    names.push(name);
                }
            }
            names
        };
        held.push(Held {
            joint: joint.name.clone(),
            link: (child.name.clone(), touching(own, &other_cells)),
            holder: (holder.name.clone(), touching(other, &own_cells)),
            problem,
        });
        visit(child, child, meshes, parts, held);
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

/// The cells around the origin in which each shape, part and look of a link, or of what is welded to
/// it, has material. Pieces without any are left out.
fn around(
    link: &Link,
    pose: Transform,
    meshes: &Meshes,
    parts: &PartCatalog,
) -> Vec<(String, Cells)> {
    let mut pieces = Vec::new();
    let add = |cells: &mut Cells, p: Vec3| {
        if p.length() < REACH_M {
            cells.insert((p / CELL_M).floor().to_array().map(|x| x as i32));
        }
    };
    let place = |at: Vec3, turn: Quat| {
        pose * Transform::from_translation(at).with_rotation(turn.normalize())
    };
    for (i, shape) in link.shapes.iter().enumerate() {
        let at = place(shape.position_m, shape.rotation);
        let inside: Box<dyn Fn(Vec3) -> bool> = match shape.shape {
            Solid::Box(size) => {
                Box::new(move |p: Vec3| (p.abs() - size / 2.0).max_element() <= THIN_M)
            }
            Solid::Cylinder { radius_m, length_m } => Box::new(move |p: Vec3| {
                p.xz().length() <= radius_m + THIN_M && p.y.abs() <= length_m / 2.0 + THIN_M
            }),
        };
        let mut cells = Cells::new();
        fill(at, inside, &mut |p| add(&mut cells, p));
        pieces.push((shape_name(&link.name, i), cells));
    }
    for (i, part) in link.parts.iter().enumerate() {
        if let Some(spec) = parts.parts.get(&part.part) {
            let half = Vec3::from(spec.size_m) / 2.0;
            let at = place(part.position_m, part.rotation);
            let mut cells = Cells::new();
            fill(
                at,
                move |p| (p.abs() - half).max_element() <= THIN_M,
                &mut |p| add(&mut cells, p),
            );
            pieces.push((format!("{} part {i} ({})", link.name, part.part), cells));
        }
    }
    for look in &link.looks {
        let Some((corners, triangles)) = meshes.get(&look.mesh) else {
            continue;
        };
        let at = place(look.position_m, look.rotation);
        let mut cells = Cells::new();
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
                    add(&mut cells, a + (b - a) * u + (c - a) * v);
                }
            }
        }
        pieces.push((format!("{} look {}", link.name, look.mesh), cells));
    }
    for child in link.children.iter().filter(|c| c.joint.is_none()) {
        pieces.extend(around(child, pose * child.pose(), meshes, parts));
    }
    pieces.retain(|(_, cells)| !cells.is_empty());
    pieces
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
