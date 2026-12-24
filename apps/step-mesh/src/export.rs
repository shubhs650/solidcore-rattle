// SPDX-License-Identifier: Apache-2.0
//! The files that a body is written to.

use std::fmt::Write as _;

use solidcore_record::brep::Brep;

use crate::{Mesh, Part, Result, failed};

/// A B-rep record as JSON, as solidcore writes and reads it.
///
/// # Errors
/// The record holds a number that JSON has no form for.
pub fn record_json(record: &Brep) -> Result<String> {
    serde_json::to_string(record).map_err(failed)
}

/// A mesh as JSON: an object with
///
/// - `nodes`: the places, corners first, and `corners`: how many of the nodes are corners;
/// - `triangles`: six node numbers each, from 0: three corners, counter-clockwise seen from outside, then the
///   middles of the sides 1-2, 2-3 and 3-1;
/// - `triangle_faces`: each triangle's CAD face, as its place in the record;
/// - `face_items`: the STEP entity of each of the record's faces;
/// - `edges`: the nodes along each of the record's edges, corners and middles by turns;
/// - `closed`: whether the mesh encloses its volume.
#[must_use]
pub fn mesh_json(part: &Part, mesh: &Mesh) -> String {
    let mut text = String::new();
    let _ = write!(text, "{{\"corners\":{},\"closed\":{},\"nodes\":[", mesh.corner_count, mesh.is_closed());
    list(&mut text, &mesh.nodes, |text, [x, y, z]| {
        let _ = write!(text, "[{x:?},{y:?},{z:?}]");
    });
    text.push_str("],\n\"triangles\":[");
    list(&mut text, &mesh.triangles, |text, nodes| numbers(text, nodes));
    text.push_str("],\n\"triangle_faces\":");
    numbers(&mut text, &mesh.faces);
    text.push_str(",\n\"face_items\":");
    numbers(&mut text, &part.face_items);
    text.push_str(",\n\"edges\":[");
    list(&mut text, &mesh.edges, |text, nodes| numbers(text, nodes));
    text.push_str("]}\n");
    text
}

fn numbers<T: std::fmt::Display>(text: &mut String, items: &[T]) {
    text.push('[');
    list(text, items, |text, item| {
        let _ = write!(text, "{item}");
    });
    text.push(']');
}

/// Writes items with commas between them, and a line's end now and then.
fn list<T>(text: &mut String, items: &[T], one: impl Fn(&mut String, &T)) {
    for (index, item) in items.iter().enumerate() {
        if index > 0 {
            text.push_str(if index % 16 == 0 { ",\n" } else { "," });
        }
        one(text, item);
    }
}

/// A mesh as a legacy VTK file of quadratic triangles, to look at in ParaView, with each triangle's CAD face and
/// the STEP entity of that face.
#[must_use]
pub fn mesh_vtk(part: &Part, mesh: &Mesh) -> String {
    const QUADRATIC_TRIANGLE: u32 = 22;
    let count = mesh.triangles.len();
    // The title is one line of at most 256 characters.
    let title: String = part.name.chars().map(|c| if c.is_ascii_graphic() { c } else { ' ' }).take(200).collect();
    let mut text = format!("# vtk DataFile Version 3.0\n{title}\nASCII\nDATASET UNSTRUCTURED_GRID\n");
    let _ = writeln!(text, "POINTS {} double", mesh.nodes.len());
    for [x, y, z] in &mesh.nodes {
        let _ = writeln!(text, "{x:?} {y:?} {z:?}");
    }
    let _ = writeln!(text, "CELLS {count} {}", 7 * count);
    for [a, b, c, ab, bc, ca] in &mesh.triangles {
        let _ = writeln!(text, "6 {a} {b} {c} {ab} {bc} {ca}");
    }
    let _ = writeln!(text, "CELL_TYPES {count}");
    for _ in 0..count {
        let _ = writeln!(text, "{QUADRATIC_TRIANGLE}");
    }
    let _ = writeln!(text, "CELL_DATA {count}\nSCALARS cad_face int 1\nLOOKUP_TABLE default");
    for face in &mesh.faces {
        let _ = writeln!(text, "{face}");
    }
    text.push_str("SCALARS step_entity long 1\nLOOKUP_TABLE default\n");
    for face in &mesh.faces {
        let _ = writeln!(text, "{}", part.face_items.get(*face as usize).copied().unwrap_or(0));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn long_lists_are_broken_into_lines() {
        let mut text = String::new();
        numbers(&mut text, &(0..18).collect::<Vec<u32>>());
        assert_eq!(text, "[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,\n16,17]");
    }
}
