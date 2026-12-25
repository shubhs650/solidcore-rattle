// SPDX-License-Identifier: Apache-2.0
//! What a program may rely on in a mesh: that its numbers lead somewhere, and that it closes if it says so.
//!
//! `whole.rt` is this file with contracts, for Rattle; `whole.rustc.rs` is the same without them, for rustc.
//! `port check` compares the two.

use solidcore_record::brep::Brep;

use crate::closed::closes;
use crate::mesh::{Mesh, MeshOptions, make};
use crate::{Result, failed};

/// Meshes a body of the given extent, the diagonal of its box. This is proved of a mesh: it has a face for each
/// triangle, that face is in the record, and the nodes of its triangles and edges are among its nodes.
///
/// # Errors
/// A face or edge can't be meshed, or a middle node can't be placed. Nothing is left out silently.
pub fn mesh(record: &Brep, extent: f64, options: &MeshOptions) -> Result<Mesh> {
    let mesh = make(record, extent, options)?;
    if !is_whole(&mesh, record.faces.len()) {
        return Err(failed("the mesh has a number that leads nowhere"));
    }
    Ok(mesh)
}

impl Mesh {
    /// Whether every side joins triangles that go on through it, so that the mesh encloses its volume. This looks at
    /// the triangles as they are now. That `true` means it is proved: `closed.rt`.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        !self.triangles.is_empty() && self.open_sides == 0 && closes(&self.triangles)
    }
}

/// Whether every number in a mesh leads somewhere, for a record with so many faces.
fn is_whole(mesh: &Mesh, faces: usize) -> bool {
    let nodes = mesh.nodes.len();
    mesh.faces.len() == mesh.triangles.len()
        && all_below(&mesh.faces, faces)
        && corners_below(&mesh.triangles, nodes)
        && lines_below(&mesh.edges, nodes)
}

fn all_below(numbers: &[u32], end: usize) -> bool {
    for number in numbers {
        if *number as usize >= end {
            return false;
        }
    }
    true
}

fn corners_below(triangles: &[[u32; 6]], end: usize) -> bool {
    for triangle in triangles {
        if !all_below(triangle, end) {
            return false;
        }
    }
    true
}

fn lines_below(lines: &[Vec<u32>], end: usize) -> bool {
    for line in lines {
        if !all_below(line, end) {
            return false;
        }
    }
    true
}
