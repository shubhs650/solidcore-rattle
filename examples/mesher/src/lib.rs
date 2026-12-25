// SPDX-License-Identifier: Apache-2.0
//! The start of a mesher: it takes a STEP file to closed surface meshes, and asks of each CAD face how large its
//! triangles are.

use step_mesh::{MeshOptions, Point, Result};

/// The largest triangle's area on each CAD face of each part, in mm², with edges of about `size` mm.
pub fn largest_triangles(step: &str, size: f64) -> Result<Vec<Vec<f64>>> {
    let model = step_mesh::read_step(step)?;
    let options = MeshOptions { size: Some(size), ..Default::default() };
    let mut parts = Vec::new();
    for part in &model.parts {
        let mesh = step_mesh::mesh(&part.record, part.measures()?.extent, &options)?;
        let mut largest = vec![0.0_f64; part.record.faces.len()];
        for (triangle, &face) in mesh.triangles.iter().zip(&mesh.faces) {
            // The first three nodes are the corners, and the other three lie in the middle of the edges.
            let [a, b, c] = [0, 1, 2].map(|corner| mesh.nodes[triangle[corner] as usize]);
            let largest = &mut largest[face as usize];
            *largest = largest.max(area(a, b, c));
        }
        parts.push(largest);
    }
    Ok(parts)
}

fn area(a: Point, b: Point, c: Point) -> f64 {
    let [u, v] = [b, c].map(|p| [p[0] - a[0], p[1] - a[1], p[2] - a[2]]);
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() / 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_right_triangle_has_half_its_rectangles_area() {
        assert_eq!(area([0.0; 3], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0]), 3.0);
    }

    #[test]
    fn a_file_without_step_in_it_is_an_error() {
        assert!(largest_triangles("nothing", 10.0).is_err());
    }
}
