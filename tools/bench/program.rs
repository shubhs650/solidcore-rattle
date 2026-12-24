// SPDX-License-Identifier: Apache-2.0
//! The program that tools/bench/compile builds: a little of each of the four crates of Phase 0.

use cad_geom::affine;
use cad_geom::eigen::symmetric3;
use cad_geom::mass::closed_mesh_mass_properties;
use cad_geom::profile::Similarity2;
use cad_mesh::Mesh;
use cad_values::{Vec2, Vec3};

fn main() {
    let corners = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 4.0]];
    let mut mesh = Mesh::default();
    for [x, y, z] in corners {
        mesh.positions.push(Vec3::new(x, y, z));
    }
    for (face, triangle) in (0..).zip([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]) {
        mesh.push_triangle(triangle, face);
    }
    println!("triangles {} sides {}", mesh.triangle_count(), mesh.triangle_sides().len());
    println!("mass {:?}", closed_mesh_mass_properties(&corners, mesh.triangle_indices()));

    let turn = affine::rotation([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.5).ok();
    println!("turned {:?}", turn.map(|m| affine::apply_point(&m, [1.0, 2.0, 3.0])));
    let eigen = symmetric3([[2.0, 0.5, 0.0], [0.5, 3.0, 0.25], [0.0, 0.25, 1.0]]);
    println!("eigen {}", eigen.is_ok());

    let similarity = Similarity2::new(2.0, 0.25, Vec2::new(1.0, -1.0));
    println!("similar {:?}", similarity.map(|map| map.apply(Vec2::new(0.5, 0.75))));
    println!("single {:?}", Vec3::new(1.5, 2.5, 3.5).to_f32());
    println!("steps {:e}", solidcore_numerics::next_up(1.0) - 1.0);
}
