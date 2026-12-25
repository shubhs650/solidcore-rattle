<!-- SPDX-License-Identifier: Apache-2.0 -->

# step-mesh

From a STEP file to what a finite-element mesher needs: each body's exact B-rep, and its surface as a closed mesh of
second-order triangles that know their CAD face.

```sh
tools/rk build step_mesh:step_mesh -O
.rk/release/step_mesh fixtures/vessels/nozzle-junction.step --out /tmp/nozzle --size 40 --vtk
```

| File | What it holds |
|---|---|
| `NAME-1.brep.json` | the first body's B-rep record: exact curves, surfaces and topology, as `solidcore-record` reads it |
| `NAME-1.mesh.json` | its surface mesh |
| `NAME-1.vtk` | the same mesh for ParaView, with `--vtk` |
| `NAME.summary.json` | for each body: its STEP entity, name, counts, volume, area, where the assembly places it, and how good the mesh is |

It ends with 0 when every body was read and its mesh is closed, or is a sheet, and with 1 otherwise.

## The mesh

Lengths are in mm, whatever the file's unit, and in the coordinates of the body's own part: `placements` in the summary says
where an assembly puts it. Nodes and faces are numbered from 0.

- `triangles`: six nodes each. First the corners, counter-clockwise seen from outside the material, then the middle nodes of
  the sides 1-2, 2-3 and 3-1. This is the order of a face of a C3D10 element and of an STRI65 element.
- `triangle_faces`: the CAD face of each triangle, as its place in the record's `faces`. `face_items` gives that face's entity in
  the STEP file, so loads and supports can be put on faces that a CAD system names.
- `edges`: the nodes along each of the record's edges, corners and middles by turns. A weld line or a clamped rim is there
  without a search.
- `nodes`: corners first, `corners` of them, then the middle nodes.

A middle node on a CAD edge is on the edge's curve, as far from one end as from the other. Any other is the point of the
face's surface nearest to the middle of its side. Two triangles share the middle node of their side, so the second-order mesh is
as closed as the flat one.

`closed` in the file, and `Mesh::is_closed`, say that the triangles run along each side as often one way as the other, with the
same middle node. The function that finds this out has [a proof](src/closed.rt) that a yes means it. `mesh` has one
[that every number leads somewhere](src/whole.rt): each triangle's to a face of the record, and each node's to a node of the mesh.
So a program with proofs of its own can rely on both.

The mesher itself is solidcore's (`solidcore_tess::mesh`): constrained Delaunay triangulation in each face's parameters,
refined on the surface to a chord, a size and a smallest angle.

## As a library

```rust
let model = step_mesh::read_step(&text)?;
for part in &model.parts {
    let measures = part.measures()?;
    let mesh = step_mesh::mesh(&part.record, measures.extent, &step_mesh::MeshOptions { size: Some(40.0), ..Default::default() })?;
    assert!(mesh.is_closed() && mesh.folded() == 0);
}
```

## How it is checked

`tools/parity/steps` compiles this source over the port and over the Rust version of solidcore, and compares all the files that the
two write, byte for byte. [`docs/parity/steps.md`](../../docs/parity/steps.md) has the result for solidcore's own STEP fixtures and for
the pressure-vessel parts in `fixtures/vessels`.
