# From STEP to a mesh

Written by `tools/parity/steps`, whose first lines say what it does. A file is the same when both versions end alike, print the same and write the same records, meshes and summary, byte for byte.

- Files: 17, of which 17 are the same
- Bodies: 20; meshed: 19; closed: 17; open sheets: 2
- Triangles that a middle node folds over: 0

The error of the volume is that of the mesh of second-order triangles against the exact body. Angles are the smallest between the corners. Times are those of a whole run, with Rust at opt-level 1 and Rattle not optimised.

| File | Body | Faces | Volume, mm³ | Error | Triangles | Closed | Angle | Same | Rust, s | Rattle, s |
|---|---|--:|--:|--:|--:|---|--:|---|--:|--:|
| `topology_brep_constructor_tetra.stp` | tetra | 4 | 166.667 | 1.0e-15 | 76 | yes | 27.1° | yes | 0.2 | 0.1 |
| `topology_brep_constructor_tetra.stp` | #122 | 1 | 0.000 |  | 324 | sheet | 25.0° | yes | 0.2 | 0.1 |
| `assembly_extract.stp` | washer body | 3 | 14,137.167 | 2.8e-07 | 740 | yes | 25.1° | yes | 0.7 | 0.3 |
| `assembly_extract.stp` | bracket body | 8 | 107,093.750 | 1.9e-12 | 2,852 | yes | 25.0° | yes | 0.7 | 0.3 |
| `discord-2026-10-30-fillet.step` | Sketch_extrude | 15 | 121,627,002.900 | 3.5e-07 | 6,232 | yes | 25.0° | yes | 28.0 | 101.6 |
| `closed-spline-cylinder.step` | Cylinder | 4 | 6.283 | 7.9e-07 | 2,160 | yes | 25.1° | yes | 0.5 | 0.4 |
| `cone-wall-side-edge-bulging-into-its-gap.step` | part | 4 | 3,113.992 | 8.7e-07 | 2,008 | yes | 25.0° | yes | 0.5 | 0.8 |
| `cone-wall-starting-at-a-vertex-coarse-tolerance.step` | part | 4 | 3,099.599 | 8.9e-07 | 1,984 | yes | 25.0° | yes | 0.5 | 0.4 |
| `rod_doubled_edge.step` | #1737 |  | | | | not meshed | | yes | 20.2 | 67.4 |
| `rounded-cube-conic-corners.step` | rounded cube | 26 | 7,547.151 | 6.6e-07 | 8,186 | yes | 25.0° | yes | 1.4 | 0.8 |
| `ruled-spline-patch-reparametrised.step` | Ruled spline patch | 6 | 3,200.202 | 1.5e-06 | 842 | yes | 25.4° | yes | 0.5 | 1.2 |
| `stepped_tapered_hole.step` | P | 10 | 3,766.751 | 2.0e-07 | 1,526 | yes | 25.0° | yes | 0.3 | 0.2 |
| `tetra_disk.stp` | tetra | 4 | 166.667 | 1.0e-15 | 76 | yes | 27.1° | yes | 0.1 | 0.0 |
| `tetra_disk.stp` | #122 | 1 | 0.000 |  | 324 | sheet | 25.0° | yes | 0.1 | 0.0 |
| `cone.step` | cone | 4 | 18,696,874.519 | 1.2e-06 | 3,884 | yes | 25.0° | yes | 0.7 | 0.4 |
| `cylindrical-shell.step` | cylindrical-shell | 4 | 76,303,002.370 | 9.6e-08 | 6,310 | yes | 25.0° | yes | 1.1 | 0.7 |
| `ellipsoidal-head.step` | ellipsoidal-head | 5 | 14,854,555.907 | 3.1e-06 | 7,600 | yes | 25.0° | yes | 1.4 | 1.0 |
| `nozzle-junction.step` | nozzle-junction | 7 | 46,758,294.221 | 2.3e-06 | 8,266 | yes | 25.0° | yes | 5.8 | 17.7 |
| `torispherical-head.step` | torispherical-head | 7 | 14,167,266.922 | 4.7e-06 | 5,852 | yes | 25.0° | yes | 1.2 | 0.9 |
| `weld-neck-flange.step` | weld-neck-flange | 21 | 3,822,951.316 | 5.1e-06 | 9,512 | yes | 25.0° | yes | 1.6 | 0.9 |

## Refused by both versions

- `rod_doubled_edge.step`, #1737: pcurves failed on 2 of 7 faces (face #1644, face #1192); first: face #1644: loop 0 use 0: given pcurve on [0, 8.133519703991988], its edge on [0, 29.263079979244413]
