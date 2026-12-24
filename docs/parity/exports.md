# Recorded bodies through STEP

Written by `tools/parity/exports`, whose first lines say what it does.

- Files of the corpus: 928, of which 0 differ between the versions; 5 more are left out, since they take the Rust version over 40 s
- Bodies: 1901. Written as STEP: 1901; bodies read back: 1964
- Meshes: 1934, with 4,439,599 triangles. Closed: 1901; open because the body is a sheet: 33; open though it is a solid: 0; triangles that a middle node folds over: 3160
- Time: Rust 946 s at opt-level 1, Rattle 1540 s, not optimised

Left out: `booleans__19685-hole-pattern-in-a-hollow-cone-top-beside-touching-pads`, `booleans__19685-hole-pattern-in-a-hollow-cone-top`, `crashes__2992-join-disk-and-36-twisted-loft-blades`, `fillets__3750-fillet-top-face-slot-rims-into-rounded-wall-foot-r0-5`, `sweeps__96-shallow-loft-cut-starting-in-the-top-face`.

What both versions refuse, with its numbers left out:

| Times | What |
|--:|---|
| 29 | not measured: not supported yet: the healer changed the record's topology, so its record order is not known |
| 3 | not read: #N pcurves failed on N of N faces; first: face #N: loop N use N: given pcurve on [N, N], its edge on [N, N] |
| 1 | not meshed: the operation failed: mesh: face N: the operation failed: not supported yet: tessellation: face N (plane): tri |
