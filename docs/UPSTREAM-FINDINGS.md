<!-- SPDX-License-Identifier: Apache-2.0 -->

# Findings about solidcore

Suspected faults in the pinned Rust version. The port keeps upstream's behaviour; nothing here is fixed silently.

## 1. `Region2::triangulate` depends on the optimisation level for input that isn't finite

- Where: `cad_geom::profile::Region2::triangulate`.
- What: with coordinates that are infinite or NaN, 3 of 60 random regions give another result at `opt-level` 0 than
  at 1, both compiled by rustc 1.99.1. A NaN's sign isn't fixed by Rust, LLVM swaps operands at level 1, and
  `f64::total_cmp` orders NaNs by sign.
- Effect: none for finite input, where the two agree. The port gives the results of level 0.
- Suggested upstream: refuse regions that aren't finite at the entry.

## 2. Files that nothing compiles

`port audit` lists files that no `mod` reaches. Outside `goldens` they are `solidcore-kernel/src/eval/geodesic.rs`,
its tests, `solidcore-ops/src/geodesic.rs` and two test-data files of `solidcore`. They aren't ported until something uses them.

## 3. spade 2.15.1 can loop for ever, or panic, on nearly degenerate input

- Where: the crate `spade`, which solidcore uses for constrained triangulation.
- What: of 40,000 random triangulations with constraints, 2 don't end and 208 panic, and the port does the same in each.
  Cases 2512 and 21692 of `tools/parity/triangulations` don't end.
- Effect on solidcore: it limits the number of vertices, not the time. No case in its tests is known to meet this.
