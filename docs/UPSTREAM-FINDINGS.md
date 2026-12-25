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

## 4. A test of `goldens` that the pinned version itself fails

- Where: `goldens::units::intersect_api_intersectors::tests::offset_axis_drops_only_points_that_are_no_contacts`.
- What: with the tolerance 5.15e-3, it expects the intersection of two surfaces of revolution to have 4 parts of type `Touching`. Both
  versions give 4 of type `Crossing`, with the same coordinates. The same calls in a small program compiled by rustc against the Rust
  version show it.
- Effect: the test fails in both versions. It is left as it is.

## 5. Stored values of `goldens` that the pinned version doesn't give here

- Where: `goldens::certify::trim_tolerance::fillet_executive_p3`, which compares a run with
  `crates/goldens/src/certify/trim_tolerance_rows.jsonl`.
- What: for 5 cases of `blend.fillet_executive_p3`, 19 stored values (mass properties, and one tolerance) differ from the
  port's run, most in the last digits. The Rust version, built here by rustc 1.99.1 without optimisation and run on the same unit, gives
  each of the port's 19 values bit for bit, and none of the stored ones. So the table comes from another machine or build.
- Effect: the test fails under Rattle. Rust's own test wasn't run: building the tests of `goldens` with rustc needs more memory than
  this machine has.

## 6. A knot inserted just past the domain's end leaves knots that decrease

- Where: `solidcore_nurbs::knot_cut::insert_knot_with`, and `insert_row` in `spline.rs`.
- What: `find_span` takes a parameter that lies past the domain by rounding only (8 ulps of its size) for one at the end. The insertion
  then writes the parameter itself between the knots, not the end. With the knots 0, 0, 1, 1 and the parameter 1 + 2⁻⁵², the Rust version
  returns 0, 0, 1.0000000000000002, 1, 1. The function refuses such a vector as input, and so does `check_knots`.
- Effect: a cut at a rounded parameter can give a curve that the next step refuses, or, inserted again, the error "knots must be finite and
  not decrease". No case in the tests is known to meet this. It was found while writing a contract for the insertion.
- Suggested upstream: insert the parameter that `find_span` brought into the domain.

## 7. The certified bound of de Boor's algorithm leaves out underflow

- Where: `solidcore_kernel::eval::collapse`, the bound that `DeBoorPlan::eval` gives with a point.
- What: the bound is the points' own bounds plus `gamma(12p + 4)` times their largest number. Below about 2^-1000 products lose more than
  that, down to the least float. The same steps in Python's floats, against exact fractions: of 20,000 random curves of degree 1 to 5 with
  numbers of a few times 5e-324, the bound was 0 and the point inexact in 19,774. The same can be shown on paper for points whose own bound
  is much larger than their numbers, by half an ulp of that bound.
- Effect: none known, as no model has such numbers. For numbers between 0 and 1 the largest error of 20,000 curves was 9% of the bound.
- Found while writing the contract, which therefore names the sizes that it holds for.

## 8. The certified bound of a rational point isn't rounded up

- Where: `solidcore_kernel::eval::collapse`, `Hom::euclid`, which divides a point's weight out and gives a bound on the error.
- What: the formula is right, but it is computed with the usual rounding, so the bound can be short by a few units in its last place. For
  the point (0, 0, 0) with weight 1, exact, and coordinates that are off by up to 1, the bound is 1.7320508075688772, which is below the
  root of 3. The same steps in Python's floats show it. As in finding 7, what underflow takes isn't in it either.
- Effect: none known. A decision would have to lie within 1e-15 of the bound.
- Found while writing the contract, which therefore allows 2^-48 of the bound, and 2^-530.
