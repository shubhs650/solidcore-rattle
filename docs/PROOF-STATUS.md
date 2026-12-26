<!-- SPDX-License-Identifier: Apache-2.0 -->

# What is proved

Each crate is **unproved** (tests only), **memory-safe** (its proved build passes with no contract of its own) or
**functionally proved** (it also has contracts). Daily builds are unproved, and in such a build even safe code can
corrupt memory. Nothing is released as safe until its proved build passes.

| Crate | Status |
|---|---|
| `solidcore-numerics` | functionally proved: see "Contracts" |
| `cad-geom` | memory-safe, and functionally proved for its interval arithmetic and its exact predicate: see "Contracts" |
| `solidcore-geom` | memory-safe, and functionally proved for its exact expansions, the side and orientation tests that use them, and its certified lengths |
| `solidcore-base` | memory-safe, and functionally proved for its certified comparisons and its typed ids |
| `cad-values` | memory-safe, and functionally proved for the validation of B-rep records |
| `solidcore-nurbs` | memory-safe, and functionally proved for the knot vector check, the span search, the basis functions' sign and knot insertion |
| `cad-mesh`, `cad-refusals`, `solidcore-failure`, `solidcore-weld-values`, `solidcore-par`, `solidcore-record` | memory-safe |
| `solidcore-geometry1` | memory-safe, and functionally proved for its Taylor models, de Boor's algorithm and rational points |
| `solidcore-geometry2`, `solidcore-geometry3`, `solidcore-geometry5` | memory-safe |
| `solidcore-geometry4` | memory-safe, and functionally proved for the store that holds the topology |
| each crate in `support/`: `serde`, `serde_json`, `libm`, `unstable`, `flate2`, `caught`, `spade`, `robust`, `rayon`, `process` | memory-safe |
| the kernel: `solidcore-geometry6`, `solidcore-geometry7`, `solidcore-geometry8`, `solidcore-geometry9`, `solidcore-geometry10`, `solidcore-intersect`, `solidcore-brep1`, `solidcore-brep2`, `solidcore-brep3`, `solidcore-brep4`, `solidcore-brep5`, `solidcore-brep6`, `solidcore-brep7`, `solidcore-brep8`, `solidcore-kernel` | memory-safe |
| above it: `solidcore`, `solidcore-blend`, `solidcore-blend1`, `solidcore-blend2`, `solidcore-blend3`, `solidcore-blend4`, `solidcore-blend5`, `solidcore-blend6`, `solidcore-blend7`, `solidcore-blend8`, `solidcore-convert`, `solidcore-deform`, `solidcore-develop`, `solidcore-faceted`, `solidcore-forms`, `solidcore-hlr`, `solidcore-local`, `solidcore-meshfit`, `solidcore-offset`, `solidcore-offset1`, `solidcore-offset2`, `solidcore-offset3`, `solidcore-ops`, `solidcore-ops1`, `solidcore-ops2`, `solidcore-ops3`, `solidcore-ops4`, `solidcore-ops5`, `solidcore-ops6`, `solidcore-ssi`, `solidcore-step`, `solidcore-step1`, `solidcore-step2`, `solidcore-step3`, `solidcore-step-export`, `solidcore-sweep`, `solidcore-tess`, `solidcore-threads` | memory-safe |
| `step-mesh` | memory-safe, and functionally proved for its closed mesh and its nodes: see "Contracts" |
| `goldens`, a test harness that doesn't ship | unproved |

For a memory-safe crate, `tools/rk prove --alone CRATE` ends without an error. With `--tests` it proves the crate's unit tests memory-safe
too, which don't ship and take as long again. `tools/rk proved` says where that has been done. That tests pass is for `tools/rk test`.

A program is safe only when all of its crates are, and its verdict joins their proofs: a proof covers one crate, and assumes the contracts of
those below it. No program over the kernel has a verdict yet: see "What a release needs".

`docs/proofs.json` holds the files' hashes at each crate's last proof, and `tools/rk proved step_mesh`, for example, passes only when every
crate of that program is proved as it stands. A release needs that.

No crate uses an axiom or `unproved`.

## Contracts

They are in `contracts/`, and rule 21 of `docs/PORTING-RULES.md` says how they get into the crates. Lemmas that several crates need are
in `contracts/cad-geom/specs/Lemmas`, since a crate can't use another's `proofs`.

| Function | What is proved |
|---|---|
| `solidcore_numerics::next_up`, `next_down` | the result is the next `f64` above or below, and a NaN or the last infinity is returned as it is |
| `cad_geom`: `round_down`, `round_up` | the result lies on the outer side of every number that the argument can stand for: any that is within half a unit in the last place of it, or within 2^-1002 |
| `cad_geom`: `Ivl::checked` | each end lies beyond all that its argument can stand for, so the interval holds every number between |
| `cad_geom`: `product` | the result stands for the exact product of two finite numbers, also where the subnormal range would have lost its last digits |
| `cad_geom`: `Ivl + Ivl`, `Ivl - Ivl`, `Ivl * Ivl` | for any two numbers in the operands, the exact sum, difference or product is in the result |
| `cad_geom`: `Ivl / Ivl` | for any p and q in the operands, each number that gives p when multiplied by q is in the result. If the divisor holds zero, the result is the whole line |
| `cad_geom`: `Ivl::mul_f64`, `Ivl::square` | for any number in the operand, its product with a finite number, or its square, is in the result |
| `cad_geom`: `Ivl::mag`, `Ivl::mig` | for an interval with finite ends in their order, the result is finite, not below zero, and at least as large, or at most as large, as the size of every number in it |
| `cad_geom`: `Ivl::hull` | the result holds what either operand holds, if the second one's ends aren't NaN |
| `cad_geom`: `Ivl::is_positive`, `Ivl::is_finite` | if it says yes, every number in the interval is above zero, or both ends are finite and in their order |
| `cad_geom`: `Ivl::outward_ulp` | the lower end lies below every number whose nearest `f64` isn't below the first argument, and the upper end above every one whose nearest isn't above the second, which one step to the next `f64` is enough for |
| `cad_geom`: `Ivl::add_ulp`, `sub_ulp`, `mul_ulp`, `div_ulp` | the same promises as `+`, `-`, `*` and `/`, for results that are one step wide on each side |
| `cad_geom`: `exact::significand_exponent` | for a finite number, the two results are its digits and its exponent, exactly |
| `cad_geom`: `exact::diff_products_sign` | the result is the exact sign of a1·b1 − a2·b2, and there is none only if one of the four isn't finite |
| `solidcore_geom`: `expansion::two_sum` | the rounded sum and its error are together the exact sum, whenever both are finite |
| `solidcore_geom`: `expansion::product_pair`, `product` | if there is a result, it stands for the exact product |
| `solidcore_geom`: `expansion::grow_into_checked`, `add_scaled_into`, `add_mul_into`, `scale` | if there is a result, the expansion has grown by exactly that number, multiple or product |
| `solidcore_geom`: `expansion::cross`, `dot`, `det3` | if there is a result, it stands for the exact cross product, dot product or determinant |
| `solidcore_geom`: `expansion::is_zero`, `sign` | for an expansion, the result is whether its exact value is zero, and its exact sign |
| `solidcore_nurbs`: `parameter_line::check_knots` | if the check passes, the knots are finite and none is smaller than one before it |
| `solidcore_nurbs`: `find_span` | if there is a result k and the knots are finite and don't decrease, then k is a span of the domain. It isn't empty, unless it is the first; it starts at or before the parameter, or where the domain starts; and it ends after the parameter, or where the domain ends |
| `solidcore_nurbs`: `span::basis_funs` | if there is a result, the knots don't decrease and the parameter lies in the span, then none of the p + 1 basis functions is below zero. A NaN isn't ruled out |
| `solidcore_nurbs`: `knot_cut::insert_knot`, `insert_guide_knot`, `insert_knot_with` | if there is a result, its knots are the old ones with the new one between two of them, it has one more point, and the counts fit the degree. If the parameter lies in the domain, the new knots are finite and don't decrease. [Finding 6](UPSTREAM-FINDINGS.md) says why that is a condition |
| `cad_geom`: `vector::non_negative_sqrt` | the result is the correctly rounded root, or 0 for a number that isn't positive |
| `cad_geom`: `Ivl::sqrt`, `Ivl::sqrt_ulp` | for a number q in the operand and any r that isn't negative: if q ≤ r², the lower end is at most r, and if r² ≤ q, the upper end is at least r. So the root of q lies in the result, also where it isn't a fraction |
| `cad_geom`: `norm3_upper` | for a vector of three finite numbers, the result isn't below its exact length |
| `cad_geom`: `box3::boxed`, `add`, `subtract`, `scale`, `dot`, `cross`, `norm_squared`, `norm` | for any point or vector whose coordinates lie in the operands, the exact sum, difference, multiple, dot product, cross product, squared length and length is in the result |
| `solidcore_geom`: `analytic_sign::plane_side`, `sphere_side`, `torus_side` and their `_exact` forms, `cone_radius_exact`, `cone_side_exact` | if there is a result, it is the exact sign of the surface's polynomial at the point: `Greater` outside, `Less` inside, `Equal` on it. That holds for the fast way too, whose error bound is proved against the number of its roundings |
| `solidcore_geom`: `analytic_sign::cone_side` | the same where the cone's radius at the point's height isn't below zero, and `Greater` where it is |
| `solidcore_geom`: `expansion::orient2d_sign` | if there is a result, it is the exact sign of twice the area of the triangle of the three points, also where the fast way can't tell |
| `solidcore_geom`: `certified::sum_bounds`, `product_bounds`, `quotient_bounds` | the exact sum, product or quotient of two finite numbers lies between the two results, also where the rounded one overflows or comes to zero |
| `solidcore_geom`: `expansion::two_sum` | neither the sum nor its error overflows if both numbers are at most 2^1000 |
| `solidcore_geom`: `certified::distance` | the exact distance between two points of finite coordinates lies within the result's bound of its value, also where squares underflow. It may not be a fraction, so this is said of the numbers on each side of it. `(a - b).length()` is written out there, for the proof to count its roundings |
| `solidcore_geom`: `certified::difference` | the exact distance between two finite numbers lies within the result's bound of its value |
| `solidcore_geom`: `certified::dot_error`, `dot`, `one_minus_dot` | for any two exact vectors no longer than 1 whose coordinates are within the given errors of the arguments', their exact dot product, or 1 minus it, lies within the result's bound of its value. The vectors are ones of fractions. The product is written out there, for the proof to count its roundings |
| `solidcore_geom`: `certified::cross_length` | for the same two vectors, the exact length of their cross product lies within the result's bound of its value. This is said as for `distance` |
| `solidcore_geom`: `certified::unit`, `unit_error` | if there is a result, each of its coordinates is within 5u of the exact unit vector's, with u = 2^-53, and `unit_error` isn't below that. As the exact one may not be a vector of fractions, this is said of every multiple of `v` that is no longer than 1 and whose squared length is within u of 1, which is also what `dot` and `cross_length` take. The steps of `Vec3::unitize` are written out there |
| `solidcore_geom`: `certified::scaled` | a number within the bound of `x`, times a given factor that isn't below zero, lies within the result's bound of its value, but for 2^-50 of that bound and 2^-1072 |
| `solidcore_base`: `certified::Bounded::at_most`, `above` | `Yes` and `No` are true of every number within the bound of the value, whichever is the exact one. `Undecided` promises nothing |
| `solidcore_base`: `gamma` | for n below 2^52, Higham's factor n·u / (1 − n·u) is computed with one rounding, and isn't below n·u, with u = 2^-53 |
| `solidcore_base`: the eleven typed ids of the topology | `from_index` and `index` are each other's inverse |
| `cad_values`: `Brep::validate`, and `validate_file`, `validate_built`, `validate_within` | of a B-rep record that passes: each index leads to something in the record, each loop is a closed way along the body's edges or a vertex of its own, and a face's first loop goes along edges |
| `solidcore_geometry1`, the Taylor models of a fillet's section: `add0`, `sub0`, `mul0`, `neg`, `is_zero`, `power_range`, `times_power_range` | the coefficients' interval arithmetic holds the exact result |
| `solidcore_geometry1`: `TmN::poly_range`, `range`, `at` | for any polynomial with coefficients in the model's intervals, its values from -1 to 1, or its value at the given point, lie in the result, and with the remainder those of any function that the model stands for |
| `solidcore_geometry1`: `TmN::constant`, `whole`, `with_rem`, `scale`, `add_ivl`, and `+`, `-`, `*` of two models | if the operands stand for two functions from -1 to 1, the result stands for their sum, difference or product. The product's terms of too high a degree go into the remainder |
| `solidcore_geometry1`: `TmN::recip` | for each function that the model stands for, the result stands for its reciprocal, at each point from -1 to 1 where that is a fraction, unless a coefficient has overflowed |
| `solidcore_geometry1`: `TmN::sqrt_tm` | for each function that the model stands for, the result stands for its root, at each point from -1 to 1 where that is a fraction, with the same exception |
| `solidcore_geometry1`: `eval::collapse::DeBoorPlan::new`, `combine`, and `eval::spline::onto_knots` | a point of a spline by de Boor's algorithm. For knots that ascend, the plan has the right knot span and weights, each within 4u of the exact one, with u = 2^-53. Each number of the computed point is as near as the point's bound says to what the algorithm gives without rounding, also when the control points are off by up to their own bounds. That holds for sizes from 2^-1000 to 2^1000, and if no bound is larger than the largest number (docs/UPSTREAM-FINDINGS.md, 7, has what can happen otherwise). `proofs/DeBoor/Combined.antt` has both contracts as one statement, `evaluated` |
| `solidcore_geometry1`: `eval::collapse::de_boor`, `DeBoorPlan::eval` | the whole of de Boor's algorithm for one point, in one statement: the control points are those that the caller's function gives from the span of `t` on, and for ascending knots the result is within its bound of the exact point, in the coordinates and in the weight |
| `solidcore_geometry1`: `eval::collapse::Hom::euclid`, `divided` | a point of a rational spline, from a homogeneous one whose numbers are known to within bounds. For any exact numbers within them, the weight isn't 0, and the distance from the result to the exact point is at most the result's bound, but for 2^-48 of it and 2^-530 ([finding 8](UPSTREAM-FINDINGS.md)). It holds for weights up to 2^1000. After `de_boor`, this gives a point of a NURBS curve from its control points and knots on |
| `solidcore_geometry4`: `Arena::insert`, `remove`, `get`, `get_mut`, `slot_count` | a new item gets an id that no slot had, and the rest stay as they are; a removed one is gone, and its slot is never used again; `get` finds just what is in the slot |
| `step_mesh`: `mesh` | if there is a mesh, each of its triangles has a face, which is one of the record's, and the six nodes of each triangle and the nodes along each edge are among the mesh's nodes |
| `step_mesh`: `Mesh::is_closed`, through `closes` | if the answer is yes, the triangles' boundary is empty: each time that a triangle runs along a side, one runs along it the other way, with the same middle node |

An *expansion* is a list of finite floats, least first, the digits of each below those of all that follow. It stands for their exact sum.
Two things are not promised: that there is a result (there is none when something overflows), and anything about `grow_into`, `add`, `sub` and
`to_f64`, which don't look for overflow or round.

An interval's end that is a NaN promises nothing: the interval is then the whole line. These have no contract yet:
`certified::unit_error_of`, and the sine and its like.

## What memory-safe means here

No undefined behaviour, whatever the input. The proofs don't rule out a panic, a stack overflow, running out of memory or a loop without
an end, and they say nothing about whether a result is right. Those rest on the tests and on the comparisons with the Rust version.

## What a proof costs

Measured on 4 cores and 15 GB, beside other work, so the times are upper bounds:

| Crate | Lines | Time | Memory | Size of the proof |
|---|--:|--:|--:|--:|
| `cad-values`, with its tests | 13,900 | 6 min | | 0.7 GB |
| `cad-geom`, its tests alone | 43,000 and 5,300 of tests | 8 min | 7.0 GB | 0.4 GB |
| `solidcore-nurbs`, without its tests | 10,100 | 6 min | 3.6 GB | |
| the standard library, once | | 12 min | | |

Memory grows with the crate and with those below it: the usual rule takes 9 GB for the 40,000 lines of `solidcore-geometry2`. That is why the
kernel's two largest layers are cut into 18 crates, `solidcore-blend` into nine, `-offset` into four, `-ops` into seven and `-step` into four, counting the crate itself (rule 18 of `docs/PORTING-RULES.md`).

`prove --alone` takes less, in three ways (`tools/bazel/alone.bzl`). It gives the prover 3 threads and not 12. It has the C library give freed
memory back, which halves what a crate of the kernel needs, in the same processor time. When the prover holds over 78% of the machine's
memory, it is stopped and started again: it keeps each part that it has checked in a folder of its own, and goes on from there. If that
brings it no further, it goes on with one thread: the last part joins all others, and needs the most at once. It goes on too if the kernel stops the prover. (For
`solidcore-geometry4`, with 38,000 lines, a run that was stopped once and one that found everything in the folder gave the same theorem as
each other, byte for byte.)

With all that, beside other work, and with the final code:

| Crates | Time each | Memory |
|---|--:|--:|
| `solidcore-geometry1` to `7`, `9` and `10`, and `-intersect` | 3 to 10 min | 4 to 8 GB |
| `solidcore-geometry8` | 10 min | 9.9 GB |
| `solidcore-brep1` to `8` | 4 to 11 min | 5 to 9.5 GB |
| `solidcore-kernel` | 2.5 min | 7.9 GB |
| `solidcore-sweep` | 8 min | 11.7 GB |
| the other eight that stand on the kernel, from `-deform` to `-threads` | 1 to 3.5 min | 6 to 9.5 GB |
| `solidcore-blend1` to `5`, `7`, `8` and `-blend` | 2.5 to 7 min | 9 to 12 GB |
| `solidcore-blend6` | 18 min | 10.5 GB |
| `solidcore-offset1`, `2`, `3` and `-offset` | 11, 20, 4 and 2 min | 9 to 12.7 GB |
| `solidcore` | 4 min | 12.2 GB |
| `solidcore-record`, `-convert`, `-ssi` and `-step-export` | 1.5 to 3.5 min | 3.4 to 11 GB |
| `solidcore-ops1` to `6`, and `-ops` | 2 to 12.5 min | 10.5 to 12 GB |
| `solidcore-step1`, `2`, `3` and `-step` | 2 to 5 min | 10 to 12 GB |
| `solidcore-tess` | 12 min | 12 GB |
| `step-mesh`, and its main file | 2.5 and 0.7 min | 10 and 1.2 GB |

A run that holds more than this machine has goes on from its parts, so it takes longer and not more. The contracts are written by the usual rule, with 12
threads, and that of `solidcore` needs the 12.2 GB. All of the crates one after another take about 6 hours. Close other programs first: the largest leave no
room for a build. Twice the session's own programs were stopped while `solidcore-offset2` held 12.5 GB, so from there on a proof was stopped at 11.8 GB while it had
more than one thread, and went on from its parts. That costs `solidcore-tess` and `-ops5` about 5 minutes each.

`tools/rk prove --trial CRATE` finds the open goals with no proof at its end: 8 s for `rayon`, and longer than the proof for a crate of the
kernel. `--only PREFIX` narrows it to some functions, and `--tests` adds the unit tests.

## What a release needs

- `tools/rk proved step_mesh` passes, or the same for another program: each of its crates is proved as it stands. It does. A program's
  `main.rs` is a crate too, which its rule proves only in the verdict. `prove --alone` takes it as a library of its own, `step_mesh_main` in
  `apps/step-mesh/BUILD.bazel`. That showed two faults of the program's rule, which the verdict would have met at its end.
- A verdict on the program as a whole: `tools/rk prove --joined step-mesh`. It joins the theorems of all its crates, and Rattle's threat model names cases
  that only it rules out, such as a library whose own bounds can't be met. `docs/proofs.json` notes it, and `tools/rk proved` fails without it.
  **No program over the whole kernel has one yet, because 13.3 GB, what the machine of this port allows, isn't enough.**

  Two things keep a verdict small. Every crate is proved in slices (`sliced = True`), so a verdict reads only the items that the program reaches. And the
  parts of a cut crate show only what is their own (rule 18), so a theorem no longer holds the contracts of all that is below it. Measured beside other work:

  | Program over | Crates | Time | Memory | The same without slices |
  |---|--:|--:|--:|--:|
  | `cad-mesh` | 3 | 10 s | 1.0 GB | 18 s, 2.4 GB |
  | `solidcore-nurbs` | 9 | 12 s | 1.2 GB | 40 s, 4.0 GB |
  | `solidcore-geom` | 15 | 12 s | 1.6 GB | 76 s, 5.7 GB |
  | `solidcore-geometry8`: the nearest point on a surface, which reaches most of the geometry | 23 | 4.6 min | 12.2 GB | |
  | `solidcore-kernel`: a box and a ball united | 37 | | over 12.5 GB | |

  The third takes about 10 min and 11.2 GB with one thread. `prove --joined` uses one thread, and starts the step again from the parts that it has checked when it
  holds too much. That doesn't help the last one, because a single part needs more than that: the join of `solidcore-brep1`. The join of a crate looks through all that
  the program reaches in the crates below it, so those of the seven crates above need more still.

  Two steps say what `step-mesh` will take, with its 76 crates. Reading the theorems takes 14 times the size of their code, which is 9.2 GB for the 37 crates, and
  would be about 20 GB for the 76. For the largest join there is no such rule yet. So 32 GB may do and 64 GB is the safer choice, but neither has been tried. On such a machine,
  `tools/rk prove --joined step-mesh` does it all: it proves the crates that its cache doesn't have, and then joins them.

  What else was looked at: without slices a verdict holds the whole code of all crates three times over. More threads need more memory. And the STEP tool uses nothing of about
  30 of its 76 crates, the blends and sweeps among them, which `solidcore` and `solidcore-ops` bring in. Leaving them out would lower what the reading takes, not the joins.

`goldens` isn't among what ships. It is the harness that runs solidcore's golden cases, 557,000 lines, so it stays unproved (decision 48).

## What was in the way

- *"No proof can be generated yet for a generic method that needs one of its own bound's generic methods, which leads back to it"*, for
  each `Serialize::serialize`. Decision 33 gave the impls another shape.
- *"The codegen interfaces don't describe …"*, where a constant calls another crate's `const fn`. Each Bazel rule now has
  `const_eval = True`.
- *"The build gives no variable of this name"*, for `env!("CARGO_MANIFEST_DIR")` in tests. Each rule now has a `crate_env`.
- A thread-local whose drop can't be shown to end (`rayon`): decision 36. In `solidcore-ops1`, one that held a stop token, which can hold another,
  now holds a `Weak` to it, and the call that set it keeps the token. The memos that each thread's calls share are in a static, beside a
  mark of their thread, and go once that thread has ended.
- A downcast to a type with parameters, `Carried<P>` (`solidcore-ops1`): a proof knows a `TypeId` only of a type without. `Carried` now boxes
  its data, and the second downcast is to `P`, whose bound says that it is `Any`.
- A repeated constant whose type may own something, `[const { OnceCell::new() }; N]` (`solidcore-tess`): `std::array::from_fn`.
- An iterator's own `nth` and `nth_back`, a trait's default method that a closure calls, and `and_then` with a closure that borrows
  (`spade`): each is written another way, listed in `support/spade/README.md`.
- Lifetimes that rustc infers (`solidcore-geometry8`): in a proof, a trait's method, an impl or a closure knows only the bounds that are written.
  So they are written, by rule 24 or in the patch: `&'c mut (dyn Context + 'c)`, `T: Trace<'s> + 'a`. Each caller then needs them too, so
  where one closure is the only reason, it became a labelled block instead.
- The same for a trait's own type parameters (`solidcore-brep1` to `3`): what a `ClassObject` or a `LoopObject` lends has to outlive the call,
  so rule 24 writes `+ 'static` wherever one is asked for. Each such type is a handle, which is a number, so it meets that.
- A trait's method that lends its geometry to a value it makes for a moment (`solidcore-geometry8`, `solidcore-brep3`): no bound says it, but a
  free function can show it. So the method passes everything to one.
- A view that only a trait's implementor knows, such as `type Objects<'a>: TopologyObjects<O>` (`solidcore-brep6`, `ShellRayWorld`). A generic
  function can't show that it meets its bound if one of that bound's methods lends something with an `O` in it. So the one method that used
  it, `solve_shape_on_view`, has no default: each world writes its line for its own view.
- A trait's method that asks for a trait with a generic type of its own (`solidcore-brep6`): the cut had made one of `ShellRayTarget::ray_fire`,
  whose type was a crate below. Now both are in one crate, and the planner sees to that.
- A method with a bound of its own on the trait's parameter, called on a `dyn` (`solidcore-brep7`): a proof's `dyn` doesn't list it. The bound, `O: Copy +
  PartialEq` on `TopologyObjects::surface_solve_context`, is now the trait's.
- A closure that calls `as_deref_mut` on an `Option<&mut T<'_>>` it has captured (`solidcore-brep8`, `boolean_lists_with_notifications`): the
  reborrow is made before the closure, which then takes it. A `T` without a lifetime of its own is no trouble.
- A trait above another that holds for whatever has the lower one, `trait Ops: AsOps` with `impl<T: Ops> AsOps for T` (`solidcore-blend3`,
  `FilletSolverOps`): the prover finds no end in that. Its one method, which gives `self` as a `dyn`, is now one that each solver writes.
- A method with a type parameter of its own that lends something out of a `&'s impl Trait` (`solidcore-blend3`, `eu_geom_solver`): it now gives
  the thing's id, and each caller looks that up.
- A function handed on by its name whose result is a borrowed `dyn`, as in `.map(live_solver_ops)` (`solidcore-blend6`): the call is written out in
  a `match`. One that lends a `dyn` with a longer life of its own, such as `NotifyCallback::as_any`, is no trouble.
- *"module `Rattle.CRATE.descriptions`: not found"* names a crate below whose own proof was refused. Cure that one first.
- A `matches!` in a closure that looks into an enum's variant inside a tuple (`solidcore-brep7`): it compares the enum as a whole instead.
- A thread-local that could hold a tree of any depth (`solidcore-geometry7`): it now holds only what is ever put there.
- `ptr::eq(a, b)` on references: rule 23 writes it with `ptr::from_ref`.
- A constant made of other constants' numbers (`solidcore-geometry2`): that none is a NaN is a goal, which the default tactic answers when
  `contracts/CRATE` asks for it.
- A derived `==`: the dialect's `PartialEq` promises nothing, so a function whose contract depends on one calls a function of its own
  (`Ivl::is_same`).
