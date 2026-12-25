# spade, for Rattle

[spade](https://github.com/Stoeoef/spade) 2.15.1 by Stefan Altmayer and the Spade developers, under MIT or Apache-2.0
(`LICENSE-MIT`, `LICENSE-APACHE`), changed so that it compiles with `rustc` and Rattle. It isn't an official release. `../robust` is the
crate [robust](https://github.com/georust/robust) 1.2.0, which holds the exact predicates.

solidcore uses it for constrained Delaunay triangulation: inserting points and constraints, refinement, and queries. `tools/parity/triangulations`
compares those with the real crate, bit for bit.

## Changes

- `num-traits` is replaced by `src/num.rs`, `hashbrown` by `std`'s collections, and `smallvec` by `Vec`.
- `sin`, `asin`, `log2`, `exp2` and `powf` come from `support/libm`, so they don't depend on the compiler's library.
- Left out: `HierarchyHintGenerator` and its 3 tests, the features `serde`, `mint` and `no_std`, and the pictures in the documentation.
- `HintGenerator::initialize_from_triangulation` is gone, since only the hierarchy needs it: a new triangulation starts with a default hint.
- Some calls name their types, where Rattle can't settle them (`docs/RATTLE-SUPPORT.md`).
- The tests have their own random numbers and near-equality checks, with the limits of the crate `approx`, in place of
  `rand`, `approx`, `anyhow` and `proptest`. The two property tests are still ignored by default, as in spade.
- For the proof of memory safety: the fixed iterators have no `nth` and `nth_back` of their own, so those take a step for each element;
  `bulk_load` matches on an `Option` where it called `and_then`; and the metric's default method `is_handle_inside` is a function.

`bulk_load` sorts with `sort_unstable_by_key`, whose order of equal elements differs in Rattle, so its triangulation may differ from
spade's where points are equally far from the centre. solidcore doesn't call it.
