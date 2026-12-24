<!-- SPDX-License-Identifier: Apache-2.0 -->

# Status

**Phase 0 is done and its gate passed** (24 December 2026). Phase 1, the foundations, comes next. The plan is in
[`docs/PLAN.md`](docs/PLAN.md).

## Crates

| Crate | Ported | Tests under Rattle | Compared with the Rust version | Proof |
|---|---|---|---|---|
| `solidcore-numerics` | all | none upstream | 3 of 3 functions, 3,000 results, 0 differ | unproved |
| `cad-values` | all | 50 pass | 171 of 172, 159,033 results, 0 differ | unproved |
| `cad-mesh` | all | 7 pass | 30 of 30, 30,000 results, 0 differ, 1 accepted | unproved |
| `cad-geom` | all | 510 pass, 2 ignored upstream | 924 of 972, 224,554 results, 0 differ | unproved |
| `support/libm` | for `cad-geom` | 23 pass | 3,000,000 inputs for each function, 0 differ | unproved |
| `support/serde`, `support/serde_json` | for the crates above | 12 pass, and pass against the real crates | through `cad-values` | unproved |

Nothing in them is stubbed. The accepted difference is `TessPlan::heap_bytes`, which reports the size of an enum that Rattle
lays out in its own way. `docs/parity/` lists the functions that the harness can't call, most of them generic; the crates' own
tests cover those.

## Evidence for Phase 0's gate

| Gate | Result | Command |
|---|---|---|
| The four crates pass parity | passed: every upstream test, and 416,587 random cases with no unexplained difference | `tools/rk test`; `tools/parity/parity CRATE --seeds 1000`, and 250 for `cad-geom` |
| Edit to binary at least 3 times faster than Cargo | passed: 3.6 to 6.5 times with the compiler started afresh, 16 to 40 times with it kept running | `tools/bench/compile --runs 5` |

- Tests: `tools/rk test` gives 602 passed, 0 failed, 2 ignored. `cargo test --workspace`, on the same files, gives those and
  the 2 examples that `rustdoc` runs itself.
- `port check`: `crates/` is what the tool writes from the pinned commit.
- Rust baseline for the four crates: 567 pass, 2 ignored. The whole workspace compiles in 15 minutes with two jobs, at a
  peak of 9.7 GB.
- A small proved program: 12.5 minutes the first time, since that proves the standard library too.
- At full size, going by 50 copies of `cad-geom`: under 1 s for an edit with the compiler kept running, in 4.4 GB; about 7 s
  started afresh. See [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md).

## Open

- The proofs of the four crates haven't been run to their end, so their cost isn't known.
- The Rust version's tests for the whole workspace haven't been run to their end. A debug build is too slow for that: use
  upstream's `goldens` profile.
- `scripts/setup.sh` was only run where everything was there already, not from nothing.
- 29 places catch panics, which Rattle can't. Each needs an error in its place.

## Next

1. Phase 1: `solidcore-failure`, `cad-refusals`, `solidcore-weld-values` and `solidcore-par`, then `solidcore-nurbs` and
   `solidcore-record`, each with its parity run.
2. The part of `spade` that solidcore uses, with its predicates.
3. Record the whole workspace's test baseline, and how long the first proofs take.
