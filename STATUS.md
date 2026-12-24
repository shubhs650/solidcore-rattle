<!-- SPDX-License-Identifier: Apache-2.0 -->

# Status

**Phase 0 is done and its gate passed** (24 December 2026). **So is Phase 1, the foundations** (24 December 2026). Phase 2, the
kernel's core, comes next. The plan is in [`docs/PLAN.md`](docs/PLAN.md).

## Crates

| Crate | Ported | Tests under Rattle | Compared with the Rust version | Proof |
|---|---|---|---|---|
| `solidcore-numerics` | all | none upstream | 3 of 3 functions, 3,000 results, 0 differ | unproved |
| `cad-values` | all | 50 pass | 171 of 172, 159,033 results, 0 differ | unproved |
| `cad-mesh` | all | 7 pass | 30 of 30, 30,000 results, 0 differ, 1 accepted | unproved |
| `cad-geom` | all | 510 pass, 2 ignored upstream | 924 of 972, 224,554 results, 0 differ | unproved |
| `solidcore-failure` | all | 9 pass | 14 of 15, 1,400 results, 0 differ | unproved |
| `cad-refusals` | all | 2 pass | has no function to call | unproved |
| `solidcore-weld-values` | all | none upstream | 4 of 4, 400 results, 0 differ | unproved |
| `solidcore-par` | all | 3 pass, 2 end by a panic that Rust catches | 3 of 4, 300 results, 0 differ | unproved |
| `solidcore-nurbs` | all | 117 pass | 163 of 252, 14,250 results, 0 differ | unproved |
| `solidcore-record` | all | 105 pass, 4 ignored upstream | 50 of 64, 29,125 results, 0 differ | unproved |
| `support/libm` | for `cad-geom` | 23 pass | 3,000,000 inputs for each function, 0 differ | unproved |
| `support/serde`, `support/serde_json` | for the crates above | 14 pass, and pass against the real crates | through `cad-values` and `solidcore-record`; 72,000,000 numbers as text, 0 differ | unproved |
| `support/spade`, `support/robust` | what solidcore uses, and more | 213 pass, 2 ignored upstream | 40,000 random triangulations and predicate runs, 0 differ | unproved |
| `support/flate2` | reading gzip | 4 pass | reads the corpus' 933 files | unproved |
| `support/caught` | for tests | through `solidcore-record` | | unproved |

Nothing in them is stubbed. The accepted difference is `TessPlan::heap_bytes`, which reports the size of an enum that Rattle
lays out in its own way. `docs/parity/` lists the functions that the harness can't call, most of them generic; the crates' own
tests cover those.

Two tests of `solidcore-par` need the library to catch a panic, which Rattle can't: `a_helper_copys_panic_is_its_own` and
`map_keeps_order_and_loses_only_a_panicking_item`. `tools/aborts.txt` lists them, and `tools/rk` checks that each ends by the
panic that the test itself raises. In Rattle, a panic in one item of a parallel map ends the process and not only that item.

## Evidence for Phase 1's gate

| Gate | Result | Command |
|---|---|---|
| Record files round-trip identically | passed: 1,947 bodies from 933 case files give the same JSON and native files byte for byte, each version reads the other's files, and 40,152 damaged copies are read or refused alike | `tools/parity/records` |
| Tests | passed: 1,057 passed, 0 failed, 8 ignored upstream, 2 ended as above | `tools/rk test` |
| Differential runs | passed: 0 unexplained differences in the five crates, and 0 in 40,000 triangulations | `tools/parity/parity CRATE`; `tools/parity/triangulations` |

The harness found three faults of `support/serde` and `support/serde_json`, all fixed: the last digit of some numbers that are
halfway between two decimals, an `f32` that is out of range or rounded twice, and an integer as the tag of a nested enum.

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

- No crate is proved yet. The generated `Serialize` impls need another shape first: see [`docs/PROOF-STATUS.md`](docs/PROOF-STATUS.md).
- The Rust version's tests for the whole workspace haven't been run to their end. A debug build is too slow for that: use
  upstream's `goldens` profile.
- `scripts/setup.sh` was only run where everything was there already, not from nothing.
- 29 places catch panics, which Rattle can't. Each needs an error in its place.

## Next

1. Phase 2: run every rule over `solidcore-kernel` and see what Rattle refuses, starting with its lowest modules.
2. Port Rust's `sort_unstable_by`, so that equal elements keep the order that they have in the Rust version.
3. Record the whole workspace's test baseline with the `goldens` profile.
