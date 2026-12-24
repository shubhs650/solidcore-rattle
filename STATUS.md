<!-- SPDX-License-Identifier: Apache-2.0 -->

# Status

**Phases 0 to 3 are done and their gates passed** (24 December 2026): the premise, the foundations, the kernel's core, and from STEP
to a mesh. The first useful program is [`apps/step-mesh`](apps/step-mesh/README.md). It isn't proved memory-safe, so it isn't a release yet.
Phase 4, the full modelling kernel, is under way. The plan is in [`docs/PLAN.md`](docs/PLAN.md).

All of solidcore compiles under Rattle, except the three crates that decision 12 leaves out or that are chores (`cadmpeg-ir`,
`solidcore-cadir`, `xtask`) and `diagnostics`, which draws pictures. Nothing in it is stubbed but what needs a child process: see "Not ported".

## Crates

"Compared" is how many functions the random harness calls, with how many results (`docs/parity/`), or the golden units.

| Crate | Tests under Rattle | Compared with the Rust version | Proof |
|---|---|---|---|
| `solidcore-numerics` | none upstream | 3 of 3 functions, 3,000 results, 0 differ | unproved |
| `cad-values` | 50 pass | 171 of 172, 159,033 results, 0 differ | unproved |
| `cad-mesh` | 7 pass | 30 of 30, 30,000 results, 0 differ, 1 accepted | unproved |
| `cad-geom` | 510 pass, 2 ignored upstream | 924 of 972, 224,554 results, 0 differ | unproved |
| `solidcore-failure` | 9 pass | 14 of 15, 1,400 results, 0 differ | unproved |
| `cad-refusals` | 2 pass | has no function to call | unproved |
| `solidcore-weld-values` | none upstream | 4 of 4, 400 results, 0 differ | unproved |
| `solidcore-par` | 3 pass, 2 end by a panic | 3 of 4, 300 results, 0 differ | unproved |
| `solidcore-nurbs` | 117 pass | 163 of 252, 14,250 results, 0 differ | unproved |
| `solidcore-record` | 105 pass, 4 ignored upstream | 50 of 64, 29,125 results, 0 differ | unproved |
| the kernel: `solidcore-base`, `-geom`, `-geometry`, `-intersect`, `-brep`, `-kernel` | 7,524 pass, 5 ignored upstream, 4 end by a panic | golden units | unproved |
| above it: `-sweep`, `-deform`, `-faceted`, `-hlr`, `-develop`, `-threads`, `-local`, `-meshfit`, `-blend`, `-offset`, `-forms` | 3,245 pass, 11 ignored upstream, 2 end by a panic | golden units | unproved |
| `solidcore`, `solidcore-ops`, `goldens` | not run yet: Phase 4 | golden units | unproved |
| `solidcore-convert` | 45 pass | through `apps/step-mesh` | unproved |
| `solidcore-tess` | 204 pass, 2 ignored upstream, 1 ends by a panic | through `apps/step-mesh` | unproved |
| `solidcore-step` | 438 pass, 2 ignored upstream | through `apps/step-mesh` | unproved |
| `apps/step-mesh` | 8 pass | 17 STEP files and 1,901 recorded bodies, 0 differ | unproved |
| `solidcore-ssi`, `solidcore-step-export` | 149 pass, 1 ignored upstream | golden units | unproved |
| `support/libm` | 23 pass | 3,000,000 inputs for each function, 0 differ | unproved |
| `support/serde`, `support/serde_json` | 14 pass, and pass against the real crates | 72,000,000 numbers as text, 0 differ | unproved |
| `support/spade`, `support/robust` | 213 pass, 2 ignored upstream | 40,000 random triangulations and predicate runs, 0 differ | unproved |
| `support/unstable` | pass against Rust's library | `tools/parity/sorts` | unproved |
| `support/flate2`, `support/caught`, `support/process`, `support/rayon` | through the tests of the rest | | unproved |

**Accepted differences: one,** `TessPlan::heap_bytes`, which reports the size of an enum that Rattle lays out in its own way.

**Tests that Rattle can't pass.** Ten tests need the library to catch a panic, which ends a process in Rattle. `tools/aborts.txt` lists
them, and `tools/rk` checks that each ends by the panic that the test itself raises. In Rattle, a panic in one item of a
parallel map ends the process and not only that item.

**Not ported.** Rattle can't start a process, so `spawn` in `support/process` returns the error "not ported". That is felt in the golden
harness only (`--jobs`, `--ssi-corpus`, `--step-corpus`) and in the corpus tests' `KERNEL_CASES_JOBS`. `tools/parity/goldens` starts the
processes in its place. Five tests exist only with the features `profile` and `attempts`, which nothing turns on yet.

## Evidence for Phase 3's gate

| Gate | Result | Command |
|---|---|---|
| The STEP fixtures give the same bodies, faces, closure and volumes | passed: 11 fixtures of solidcore give the same printed lines, records, meshes and summary, byte for byte. One of them is refused by both versions, as upstream's own test expects. [Report](docs/parity/steps.md) | `tools/parity/steps` |
| The pressure-vessel cases | passed: cylindrical shell, 2:1 ellipsoidal head, torispherical head, cone, nozzle junction and weld-neck flange. Both versions model the same STEP text, and read and mesh it the same, byte for byte. The volumes are those of the closed formulas | the same |
| More than the gate asks: solidcore's recorded bodies, written as STEP, read back and meshed | 928 files with 1,901 bodies and 4,439,599 triangles: 0 differ. Five more files take over 40 s in the Rust version and are left out. [Report](docs/parity/exports.md) | `tools/parity/exports` |
| Tests | passed: 695 passed, 0 failed, 4 ignored upstream, 1 needs a panic caught | `tools/rk test solidcore-convert solidcore-tess solidcore-step step_mesh` |

Every mesh of a solid is closed, and every one that isn't belongs to an open sheet. A middle node folds its triangle over in 3,160 of
the 4,439,599 triangles of the recorded bodies, and in none of the fixtures and vessels.

## Evidence for Phase 2's gate

| Gate | Result | Command |
|---|---|---|
| The matching golden units agree with the oracle | passed: all 284 units of solidcore, not only the kernel's, agree in all of their 592,163 cases, before the cut into crates and after it. [Report](docs/parity/goldens.md) | `tools/rk build goldens:goldens -O`; `tools/parity/goldens -O` |
| Tests | passed: 7,524 passed, 0 failed, 5 ignored upstream, 4 as above | `tools/rk test solidcore-kernel` |
| The kernel is cut into layered crates | done: base 36,000 lines, geom 44,000, geometry 494,000, intersect 25,000, brep 345,000, and 354,000 of tests in `solidcore-kernel` | `tools/cut/plan`; `docs/PORTING-RULES.md`, rule 18 |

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
- The Rust version's tests for the whole workspace haven't been run to their end.
- `scripts/setup.sh` was only run where everything was there already, not from nothing.
- 31 places in the libraries catch a panic. None uses one as a way out of a calculation: 9 put state back and raise it again, and
  the other 22, in worker pools and in the sessions of `solidcore-ops`, turn a fault of the kernel into an error. In Rattle such a fault
  ends the process, so a program that must survive one runs its work in a process of its own.

## Next

1. Phase 4: run the tests of `solidcore-ops`, `solidcore` and `goldens`, about 7,200.
2. Phase 5: give the generated `Serialize` impls a shape that can be proved, then prove the crates from the bottom up.
3. Time an edit of the whole kernel against Cargo with `tools/bench/whole`.
