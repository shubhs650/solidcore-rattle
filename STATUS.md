<!-- SPDX-License-Identifier: Apache-2.0 -->

# Status

**Phases 0 to 4 are done and their gates passed** (24 December 2026): the premise, the foundations, the kernel's core, from STEP to a
mesh, and the full modelling kernel. The first useful program is [`apps/step-mesh`](apps/step-mesh/README.md), and
[`docs/USING.md`](docs/USING.md) says how a program of your own uses the kernel. Phase 5, proofs and run time, is nearly done: each crate that ships is proved memory-safe by itself, and
the run time is within its limit. What is missing for a release is a verdict on a whole program: see "Open". The plan is in [`docs/PLAN.md`](docs/PLAN.md).

All of solidcore compiles under Rattle, except the three crates that decision 12 leaves out or that are chores (`cadmpeg-ir`,
`solidcore-cadir`, `xtask`) and `diagnostics`, which draws pictures. Nothing in it is stubbed but what needs a child process: see "Not ported".

## Crates

"Compared" is how many functions the random harness calls, with how many results (`docs/parity/`), or the golden units.

| Crate | Tests under Rattle | Compared with the Rust version | Proof |
|---|---|---|---|
| `solidcore-numerics` | none upstream | 3 of 3 functions, 3,000 results, 0 differ | functionally proved |
| `cad-values` | 50 pass | 171 of 172, 159,033 results, 0 differ | memory-safe; the validation of B-rep records functionally proved |
| `cad-mesh` | 7 pass | 30 of 30, 30,000 results, 0 differ, 1 accepted | memory-safe |
| `cad-geom` | 511 pass, 2 ignored upstream | 924 of 972, 224,554 results, 0 differ | memory-safe; interval arithmetic and the exact predicate functionally proved |
| `solidcore-failure` | 9 pass | 14 of 15, 1,400 results, 0 differ | memory-safe |
| `cad-refusals` | 2 pass | has no function to call | memory-safe |
| `solidcore-weld-values` | none upstream | 4 of 4, 400 results, 0 differ | memory-safe |
| `solidcore-par` | 3 pass, 2 end by a panic | 3 of 4, 300 results, 0 differ | memory-safe |
| `solidcore-nurbs` | 117 pass | 163 of 252, 14,250 results, 0 differ | memory-safe; the knot vector check, the span search and knot insertion functionally proved |
| `solidcore-record` | 105 pass, 4 ignored upstream | 50 of 64, 29,125 results, 0 differ | memory-safe |
| the kernel, in 21 crates: `solidcore-base`, `-geom`, `-geometry1` to `10`, `-intersect`, `-brep1` to `8`, and `-kernel` over them | 7,524 pass, 5 ignored upstream, 4 end by a panic | golden units | memory-safe; with contracts for exact expansions, side and orientation tests, certified bounds and lengths, de Boor's algorithm, Taylor models and the store of the topology |
| above it: `-sweep`, `-deform`, `-faceted`, `-hlr`, `-develop`, `-threads`, `-local`, `-meshfit`, `-blend`, `-offset`, `-forms` | 3,245 pass, 11 ignored upstream, 2 end by a panic | golden units | memory-safe, with `-blend` in nine crates and `-offset` in four |
| `solidcore` | 2,848 pass, 54 ignored upstream | golden units | memory-safe |
| `solidcore-ops`, in seven crates | 3,124 pass, 18 ignored upstream, 9 end by a panic | golden units | memory-safe |
| `goldens` | 1,204 pass, 55 ignored upstream, 2 fail, neither for a difference | golden units | unproved: a test harness, which doesn't ship |
| `solidcore-convert` | 45 pass | through `apps/step-mesh` | memory-safe |
| `solidcore-tess` | 204 pass, 2 ignored upstream, 1 ends by a panic | through `apps/step-mesh` | memory-safe |
| `solidcore-step`, in four crates | 438 pass, 2 ignored upstream | through `apps/step-mesh` | memory-safe |
| `apps/step-mesh` | 9 pass | 17 STEP files and 1,901 recorded bodies, 0 differ | memory-safe by itself, and functionally proved for its closed mesh and its nodes; no verdict on the whole program yet |
| `solidcore-ssi`, `solidcore-step-export` | 149 pass, 1 ignored upstream | golden units | memory-safe |
| `support/libm` | 23 pass | 3,000,000 inputs for each function, 0 differ | memory-safe |
| `support/serde`, `support/serde_json` | 14 pass, and pass against the real crates | 72,000,000 numbers as text, 0 differ | memory-safe |
| `support/spade`, `support/robust` | 213 pass, 2 ignored upstream | 40,000 random triangulations and predicate runs, 0 differ | memory-safe |
| `support/unstable` | pass against Rust's library | `tools/parity/sorts` | memory-safe |
| `support/flate2`, `support/caught`, `support/process`, `support/rayon` | through the tests of the rest | | memory-safe |

**Accepted differences: one,** `TessPlan::heap_bytes`, which reports the size of an enum that Rattle lays out in its own way.

**Tests that Rattle can't pass.** Eighteen tests need the library to catch a panic, which ends a process in Rattle. `tools/aborts.txt` lists
them, and `tools/rk` checks that each ends by the panic that the test itself raises. In Rattle, a panic in one item of a
parallel map ends the process and not only that item.

**Not ported.** Rattle can't start a process, so `spawn` in `support/process` returns the error "not ported". That is felt in the golden
harness only (`--jobs`, `--ssi-corpus`, `--step-corpus`) and in the corpus tests' `KERNEL_CASES_JOBS`. `tools/parity/goldens` starts the
processes in its place.

**Tests that need a feature.** Twenty-one tests exist only with solidcore's features `profile` and `attempts`, 4 in the kernel and 17 in
`solidcore-ops`. All pass: `tools/rk --feature profile --feature attempts quick solidcore-kernel -k enabled::tests`, and the same for
`attempts::tests` and, in `solidcore-ops`, `proof_reuse`, `check_cost`, `profile_hook` and the two of `tests/prism.rs`.

## Phase 5 so far

| Goal | Result | Command |
|---|---|---|
| A fast loop on the whole kernel | with Rattle kept running, an edit in the body of a kernel function is in the STEP tool after 0.03 s, and one in a signature after 1.2 s. Started afresh, it takes 15 s. Cargo takes 68 to 71 s. [Numbers](docs/BENCHMARKS.md) | `tools/bench/whole` |
| Optimised run time within 1.5 times Rust's on a fixed set | reached: 1.14 times on average by medians, from 1.01 to 1.32, and 1.17 by the fastest runs, from 1.08 to 1.29. [Numbers](docs/BENCHMARKS.md) | `tools/bench/run` |
| `docs/MAINTAINING.md`, with how to take upstream changes | written, and tried on a later commit of solidcore | |
| Contracts where they matter most | done for intervals, exact predicates, knots, topology and evaluation error bounds. [What they say, and what has none](docs/PROOF-STATUS.md) | `tools/rk prove --alone CRATE` |
| Every crate that ships is proved memory-safe | reached, crate by crate: 81 of 81. A joined verdict on a whole program is still open. [Details](docs/PROOF-STATUS.md) | `tools/rk proved` |

## Evidence for Phase 4's gate

| Gate | Result | Command |
|---|---|---|
| Every golden unit is ported and compared | passed: all 284 units of solidcore agree in all of their 592,163 cases, on the crates as they are cut now. [Report](docs/parity/goldens.md) | `tools/rk build goldens:goldens -O`; `tools/parity/goldens -O` |
| Each difference is explained | none to explain | |
| Tests of all crates above the kernel | passed but for two of `goldens`: 1,023 of `solidcore-blend`, 2,848 of `solidcore`, 3,124 of `solidcore-ops` and 1,204 of `goldens` pass, and 9 need a panic caught | `tools/rk test CRATE -O --limit 1500` |

The two that fail are no difference between the versions. `offset_axis_drops_only_points_that_are_no_contacts` expects touching curves
where both versions give crossing ones, with the same coordinates ([finding 4](docs/UPSTREAM-FINDINGS.md)). `fillet_executive_p3` compares
with 19 stored values that the Rust version doesn't give on this machine either: it gives the port's, bit for bit (finding 5). Both tests
are left as they are.

## Evidence for Phase 3's gate

| Gate | Result | Command |
|---|---|---|
| The STEP fixtures give the same bodies, faces, closure and volumes | passed: 11 fixtures of solidcore give the same printed lines, records, meshes and summary, byte for byte. One of them is refused by both versions, as upstream's own test expects. [Report](docs/parity/steps.md) | `tools/parity/steps` |
| The pressure-vessel cases | passed: cylindrical shell, 2:1 ellipsoidal head, torispherical head, cone, nozzle junction and weld-neck flange. Both versions model the same STEP text, and read and mesh it the same, byte for byte. The volumes are those of the closed formulas | the same |
| More than the gate asks: solidcore's recorded bodies, written as STEP, read back and meshed | 928 files with 1,901 bodies and 4,439,599 triangles: 0 differ ([report](docs/parity/exports.md)). The five files that take the Rust version over 40 s, run once with a limit of 4 hours each: 46 bodies and 2,601,438 triangles, 0 differ | `tools/parity/exports` |
| Tests | passed: 695 passed, 0 failed, 4 ignored upstream, 1 needs a panic caught | `tools/rk test solidcore-convert solidcore-tess solidcore-step step_mesh` |

Every mesh of a solid is closed, and every one that isn't belongs to an open sheet. A middle node folds its triangle over in 3,160 of
the 4,439,599 triangles of the recorded bodies, and in none of the fixtures and vessels. In the five slow files it does so in 252,392 of
2,601,438, in both versions alike. Half of those are in one body, a needle 1,000 long and 1 wide at its tip, since the default chord goes by a
body's size. So look at `Mesh::folded` before an analysis, and give such a body a chord of its own.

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

- 81 of 82 crates are proved as they stand, contracts included: all but `goldens`, the harness of the golden cases, which doesn't ship. `tools/rk proved`
  lists them, by `docs/proofs.json`.
- **No joined proof of a whole program over the kernel.** A proof covers one crate and assumes the contracts of those below. Rattle joins the proofs of all crates in the
  program's verdict, and some faults show only there. Programs over 3, 9, 15 and 23 crates have one. The next larger, over 37 crates, needs more than the 13.3 GB that
  this port's machine allows, and `step-mesh` has 76. Until that has passed, no release is called safe. It takes one command on a machine with more memory:
  32 GB by estimate, 64 GB to be safe. [What a release needs](docs/PROOF-STATUS.md#what-a-release-needs)
- The Rust version's own tests have been run for comparison in 27 crates, and pass and fail alike ([report](docs/parity/tests.md)).
  `threads::tests::hostile::catalogue` fails in both, through a time limit of its own, on a busy machine. Only those of `goldens` are still to be run.
- 31 places in the libraries catch a panic. None uses one as a way out of a calculation: 9 put state back and raise it again, and
  the other 22, in worker pools and in the sessions of `solidcore-ops`, turn a fault of the kernel into an error. In Rattle such a fault
  ends the process, so a program that must survive one runs its work in a process of its own.

## Next

1. The joined proof of the STEP tool, `tools/rk prove --joined step-mesh`, on a machine with 32 GB or more. The first run proves all crates too, which takes about 8 hours.
2. If builds started afresh should be faster: let `step-mesh` stand on the 45 or so crates that it uses, not on 76. A program over the kernel alone takes 30 % less.
3. Solidcore's own tests of `goldens` in both versions: `tools/parity/tests goldens`. Its build takes 7 GB.
