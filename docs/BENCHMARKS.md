<!-- SPDX-License-Identifier: Apache-2.0 -->

# Build times

## Phase 0: the four crates, 24 December 2026

Machine: 4 cores (x86-64), 15 GB of memory, no swap, a cloud container with nothing else running. Rust 1.99.1 with its
default linker, solidcore's own dev profile, incremental. Rattle is the pinned compiler, `--unproved`.

`tools/bench/compile --runs 5` builds the same small program on `solidcore-numerics`, `cad-values`, `cad-mesh` and
`cad-geom`: 27,900 lines of code, and 17,600 of tests. Cargo builds the pinned Rust source, and Rattle the ported one. The two take
turns. Every edit changes one line, and the program that results is run to see the change. The edits were chosen before
anything was timed: two in the largest crate, two in the one that all others use.

Medians of 5 runs, or of 6 for edits, in seconds. Raw numbers: [`bench/phase0-compile.json`](bench/phase0-compile.json).

| | `cargo build` | Rattle, started afresh | Rattle, kept running | Against Cargo | `cargo check` |
|---|--:|--:|--:|--:|--:|
| Body edit in `cad-geom` | 1.195 | 0.329 | 0.064 | 3.6 and 19 times | 0.637 |
| Signature edit in `cad-geom` | 1.217 | 0.319 | 0.074 | 3.8 and 16 times | 0.653 |
| Body edit in `cad-values` | 2.052 | 0.315 | 0.051 | 6.5 and 40 times | 1.443 |
| Signature edit in `cad-values` | 2.133 | 0.330 | 0.064 | 6.5 and 33 times | 1.490 |
| Cold debug build | 14.195 | 0.331 | | 43 times | 9.135 |
| Cold, with other people's crates built already | 10.557 | 0.331 | | 32 times | |
| Cold optimised build | 21.598 | 0.670 | | 32 times | |

"Started afresh" is `tools/rk build`, which compiles everything again from the source each time and keeps nothing. "Kept
running" is `tools/rk watch`.

| Peak memory, in MB | `cargo build` | Rattle, started afresh | Rattle, kept running | `cargo check` |
|---|--:|--:|--:|--:|
| Edits | 554 | 200 | 498 | |
| Cold debug build | 739 | 190 | | 641 |
| Cold optimised build | 770 | 278 | | |

### Tests

After the same body edit in `cad-geom`, until its test programs are built, and then the time to run its 510 tests:

| | Build | Against Cargo | Run | Peak memory |
|---|--:|--:|--:|--:|
| `cargo test` | 1.791 | | 8.770 | |
| `tools/rk quick --watch` | 0.07 | 25 times | 3.1 | |
| `tools/rk quick` | 0.85 | 2.1 times | 3.1 | |
| `tools/rk test` | 1.573 | 1.1 times | 3.886 | |

`tools/rk test` runs the compiler's own steps for tests, which read `cad-geom` six times. `rattle build` takes no tests, so
`tools/rk quick` gives it a copy of the crate in which they are ordinary functions. It was written after the first
measurements. Its times are the medians of 6 edits (`--watch`) and of 3, taken by hand and not by `tools/bench/compile`. Both
commands pass and ignore the same tests.

### What the comparison leaves out

- `rattle build` checks the types and borrows of all code, but writes machine code only for what the program reaches. `cargo build`
  writes it for all. The test programs reach nearly all of it, so the table above shows both ends.
- The Rust crates use serde's derives and the real `libm`. The ported ones have the derives written out. Third-party crates
  are built once, so they don't count in the edits.

## How it grows

`tools/bench/scale` puts many copies of `cad-geom`, 23,490 lines each, under one program. Without tests and `goldens`, solidcore
has 1.18 million lines, which is 50 copies. Medians of 4 edits; one cold build. Raw numbers:
[`bench/phase0-scale.json`](bench/phase0-scale.json).

| Copies | Lines | Build | Rattle, afresh | Rattle, kept running | `cargo build` |
|--:|--:|---|--:|--:|--:|
| 1 | 23,000 | edit in one copy | 0.38 s, 0.2 GB | 0.08 s, 0.5 GB | 1.65 s, 0.4 GB |
| | | edit in `cad-values` | 0.39 s | 0.06 s | 2.78 s, 0.5 GB |
| | | cold | 0.36 s | | 18.4 s, 0.7 GB |
| 10 | 235,000 | edit in one copy | 1.53 s, 0.5 GB | 0.18 s, 1.3 GB | 2.05 s, 1.3 GB |
| | | edit in `cad-values` | 1.63 s | 0.17 s | 6.18 s, 1.4 GB |
| | | cold | 1.53 s | | 47.1 s, 2.1 GB |
| 25 | 587,000 | edit in one copy | 3.27 s, 0.8 GB | 0.39 s, 2.4 GB | |
| | | edit in `cad-values` | 3.34 s | 0.39 s | |
| | | cold | 3.35 s | | |
| 50 | 1,175,000 | edit in one copy | 7.95 s, 1.3 GB | 0.89 s, 4.4 GB | *about 4 s* |
| | | edit in `cad-values` | 7.15 s | 0.85 s | *about 21 s* |
| | | cold | 6.42 s | | *about 175 s* |

Cargo's numbers for 50 copies are straight lines through those for 1, 5 and 10, not measurements.

**What follows for the full kernel:**

- Kept running, Rattle should take under a second for an edit anywhere, 4 times faster than Cargo for one at the top of the
  graph and 25 times for one at the bottom. It needs some 4 to 5 GB of memory.
- Started afresh, it reads everything again, so its time grows with all of the code. At full size it takes about 7 s, **slower
  than Cargo for an edit near the top.** So `rk watch` and `rk quick --watch` are the daily loop, and most work should be on a
  program that needs only some of the crates.
- Copies of one crate say nothing about code that is harder to compile. `solidcore-kernel` has more generic code, and is one
  crate of 679,000 lines until Phase 2 cuts it. The estimate has to be measured again there.

## The whole kernel, 25 and 26 December 2026

`tools/bench/whole` times the real thing: `apps/step-mesh`, which links the kernel and all that stands on it, 76 crates. Cargo builds
solidcore as it is laid out, with its kernel in one crate, and Rattle the ported crates, where it is cut into 21. Both are debug
builds on the machine above with nothing else running. Each edit changes one line, and the program that results is run to see
the change. Medians of 3 edits in Cargo and 6 in Rattle, in seconds; one build from nothing. Raw numbers:
[`bench/whole.json`](bench/whole.json).

| | `cargo build` | Rattle, started afresh | Rattle, kept running | Cargo against Rattle | `cargo check` |
|---|--:|--:|--:|--:|--:|
| All from nothing | 346.3 | 16.9 |  | 21 times |  |
| Body edit in the kernel | 67.5 | 15.3 | 0.03 | 4.4 and 2,600 times | 34.5 |
| Signature edit in the kernel | 71.0 | 15.0 | 1.17 | 4.7 and 61 times | 35.7 |
| Body edit in `solidcore-tess` | 8.5 | 14.6 | 0.02 | 0.6 and 380 times | 0.8 |
| Body edit in the program | 5.9 | 14.8 | 0.01 | 0.4 and 440 times | 0.2 |
| Peak memory, body edit in the kernel | 6.5 GB | 1.8 GB | 5.8 GB | | |

- **Kept running, Rattle has the program ready 0.01 to 0.03 s after an edit in a function's body, wherever that is,** and in 1.2 s after
  one in a signature. `rk watch` and `rk quick --watch` work that way.
- Started afresh, it reads all of the code each time, in about 15 s. That is slower than Cargo for an edit near the top.
- Rattle's numbers are of 26 December, on the crates whose parts show only what is their own (rule 18). Cargo's are of the day before. By turns with the
  new crates, the ones before take 16.8 s where the new ones take 17.1 s.
- Until then this table said 1.1 to 1.3 s for body edits with Rattle kept running. The benchmark deleted the program before each build, to know that it
  was new, so Rattle had to write all of it again. In daily work it changes the program where it is. What the program prints shows that it is new.
  `tools/bench/compile`, for the four crates above, still deletes it.
- The edits in the kernel were chosen before anything was timed. The one in `solidcore-tess` first halved a limit that has no effect on the
  mesh of the file that is read, so nothing showed that the program was new. It now divides the limit by 20, on the same line. The one in a signature
  doesn't change what the program does, so there only Rattle's own answer says that it was built.

# Run times

`tools/bench/run`, 25 December 2026, on the machine above with nothing else running. Both programs are optimised: rustc at
opt-level 3 without debug assertions, Rattle with `-O`. They compile the same files, do the same work by turns, and give the
same result. Each runs on one core, 5 times, and the numbers are the processor's seconds. The goal of Phase 5 is at most 1.5
times as long as Rust. Raw numbers: [`bench/run.json`](bench/run.json).

| Work | Rust, median | Rattle, median | Rattle against Rust | The same, by the fastest run of each |
|---|--:|--:|--:|--:|
| `blend.fillet_corner_p3` | 19.73 | 23.45 | 1.19 | 1.18 |
| `blend.fillet_geom_p6` | 15.50 | 16.73 | 1.08 | 1.29 |
| `boolean.merge_p3` | 1.67 | 1.84 | 1.10 | 1.10 |
| `boolean.topology_intersector_p1` | 27.22 | 28.73 | 1.06 | 1.12 |
| `heal.stitch_p1` | 12.08 | 12.84 | 1.06 | 1.19 |
| `intersect.curve_class_p1` | 92.64 | 107.86 | 1.16 | 1.21 |
| `intersect.surface_intersector_p5` | 7.60 | 9.30 | 1.22 | 1.25 |
| `offset.offset_executive_p1` | 6.20 | 7.31 | 1.18 | 1.20 |
| `primitive.primitive_creation_p2` | 8.58 | 11.33 | 1.32 | 1.13 |
| `query.brep` | 13.56 | 16.04 | 1.18 | 1.22 |
| `query.edge` | 19.55 | 20.68 | 1.06 | 1.15 |
| `surface.offset_surface` | 101.32 | 113.50 | 1.12 | 1.15 |
| `weld-neck-flange` | 0.51 | 0.68 | 1.32 | 1.09 |
| `nozzle-junction` | 2.97 | 3.00 | 1.01 | 1.08 |
| **Geometric mean** | | | **1.14** | **1.17** |

The goal is reached for each of the 14. The machine is a virtual one and unsteady: between the fastest and the slowest of 5 runs
of one program lies a factor of 1.2 to 1.7, so a single number is good to a tenth or two at best. The fastest runs are the
steadier comparison.
