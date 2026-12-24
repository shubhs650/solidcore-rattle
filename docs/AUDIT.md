<!-- SPDX-License-Identifier: Apache-2.0 -->

# Audit of the pinned source

What solidcore at `ba0ef9549e52` holds, counted by `tools/port/target/release/port audit`. It reads each file as
the compiler does, following `mod` and `#[path]` from each crate's targets, so comments, texts and files that
nothing compiles don't count. A crate's tests are its test targets and its `#[cfg(test)]` items.

## What matters for the port

- **1.18 million lines of code, and 0.83 million of tests,** outside `goldens`. `solidcore-kernel` holds 57% of
  the code. `goldens`, the harness for golden units, holds another 0.4 million.
- **serde is small outside `goldens`.** Of about 2,900 `#[serde(…)]` attributes, 116 are in the 32 other crates
  and 2,810 in `goldens`. The same goes for the derives: 181 of 1,476 `Serialize`. So the rules written in
  Phase 0, tested on `cad-values`, which has 66 of the 106 attributes in code, cover most of what the kernel needs.
- **Panics are caught in 29 places,** in five crates. Rattle can't catch one, so each has to return an error or
  move its case to a process of its own. This is the one construct that needs design and not a rule.
- **No `unsafe` and no `async`** anywhere.
- **Four third-party crates reach the kernel:** `serde`, `thiserror`, `spade` and `rayon`, and `libm` through
  `cad-geom`. The rest serve tests, diagnostics or an importer.
- **Two crates have build scripts,** `solidcore-kernel` and `goldens`. Both write a list from the names of files
  in a folder, so the port tool can write the same text.
- **`solidcore-kernel` is one crate with modules that use each other.** Upstream's own list,
  `scripts/ci/layer-violations.tsv`, has 233 references from a module to one that is planned for the same or a
  higher layer. `layers.toml` gives each module its planned crate.

## Dependencies outside the workspace

| Crate | Used by | What for | Direction |
|---|---|---|---|
| `serde`, `serde_json` | 8 crates, `goldens` and two tools | the record's wire format, values, golden files | `support/serde`, `support/serde_json`: done, for what the Phase 0 crates use |
| `thiserror` | 7 crates | `Display`, `Error`, `From` | a rule of `tools/port` writes the impls: done |
| `libm` | `cad-geom`'s `det` | every transcendental function | `support/libm`: done |
| `spade` | `solidcore-tess`, `solidcore-meshfit` (`solidcore-kernel` lists it and doesn't use it) | constrained Delaunay | port the part used, with its `robust` predicates, in Phase 1 |
| `rayon` | `solidcore-kernel::beside`, `solidcore-tess` | a pool of threads | scoped threads of std, or `solidcore-par` |
| `flate2`, `miniz_oxide` | tests of 5 crates, `diagnostics` | packed fixtures | unpack fixtures when the tree is generated |
| `cadmpeg-ir` | `solidcore-cadir` | an importer of another project's format | not needed for any phase's gate; left out until asked for |

## Crates, by size

Lines hold at least one token, so blank lines and comments are left out.

| Crate | Lines | Lines of tests | `#[test]` | Depends on |
|---|--:|--:|--:|---|
| `cad-geom` | 23,490 | 15,225 | 510 | cad-mesh, cad-values, libm, serde, solidcore-numerics |
| `cad-mesh` | 478 | 234 | 7 | cad-values, serde |
| `cad-refusals` | 125 | 109 | 2 | thiserror |
| `cad-values` | 3,895 | 2,155 | 50 | serde |
| `diagnostics` | 833 | 93 | 5 | miniz_oxide, serde_json, solidcore, solidcore-convert, solidcore-tess |
| `goldens` | 325,279 | 70,428 | 1,165 | serde, serde_json, solidcore, solidcore-record, solidcore-ssi, solidcore-step-export |
| `solidcore` | 19 | 173,114 | 2,902 | solidcore-blend, solidcore-deform, solidcore-develop, solidcore-faceted, solidcore-forms, solidcore-hlr, solidcore-kernel, solidcore-local, solidcore-meshfit, solidcore-numerics, solidcore-offset, solidcore-sweep, solidcore-threads |
| `solidcore-blend` | 171,879 | 42,843 | 1,023 | solidcore-kernel, solidcore-sweep, solidcore-weld-values |
| `solidcore-cadir` | 2,953 | 4,077 | 66 | cadmpeg-ir, solidcore, solidcore-ops, solidcore-record, solidcore-step |
| `solidcore-convert` | 3,630 | 3,797 | 45 | solidcore, solidcore-record |
| `solidcore-deform` | 3,219 | 791 | 15 | solidcore-kernel |
| `solidcore-develop` | 5,433 | 4,126 | 144 | solidcore-kernel |
| `solidcore-faceted` | 10,769 | 7,177 | 235 | cad-geom, solidcore-kernel, thiserror |
| `solidcore-failure` | 479 | 599 | 9 |  |
| `solidcore-forms` | 6,918 | 4,868 | 165 | cad-geom, cad-values, solidcore-kernel |
| `solidcore-hlr` | 9,240 | 8,384 | 141 | serde, solidcore-kernel, thiserror |
| `solidcore-kernel` | 678,683 | 296,308 | 7,538 | cad-geom, cad-refusals, cad-values, serde, solidcore-failure, solidcore-nurbs, solidcore-par, solidcore-weld-values, spade, thiserror, rayon |
| `solidcore-local` | 706 | 461 | 19 | solidcore-kernel |
| `solidcore-meshfit` | 4,075 | 3,015 | 57 | solidcore-faceted, solidcore-kernel, spade |
| `solidcore-numerics` | 43 | 0 | 0 |  |
| `solidcore-nurbs` | 9,737 | 3,831 | 117 | cad-geom, cad-values, solidcore-numerics, solidcore-par, thiserror |
| `solidcore-offset` | 79,121 | 23,050 | 569 | solidcore-blend, solidcore-kernel, solidcore-sweep |
| `solidcore-ops` | 61,711 | 156,619 | 3,129 | cad-geom, cad-refusals, serde, solidcore, solidcore-convert, solidcore-failure, solidcore-nurbs, solidcore-record, solidcore-weld-values |
| `solidcore-par` | 138 | 68 | 5 |  |
| `solidcore-record` | 7,353 | 4,728 | 106 | cad-values, serde, serde_json, thiserror |
| `solidcore-ssi` | 13,253 | 4,890 | 89 | cad-geom, solidcore |
| `solidcore-step` | 17,723 | 17,342 | 440 | solidcore, solidcore-convert, solidcore-nurbs, solidcore-ops, solidcore-record |
| `solidcore-step-export` | 3,752 | 3,161 | 61 | solidcore, solidcore-record |
| `solidcore-sweep` | 30,855 | 19,304 | 437 | cad-geom, cad-values, solidcore-kernel |
| `solidcore-tess` | 13,947 | 7,889 | 207 | cad-geom, cad-mesh, serde, solidcore, solidcore-convert, solidcore-par, solidcore-record, spade, thiserror, rayon |
| `solidcore-threads` | 17,981 | 22,621 | 450 | solidcore-kernel |
| `solidcore-weld-values` | 131 | 0 | 0 |  |
| `xtask` | 1,371 | 468 | 38 | serde_json |
| **All but `goldens`** | **1,183,940** | **831,347** | **18,581** | |

## Constructs

| Construct | Code | Tests | `goldens` | Crates whose code has it |
|---|--:|--:|--:|---|
| `#[serde(…)]` | 106 | 10 | 2,810 | cad-values 66, solidcore-record 15, solidcore-kernel 13, cad-mesh 5, cad-geom 4, 1 more |
| `thiserror`'s `#[error]` | 109 | 0 | 0 | solidcore-kernel 63, solidcore-faceted 16, solidcore-record 10, cad-refusals 8, solidcore-hlr 5, 2 more |
| `libm::` | 28 | 0 | 0 | cad-geom 28 |
| `spade::` | 16 | 0 | 0 | solidcore-tess 11, solidcore-meshfit 5 |
| `rayon` | 12 | 1 | 0 | solidcore-tess 6, solidcore-kernel 6 |
| `flate2` and `miniz_oxide` | 1 | 44 | 0 | diagnostics 1 |
| `catch_unwind` | 29 | 26 | 13 | solidcore-ops 12, solidcore-kernel 9, solidcore-par 6, solidcore-tess 1, solidcore-offset 1 |
| `resume_unwind` | 17 | 1 | 0 | solidcore-ops 9, solidcore-kernel 7, solidcore-offset 1 |
| `set_hook`, `take_hook` | 0 | 4 | 3 |  |
| `thread_local!` | 25 | 36 | 13 | solidcore-ops 12, solidcore-kernel 9, solidcore-blend 2, solidcore-tess 1, solidcore-sweep 1 |
| `OnceLock::new` | 37 | 3 | 2 | solidcore-kernel 28, solidcore-deform 3, solidcore-tess 2, solidcore-par 2, solidcore-ops 1, 1 more |
| `LazyLock::new` | 1 | 0 | 0 | solidcore-kernel 1 |
| `thread::scope` | 5 | 9 | 1 | solidcore-ops 3, solidcore-par 2 |
| `thread::spawn`, `thread::Builder` | 5 | 42 | 9 | solidcore-par 2, solidcore-ops 2, solidcore-kernel 1 |
| `dyn` | 1,229 | 274 | 112 | solidcore-kernel 656, solidcore-blend 284, solidcore-offset 97, solidcore-tess 28, solidcore-hlr 26, 13 more |
| `macro_rules!` | 44 | 7 | 47 | solidcore-kernel 29, solidcore-ops 5, solidcore-blend 3, solidcore-threads 2, solidcore-tess 1, 4 more |
| `HashMap` | 499 | 131 | 3 | solidcore-faceted 123, solidcore-step 110, solidcore-kernel 64, solidcore-tess 48, solidcore-cadir 48, 12 more |
| `HashSet` | 176 | 30 | 0 | solidcore-step 48, solidcore-ops 34, solidcore-kernel 28, solidcore-faceted 13, solidcore-cadir 13, 8 more |
| `BTreeMap` | 1,463 | 297 | 429 | solidcore-kernel 524, solidcore-offset 242, solidcore-blend 167, solidcore-ops 112, solidcore-forms 51, 15 more |
| `BTreeSet` | 1,080 | 258 | 67 | solidcore-kernel 377, solidcore-offset 309, solidcore-blend 136, solidcore-ops 50, solidcore-faceted 49, 14 more |
| `sort_unstable` | 167 | 198 | 22 | solidcore-kernel 32, solidcore-tess 25, solidcore-ops 20, solidcore-faceted 18, solidcore-offset 17, 11 more |
| `sort_unstable_by`, `…_by_key` | 27 | 4 | 1 | solidcore-tess 8, solidcore-kernel 6, solidcore-blend 5, solidcore-offset 3, solidcore-faceted 2, 3 more |
| `select_nth_unstable…` | 5 | 0 | 0 | cad-geom 2, solidcore-nurbs 1, solidcore-kernel 1, solidcore-faceted 1 |
| `size_of` | 81 | 87 | 0 | solidcore-hlr 34, solidcore-kernel 21, cad-values 8, solidcore-ops 7, solidcore-sweep 5, 4 more |
| `include_str!` | 0 | 75 | 44 |  |
| `include_bytes!` | 0 | 99 | 2 |  |
| `env!`, `option_env!` | 3 | 153 | 37 | xtask 2, solidcore-kernel 1 |
| `Command` | 3 | 4 | 5 | xtask 3 |
| `const N: usize` parameters | 433 | 101 | 149 | solidcore-kernel 250, solidcore-blend 36, solidcore-offset 24, solidcore-threads 17, solidcore-ssi 16, 15 more |
| `unsafe` | 0 | 0 | 0 |  |
| `async` | 0 | 0 | 0 |  |
| `#[test]` | 9 | 18,572 | 1,165 | solidcore-kernel 9 |
| `#[ignore]` | 0 | 99 | 55 |  |
| `#[should_panic]` | 0 | 30 | 3 |  |
| `derive(Serialize)` | 181 | 2 | 1,293 | cad-values 106, solidcore-kernel 43, solidcore-record 15, cad-geom 7, solidcore-hlr 6, 2 more |
| `derive(Deserialize)` | 171 | 10 | 1,314 | cad-values 106, solidcore-kernel 43, solidcore-record 15, cad-geom 6, cad-mesh 1 |
| `derive(Error)` | 21 | 0 | 0 | solidcore-kernel 11, solidcore-faceted 4, solidcore-record 2, solidcore-tess 1, solidcore-nurbs 1, 2 more |
| `derive(Debug)` | 4,459 | 255 | 1,613 | solidcore-kernel 2419, solidcore-ops 407, solidcore-blend 387, solidcore-threads 200, solidcore-offset 165, 23 more |
| `derive(Clone)` | 4,509 | 230 | 1,611 | solidcore-kernel 2385, solidcore-ops 407, solidcore-blend 394, solidcore-threads 201, solidcore-offset 186, 24 more |
| `derive(Copy)` | 3,056 | 169 | 346 | solidcore-kernel 1655, solidcore-blend 278, solidcore-ops 260, solidcore-threads 189, cad-geom 123, 24 more |
| `derive(PartialEq)` | 3,166 | 137 | 267 | solidcore-kernel 1652, solidcore-ops 351, solidcore-blend 208, solidcore-threads 194, cad-geom 120, 23 more |
| `derive(Eq)` | 1,195 | 34 | 125 | solidcore-kernel 636, solidcore-threads 124, solidcore-ops 92, solidcore-blend 78, solidcore-offset 57, 20 more |
| `derive(PartialOrd)` | 162 | 10 | 8 | solidcore-kernel 70, solidcore-threads 47, solidcore-offset 12, solidcore-blend 10, cad-values 6, 7 more |
| `derive(Ord)` | 162 | 10 | 8 | solidcore-kernel 70, solidcore-threads 47, solidcore-offset 12, solidcore-blend 10, cad-values 6, 7 more |
| `derive(Hash)` | 317 | 1 | 1 | solidcore-kernel 150, solidcore-threads 107, cad-values 26, solidcore-ops 8, solidcore-offset 7, 5 more |
| `derive(Default)` | 657 | 35 | 78 | solidcore-kernel 443, solidcore-blend 51, solidcore-ops 39, cad-geom 23, solidcore-offset 18, 18 more |
