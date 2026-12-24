<!-- The first section is this project's. The rest is solidcore's ATTRIBUTION.md at the pinned commit, unchanged. -->

# Attribution of solidcore-rattle

solidcore-rattle is a port of [solidcore](https://github.com/tangency-labs/solidcore), at commit
`ba0ef9549e5269b61e84cc9f8460c0ffb32b916f`, from Rust to Rattle. solidcore is licensed under the Apache
License, Version 2.0, and so is this port ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Links in the text
below that name solidcore's own files lead to its repository.

This is an independent project, not an official one of solidcore, NVIDIA or Anthropic.

| Part | Origin | Licence |
|---|---|---|
| `crates/` | solidcore, rewritten by `tools/port` | Apache-2.0 |
| `support/libm` | the Rust crate `libm` 0.2.16, reduced to the `f64` functions that solidcore uses | MIT |
| `support/spade`, `support/robust` | the Rust crates `spade` 2.15.1 and `robust` 1.2.0, reduced and changed as `support/spade/README.md` says | MIT or Apache-2.0 |
| `support/unstable` | ported from the Rust standard library 1.99.1 (`core::slice::sort`), into safe code | Apache-2.0 or MIT |
| `support/caught`, `support/process`, `support/rayon`, `support/flate2` | written for this project; `rayon` and `flate2` have the interfaces of the parts of the Rust crates of those names that solidcore uses | Apache-2.0 |
| `support/serde`, `support/serde_json` | written for this project, after the interfaces of `serde` and `serde_json`; the trait signatures, the tagged serializer and the `json!` macro follow their source | Apache-2.0 (the originals are MIT or Apache-2.0) |
| `tools/`, `scripts/`, `docs/`, `patches/` | written for this project | Apache-2.0 |

# Attribution

solidcore is a Rust port of **SMLib**, the NURBS B-rep solid modeling kernel by
NVIDIA, published as part of USD BRep:

- Repository: <https://github.com/NVIDIA-Omniverse/usd-brep>
- Pinned release: v1.0.1, commit `3fd5b95` (`scripts/upstream-pin.env`; ported from
  `c9c5979` up to the move to v1.0.1)
- Licence: Apache License, Version 2.0 (see [`LICENSE`](LICENSE), copied verbatim
  from upstream, and [`NOTICE`](NOTICE))
- Copyright: (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES

solidcore is an independent project. It is not affiliated with or endorsed by
NVIDIA, and "SMLib" and "NVIDIA" are used here only to identify the origin of the
code, not as branding.

## Upstream material used

Only these upstream paths are read, ported or exercised:

| Upstream path                  | Use                                                    |
|--------------------------------|--------------------------------------------------------|
| `source/SMLib/`                | Kernel being ported (geometry, topology, algorithms)   |
| `source/SM_API/`               | High-level API being ported; reference for public ops  |
| `tests/SM_API_test/`           | Reference tests; source of unit cases                 |
| `tests/prog_test/`             | Reference tests; source of unit cases                 |
| `TestFiles/pt_TestFiles/`      | Test fixtures                                          |
| `AGENTS.md`, `.agents/`        | Upstream developer documentation (OCCT/USD files excluded) |
| `LICENSE`, `THIRD_PARTY_NOTICES.md` | Licence text and notices                          |

The upstream sources are read, never built or linked: a local clone that is never
committed (`upstream/` is gitignored), also the source of the `TestFiles` fixtures.

## Upstream material not used

The following upstream layers are **not** read, ported, built or linked:

- OCCT translation: `source/OCCT_BREP_IMPORT`, `source/OCCT_BREP_EXPORT`,
  `TestFiles/occt_breps*`
- USD / Hydra integration: `source/SM_API_USD`, `source/BREP_SM_USD`,
  `source/BREP_USD_DATA`, `source/HYDRA_USD_BREP`, `source/USD_BREP_UTILS`,
  `source/schema`, `TestFiles/usd_TestFiles`
- Python bindings and tooling: `source/SmPyLib`, `source/SmPyDevLib`, `tools/`
- Proposals: `proposals/`

No GPL/LGPL code is used anywhere in solidcore.

## Per-file provenance

Every ported Rust file begins with a header naming the upstream source file(s) it
derives from and a table mapping its Rust items to upstream names (see
[`docs/agent-style.md`](https://github.com/tangency-labs/solidcore/blob/main/docs/agent-style.md#file-header)).

## Test corpora

These are fetched at run time (never committed) and used only by the goldens crate's
`--ssi-corpus` correctness report (`crates/goldens/README.md`).

### ssi-corpus

- Repository: <https://github.com/jyviko/ssi-corpus> (fetched by
  `scripts/fetch-ssi-corpus.sh` into the gitignored `corpus/ssi/`)
- Pinned commit: `b04c8a6`
- Author: Iraklis Kourtis (jyviko), published for solidcore in
  [issue #17](https://github.com/tangency-labs/solidcore/issues/17)
- Licence: MIT OR Apache-2.0
- Copyright: (c) 2026 SolidCraft contributors
- Use: 119 surface/surface intersection cases with exact ground truth. The scorer in
  `crates/goldens/src/ssi/` (`score.rs`, `polyset.rs`, `geom.rs`) is ported from the
  corpus' `scoring/score.py` and `scoring/ssi_geom.py`, and `crates/goldens/src/ssi/kernel.rs`
  samples intersections as its `runner/ssi_runner.cpp` does; each of those files says so in
  its header. The truth generators are not ported.

### Yang, Jia & Yan (2023)

- Yang, Jia and Yan, "Topology Guaranteed B-Spline Surface/Surface Intersection",
  *ACM Transactions on Graphics* 42(6), Article 211, 2023. Licence: CC-BY.
- Use: the corpus' 25 `y23_*` cases come from this paper (its published data, or surface
  pairs reconstructed from its figures); each such case cites it in its `source` field.
