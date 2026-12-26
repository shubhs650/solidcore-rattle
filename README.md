# solidcore-rattle

A port of the [solidcore](https://github.com/tangency-labs/solidcore) B-rep solid modelling kernel from Rust to the
Rattle language. It is under way: [`STATUS.md`](STATUS.md) says what works today, and [`docs/PLAN.md`](docs/PLAN.md) where
it is going.

This is an independent project. It isn't an official one of solidcore, NVIDIA or Anthropic. The Rattle compiler is a
research preview, and crates that `docs/PROOF-STATUS.md` calls unproved have only been tested.

```sh
scripts/setup.sh --oracle      # the pinned compiler and the pinned Rust source, outside this folder
tools/rk test                  # build and run every test
```

It needs x86-64 Linux with AVX2, BMI2 and FMA. [`docs/USING.md`](docs/USING.md) says how a program of your own uses the kernel.

| Folder | What it holds |
|---|---|
| `crates/` | the ported crates, written by `tools/port` from the pinned source and never edited by hand |
| `apps/step-mesh` | a program and library of this project: from STEP to B-rep records and closed second-order surface meshes for finite elements |
| `examples/mesher` | a program in a folder of its own that uses the kernel |
| `contracts/` | what functions promise beyond memory safety, and the proofs of it; `tools/port` puts them into `crates/` |
| `patches/` | the few changes that no rule covers |
| `support/` | what replaces third-party crates, such as `serde`, `libm`, `spade` and `rayon` |
| `tools/` | `port` writes the tree, `rk` builds and tests it, `parity` compares it with the Rust version, `probes` tries the compiler, `bench` times builds and programs |
| `docs/` | the plan, the audit, the rules, the decisions and the measurements |

Licence: Apache-2.0, as solidcore; see [`LICENSE`](LICENSE), [`NOTICE`](NOTICE) and [`ATTRIBUTION.md`](ATTRIBUTION.md).
`support/libm` is under the MIT licence.
