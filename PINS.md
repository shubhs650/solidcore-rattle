# Pinned inputs

| Input | Version |
|---|---|
| solidcore, the source of the port and the oracle | <https://github.com/tangency-labs/solidcore> at `ba0ef9549e5269b61e84cc9f8460c0ffb32b916f` |
| Rattle compiler, prebuilt | <https://github.com/Decryptu/rattle-prebuilt>, release archive `rattle-bootstrapped.tar.zst` |
| SHA-256 of that archive | `90d6f508b55c08c34d7ed2f948891975eb593b5cfc6d047a7a9200d4191fb03c` |
| What it was built from | `anthropics/rattle` at `3237c1496bb7566637d2bacf51c67d8c984d4e56` |
| Rust, for the oracle and `tools/port` | 1.99.1 (`rust-toolchain.toml` of the pinned solidcore) |
| usd-brep, whose `TestFiles` solidcore's tests read | <https://github.com/NVIDIA-Omniverse/usd-brep> at `3fd5b9548d19aa8c12c29bc9637a96d42a06f8a5` |
| `libm`, which `support/libm` is reduced from | 0.2.16 |

`scripts/setup.sh` fetches the compiler and refuses an archive with another hash; `scripts/setup.sh --oracle`
also fetches solidcore and the test files of usd-brep. They go to `~/.cache/solidcore-rattle`, or to `$SOLIDCORE_RATTLE_STORE`, never into
this repository. The compiler is never built from source here.

The compiler is an unofficial build of a research preview. It needs x86-64 Linux with AVX2, BMI2 and FMA.

To move to a newer solidcore, change the commit here and in `scripts/setup.sh`, then run
`tools/port/target/release/port generate`; `docs/PORTING-RULES.md` says what may need a new rule.
