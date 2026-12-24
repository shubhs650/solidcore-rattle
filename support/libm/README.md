# libm, reduced

The `f64` functions of the Rust crate [`libm`](https://crates.io/crates/libm) 0.2.16 that `cad_geom::det` calls.
solidcore uses them so that a model has the same bits on every platform, so this copy has to give those bits too.

What was changed:

- `f32`, `f16` and `f128` functions, and those that solidcore doesn't call, are gone.
- The crate's generic versions are written out for `f64`, with the same constants and the same order of operations.
- `fma`, `sqrt` and `fabs` are the processor's instructions, by way of `std`. IEEE 754 fixes their results.
- Code that picks an implementation for each architecture is gone.

How it was checked: under `rustc`, each function gave the same bits as the crate itself for 3,000,000 inputs, spread over
all exponents, with infinities, NaNs and subnormal numbers among them. Its 23 tests, with fixed values,
run under Rattle.

The licence is MIT, in `LICENSE.txt`.
