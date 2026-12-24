<!-- SPDX-License-Identifier: Apache-2.0 -->

# What the Rattle compiler supports

The pinned compiler, tried on what solidcore uses. Each probe is a small program in `tools/probes/src` that
`tools/probes/run` compiles with `rustc` 1.99.1 and with `rattle build --unproved`, runs, and compares. Run it again
after a change of compiler. The table is what `tools/probes/run --table` prints.

**Same** means that both programs print the same and end alike, **differs** that they don't, and **refused** that Rattle
doesn't compile it. No probe was miscompiled: each difference is one that Rust leaves open or that Rattle documents.


## What to do about the gaps

| Gap | Where solidcore meets it | Direction |
|---|---|---|
| A panic ends the process, so `catch_unwind` never returns an error | 29 places in code, in `solidcore-ops`, `solidcore-kernel`, `solidcore-par`, `solidcore-tess` and `solidcore-offset` | Return errors. Where a batch isolates its cases, give each a process |
| A panic's exit status is that of SIGILL, not 101 | tests that expect a panic | `tools/rk` and the harness know both |
| `HashMap`'s order is the same on each run, in place of a random one | none may depend on it, or the Rust version would vary too | nothing to do |
| `sort_unstable_by`, `…_by_key` and `select_nth_unstable…` leave equal elements in another order than Rust's | 27 and 5 places in code | Look at each. Where equal elements can be told apart and the order reaches a result, use a port of Rust's algorithm. `sort_unstable` of whole values is safe, and `sort_by` gives the same order |
| `std`'s `sin`, `exp` and so on give other last bits | about 20 calls outside `det`, mostly for estimates | A rule that sends them to `det` would change the Rust version's bits, so treat each as a named case |
| `powi` gives the same bits for all that were tried | `det::powi` is solidcore's own | nothing to do |
| The sign of a NaN that is folded at compile time, or that `%` by zero gives | only results that aren't finite | the harness compares such bits, and found no case in four crates |
| No `include_bytes!` | 99 places, all in tests | a rule that reads the file when the test runs |
| `include_str!` needs a literal path | 75 places in tests; some use `concat!` | a rule that writes the path out |
| No `std::process::Command` | `xtask`, and 4 tests | `xtask` isn't ported |
| No `str`, `[T]` or `dyn` as a type parameter, even with `?Sized` | 292 mentions of `?Sized` outside `goldens`, most of them bounds that only take sized types | a rule for each shape, in Phase 2 |
| No closure that returns an iterator which borrows from its argument | 1 place so far | a patch |
| `include!(concat!(env!("OUT_DIR"), …))` and build scripts | `solidcore-kernel`, `goldens` | the port tool writes the file |
| Tests can't read each other's thread, so `#[test]`s share nothing | none so far | nothing to do |

## Differences that show no error

From `rattle/tests/dialect/README.md` in the toolchain, those that can reach a kernel's results:

- A derived `partial_cmp` calls `cmp`, so a written `Ord` decides it.
- Collecting into a `BTreeMap` or a `BTreeSet` drops duplicates by `cmp`.
- A derived `Hash` feeds a variant's position as a `usize`, so a hash that is stored or printed differs. Hashes from
  solidcore's own `cad_geom::hash` are fed by hand, and agree.
- An enum can have another size, so a function that reports `size_of` differs. `cad_mesh::plan::TessPlan::heap_bytes`
  is the one case so far, and `tools/parity/accepted.json` names it.
- A method that Rattle's library adds, such as `try_push` or `close`, comes before a trait's method of that name.
- `clone` on a type that lacks `Clone` copies the reference.
- `{:?}` of `PhantomData<T>` prints no type.

## Building

- `rattle build --unproved` type checks and borrow checks **all** code, as `cargo check` does, but writes machine code only
  for what the program reaches. `cargo build` writes it for all.
- `--watch` and `--incremental` keep the compiler running, and redo only what changed.
- Tests need the compiler's separate steps, which `tools/rk test` runs.
- Running out of stack ends a process with SIGTRAP; `rustc`'s ends with SIGABRT.
