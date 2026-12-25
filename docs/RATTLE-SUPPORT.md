<!-- SPDX-License-Identifier: Apache-2.0 -->

# What the Rattle compiler supports

The pinned compiler, tried on what solidcore uses. Each probe is a small program in `tools/probes/src` that
`tools/probes/run` compiles with `rustc` 1.99.1 and with `rattle build --unproved`, runs, and compares. Run it again
after a change of compiler. The table is what `tools/probes/run --table` prints.

**Same** means that both programs print the same and end alike, **differs** that they don't, and **refused** that Rattle
doesn't compile it. No probe was miscompiled: each difference is one that Rust leaves open or that Rattle documents.

| Probe | What it uses | Result |
|---|---|---|
| [`borrowing_closure`](../tools/probes/src/borrowing_closure.rs) | A closure that returns an iterator which borrows from its argument, and passes it to `Option::map` | refused |
| [`catch_unwind`](../tools/probes/src/catch_unwind.rs) | `catch_unwind` around a panic | differs |
| [`child_process`](../tools/probes/src/child_process.rs) | `std::process::Command` | refused |
| [`collections`](../tools/probes/src/collections.rs) | `BTreeMap`, `BTreeSet`, `HashMap`, `VecDeque`, `BinaryHeap` and their entry and range methods | same |
| [`constant_nan`](../tools/probes/src/constant_nan.rs) | The sign of a NaN that the compiler computes | differs |
| [`consts`](../tools/probes/src/consts.rs) | Constants: `const fn`, tables that are computed, statics with inner mutability, `const` blocks | same |
| [`deep_recursion`](../tools/probes/src/deep_recursion.rs) | A recursion 100,000 calls deep, on the main thread and on one with a stack of its own size | same |
| [`drops`](../tools/probes/src/drops.rs) | When values are dropped: order in a scope, temporaries, partial moves, `mem::take` | same |
| [`errors`](../tools/probes/src/errors.rs) | `Box<dyn Error>`, `source`, `From` through `?`, and `Result` adaptors | same |
| [`files`](../tools/probes/src/files.rs) | Reading and writing files, standard input, arguments, the environment, time | same |
| [`float_maths`](../tools/probes/src/float_maths.rs) | `f64` operations that IEEE 754 rounds exactly, and conversions | differs |
| [`fmt_width`](../tools/probes/src/fmt_width.rs) | Formatting: widths, precisions, `{:#?}` of nested values, `{:e}` and padding by variables | same |
| [`generics`](../tools/probes/src/generics.rs) | Const generics, associated types and constants, `impl Trait`, closures that are returned | same |
| [`hash_order`](../tools/probes/src/hash_order.rs) | The order in which a `HashMap` with the default hasher gives its entries, twice in a program | differs |
| [`include_bytes`](../tools/probes/src/include_bytes.rs) | `include_bytes!` | refused |
| [`include_file`](../tools/probes/src/include_file.rs) | `include_str!`, `option_env!`, `file!`, `line!` and `module_path!` | same |
| [`index_panics`](../tools/probes/src/index_panics.rs) | An index out of range, in a safe function | differs |
| [`integers`](../tools/probes/src/integers.rs) | Wrapping, checked and wide integer operations | same |
| [`json_layer`](../tools/probes/src/json_layer.rs) | A generic visitor-like trait with associated types, as the serialisation layer needs | same |
| [`local_types`](../tools/probes/src/local_types.rs) | Items inside functions, shadowed names, nested modules with `use super::*`, and glob imports of enums | same |
| [`macros`](../tools/probes/src/macros.rs) | `macro_rules!` with repetition, recursion, hygiene, and items from a macro | same |
| [`once_lock`](../tools/probes/src/once_lock.rs) | `OnceLock` and `LazyLock` in statics | same |
| [`overflow_panics`](../tools/probes/src/overflow_panics.rs) | An overflow in a debug build | differs |
| [`panic_hook`](../tools/probes/src/panic_hook.rs) | `std::panic::set_hook`, and what a panic writes | differs |
| [`path_attribute`](../tools/probes/src/path_attribute.rs) | `#[path]` on a module, whose own modules are then looked for beside its file | same |
| [`patterns`](../tools/probes/src/patterns.rs) | `let else`, `if let` chains, slices and bindings in patterns, labelled blocks, `?` on options | same |
| [`phantom_debug`](../tools/probes/src/phantom_debug.rs) | `{:?}` of `PhantomData` | differs |
| [`powi`](../tools/probes/src/powi.rs) | `powi`, whose order of multiplications Rust leaves open | same |
| [`scoped_threads`](../tools/probes/src/scoped_threads.rs) | `std::thread::scope`, atomics, a `Mutex`, a channel and `available_parallelism` | same |
| [`shared`](../tools/probes/src/shared.rs) | `Rc`, `Weak`, `RefCell`, `Arc`, `RwLock`, `Condvar` and `Cow` on a slice | same |
| [`size_of`](../tools/probes/src/size_of.rs) | `size_of` and `align_of` for structs and enums, which each compiler lays out in its own way | same |
| [`slices`](../tools/probes/src/slices.rs) | Slices and iterators: sorting, searching, windows, chunks, splitting, and iterator adaptors | same |
| [`sort_stability`](../tools/probes/src/sort_stability.rs) | The order of equal elements after `sort_by_key`, `sort_unstable_by_key` and `select_nth_unstable_by_key` | differs |
| [`std_transcendental`](../tools/probes/src/std_transcendental.rs) | `std`'s own `sin`, `exp` and so on, which solidcore calls through `det` and not directly | differs |
| [`strings`](../tools/probes/src/strings.rs) | Text: characters, splitting, parsing, formatting traits, `Cow` and byte strings | same |
| [`thread_local`](../tools/probes/src/thread_local.rs) | `thread_local!` with a `Cell`, a `RefCell`, a `const` start and a destructor | same |
| [`trait_objects`](../tools/probes/src/trait_objects.rs) | `dyn` traits: boxed, borrowed, with generic callers, supertraits, upcasts and `Any` | same |
| [`unsized_impls`](../tools/probes/src/unsized_impls.rs) | A trait of one's own for `str` and `[T]`, used through a bound with `?Sized` | refused |

## What to do about the gaps

| Gap | Where solidcore meets it | Direction |
|---|---|---|
| A panic ends the process, so `catch_unwind` never returns an error | 29 places in code, in `solidcore-ops`, `solidcore-kernel`, `solidcore-par`, `solidcore-tess` and `solidcore-offset` | Return errors. Where a batch isolates its cases, give each a process. Tests that catch a panic use `support/caught` |
| A panic's exit status is that of SIGILL, not 101 | tests that expect a panic | `tools/rk` and the harness know both |
| `HashMap`'s order is the same on each run, in place of a random one | none may depend on it, or the Rust version would vary too | nothing to do |
| `sort_unstable_by`, `…_by_key` and `select_nth_unstable…` leave equal elements in another order than Rust's | 27 and 5 places in code | rule 11 uses a port of Rust's algorithm. `sort_unstable` of whole values is safe, and `sort_by` gives the same order |
| `std`'s `sin`, `exp` and so on give other last bits | about 20 calls outside `det`, mostly for estimates | A rule that sends them to `det` would change the Rust version's bits, so treat each as a named case |
| `powi` gives the same bits for all that were tried | `det::powi` is solidcore's own | nothing to do |
| The sign of a NaN that is folded at compile time, or that `%` by zero gives | only results that aren't finite | the harness compares such bits, and found no case in four crates |
| No `include_bytes!`, and no `include!` | 99 places, all in tests | rules 10 and 7 |
| `include_str!` needs a literal path, of a file beside the crate's root file or below it | 75 places in tests; some use `concat!` | a rule that writes the path out and copies the file to `included/` |
| No `std::process::Command` | `xtask`, 4 tests, and the batch runners of `goldens` and `solidcore-ops` | rule 16; `xtask` isn't ported |
| No `str`, `[T]` or `dyn` as a type parameter, even with `?Sized` | 292 mentions of `?Sized` outside `goldens`, most of them bounds that only take sized types | patches |
| No call on a concrete type, such as `Point2<f64>`, whose type parameter a bound in scope *suggests* to be another: "types that a generic bound suggests but doesn't force" | generic code over a trait whose associated type has the same bound; 8 places in `spade` | name the type: `Point2::<f64>::add(&a, b)`. Where that isn't enough, a macro that writes the function for each type |
| No two routes to one supertrait, as in `S: A + B` where both need `C` | `spade`'s hierarchy of hints, which solidcore doesn't use | leave one route |
| No closure that returns an iterator which borrows from its argument | 1 place so far | a patch |
| `include!(concat!(env!("OUT_DIR"), …))` and build scripts | `solidcore-kernel`, `goldens` | the port tool writes the file |
| References have no `Deref` as a trait, so `P: Deref<Target = T>` takes no `&T` | 9 impls in the kernel | a trait of our own |
| Closures aren't promoted to `'static`: `&\|_\| None` ends with its block | a few dozen places | `&` of a function |
| `Any` isn't seen through a `'static` bound; a blanket impl may not be bounded by the trait that has it as its supertrait | attribute handlers | rule 15 |
| A constant or `const` block can't depend on a generic parameter | the kernel's typed identities | a function that is checked when the code runs |
| A `const fn` can't read through a `Box` | 3 functions | rule 17 |
| `std::panic::Location::caller()` returns the `Location`, not a reference to it; a thread's `join()` has an error that can't exist | errors' places; scoped threads | patches |
| `cfg(panic = "unwind")` is false, and `cfg(panic = "abort")` is true | tells the two compilers apart in one file | use it for that only |
| A `thread_local!` within a function can't name the function's own types; in a macro, an arm for `[…]` has to come before one for a `$t:ty` | 2 and 1 places | patches |
| `env!` knows only what `--env` gives | `CARGO_PKG_VERSION` and its like | `tools/rk` gives them |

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

## What costs time in an optimised program

- Rattle computes an argument before the call even if the callee doesn't use it. LLVM moves `a * b` in `x.unwrap_or(a * b)` to the case
  that needs it. In the interval product (`cad_geom::interval::rounded::product`) that was a product with a subnormal result, which
  the function is there to avoid, since an Intel core takes 40 ns for one. A `match` in its place brought a product near zero from 372 to
  162 ns, where Rust takes 166.

## Building

- `rattle build --unproved` type checks and borrow checks **all** code, as `cargo check` does, but writes machine code only
  for what the program reaches. `cargo build` writes it for all.
- `--watch` and `--incremental` keep the compiler running, and redo only what changed.
- Tests need the compiler's separate steps, which `tools/rk test` runs.
- Running out of stack ends a process with SIGTRAP; `rustc`'s ends with SIGABRT.
