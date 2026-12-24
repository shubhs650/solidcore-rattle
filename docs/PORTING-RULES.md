<!-- SPDX-License-Identifier: Apache-2.0 -->

# Porting rules

`tools/port` reads the pinned solidcore source and writes `crates/`, `graph.json` and the root `Cargo.toml`.
Nothing in `crates/` is edited by hand: a change is a rule here, or part of `patches/CRATE.patch`.

```sh
(cd tools/port && cargo build --release)
tools/port/target/release/port generate            # writes every crate in tools/port/crates.txt
tools/port/target/release/port check               # fails unless crates/ is what generate writes
```

The output is `.rs` in Rattle's Rust dialect, and `rustc` compiles the same files. The rules edit the source's
text by position, so comments, names and layout stay as they are, and a newer upstream gives a small diff.

## Rules

### 1. Every file says that it was modified

The first line names the origin and points to `NOTICE`. It adds one line, so line numbers in panics move by one.

### 2. `#[derive(Serialize, Deserialize)]` becomes plain impls

Rattle has no procedural macros. The derive and its `#[serde(…)]` attributes go, and the impls that they stand
for follow the item, over `support/serde`.

```rust
#[derive(Clone, Serialize)]              #[derive(Clone)]
#[serde(rename_all = "camelCase")]       pub struct Tolerance {
pub struct Tolerance {                       pub max_angle: f64,
    pub max_angle: f64,             →    }
}
                                         impl ::serde::Serialize for Tolerance { … "maxAngle" … }
```

On a type, the rule knows `rename_all`, `tag`, `untagged`, `deny_unknown_fields`, `default`, `from`, `try_from`
and `into`; on a field, `rename`, `default`, `skip_serializing_if`, `with`, `skip` and `flatten`; on a variant,
`rename`. With `tag`, `content` too. **Any other one stops the port,** so nothing of the wire format is lost in silence. So do a `tag` on a
struct, a tuple variant beside a `tag` alone, and an untagged enum with parameters, which nothing ported has used yet.

### 3. `#[derive(thiserror::Error)]` becomes `Display`, `Error` and `From`

```rust
#[error("degree {0} is over {max}", max = MAX)]    →    Refused::Degree(f0) => write!(f, "degree {} is over {max}", f0, max = MAX),
```

`#[from]` and `#[source]` give the `From` impl and `source`. `transparent` passes both on.

### 4. Examples in documentation become tests

Rattle has no `rustdoc`. Each example that `cargo test` would run becomes a test in `tests/doc_tests.rs`.

### 5. Build files

Each crate gets a `Cargo.toml` for `rustc` and a `BUILD.bazel` for proved builds. `thiserror` is dropped from its
dependencies, and `serde`, `serde_json`, `flate2`, `libm` and `spade` lead to `support/`. A dependency that isn't ported stops the port.

### 6. Files that a crate's tests read from another crate

`tools/port/data.txt` lists them, and they are copied to the same place. A line may name a folder, whose pictures
are left out.

### 7. `include_str!` of a file outside the crate's root folder

Rattle only reads files that are beside the crate's root file or below it, by a path that is a literal. Such a file is copied
to `included/` there, and the macro names the copy. `include!` gives way to the file's code. `concat!(env!("CARGO_MANIFEST_DIR"), "…")` is worked out.

```rust
include_str!("../../tests/fixtures/a.step")    →    include_str!("../included/fixtures/a.step")
```

### 8. `catch_unwind` in tests goes to `support/caught`

A panic ends the process in Rattle, so a test that catches one would end there. `::caught::catch_unwind` lets
`tools/rk` run such a test again in a new process, where each call that panicked returns that error at once. So every later check in
the test still runs. Under `rustc` it is `std`'s function. What a closure changes before it panics is lost.

```rust
std::panic::catch_unwind(|| decode(&bad))    →    ::caught::catch_unwind(|| decode(&bad))
```

A library's own `catch_unwind` stays as it is. It compiles, and never returns an error. A test that needs it to is listed in
`tools/aborts.txt` with its panic's text; `rk` checks that it ends with that panic, and counts it apart.

### 9. Unused imports of what a rule removed

A `use` of `serde`'s or `thiserror`'s derives goes with them, unless the file declares a module, which could take the name by
`use super::…`.

### 10. `include_bytes!` becomes a read when the program runs

Rattle lacks the macro. All uses are in tests and in `goldens`. A constant can't be read from a file, so it becomes a function.

```rust
const CUBE: &[u8] = include_bytes!("cube.stp");    →    fn CUBE() -> &'static [u8] { static FILE: … }   // used as CUBE()
```

### 11. Unstable sorts whose order can be seen go to `support/unstable`

`sort_unstable_by`, `sort_unstable_by_key`, `select_nth_unstable_by` and `select_nth_unstable_by_key` leave equal elements in an
order that depends on the algorithm. `support/unstable` holds Rust 1.99.1's, without `unsafe`. `tools/parity/sorts` compares the two.

### 12. Modules whose file is in another folder

Rattle takes only files in the folder of the crate's root. A test program `tests/NAME/main.rs` becomes `tests/NAME_main.rs`, and
`#[path]` is rewritten to match. A file of another package, or of `examples/`, is copied to `included/` in the root's folder.
Each `Cargo.toml` names its tests itself (`autotests = false`).

### 13. Build scripts run once, in the port tool

Rattle has none. The tool does what the script does, and writes the file that it makes into the crate.

### 14. `rayon` is `support/rayon`

The same names over scoped threads, without `unsafe`. Only what solidcore uses is there. Results keep their order.

### 15. `impl AttributeHandlers for T` gets an impl of its base trait beside it

Upstream gives every such type `AttributeHandlersBase` with one impl, whose bound is the trait that has it as its supertrait. Rattle
refuses that circle.

### 16. `std::process` goes to `support/process`

Rattle can't start a process. Under `rustc` the names lead to `std`. In Rattle, `spawn` returns the error "not ported", and `output` and
`status` ask `tools/rk`, which runs the program that a test wants and hands back what it printed.

### 17. A `const fn` that Rattle can't run at compile time loses its `const`

It can't read through a `Box` there. The names are in `tools/port`'s list, and no constant uses them.

### 18. `solidcore-kernel` is cut into crates

It is 680,000 lines in one crate. Its modules refer to each other in circles, so no module can move as a whole. `tools/port/cut.txt`
says where each function, type, method and impl goes: to `solidcore-base`, `-geom`, `-geometry`, `-intersect` or `-brep`, each of which uses
only those before it, or, if only tests use it, to `solidcore-kernel`, which also re-exports the rest. No logic changes.

Every crate has the same tree of modules. A module starts with what the crate below has under its name, so paths stay as they are:

```rust
// solidcore-geometry/src/curve/line.rs
pub use ::solidcore_geom::curve::line::*;
use crate::curve::curve::Curve;          // the same line as upstream
```

| In the whole kernel | In a crate of the cut |
|---|---|
| a `use` of something that only a higher crate has | left out there |
| a part that another crate uses, and its types | `pub`, and all fields of a struct whose fields it uses |
| `#[non_exhaustive]` | left out, since the crates are one |
| `cfg(test)` in the lower crates: counters and switches for tests | `cfg(feature = "test-support")` |
| a method that uses more than the crate of its type has (203 of them) | a method of a trait, such as `BrepInBrep`; `methods` in each crate has all of these |
| `macro_rules!` | copied to each crate where the module uses it |

The plan is made by `tools/cut/plan`, not by hand. To make it again, after a new pin or a change of the kernel's patch:

```sh
port=tools/port/target/release/port
$port generate --whole --out /tmp/whole           # the kernel in one piece
ln -s $PWD/support /tmp/whole/support; cp Cargo.lock /tmp/whole/
tools/refs/run /tmp/whole /tmp/refs -p solidcore-kernel --lib
tools/refs/run /tmp/whole /tmp/refs -p solidcore-kernel --lib --profile test
tools/cut/plan /tmp/whole /tmp/refs               # writes tools/port/cut.txt
$port generate && tools/rk check --tests
```

`tools/refs` asks `rustc` what each item uses. The planner then finds, by a minimum cut, the plan that moves the least code away
from the crate that solidcore's own `layers.toml` intends for its module.

### 19. Users of the kernel import `methods`

A crate above the kernel that calls one of the methods which rule 18 gives to a trait gets this in the module that calls it:

```rust
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
```

### 20. Files have LF line ends

Two of upstream's have CRLF.

## For quick test builds: `port test-view`

`tools/rk quick` builds the tests of several crates as one program. `port test-view` writes the list of tests that it needs, with
their paths. Tests that a macro writes aren't in it, and it says so; `tools/rk test` runs those too.

## Patches

For a change that fits no rule. Edit the file in `crates/` and say why in a comment beside the change, then save all of the crate's
changes as `patches/CRATE.patch`:

```sh
tools/port/new-patch.sh cad-geom
```

The kernel has two. `solidcore-kernel-whole.patch` applies before the cut, and the others after it. To change the first:

```sh
tools/port/target/release/port generate --whole --out /tmp/whole solidcore-kernel
# edit /tmp/whole/crates/solidcore-kernel
tools/port/new-patch.sh --whole /tmp/whole
```

If a patch no longer applies, the port stops and says which one. **Save patches before you change a rule.** Otherwise the patch
also holds the difference between the old rule's output and the new one's. If that happens, take that file's part out of
the patch and generate again.

What the patches do, by the refusal that they answer:

| Refusal | What the patch writes |
|---|---|
| A closure that returns an iterator which borrows from its argument, or that passes on an `Option<&mut (dyn X + '_)>` | a nested `fn` |
| `&\|_\| None` or `&\|\| true` where a `&'static dyn Fn` is asked for: closures aren't promoted to `'static` | `&` of a function |
| `P: Deref<Target = T>` for a `P` that is `&T` or `&mut T`: references have no `Deref` as a trait | a small trait of our own (`reference.rs` in the kernel) |
| A type parameter that is a `dyn`, a slice or `str`, even with `?Sized` | a sized type around it, or the type itself |
| A constant that depends on a generic parameter, such as `const OK: () = assert!(P::ID > 0)` | a `const fn`, checked when the code runs |
| Moving a field out of a value that has private fields to drop | `.clone()`, or `mem::take` |
| `impl Fn` returned from a function counts as borrowing each argument | `+ use<>`, or a type of its own |
| A type that inference leaves open, though rustc finds it | the type, written out |
| `Box::leak`, `BinaryHeap::try_reserve_exact`, `Cell::as_slice_of_cells`, `{:p}` of a `dyn`, `env::set_var` | what gives the same result |

## Adding a rule

When the compiler refuses something, look for every instance of it (`port audit` counts constructs), and
prefer a rule to several patches. Add the rule to `tools/port/src`, an entry here with the smallest example, and
a probe in `tools/probes/src` if the limit is the compiler's.
