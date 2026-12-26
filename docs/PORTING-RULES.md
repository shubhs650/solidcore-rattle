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
                                         impl ::serde::Serialize for Tolerance {
                                             fn to_sink(&self, __sink: &mut dyn ::serde::ser::Sink) -> ::serde::ser::Written {
                                                 __sink.open_object()?;
                                                 ::serde::ser::entry(__sink, "maxAngle", &self.max_angle)?;
                                                 __sink.close_object()
                                             }
                                         }
```

A value writes itself to a `&mut dyn Sink` rather than to a generic `Serializer`, because Rattle can't generate the proof of
serde's form (decision 33). An `impl Serialize` that is written by hand over a `Serializer` stays as it is, and the rule adds a
`to_sink` to it that calls it.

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

Rattle has no `rustdoc`. Each example that `cargo test` would run becomes a test in `tests/doc_tests.rs`. One that must not
compile (`compile_fail`) becomes a file in `tests/refused`, and `tools/rk test` and `quick` fail if the compiler takes it. Where the
error would be a constant's panic (`E0080`), the port panics when it runs (see "Patches"), so that example is a test with `#[should_panic]`.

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
the test still runs. Under `rustc` it is `std`'s function. What a closure changes before it panics is lost. Test code is what has
`#[cfg(test)]` or `#[test]`, and each file that only tests use.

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

The same names, without `unsafe`. Only what solidcore uses is there. Results keep their order. In Rattle a pool keeps its threads, by the
standard library's `Deferred`: a closure that borrows as a scoped thread's does, and that any thread may run. Rust's library has nothing
like it, so under `rustc` the pool starts scoped threads for each call. `support/rayon/tests` runs the same tests on both.

### 15. `impl AttributeHandlers for T` gets an impl of its base trait beside it

Upstream gives every such type `AttributeHandlersBase` with one impl, whose bound is the trait that has it as its supertrait. Rattle
refuses that circle.

### 16. `std::process` goes to `support/process`

Rattle can't start a process. Under `rustc` the names lead to `std`. In Rattle, `spawn` returns the error "not ported", and `output` and
`status` ask `tools/rk`, which runs the program that a test wants and hands back what it printed.

### 17. A `const fn` that Rattle can't run at compile time loses its `const`

It can't read through a `Box` there. The names are in `tools/port`'s list, and no constant uses them.

### 18. Five crates are cut into smaller ones: `solidcore-kernel`, `-blend`, `-offset`, `-ops` and `-step`

The kernel is 680,000 lines in one crate, and its modules refer to each other in circles, so no module can move as a whole.
`tools/port/cuts/solidcore-kernel.txt` lists the crates and says where each function, type, method and impl goes. Each crate uses only
those before it:

- `solidcore-base` and `-geom`;
- `-geometry1` to `-geometry10`, `-intersect` and `-brep1` to `-brep8`, which are solidcore's own layers `geometry`, `intersect` and
  `brep`. The prover needs memory in proportion to a crate, so a layer of over 45,000 lines is split;
- `-kernel`, which has what only tests use, and re-exports the rest. Users need to know of no other crate.

`solidcore-blend`, with 172,000 lines, is cut in the same way into `-blend1` to `-blend8` and itself, `-offset` into `-offset1` to `-offset3`, and `-ops`
into `-ops1` to `-ops6`, and `-step` into `-step1` to `-step3`. `solidcore::methods` has the traits of the first three. The parts of the blends from the fifth on are smaller than the others
(`SIZES` in `tools/cut/plan`), since the prover needs far more memory for the fillets' executive than for other code of that length. Those of `-ops`
and `-step` are smaller still: they stand on 60 other crates and more, whose contracts take most of the memory.

No logic changes.

Every crate has the same tree of modules. A module starts with what the crates below have under its name, so paths stay as they are:

```rust
// solidcore-geometry3/src/curve/line.rs
pub(crate) use ::solidcore_geom::curve::line::*;
pub(crate) use ::solidcore_geometry1::curve::line::*;
use crate::curve::curve::Curve;          // the same line as upstream
```

Only the last crate, `solidcore-kernel` for example, says `pub use`, so its users find everything there. The others show what is their own and no
more. That matters to the prover: a crate's contracts hold everything that its interface shows, and a `pub use` of all that is below
made those of the last parts 2.5 GB each. Three things follow from it, and the port tool sees to them:

- a module names each lower crate that has something of it, not only the one just below;
- a `use` of a name that a lower module had only through a `use` of its own names the place that it comes from;
- a module of the last crate that is only for tests upstream has a second form for builds without them, which re-exports what is below.

| In the whole kernel | In a crate of the cut |
|---|---|
| a `use` of something that only a higher crate has | left out there |
| a part that another crate uses, and its types | `pub`, and all fields of a struct whose fields it uses |
| `#[non_exhaustive]` | left out, since the crates are one |
| `cfg(test)` in the lower crates: counters and switches for tests | `cfg(feature = "test-support")` |
| a feature that a crate passes on to the ones below, `profile = ["solidcore-kernel/profile"]` | the same line in `Cargo.toml`, and one to each crate of a cut; `tools/rk --feature NAME` turns it on in every crate that has it |
| a method that uses more than the crate of its type has (1,598 of them) | a method of a trait, such as `BrepInBrep3`; `methods` in each crate has all of these |
| such a method with the name of one that a trait of the type has too (20 of them), as `Curve::evaluate` and `CurveEvaluate::evaluate` | `evaluate_itself`. The trait's method only passed on to it, and still does, so a call means that one now, and `methods` has the trait too. If the trait's method does more, the port stops: give one of the two another name in the kernel's patch, as was done for three |
| `macro_rules!` | copied to each crate where the module uses it |

The plan is made by `tools/cut/plan`, not by hand. To make it again, after a new pin or a change of the patch, or to cut another crate:

```sh
port=tools/port/target/release/port
crate=solidcore-kernel
$port generate --out /tmp/whole; $port generate --whole --out /tmp/whole $crate    # it in one piece, and the others as they are
ln -s $PWD/support $PWD/apps /tmp/whole/; cp Cargo.lock /tmp/whole/
tools/refs/run /tmp/whole /tmp/refs -p $crate --lib
tools/refs/run /tmp/whole /tmp/refs -p $crate --lib --profile test
tools/cut/plan $crate /tmp/whole /tmp/refs        # writes tools/port/cuts/$crate.txt
$port generate && tools/rk check --tests
```

A method that asks for a trait with a generic type of its own, as `W: ShellRayWorld<O>` with `type Objects<'a>`, can't be a trait's method in a
proof. The planner therefore keeps such a method in the crate of its type.

A crate that is cut for the first time is in one piece already, so the first line isn't needed, and this repository can be `/tmp/whole`. Rename its
patch to `patches/CRATE-whole.patch`, since it applies before the cut.

`tools/refs` asks `rustc` what each item uses. The planner then finds, by a minimum cut, the plan that moves the least code away
from the layer that solidcore's own `layers.toml` intends for its module. `tools/cut/split.py` splits each layer that is too large, at
places that leave few methods above their type. One crate keeps 98,000 lines, `-geometry8`: `Surface` can hold a surface made of
others, so its evaluation and all that this needs is one circle.

### 19. Users of the kernel import `methods`

A crate above the kernel that calls one of the methods which rule 18 gives to a trait gets this in the module that calls it:

```rust
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
```

### 20. Files have LF line ends

Two of upstream's have CRLF.

### 21. Contracts beside the port

A `.rs` file can't hold a contract, and rustc can't read one. So `contracts/CRATE/` has this project's contracts apart from the code, and
`port generate` puts them into a copy of each file for Rattle:

```
contracts/cad-geom/clauses.txt       which function promises what
contracts/cad-geom/specs/Lib.antt    the definitions that the clauses use
contracts/cad-geom/proofs/*.antt     the proofs
```

```text
src/exact.rs
use std::lang::rust::native::Ord;
diff_products_sign::product_key: ensures { specs.IsProductKey a b result }
src/interval/rounded.rs
round_up: ensures { specs.StaysAbove x result }
Ivl::checked: ensures { specs.Encloses a b result }
Add for Ivl: ghost gives = { λ a b result. specs.Sums a b result };
```

gives `rounded.rt`, which is the ported file with `#![dialect(Rust)]` and the clauses, and leaves the file for rustc as
`rounded.rustc.rs`. A function inside another is `OUTER::NAME`, and a `use` line goes above the file's items. Rattle refuses two
files for one module, so the `mod` above names rustc's on a condition that no Rattle build meets. A `.rt` file knows no condition but
`cfg(test)`, so what stands under `#[cfg(target_arch = "wasm32")]` is only in the file for rustc:

```rust
#[cfg_attr(target_feature = "sse2", path = "interval/rounded.rustc.rs")]
mod rounded;
```

A crate's root needs no such line: `lib.rs` stays, and Rattle's build names `lib.rt`. Where a file with contracts has modules
in files of their own, rustc would look for them beside the file, since a path names it. So each such `mod` in rustc's copy gets a path
as well: `brep.rustc.rs` leads to `brep/topology.rustc.rs`. A `.rt` file sees little of `core`, so there the tool writes `std::` for a
path that starts with `core::`.

Beside a clause each parameter must be a name. So `add([x, y, z]: Box3, …)` with a clause becomes `add(parameter_1: Box3, …)`, whose body
starts with `let [x, y, z] = parameter_1;`, and the clause says `parameter_1`.

An impl's method takes its contract from the trait, so the impl gives the trait's `ghost` a meaning instead. A trait of the port gets its
words and clauses in the same way:

```text
src/topology/ids.rs
ArenaId: ghost number: { Self → ℕ };
ArenaId::index: ensures { result ≡ number self }
```

Each impl then owes the meaning of `number`. One that a macro writes, or that stands in a `.rs` file, has it in `specs/Impls.antt`,
as `abbrev pub MODULE-impl-TRAIT-for-TYPE-NAME : TYPE → ℕ`. It has to be an `abbrev`, or no proof sees through it.

Lemmas that proofs in other crates use belong in `specs/` too, since a crate's `proofs/` are its own. They are modules below
`contracts/CRATE/specs/Lemmas.antt`, such as `Rattle.cad_geom.specs.Lemmas.Neighbours`.

Contracts and proofs may take definitions from any crate below, also from one that the crate's code doesn't use. The tool finds
these names and declares them to the prover, in `BUILD.bazel` only.

A function can have several clauses, each on a line of its own. All but one then need a name: `two_sum: ensures finite { … }`.

Some of the dialect's functions promise nothing, so a contract can't rest on them. The patch writes such a line another way, with the
same result:

| Promises nothing | Written instead |
|---|---|
| `(a..=b).contains(&x)` on `f64` | `a <= x && x <= b` |
| `==` on `Ordering`, an array of `f64` or a type that derives `PartialEq` | a `match`, one comparison for each item, or a function of its own |
| `matches!(…)` with a guard | a `match` |
| `option.map(\|x\| …)` | a `match`: the closure's contract is hard to use |
| `a.cmp(&b)` in a file with contracts | the same, with `use std::lang::rust::native::Ord;` in `clauses.txt` |

Code written by hand that rustc compiles too, like `apps/step-mesh`, has its contracts in the code: `closed.rt` holds them, and
`closed.rustc.rs` is the same file without them. `specs/` and `proofs/` stand beside `src/`. `port check` compares the two files, so
each clause needs a line of its own there.

Check a draft with `tools/rk prove --trial CRATE`, which takes seconds; `tools/rk prove CRATE` is what counts.

### 22. An atomic's `new` passed as a function becomes a closure

`[1; 5].map(AtomicU64::new)` compiles, but a proof refuses it: "a function with starred clauses can't be used as a closure, so write one
that calls it". It becomes `[1; 5].map(|value| AtomicU64::new(value))`.

### 23. Two references are compared through `ptr::from_ref`

`ptr::eq(a, b)` turns each reference into a raw pointer by itself, which the prover wants a proof by hand for: "this makes or follows a
raw pointer". `core` has proved that step in a function of its own, so the rule writes
`ptr::eq(core::ptr::from_ref(a), core::ptr::from_ref(b))`, and `from_ref(&place)` for `&raw const place`. An argument that is a pointer
already (`.as_ptr()`) stays. `goldens` keeps its calls, since it is never proved.

### 24. A type that a closure borrows from has the lifetime's bound

```rust
fn surface_of<'g>(geometry: &'g impl ClassGeometry<O>, ...) -> ... { ... |h| geometry.surface(h) ... }          // before
fn surface_of<'g>(geometry: &'g (impl ClassGeometry<O> + 'g), ...) -> ... { ... |h| geometry.surface(h) ... }   // after
```

The same goes for `<'g, G: ClassGeometry<O>>(geometry: &'g G)`, which gets `G: ClassGeometry<O> + 'g`. rustc infers this bound from the
reference. The proof of a closure knows only what is written: "passing on a bound that may be kept for longer than its type is known to
live". A caller of such a function that returns what it borrows needs the bound too, so functions without such a closure stay as they
are. What the rule can't see is in the patches: a closure in a closure has no bound between its own lifetimes at all, so it is a `match`.

A written bound spreads to every caller. Where one closure is all that needs it, that closure is better written as a labelled block, with
`break 'label` for its `return`.

It also spreads from a trait's method to the functions that call it with a geometry of their own: only a free function's proof can show that
its argument outlives a borrow that ends within the call. So a method that lends its geometry to a short-lived value, as
`insert_point_class` does, passes it to a free function that makes the value (`insert_point_read_only`). A new function in a whole crate's
patch needs a line in `tools/port/cuts/CRATE.txt`, such as `geometry8 fn insert_point_read_only`, or it goes to the module's first crate.

The rule writes one more bound: a type parameter for a `ClassObject` (or a `LoopObject`, which is one) borrows nothing, so `O:
ClassObject` is `O: ClassObject + 'static`, in every header and `where` clause. Each such type is a handle, which is a number. A cut
makes methods into a trait's, and in those the prover knows nothing of how long `O` lives: "a call that needs a bound between lifetimes
which the function's trait doesn't have". To write `'static` once, on the trait `ClassObject` itself, made it worse: each call then has
to show it, and the prover doesn't look for it there.

The same is needed where `&mut X` becomes a `&mut dyn T<O>` and a method of `T` lends a trait object of `O`, as `fn queries(&self) ->
Option<&dyn Q<O>>` does: `O: Copy + 'static` on the function that makes it, in a closure or not. Without that method no bound is needed.

## For quick test builds: `port test-view`

`tools/rk quick` builds the tests of several crates as one program. `port test-view` writes the list of tests that it needs, with
their paths. Tests that a macro writes aren't in it, and it says so; `tools/rk test` runs those too.

## Patches

For a change that fits no rule. Edit the file in `crates/` and say why in a comment beside the change, then save all of the crate's
changes as `patches/CRATE.patch`:

```sh
tools/port/new-patch.sh cad-geom
```

A crate that is cut has two. `solidcore-kernel-whole.patch` and `solidcore-blend-whole.patch` apply before the cut, and the others after
it. To change one of the first:

```sh
tools/port/target/release/port generate --whole --out /tmp/whole solidcore-kernel
# edit /tmp/whole/crates/solidcore-kernel
tools/port/new-patch.sh --whole /tmp/whole solidcore-kernel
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
| Only in proofs: "a call that needs a bound between lifetimes which the function's trait doesn't have". rustc infers bounds such as `'c: 'b` from a signature's types, but a trait's method, an impl or a closure has only those that are written, and the cut makes many methods a trait's | the bound: `&'c mut (dyn X<O> + 'c)` with `O: 'c`, `&'g (impl X + 'g)`, or `'s: 'a` and `T: 'a` on the impl. In a closure, `match &mut it { Some(it) => .. }` in place of `it.as_deref_mut()` |
| Only in proofs: a pointer to a function that is generic over a type which may borrow | a call by name in each branch |
| Only in proofs: `[const { OnceCell::new() }; N]`, a repeated constant whose type may own something | `std::array::from_fn(\|_\| OnceCell::new())` |
| Only in proofs: goal `drop_at_exit`, for a `thread_local!` whose value's drop isn't proved to end without a panic, such as that of a type that holds itself | a `Weak` in the thread-local while the scope that set it keeps the `Arc`, or a mark in it and the values in a static |
| Only in proofs: "`Any` for a type that its `TypeId` doesn't determine in the logic", which is a downcast to a type with parameters | a type without parameters around a `Box<dyn …>` |
| `Box::leak`, `BinaryHeap::try_reserve_exact`, `Cell::as_slice_of_cells`, `{:p}` of a `dyn`, `env::set_var` | what gives the same result |

## Adding a rule

When the compiler refuses something, look for every instance of it (`port audit` counts constructs), and
prefer a rule to several patches. Add the rule to `tools/port/src`, an entry here with the smallest example, and
a probe in `tools/probes/src` if the limit is the compiler's.
