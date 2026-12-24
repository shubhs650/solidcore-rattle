<!-- SPDX-License-Identifier: Apache-2.0 -->

# Porting rules

`tools/port` reads the pinned solidcore source and writes `crates/`, `graph.json` and the root `Cargo.toml`.
Nothing in `crates/` is edited by hand: a change is a rule here, or a patch in `patches/CRATE/`.

```sh
(cd tools/port && cargo build)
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
`rename`. **Any other one stops the port,** so nothing of the wire format is lost in silence. So do a serialised
`flatten`, a `tag` on a struct, a tuple variant beside a `tag`, and an untagged enum with parameters, which
nothing ported has used yet.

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
to `included/` there, and the macro names the copy. `concat!(env!("CARGO_MANIFEST_DIR"), "…")` is worked out.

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

## For quick test builds: `port test-view`

`tools/rk quick` builds the tests of several crates as one program. `port test-view` writes the list of tests that it needs, with
their paths. Tests that a macro writes aren't in it, and it says so; `tools/rk test` runs those too.

## Patches

For a change that fits no rule. Edit the file in `crates/`, then save the difference with the reason:

```sh
tools/port/new-patch.sh cad-geom closure-returns-borrow 'Rattle refuses a closure that …'
```

| Patch | Why |
|---|---|
| `cad-geom/0001-closure-returns-borrow` | Rattle refuses a closure that returns an iterator which borrows from its argument |

If a patch no longer applies, the port stops and says which one.

## Adding a rule

When the compiler refuses something, look for every instance of it (`port audit` counts constructs), and
prefer a rule to several patches. Add the rule to `tools/port/src`, an entry here with the smallest example, and
a probe in `tools/probes/src` if the limit is the compiler's.
