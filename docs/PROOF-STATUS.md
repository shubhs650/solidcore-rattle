<!-- SPDX-License-Identifier: Apache-2.0 -->

# What is proved

Each crate is **unproved** (tests only), **memory-safe** (its proved build passes with no contract of its own) or
**functionally proved** (it also has contracts). Daily builds are unproved, and in such a build even safe code can
corrupt memory. Nothing is released as safe until its proved build passes.

| Crate | Status |
|---|---|
| `solidcore-numerics` | unproved |
| `cad-values` | unproved |
| `cad-mesh` | unproved |
| `cad-geom` | unproved |
| `solidcore-failure`, `cad-refusals`, `solidcore-weld-values`, `solidcore-par` | unproved |
| `solidcore-nurbs` | unproved |
| `solidcore-record` | unproved |
| `solidcore-base`, `-geom`, `-geometry`, `-intersect`, `-brep`, `-kernel` | unproved |
| every other crate in `crates/` | unproved |
| all of `support/` | unproved |

No crate uses an axiom, `unproved` or a contract of its own.

## What the first proof runs showed (24 December 2026)

`tools/rk prove solidcore_numerics cad_values` ran for 19 minutes on 4 cores, most of it for the standard library, whose proofs
are now cached. The first run was disturbed by edits to the files, so `solidcore-numerics` has to be run again before it can be
called memory-safe.

`cad-values` has 83 functions with one limit in common: *"no proof can be generated yet for a generic method that needs one of its
own bound's generic methods, which leads back to it"*. All are `Serialize::serialize`, which `tools/port` writes. Reading has no such
error, because `Deserialize::from_content` isn't generic. The way out is the same for writing: a `Serialize` whose
generated method isn't generic and writes to a `&mut dyn` sink, with serde's shape kept on top of it for the one format that
is written by hand. It is planned for the start of the proofs, phase 5, since it changes nothing that a caller sees.
