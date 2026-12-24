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
| `libm`, `serde`, `serde_json` in `support/` | unproved |

No crate uses an axiom, `unproved` or a contract of its own.
