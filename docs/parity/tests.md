# Solidcore's own tests in both versions

Written by `tools/parity/tests`, whose first lines say what it does.

| Crate | Rust: pass | fail | ignored | Rattle: pass | fail | ignored | |
|---|--:|--:|--:|--:|--:|--:|---|
| `cad-values` | 50 | 0 | 0 | 50 | 0 | 0 |  |
| `cad-mesh` | 7 | 0 | 0 | 7 | 0 | 0 |  |
| `cad-geom` | 511 | 0 | 2 | 511 | 0 | 2 |  |
| `cad-refusals` | 2 | 0 | 0 | 2 | 0 | 0 |  |
| `solidcore-failure` | 9 | 0 | 0 | 9 | 0 | 0 |  |
| `solidcore-par` | 5 | 0 | 0 | 3 | 0 | 0 | 2 of Rattle's end by the panic that Rust's catch |
| `solidcore-nurbs` | 117 | 0 | 0 | 117 | 0 | 0 |  |
| `solidcore-record` | 105 | 0 | 4 | 105 | 0 | 4 |  |
| `solidcore-kernel` | 7,528 | 0 | 5 | 7,524 | 0 | 5 | 4 of Rattle's end by the panic that Rust's catch |
| `solidcore-sweep` | 435 | 0 | 2 | 435 | 0 | 2 |  |
| `solidcore-hlr` | 139 | 0 | 2 | 137 | 0 | 2 | 2 of Rattle's end by the panic that Rust's catch |
| `solidcore-meshfit` | 56 | 0 | 1 | 56 | 0 | 1 |  |
| `solidcore-develop` | 145 | 0 | 0 | 145 | 0 | 0 |  |
| `solidcore-deform` | 13 | 0 | 2 | 13 | 0 | 2 |  |
| `solidcore-faceted` | 234 | 0 | 1 | 234 | 0 | 1 |  |
| `solidcore-forms` | 165 | 0 | 0 | 165 | 0 | 0 |  |
| `solidcore-local` | 19 | 0 | 0 | 19 | 0 | 0 |  |
| `solidcore-offset` | 566 | 0 | 3 | 566 | 0 | 3 |  |
| `solidcore-threads` | 452 | 1 | 0 | 452 | 1 | 0 |  |
| `solidcore-blend` | 1,023 | 0 | 0 | 1,023 | 0 | 0 |  |
| `solidcore` | 2,848 | 0 | 54 | 2,848 | 0 | 54 |  |
| `solidcore-ssi` | 88 | 0 | 1 | 88 | 0 | 1 |  |
| `solidcore-step-export` | 61 | 0 | 0 | 61 | 0 | 0 |  |
| `solidcore-convert` | 45 | 0 | 0 | 45 | 0 | 0 |  |
| `solidcore-tess` | 205 | 0 | 2 | 204 | 0 | 2 | 1 of Rattle's end by the panic that Rust's catch |
| `solidcore-ops` | 3,133 | 0 | 18 | 3,124 | 0 | 18 | 9 of Rattle's end by the panic that Rust's catch |
| `solidcore-step` | 438 | 0 | 2 | 438 | 0 | 2 |  |
