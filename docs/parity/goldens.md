# The golden units

Written by `tools/parity/goldens -O`, whose first lines say what it does.

- Units: 284, with 592,163 cases (16 seeds for each random one)
- Different: 0

Times are sums over the units, each in a process of its own, with several at a time: they show no more than the order of size. Rust is at opt-level 1, Rattle at `-O`.

| Units | Number | Cases | Different | Rust, s | Rattle, s |
|---|--:|--:|--:|--:|--:|
| `blend` | 25 | 16,726 | 0 | 438 | 1416 |
| `boolean` | 9 | 4,348 | 0 | 161 | 661 |
| `corpus` | 1 | 268 | 0 | 130 | 411 |
| `curve` | 25 | 65,823 | 0 | 15 | 49 |
| `eval` | 1 | 28 | 0 | 0 | 0 |
| `geom` | 29 | 81,880 | 0 | 10 | 28 |
| `heal` | 7 | 6,075 | 0 | 124 | 489 |
| `intersect` | 26 | 49,272 | 0 | 877 | 3433 |
| `mass` | 1 | 1,628 | 0 | 2 | 2 |
| `nlib` | 39 | 91,371 | 0 | 28 | 46 |
| `nurbs` | 10 | 21,068 | 0 | 7 | 14 |
| `offset` | 3 | 2,580 | 0 | 321 | 1009 |
| `primitive` | 8 | 7,187 | 0 | 214 | 611 |
| `query` | 12 | 15,237 | 0 | 404 | 2789 |
| `surface` | 42 | 144,100 | 0 | 165 | 371 |
| `sweep` | 5 | 3,895 | 0 | 23 | 67 |
| `topology` | 41 | 80,677 | 0 | 1744 | 6515 |
| all | 284 | 592,163 | 0 | 4663 | 17913 |
