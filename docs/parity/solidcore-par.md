# Parity of solidcore-par

Written by `tools/parity/parity solidcore-par --seeds 100`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 4
- Compared: 3
- Cases with a result: 300; that panic in the Rust version: 0; with no arguments to give: 0; that take too long: 0
- Different: none

## Not compared

- `solidcore_par::install`: the trait bound `dyn solidcore_par::Pool: Vary` is not satisfied

## Compared, but every case gave the same result

None.
