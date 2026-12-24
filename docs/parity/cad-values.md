# Parity of cad-values

Written by `tools/parity/parity cad-values --seeds 600`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 172
- Compared: 171
- Cases with a result: 95,364; that panic in the Rust version: 16; with no arguments to give: 7,220; that take too long: 0
- Different: none

## Not compared

- `cad_values::history::EdgeOrigin::meet`: the trait bound `cad_values::history::Side: From<u32>` is not satisfied

## Compared, but every case gave the same result

- `cad_values::plane::Plane::named`
