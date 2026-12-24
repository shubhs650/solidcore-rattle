# Parity of solidcore-failure

Written by `tools/parity/parity solidcore-failure --seeds 100`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 15
- Compared: 14
- Cases with a result: 1,400; that panic in the Rust version: 0; with no arguments to give: 0; that take too long: 0
- Different: none

## Not compared

- the type `solidcore_failure::Fit<E>#0`: conflicting implementations of trait `Vary` for type `solidcore_failure::Fit<u32>`
- the type `solidcore_failure::Fit`: cannot create non-exhaustive struct using struct expression
- `solidcore_failure::ErrorKind::remedy_where_none_builds`: type annotations needed

## Compared, but every case gave the same result

None.
