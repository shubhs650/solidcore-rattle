# Parity of cad-mesh

Written by `tools/parity/parity cad-mesh --seeds 1000`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 30
- Compared: 30
- Cases with a result: 30,000; that panic in the Rust version: 0; with no arguments to give: 0; that take too long: 0
- Different: none
- Different for a known reason: `cad_mesh::plan::TessPlan::heap_bytes`: it counts with size_of, and the two compilers lay out enums differently

## Not compared


## Compared, but every case gave the same result

- `cad_mesh::Mesh::buffers_within`
