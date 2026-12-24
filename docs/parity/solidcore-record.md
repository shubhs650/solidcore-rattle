# Parity of solidcore-record

Written by `tools/parity/parity solidcore-record --seeds 600`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 64
- Compared: 50
- Cases with a result: 29,125; that panic in the Rust version: 0; with no arguments to give: 875; that take too long: 0
- Different: none

## Not compared

- the type `solidcore_record::step::geom::Pcurve`: the trait bound `std::sync::Arc<solidcore_record::step::geom::Surface>: Vary` is not satisfied
- the type `solidcore_record::step::geom::Associated`: the trait bound `std::sync::Arc<solidcore_record::step::geom::Surface>: Vary` is not satisfied
- the type `solidcore_record::step::geom::Curve`: the trait bound `std::sync::Arc<solidcore_record::step::geom::Curve>: Vary` is not satisfied
- the type `solidcore_record::step::geom::Surface`: the trait bound `std::sync::Arc<solidcore_record::step::geom::Curve>: Vary` is not satisfied
- `solidcore_record::facets::components`: `solidcore_record::facets::Component` doesn't implement `Debug`
- `solidcore_record::native::Saved (JSON)`: `solidcore_record::native::Saved` doesn't implement `Debug`
- `solidcore_record::native::Runtime (JSON)`: `solidcore_record::native::Runtime` doesn't implement `Debug`
- `solidcore_record::native::decode`: `solidcore_record::native::Saved` doesn't implement `Debug`
- `solidcore_record::native::write_value`: the trait bound `Value: Vary` is not satisfied
- `solidcore_record::native::check_value`: the trait bound `Value: Vary` is not satisfied
- `solidcore_record::step::p21::parse_with`: the trait bound `dyn solidcore_record::step::p21::Progress: Vary` is not satisfied
- `solidcore_record::step::p21::parse_compact_with`: the trait bound `dyn solidcore_record::step::p21::Progress: Vary` is not satisfied
- `solidcore_record::step::p21::parse_with_max_bytes`: the trait bound `dyn solidcore_record::step::p21::Progress: Vary` is not satisfied
- `solidcore_record::step::p21::parse_with_budget`: the trait bound `dyn solidcore_record::step::p21::Progress: Vary` is not satisfied
- `solidcore_record::step::read::Reader<'a>::new`: `solidcore_record::step::read::Reader<'_>` doesn't implement `Debug`
- `solidcore_record::step::read::Reader<'a>::curve`: `solidcore_record::step::read::Reader<'_>` doesn't implement `Debug`
- `solidcore_record::step::read::Reader<'a>::pcurve`: `solidcore_record::step::read::Reader<'_>` doesn't implement `Debug`
- `solidcore_record::step::read::Reader<'a>::surface`: `solidcore_record::step::read::Reader<'_>` doesn't implement `Debug`

## Compared, but every case gave the same result

- `solidcore_record::step::p21::Param::as_bool`
- `solidcore_record::step::p21::Exchange::common_face_name`
- `solidcore_record::step::product::pre_defined_rgb`
- `solidcore_record::step::product::read`
- `solidcore_record::step::units::context`
