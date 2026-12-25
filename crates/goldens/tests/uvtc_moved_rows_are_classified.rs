// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The `blend.fillet_executive_p3` rows whose `mass_properties` the retirement of
//! `uv_trim_corner_end_points_only` moves (a face's UV trims are closed at its corners by
//! moving only their end control points, not by trimming and re-stretching each trim), each
//! moved entry classified against a certified enclosure of the body's true value.
//!
//! The old rows are main's (with #21353, the drop tracer's clamped-sliver rule);
//! the new are this branch's. Both are estimates
//! (`brep_mass_properties(k, b, 1e-4, density 1, origin 0)`), and exact floats, so which is
//! nearer the true value depends only on which side of their midpoint the true value lies
//! (`harness::side`). For each row the test runs the case with `goldens::dump::capture` on,
//! checks that the run reproduces the new row (to `values_agree`'s `1e-9`, as a bless keeps
//! a line that agrees), encloses the captured body (`enclose_mass_properties`, asking
//! [`ENCLOSURE_WIDTH`] of each quantity's scale) and classifies each moved entry. The classes
//! are pinned in [`EXPECTED`]; a FARTHER entry would be pinned as FARTHER and listed as open,
//! never relabelled. [`WIDE`] lists the entries whose enclosure is too wide for EQUAL to
//! bound the new value's error within the rows' accuracy.
//!
//! Run (each body's enclosure is a full sweep, so `#[ignore]`d; the goldens job checks the
//! rows themselves):
//! `cargo test --profile goldens -p goldens --test uvtc_moved_rows_are_classified -- --include-ignored --nocapture`.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stderr,
    clippy::float_cmp
)]
#[allow(unused_imports)]
use ::solidcore::methods::*;
 // test

#[path = "moved_mass_rows/harness.rs"]
mod harness;
use harness::{Row, Side, Table};

// Every row of the blessed `blend.fillet_executive_p3.jsonl` whose `mass_properties` the
// retirement moves against main's (after #21825; the old rows are main's bit for bit), as
// (case, main's row, this branch's row). `source-file-corner_box-edge9` moves within the
// goldens' `1e-9`, so its blessed line stays main's; its run's move is classified too.
static ROWS: [Row; 11] = [
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1",
        [
            38227.43018631564,
            169498.72044883133,
            169498.72044883133,
            -5.483929502537304e-14,
            -3.598662529695966e-05,
            0.00010882600487354507,
            200903696.71038702,
            200903696.71039194,
            200904372.36348903,
            248.59247880711786,
            2.796002256401614e-08,
            -2.0343614491805427e-07,
        ],
        [
            38227.430186269004,
            169498.7204488313,
            169498.7204488313,
            -5.509102874961979e-14,
            -3.59866253024435e-05,
            0.00010882600487442507,
            200903696.710387,
            200903696.7103919,
            200904372.36348903,
            248.59247881021741,
            2.889441420967059e-08,
            -2.0439269716709849e-07,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5",
        [
            38192.75083780909,
            169488.11176517556,
            169488.11176517556,
            -5.2803102454761484e-14,
            -0.0009204325605417978,
            0.0027597713757673446,
            200882054.246213,
            200882054.2464163,
            200899145.80754247,
            6597.350500884672,
            2.160747414620124e-08,
            -2.0991008324198955e-07,
        ],
        [
            38192.750837762454,
            169488.11176517553,
            169488.11176517553,
            -5.305485193628961e-14,
            -0.0009204325605472928,
            0.0027597713757682037,
            200882054.24621296,
            200882054.24641627,
            200899145.80754247,
            6597.3505008878155,
            2.2541865793590414e-08,
            -2.1086663549104057e-07,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38227.43032490828,
            169498.72044888182,
            169498.72044888182,
            -5.507154764371467e-14,
            3.520430908582185e-5,
            0.00010882599379350385,
            200903696.71048707,
            200903696.71047622,
            200904372.36353672,
            -265.43227150363157,
            2.812751277528472e-8,
            -1.946073944465289e-7,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1",
        [
            38227.430186279256,
            169498.7204488314,
            169498.7204488314,
            -4.656383752053718e-14,
            -3.59866252927154e-05,
            -0.0001072613865956938,
            200903696.71038702,
            200903696.71039194,
            200904372.3634892,
            -265.4323215010656,
            2.6821203683154863e-08,
            -1.9417480690899903e-07,
        ],
        [
            38227.4301862336,
            169498.72044883133,
            169498.72044883133,
            -4.6797089401010045e-14,
            -3.5986625296847074e-05,
            -0.00010726138659481385,
            200903696.71038702,
            200903696.7103919,
            200904372.36348918,
            -265.4323214979515,
            2.776221351918005e-08,
            -1.9505930605128962e-07,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5",
        [
            38192.75083787727,
            169488.1117651757,
            169488.1117651757,
            -5.3672013888637526e-14,
            -0.0009204325605400262,
            -0.002758206659555603,
            200882054.24621314,
            200882054.24641627,
            200899145.80754247,
            -6614.190343576014,
            2.8219810861359775e-08,
            -1.6495778163726994e-07,
        ],
        [
            38192.75083783161,
            169488.11176517565,
            169488.11176517565,
            -5.3905280368927373e-14,
            -0.0009204325605441477,
            -0.002758206659554745,
            200882054.24621314,
            200882054.24641624,
            200899145.80754244,
            -6614.190343572987,
            2.9160820695650234e-08,
            -1.6584228077956221e-07,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38227.43032498782,
            169498.72044888177,
            169498.72044888177,
            -6.69859471081795e-14,
            3.5204309102050234e-5,
            -0.00010726137551305101,
            200903696.710487,
            200903696.71047625,
            200904372.36353654,
            248.59242880636373,
            2.2858357301110257e-8,
            -1.8634192312624388e-7,
        ],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38192.75098028894,
            169488.11176647642,
            169488.11176647642,
            -3.935520104141042e-14,
            0.0009196500068235159,
            -0.0027582063762494786,
            200882054.24877134,
            200882054.24856213,
            200899145.80878,
            6597.349216623879,
            2.4757180931762486e-8,
            -2.163203072264434e-7,
        ],
    ),
    (
        "sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38235.992668036284,
            169499.15035432673,
            169499.15035432673,
            -5.016784661935696e-14,
            -3.9115331240791503e-07,
            7.823071705303073e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.2882039,
            -8.419921385265003,
            2.4274660136911945e-08,
            -1.970144395596927e-07,
        ],
    ),
    (
        "sweep4-sphere_diff_3cylinders-all-r0.1",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38235.992668036284,
            169499.15035432673,
            169499.15035432673,
            -5.016784661935696e-14,
            -3.9115331240791503e-07,
            7.823071705303073e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.2882039,
            -8.419921385265003,
            2.4274660136911945e-08,
            -1.970144395596927e-07,
        ],
    ),
    (
        "sweep5-sphere_diff_3cylinders-e29-r1.0",
        [
            38235.99266808096,
            169499.15035432673,
            169499.15035432673,
            -4.9914225161204416e-14,
            -3.9115330828699804e-07,
            7.82307169656874e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.28820392,
            -8.419921388397471,
            2.3332085339184868e-08,
            -1.9606938803654363e-07,
        ],
        [
            38235.992668036284,
            169499.15035432673,
            169499.15035432673,
            -5.016784661935696e-14,
            -3.9115331240791503e-07,
            7.823071705303073e-07,
            200904581.28820398,
            200904581.28820094,
            200904581.2882039,
            -8.419921385265003,
            2.4274660136911945e-08,
            -1.970144395596927e-07,
        ],
    ),
    (
        "source-file-corner_box-edge9",
        [
            364.06594668663934,
            456.1624640146975,
            456.1624640146975,
            -9.947422384380607,
            -10.031863218072626,
            3.4631432879482604,
            54563.03258504972,
            57013.694978759406,
            96962.22028480013,
            -15889.882518021506,
            -15777.176120384103,
            45467.36773833836,
        ],
        [
            364.06594668661955,
            456.1624640146975,
            456.1624640146975,
            -9.947422384380607,
            -10.031863218072626,
            3.4631432879482604,
            54563.03258504972,
            57013.694978759406,
            96962.22028480013,
            -15889.882518021506,
            -15777.176120384103,
            45467.36773833836,
        ],
    ),
];

// Every moved entry of `ROWS` with its class against the certified enclosure.
static EXPECTED: [(&str, usize, Side); 105] = [
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 0, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 0, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 0, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 8, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 0, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 8, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 0, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 8, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 0, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 1, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 2, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 8, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 0, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 1, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 2, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 4, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 5, Side::Closer),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 7, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 8, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 11, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 0, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 3, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 4, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 5, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 8, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 9, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 10, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 11, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 0, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 3, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 4, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 5, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 8, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 9, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 10, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 11, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 0, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 3, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 4, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 5, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 8, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 9, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 10, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 11, Side::Equal),
    ("source-file-corner_box-edge9", 0, Side::Equal),
];

// The entries whose enclosure is too wide for EQUAL to bound the new value's error
// within the rows' accuracy.
static WIDE: [(&str, usize); 3] = [
    ("stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1", 0),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1", 0),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5", 0),
];


/// The width asked of each enclosure, relative to its value's scale.
const ENCLOSURE_WIDTH: f64 = 1e-5;
/// The tests the rows are split into, by body.
const PARTS: usize = 2;

/// The moved rows and how they are classified.
const TABLE: Table = Table {
    unit: "blend.fillet_executive_p3",
    tag: "UVTC",
    rows: &ROWS,
    parts: PARTS,
    width: ENCLOSURE_WIDTH,
    // (`brep_mass_properties` at `1e-4`, relative to each value's scale)
    accuracy: 1e-4,
};

#[test]
#[ignore = "encloses whole bodies (minutes); see the module docs"]
fn uvtc_moved_entries_are_classified_part_0() {
    TABLE.check(0, &EXPECTED, &WIDE);
}

#[test]
#[ignore = "encloses whole bodies (minutes); see the module docs"]
fn uvtc_moved_entries_are_classified_part_1() {
    TABLE.check(1, &EXPECTED, &WIDE);
}

/// The pinned table is the moved entries of [`ROWS`], in order, every row is in a part,
/// and no entry is pinned FARTHER.
#[test]
fn expected_lists_every_moved_entry() {
    let pinned: Vec<(&str, usize)> = EXPECTED.iter().map(|e| (e.0, e.1)).collect();
    assert_eq!(TABLE.moved(), pinned);
    assert!((0..ROWS.len()).all(|i| TABLE.part_of(i) < PARTS));
    assert!(EXPECTED.iter().all(|e| e.2 != Side::Farther));
}
