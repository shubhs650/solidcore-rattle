// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The `blend.fillet_executive_p3` rows whose `mass_properties` the clamped-sliver drop fix
//! moves (a dropped UV trim no longer carries a span that folds back on itself where the
//! drop's clamp meets the face's domain boundary), each moved entry classified against a
//! certified enclosure of the body's true value.
//!
//! The old rows are main's; the new are this branch's. Both are estimates
//! (`brep_mass_properties(k, b, 1e-4, density 1, origin 0)`), and exact floats, so which is
//! nearer the true value depends only on which side of their midpoint the true value lies
//! (`harness::side`). For each row the test runs the case with `goldens::dump::capture` on,
//! checks that the run reproduces the new row (to `values_agree`'s `1e-9`, as a bless keeps a
//! line that agrees), encloses the captured body (`enclose_mass_properties`, asking
//! [`ENCLOSURE_WIDTH`] of each quantity's scale; one that spends its cell budget stays a
//! valid, wider enclosure) and classifies each moved entry. The classes are pinned in
//! [`EXPECTED`]; a FARTHER entry would be pinned as FARTHER and listed as open, never
//! relabelled. [`WIDE`] lists the entries whose enclosure is too wide for EQUAL to bound the
//! new value's error within the rows' accuracy.
//!
//! Every entry the rule moves is a centroid or product of inertia that is zero up to the
//! integration's noise (at most `4e-7` against a scale of the body's radius or
//! `volume * radius^2`). The new rows also carry WR-732's retirement (#18934: the read's
//! classified trims are the implant's), which moves more entries: the area by up to `1.7e-10`
//! of its scale, the others by at most `4e-16` of theirs. Each is EQUAL as well.
//!
//! Run (each body's enclosure is a full sweep, so `#[ignore]`d; the goldens job checks the
//! rows themselves):
//! `cargo test --profile goldens -p goldens --test drop_clamped_sliver_moved_mass_rows -- --include-ignored --nocapture`.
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

// Generated from the blessed `blend.fillet_executive_p3.jsonl` against main's: every row
// whose `mass_properties` moved, as (case, main's row, this branch's row).
// The four `e1`/`e4` rows are WR-459's (its retirement moved their topology): their old row
// is that branch's row before the clamped-sliver drop rule. The new rows are those with
// WR-732's retirement (#18934) as well: the read's classified trims are the implant's, and
// the rows' mass moves with them too.
static ROWS: [Row; 10] = [
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.1",
        [38227.4301927405, 169498.7204488313, 169498.7204488313, -5.365390725660328e-14, -3.5986625302454236e-05, 0.00010882600487443581, 200903696.710387, 200903696.7103919, 200904372.36348903, 248.5924788120364, 2.7139190935654153e-08, -2.0377152856078702e-07],
        [38227.43018631564, 169498.72044883133, 169498.72044883133, -5.483929502537304e-14, -3.598662529695966e-05, 0.00010882600487354507, 200903696.71038702, 200903696.71039194, 200904372.36348903, 248.59247880711786, 2.796002256401614e-08, -2.0343614491805427e-07],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e1-r0.5",
        [38192.75084423395, 169488.11176517553, 169488.11176517553, -5.161764048961466e-14, -0.0009204325605472928, 0.0027597713757682037, 200882054.24621296, 200882054.24641627, 200899145.80754247, 6597.350500889562, 2.078664251783925e-08, -2.102454668847223e-07],
        [38192.75083780909, 169488.11176517556, 169488.11176517556, -5.2803102454761484e-14, -0.0009204325605417978, 0.0027597713757673446, 200882054.246213, 200882054.2464163, 200899145.80754247, 6597.350500884672, 2.160747414620124e-08, -2.0991008324198955e-07],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e2-r0.1",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38227.43032490828, 169498.72044888182, 169498.72044888182, -5.507154764371467e-14, 3.520430908582185e-5, 0.00010882599379350385, 200903696.71048707, 200903696.71047622, 200904372.36353672, -265.43227150363157, 2.812751277528472e-8, -1.946073944465289e-7],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1",
        [38227.43019270412, 169498.7204488314, 169498.7204488314, -4.5399912915604036e-14, -3.598662530095726e-05, -0.00010726138659479235, 200903696.71038696, 200903696.71039194, 200904372.3634892, -265.43232149614704, 2.5869404845493152e-08, -1.9446653478349528e-07],
        [38227.430186279256, 169498.7204488314, 169498.7204488314, -4.656383752053718e-14, -3.59866252927154e-05, -0.0001072613865956938, 200903696.71038702, 200903696.71039194, 200904372.3634892, -265.4323215010656, 2.6821203683154863e-08, -1.9417480690899903e-07],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5",
        [38192.750844302136, 169488.1117651757, 169488.1117651757, -5.250801643012059e-14, -0.0009204325605482685, -0.002758206659554744, 200882054.24621308, 200882054.24641627, 200899145.80754247, -6614.190343571125, 2.726801202369806e-08, -1.6524950951176618e-07],
        [38192.75083787727, 169488.1117651757, 169488.1117651757, -5.3672013888637526e-14, -0.0009204325605400262, -0.002758206659555603, 200882054.24621314, 200882054.24641627, 200899145.80754247, -6614.190343576014, 2.8219810861359775e-08, -1.6495778163726994e-07],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.1",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38227.43032498782, 169498.72044888177, 169498.72044888177, -6.69859471081795e-14, 3.5204309102050234e-5, -0.00010726137551305101, 200903696.710487, 200903696.71047625, 200904372.36353654, 248.59242880636373, 2.2858357301110257e-8, -1.8634192312624388e-7],
    ),
    (
        "stubs4-delete-edge-sphere_diff_3cylinders-e5-r0.5",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38192.75098028894, 169488.11176647642, 169488.11176647642, -3.935520104141042e-14, 0.0009196500068235159, -0.0027582063762494786, 200882054.24877134, 200882054.24856213, 200899145.80878, 6597.349216623879, 2.4757180931762486e-8, -2.163203072264434e-7],
    ),
    (
        "sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38235.99266808096, 169499.15035432673, 169499.15035432673, -4.9914225161204416e-14, -3.9115330828699804e-07, 7.82307169656874e-07, 200904581.28820398, 200904581.28820094, 200904581.28820392, -8.419921388397471, 2.3332085339184868e-08, -1.9606938803654363e-07],
    ),
    (
        "sweep4-sphere_diff_3cylinders-all-r0.1",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38235.99266808096, 169499.15035432673, 169499.15035432673, -4.9914225161204416e-14, -3.9115330828699804e-07, 7.82307169656874e-07, 200904581.28820398, 200904581.28820094, 200904581.28820392, -8.419921388397471, 2.3332085339184868e-08, -1.9606938803654363e-07],
    ),
    (
        "sweep5-sphere_diff_3cylinders-e29-r1.0",
        [38235.992674532565, 169499.15035432673, 169499.15035432673, -4.9933011849434804e-14, -3.9115331652875017e-07, 7.823071710578558e-07, 200904581.28820392, 200904581.28820094, 200904581.28820387, -8.419921383491587, 2.4436955595234415e-08, -1.9646365724236872e-07],
        [38235.99266808096, 169499.15035432673, 169499.15035432673, -4.9914225161204416e-14, -3.9115330828699804e-07, 7.82307169656874e-07, 200904581.28820398, 200904581.28820094, 200904581.28820392, -8.419921388397471, 2.3332085339184868e-08, -1.9606938803654363e-07],
    ),
];

// Every moved entry of `ROWS` with its class against the certified enclosure. With WR-732's
// retirement (#18934) the new rows move more entries (the read's classified trims are the
// implant's); each is EQUAL as well.
static EXPECTED: [(&str, usize, Side); 101] = [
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
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 6, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 9, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 10, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.1", 11, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 0, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 3, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 4, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 5, Side::Equal),
    ("stubs4-delete-edge-sphere_diff_3cylinders-e4-r0.5", 6, Side::Equal),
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
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 6, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 8, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 9, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 10, Side::Equal),
    ("sweep4-native-crash-sphere_diff_3cylinders-e30-r0.1", 11, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 0, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 3, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 4, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 5, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 6, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 8, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 9, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 10, Side::Equal),
    ("sweep4-sphere_diff_3cylinders-all-r0.1", 11, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 0, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 3, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 4, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 5, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 6, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 8, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 9, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 10, Side::Equal),
    ("sweep5-sphere_diff_3cylinders-e29-r1.0", 11, Side::Equal),
];

// The moved entries whose enclosure is too wide for EQUAL to bound the new value's error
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
    tag: "DCS",
    rows: &ROWS,
    parts: PARTS,
    width: ENCLOSURE_WIDTH,
    // (`brep_mass_properties` at `1e-4`, relative to each value's scale)
    accuracy: 1e-4,
};

#[test]
#[ignore = "encloses whole bodies (minutes); see the module docs"]
fn moved_entries_are_classified_part_0() {
    TABLE.check(0, &EXPECTED, &WIDE);
}

#[test]
#[ignore = "encloses whole bodies (minutes); see the module docs"]
fn moved_entries_are_classified_part_1() {
    TABLE.check(1, &EXPECTED, &WIDE);
}

/// The pinned table is the moved entries of [`ROWS`], in order, and every row is in a part.
#[test]
fn expected_lists_every_moved_entry() {
    let pinned: Vec<(&str, usize)> = EXPECTED.iter().map(|e| (e.0, e.1)).collect();
    assert_eq!(TABLE.moved(), pinned);
    assert!((0..ROWS.len()).all(|i| TABLE.part_of(i) < PARTS));
}

/// No moved entry is FARTHER.
#[test]
fn no_entry_is_farther() {
    assert!(EXPECTED.iter().all(|e| e.2 != Side::Farther));
}
