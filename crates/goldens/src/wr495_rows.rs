// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The rows that retiring `offset_analytic_mate_edges` moves (WR-495, tangency-labs/solidcraft#21301),
//! each replayed and held to main's facts (tests only).
//!
//! `MateEdges` now replaces each marched mate piece that lies on an exact line or conic of
//! its two analytic surfaces with that curve. So the moved rows hold the same bodies with
//! exact edge curves where main held marched B-splines. Their keys move with those curves:
//! the entity type codes (`edge_kinds`, `record`), the geometry digests, and the UV trims
//! that a line on two planes does not need (`uv_curve_owners`). The mass properties move
//! with the integration over the new edges.
//!
//! The rows are [`FILLET`] (2 in `blend.fillet_executive_p3`), [`OFFSET`] (109 in
//! `offset.offset_executive_p2`) and [`LOCAL`] (55 in `topology.brep_local_operation`). Main's
//! facts of each row were measured on main with the same measures (written by the ignored
//! [`main_facts`] generator):
//! - [`crate::soundness`]: the kernel's soundness check, the manifold test, the volume's
//!   certified enclosure, and the face, edge and vertex counts;
//! - [`unproved`] on every body the runner hands to [`crate::dump`].
//!
//! Each test runs its unit's moved rows again and asserts, row by row:
//! 1. (retired with the committed goldens: the row is no longer compared with a stored line);
//! 2. the bodies are sound exactly where main's are, with main's manifold result and check
//!    line counts, with the tolerance reports of four small box shells checked explicitly.
//!    Their counts are main's, except in [`ONE_CIRCLE`]. There, main split an inner circle
//!    into two arcs at a degree-2 vertex. This branch keeps it as one closed
//!    circle, like the outer circles, so it has one edge and one vertex fewer and every circle
//!    edge is closed ([`assert_one_circle`]). The four [`CROSSING_INSETS`] rows are not held to
//!    main's body: main's faces cross there, and the inset is refused
//!    (tangency-labs/solidcraft#21674, [`crossing_inset_refused`]);
//! 3. the certified volume enclosure overlaps main's, so the two bodies' volumes may be the same
//!    (only that: some enclosures are wide);
//! 4. each body has no more unproved edges than main's. An edge is proved when
//!    `curve_on_surfaces` proves its curve within its tolerance of each of its faces, the
//!    measure main's counts were taken with. Where main's count is 0 and that measure leaves
//!    an edge, the edge may instead be proved through the plane that caps a cylinder, for a
//!    circle on the cylinder's end height ([`at_cylinder_end`]). Main's count stays 0 under
//!    that wider measure, so the comparison is by one measure either way. Rows whose main
//!    run had no measured body (`fact` `None`) are held to 1 and 4 only;
//! 5. in `blend.fillet_executive_p3`, both the new area and volume and main's are within the
//!    record's accuracy 1e-4 of a certified enclosure of the shelled body's true values
//!    ([`assert_mass_within_accuracy`]). They differ by a few ulps.
//!
//! Nothing is sampled: every row that moves is in a list, and every list entry is run.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;
use solidcore::curve::curve::CurveKind;
use solidcore::mass::enclosure::{enclose_mass_properties, VolumeSign};
use solidcore::offset::curve_on_surfaces::curve_on_surfaces;
use solidcore::surface::surface::{Surface, SurfaceKind};
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::{edge, Brep};
use solidcore::Kernel;

use crate::case::regression_case;
use crate::dump::Captured;
use crate::golden::encode;
use crate::soundness::Soundness;
use crate::UnitDiff;

/// What [`crate::soundness`] found of a row's body on main.
struct Fact {
    /// Sound.
    sound: bool,
    /// `check_brep`'s line count; `None` where the check failed to run.
    lines: Option<usize>,
    /// The manifold test.
    manifold: Option<bool>,
    /// Faces, edges, vertices.
    counts: [usize; 3],
    /// The certified volume enclosure of a positive volume.
    volume: Option<(f64, f64)>,
}

/// A moved row: its case, main's soundness facts and main's unproved edge count per
/// captured body, in capture order.
struct Row {
    case: &'static str,
    fact: Option<Fact>,
    unproved: &'static [usize],
}

// Main's facts of each moved row, measured on main b6bed2ad52 by `wr495_rows::main_facts`
// (see the module docs), with this branch's `curve_on_surfaces`, so both sides are
// counted by one measure. Generated: do not edit.

/// `blend.fillet_executive_p3`'s moved rows.
const FILLET: [Row; 2] = [
    Row { case: "real-box-fillet1v-r3-shell-closed", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [14, 30, 20], volume: Some((2412.956888123633, 4558.987882217894)) }), unproved: &[8] },
    Row { case: "real-box-fillet4v-r3-shell-closed", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [20, 48, 32], volume: Some((127.83975653613903, 6734.252500002114)) }), unproved: &[32] },
];

/// `offset.offset_executive_p2`'s moved rows.
const OFFSET: [Row; 109] = [
    Row { case: "api_offset_box_extend_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((511.9999999997449, 512.0000000002545)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((511.9999999997441, 512.000000000256)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_out_reference", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_out_standalone_copy", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_out_standalone_reference", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_merge_out_temp", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_box_extend_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.9999999993167, 1728.0000000006844)) }), unproved: &[0] },
    Row { case: "api_offset_box_upstream", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "api_offset_cylinder_extend_merge_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((230.90566508037588, 230.9084181465597)) }), unproved: &[0] },
    Row { case: "api_offset_cylinder_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((230.90566508037588, 230.9084181465597)) }), unproved: &[0] },
    Row { case: "api_shell_box_top_extend_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 24, 16], volume: Some((583.9999999989648, 584.0000000010344)) }), unproved: &[0] },
    Row { case: "api_shell_cylinder_r5_top_open_tol_1e6", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [5, 7, 5], volume: Some((130.76233912175363, 535.9760216487806)) }), unproved: &[2] },
    Row { case: "api_shell_cylinder_top_extend_merge_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [5, 7, 5], volume: Some((15.867315134185587, 90.4046364780928)) }), unproved: &[5] },
    Row { case: "api_shell_cylinder_top_face", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [5, 7, 5], volume: Some((15.867315134185587, 90.4046364780928)) }), unproved: &[5] },
    Row { case: "boolean_domain_problemShell12_face0_extend", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [2, 2, 2], volume: Some((558829.5687710958, 611435.6742107245)) }), unproved: &[1] },
    Row { case: "extended_box_inset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(false), counts: [6, 12, 8], volume: None }), unproved: &[0] },
    Row { case: "extended_box_outset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(false), counts: [6, 12, 8], volume: None }), unproved: &[0] },
    Row { case: "extended_cylinder_outset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(false), counts: [3, 3, 2], volume: None }), unproved: &[0] },
    Row { case: "fuzz00035", fact: None, unproved: &[0] },
    Row { case: "gen0005", fact: Some(Fact { sound: false, lines: Some(21), manifold: Some(true), counts: [6, 12, 8], volume: Some((2.6690999999984454e-5, 2.669100000001554e-5)) }), unproved: &[0] },
    Row { case: "gen0010", fact: Some(Fact { sound: false, lines: Some(21), manifold: Some(true), counts: [6, 12, 8], volume: Some((0.02148899999998113, 0.021489000000018892)) }), unproved: &[0] },
    Row { case: "gen0013", fact: Some(Fact { sound: false, lines: Some(41), manifold: Some(true), counts: [11, 24, 16], volume: Some((0.0020554999999597133, 0.0020555000000403163)) }), unproved: &[0] },
    Row { case: "gen0021", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((26690.999999984582, 26691.00000001541)) }), unproved: &[0] },
    Row { case: "gen0054", fact: Some(Fact { sound: false, lines: Some(41), manifold: Some(true), counts: [11, 24, 16], volume: Some((2.260499999954229e-6, 2.2605000000457976e-6)) }), unproved: &[0] },
    Row { case: "gen0084", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21488.99999998352, 21489.00000001648)) }), unproved: &[0] },
    Row { case: "gen0089", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((26.690999999978967, 26.691000000020995)) }), unproved: &[0] },
    Row { case: "gen0090", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21.48899999997859, 21.48900000002144)) }), unproved: &[0] },
    Row { case: "gen0098", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21.488999999985722, 21.489000000014265)) }), unproved: &[0] },
    Row { case: "gen0111", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((26690999.99997965, 26691000.000020336)) }), unproved: &[0] },
    Row { case: "gen0135", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21488999.99998509, 21489000.000014916)) }), unproved: &[0] },
    Row { case: "gen0155", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21.488999999982944, 21.489000000017068)) }), unproved: &[0] },
    Row { case: "gen0162", fact: Some(Fact { sound: false, lines: Some(21), manifold: Some(true), counts: [6, 12, 8], volume: Some((0.026690999999981504, 0.026691000000018526)) }), unproved: &[0] },
    Row { case: "gen0172", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((21.4889999999786, 21.489000000021402)) }), unproved: &[0] },
    Row { case: "gen0187", fact: Some(Fact { sound: false, lines: Some(21), manifold: Some(true), counts: [6, 12, 8], volume: Some((2.1488999999980038e-5, 2.1489000000019973e-5)) }), unproved: &[0] },
    Row { case: "gen0195", fact: Some(Fact { sound: false, lines: Some(41), manifold: Some(true), counts: [11, 24, 16], volume: Some((2.365499999961207e-6, 2.3655000000388247e-6)) }), unproved: &[0] },
    Row { case: "gen0218", fact: Some(Fact { sound: false, lines: Some(21), manifold: Some(true), counts: [6, 12, 8], volume: Some((2.1488999999988172e-5, 2.148900000001182e-5)) }), unproved: &[0] },
    Row { case: "gen0226", fact: Some(Fact { sound: false, lines: Some(41), manifold: Some(true), counts: [11, 24, 16], volume: Some((2.2604999999704333e-6, 2.2605000000295985e-6)) }), unproved: &[0] },
    Row { case: "member_box_extend_inset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((144.37499999990638, 144.37500000009373)) }), unproved: &[0] },
    Row { case: "member_box_extend_outset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((248.62499999985477, 248.62500000014518)) }), unproved: &[0] },
    Row { case: "member_cylinder_extend_outset", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((230.9056650807408, 230.9084181461948)) }), unproved: &[0] },
    Row { case: "member_cylinder_extend_outset_large", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 5, 4], volume: Some((7013.785259854306, 7013.818280647098)) }), unproved: &[0] },
    Row { case: "member_cylinder_extend_outset_tiny", fact: Some(Fact { sound: false, lines: Some(6), manifold: Some(true), counts: [3, 3, 2], volume: Some((1.0857327385620128e-8, 1.0857360717157605e-8)) }), unproved: &[0] },
    Row { case: "member_shell_cylinder_side", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(false), counts: [3, 3, 2], volume: None }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((851351.2039102692, 851352.5641352346)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2380494.2695893967, 2380494.553835641)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((100629.00255564605, 1526357.330140984)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2387130.5436387123, 2387461.32609615)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((566551.2054643197, 566552.5656328683)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_big_rad_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2728583.150081966, 2728583.447392285)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((702.5901656039537, 702.5964536449895)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((702.590167750921, 702.5964514633239)) }), unproved: &[0] },
    Row { case: "pe_Fillet_box_diff_cyl_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((702.5902250103707, 702.5963916879914)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((853.3968713187722, 853.4224550612647)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2121.131882342149, 2121.1744440212283)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((853.3955955163714, 853.4237491963364)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2121.132328466786, 2121.173972568323)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((853.3967768736477, 853.4225829555986)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box1_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2121.1323024653116, 2121.174016292478)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((87.8748322177717, 87.87564368547359)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((195.21598244320188, 195.22125612422104)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((19.651619558882793, 154.8308779651271)) }), unproved: &[1] },
    Row { case: "pe_Fillet_cyl_on_box_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((197.76231853354875, 197.92743359507458)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((87.87486502453012, 87.87561089439443)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((195.21579898975037, 195.22143954901193)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet1_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((55.109753084265314, 119.84532294652377)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet1_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((8.941206865238453, 376.7064566675965)) }), unproved: &[4] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet1_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((18.295103714095337, 153.48268155033782)) }), unproved: &[1] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet1_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((57.089137889583775, 117.89526041912298)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet1_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((3.049904129055283, 382.51048252392417)) }), unproved: &[4] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet2_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 24, 16], volume: Some((376.94496960307237, 1049.0767304510512)) }), unproved: &[8] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet2_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 24, 16], volume: Some((1562.5629028191072, 1562.668781511531)) }), unproved: &[8] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((55.109753084305886, 119.84532294648362)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((8.941206865289386, 376.7064566675459)) }), unproved: &[4] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((18.29510371410051, 153.48268155033313)) }), unproved: &[1] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((57.08913788961953, 117.89526041908756)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_fillet_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((3.049904129110526, 382.51048252386977)) }), unproved: &[4] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f0_d0_in_ext", fact: None, unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((7289181.334627435, 7291012.868750477)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f1_d0_in_ext", fact: None, unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [9, 18, 12], volume: Some((7559069.689287603, 7563403.25834789)) }), unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f2_d0_in_ext", fact: None, unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_hole_f2_d0_out_ext", fact: None, unproved: &[0] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f0_d0_in_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [13, 23, 15], volume: Some((424296.35182788613, 9255360.619135793)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f1_d0_in_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [14, 25, 16], volume: Some((572773.8676350384, 9867655.80970357)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f2_d0_in_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole2_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [13, 23, 15], volume: Some((370189.899461214, 10271631.703584788)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 20, 13], volume: Some((3315.874089958135, 1679345.7553404528)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f0_d0_out_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [12, 22, 14], volume: Some((13615.696247063563, 1556628.2984422955)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f1_d0_out_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 20, 13], volume: Some((2228.0683009589497, 1362911.5177480404)) }), unproved: &[3] },
    Row { case: "pe_Fillet_cyl_on_box_w_tan_hole_f2_d0_out_ext", fact: None, unproved: &[3] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f0_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((731251.9924344069, 731354.5872032335)) }), unproved: &[0] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f0_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2342299.677947037, 2344722.071256982)) }), unproved: &[0] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f1_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((728456.0108273058, 728536.0875744282)) }), unproved: &[0] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f1_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2375865.952638312, 2378865.680511143)) }), unproved: &[0] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f2_d0_in_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((515102.22370562237, 515204.7920376351)) }), unproved: &[0] },
    Row { case: "pe_Fillet_tilt_cyl_on_box_f2_d0_out_ext", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [8, 15, 10], volume: Some((2606487.858251228, 2608910.664384636)) }), unproved: &[0] },
    Row { case: "shell_file_problemShell10_face1_extend", fact: Some(Fact { sound: false, lines: None, manifold: None, counts: [6, 12, 8], volume: None }), unproved: &[4] },
    Row { case: "shell_file_problemShell10_face5_extend", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((277159.7187475474, 277160.13050636265)) }), unproved: &[4] },
    Row { case: "shell_file_problemShell16_face1_extend", fact: Some(Fact { sound: false, lines: None, manifold: None, counts: [6, 12, 8], volume: None }), unproved: &[0] },
    Row { case: "shell_file_problemShell3_face0_extend", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((112751.19385185752, 112751.19385214275)) }), unproved: &[0] },
    Row { case: "shell_file_problemShell4_face2_extend", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 5, 4], volume: Some((297626.95589966036, 300377.9152562086)) }), unproved: &[0] },
    Row { case: "shell_file_problemShell5_face5_extend", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((310677.4238153094, 310677.7619287007)) }), unproved: &[4] },
    Row { case: "static_offset_box_extend_merge_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.999999999313, 1728.0000000006878)) }), unproved: &[0] },
    Row { case: "static_offset_box_extend_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1727.9999999993167, 1728.0000000006844)) }), unproved: &[0] },
];

/// `topology.brep_local_operation`'s moved rows.
const LOCAL: [Row; 55] = [
    Row { case: "attributed_box_face0_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((949.9999985840045, 950.0000014159955)) }), unproved: &[0] },
    Row { case: "attributed_box_face0_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999984349543, 1050.0000015650455)) }), unproved: &[0] },
    Row { case: "attributed_box_face1_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999984288477, 1050.0000015711523)) }), unproved: &[0] },
    Row { case: "attributed_box_face2_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.999998503655, 1050.0000014963452)) }), unproved: &[0] },
    Row { case: "attributed_box_face3_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((949.9999985094942, 950.0000014905054)) }), unproved: &[0] },
    Row { case: "attributed_box_face4_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999985094832, 1050.0000014905172)) }), unproved: &[0] },
    Row { case: "attributed_box_face5_tilt", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1019.9999985036535, 1020.0000014963466)) }), unproved: &[0] },
    Row { case: "box_face0_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((949.9999985840045, 950.0000014159955)) }), unproved: &[0] },
    Row { case: "box_face0_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999984349543, 1050.0000015650455)) }), unproved: &[0] },
    Row { case: "box_face1_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999984288477, 1050.0000015711523)) }), unproved: &[0] },
    Row { case: "box_face2_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.999998503655, 1050.0000014963452)) }), unproved: &[0] },
    Row { case: "box_face3_in", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((949.9999985094942, 950.0000014905054)) }), unproved: &[0] },
    Row { case: "box_face4_out", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1049.9999985094832, 1050.0000014905172)) }), unproved: &[0] },
    Row { case: "box_face5_tilt", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1019.9999985036535, 1020.0000014963466)) }), unproved: &[0] },
    Row { case: "fc0000", fact: Some(Fact { sound: false, lines: Some(4), manifold: Some(true), counts: [20, 47, 31], volume: Some((2.553792057266841, 2692.5984122031236)) }), unproved: &[23] },
    Row { case: "fc0008", fact: Some(Fact { sound: false, lines: Some(4), manifold: Some(true), counts: [20, 47, 31], volume: Some((4.28440064465267, 2650.909909037013)) }), unproved: &[23] },
    Row { case: "fc0025", fact: Some(Fact { sound: false, lines: Some(4), manifold: Some(true), counts: [20, 47, 31], volume: Some((2.2416779084869605, 2612.2708172490284)) }), unproved: &[23] },
    Row { case: "gen0000", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((41.79159374393772, 1252.8167865587)) }), unproved: &[1] },
    Row { case: "gen0003", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((732.5375981119906, 732.8048410346888)) }), unproved: &[0] },
    Row { case: "gen0004", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((15.71616518189607, 1412.9636862426535)) }), unproved: &[2] },
    Row { case: "gen0009", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [7, 15, 10], volume: Some((1638.5307587844559, 2964.128374136311)) }), unproved: &[3] },
    Row { case: "gen0011", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [7, 15, 10], volume: Some((726.7192290186113, 750.3017650304208)) }), unproved: &[0] },
    Row { case: "gen0016", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((945.5003554838942, 945.5003584649178)) }), unproved: &[0] },
    Row { case: "gen0021", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((16.09452342159496, 1358.223788023094)) }), unproved: &[5] },
    Row { case: "gen0025", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((169.83812878615694, 1092.2005395236872)) }), unproved: &[2] },
    Row { case: "gen0026", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1123.5557605616857, 1123.5557635544014)) }), unproved: &[0] },
    Row { case: "gen0031", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((11.044727457326172, 989.1245646939427)) }), unproved: &[1] },
    Row { case: "gen0033", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((867.3315976648839, 879.3446169931301)) }), unproved: &[0] },
    Row { case: "gen0039", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1099.3974958548683, 1108.3617876090425)) }), unproved: &[0] },
    Row { case: "gen0040", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [5, 9, 6], volume: Some((930580.314212448, 1053508.0848287402)) }), unproved: &[0] },
    Row { case: "gen0041", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((31.023334405655962, 1131.2425921399413)) }), unproved: &[0] },
    Row { case: "gen0042", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((941.8331499859809, 941.8346528510634)) }), unproved: &[0] },
    Row { case: "gen0043", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((253.44830965922853, 1196.7579486313973)) }), unproved: &[2] },
    Row { case: "gen0047", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((821.149274786035, 821.3578477593109)) }), unproved: &[0] },
    Row { case: "gen0048", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((40.870406321497136, 1205.1845073680593)) }), unproved: &[8] },
    Row { case: "gen0050", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [7, 15, 10], volume: Some((64.78851635177533, 6579.375917430292)) }), unproved: &[10] },
    Row { case: "gen0051", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((837.8713477317641, 840.6998735645674)) }), unproved: &[0] },
    Row { case: "gen0052", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((754.3222100247783, 754.4888715147157)) }), unproved: &[0] },
    Row { case: "gen0055", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((345.22822322625456, 1288.537862198441)) }), unproved: &[2] },
    Row { case: "gen0057", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((76.37023191675347, 2007.9851978109061)) }), unproved: &[0] },
    Row { case: "gen0058", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((951.4358310256537, 957.6439391603485)) }), unproved: &[0] },
    Row { case: "gen0059", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((16.65061824786769, 908.538599691475)) }), unproved: &[8] },
    Row { case: "gen0065", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((300.1378037295029, 1250.548066683803)) }), unproved: &[2] },
    Row { case: "gen0067", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((33.71987404238019, 1871.9366903756509)) }), unproved: &[1] },
    Row { case: "gen0069", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((900.0639637678523, 900.0639696379874)) }), unproved: &[0] },
    Row { case: "gen0070", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [11, 27, 18], volume: Some((24.60429387377227, 1299.7088569205953)) }), unproved: &[0] },
    Row { case: "gen0071", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1126.3664839822945, 1126.3664873400876)) }), unproved: &[0] },
    Row { case: "gen0072", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1165.0526515319616, 1168.0033526054635)) }), unproved: &[0] },
    Row { case: "gen0074", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1325.7347050388714, 1332.7637473997472)) }), unproved: &[0] },
    Row { case: "gen0079", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [10, 21, 14], volume: Some((225.1461192527317, 1193.2653071301208)) }), unproved: &[2] },
    Row { case: "gen0080", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1025.104011148612, 1035.751803704292)) }), unproved: &[0] },
    Row { case: "gen0081", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((854.0631598701858, 854.3604960766808)) }), unproved: &[0] },
    Row { case: "gen0087", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [3, 3, 2], volume: Some((179.60722466652277, 1427.34769634472)) }), unproved: &[0] },
    Row { case: "gen0092", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((1106.685003520058, 1113.5728754117936)) }), unproved: &[0] },
    Row { case: "gen0095", fact: Some(Fact { sound: true, lines: Some(0), manifold: Some(true), counts: [6, 12, 8], volume: Some((927.1120423027227, 929.8803008327835)) }), unproved: &[0] },
];


const OFFSET_UNIT: &str = "offset.offset_executive_p2";

/// The offset rows where main split a circle into two arcs and this branch keeps it whole.
const ONE_CIRCLE: [&str; 3] = [
    "api_shell_cylinder_r5_top_open_tol_1e6",
    "api_shell_cylinder_top_extend_merge_in",
    "api_shell_cylinder_top_face",
];

/// The offset rows that main built and that are now refused (tangency-labs/solidcraft#21674):
/// unmerged extended insets of a body with a blind hole whose floor is thinner than twice the
/// wall, the bottom under it offset too (the open face is the top or a side). Main's body was
/// not the inset, and its faces crossed. By main's committed rows (`source.before.geometry`
/// and `result.geometry`, each the B-rep's tolerance and its vertices' box) and
/// `executive.geometry_parameters[0]`, the wall `w`:
/// - `box_diff_cyl_big_rad` (`f1`, `f2`): the block's bottom is at z -40.0000076, `w` is 10,
///   and main's result has a vertex at z -39.3333340, the inset of the hole's floor
///   (z -29.3333340, 10.6666737 above the bottom, less than `2 w`);
/// - `cyl_on_box_w_tan_hole` (`f1`, `f2`): the bottom is at z -58.4980240, `w` is 11.1404,
///   and main's result has a vertex at z -55.0139161, the inset of the hole's floor
///   (z -43.8735161, 14.6245079 above the bottom, less than `2 w`).
///
/// Every point of a solid's inset by `w` is at least `w` from the solid's complement, so at
/// least `w` above the lowest plane the solid reaches; where the face on that plane is left
/// open instead, it keeps its vertices and the lowest vertex stays on the plane (the `f0`
/// rows, which still build). Main's lowest vertex is 0.6666737 and 3.4841079 above that
/// plane: neither 0 nor at least `w`. The bottom's own inset is at `w` above it (z
/// -30.0000076 and -47.3576240), so the hole's inset wall and floor passed through the inset
/// bottom, 9.3333263 and 7.6562921 below it: the true inset has a through-hole there, which
/// an unmerged offset, keeping the input's topology (main's counts are the source's), cannot
/// make. The kernel's soundness check does not test for faces that cross, so main's fact
/// reads sound.
const CROSSING_INSETS: [&str; 4] = [
    "pe_Fillet_box_diff_cyl_big_rad_f1_d0_in_ext",
    "pe_Fillet_box_diff_cyl_big_rad_f2_d0_in_ext",
    "pe_Fillet_cyl_on_box_w_tan_hole_f1_d0_in_ext",
    "pe_Fillet_cyl_on_box_w_tan_hole_f2_d0_in_ext",
];

/// A [`CROSSING_INSETS`] row, `encoded`: it is refused (status 1001, `SM_ERR`, no result),
/// and the offset the executive built and kept (`executive_offset.geometry`) shows why, by
/// the measure of [`CROSSING_INSETS`]: its lowest vertex is above the source's lowest plane
/// by more than the tolerance (the face there is offset, not left open) and by less than the
/// wall less the tolerance, where an inset's is the wall above it.
fn crossing_inset_refused(encoded: &Value) -> Result<(), String> {
    let ints = |key: &str| encoded["ints"][key].clone();
    if ints("status") != serde_json::json!([1001])
        || ints("result.present") != serde_json::json!([0])
    {
        return Err(format!(
            "status {} with result.present {}, not a refusal",
            ints("status"),
            ints("result.present")
        ));
    }
    let value = |key: &str, i: usize| {
        encoded["values"][key][i]
            .as_f64()
            .ok_or_else(|| format!("no {key}[{i}]"))
    };
    let wall = value("executive.geometry_parameters", 0)?;
    let tolerance = value("source.before.geometry", 0)?;
    let rise = value("executive_offset.geometry", 3)? - value("source.before.geometry", 3)?;
    if tolerance < rise && rise < wall - tolerance {
        Ok(())
    } else {
        Err(format!(
            "the built offset's lowest vertex is {rise} above the source's, wall {wall}"
        ))
    }
}

/// The unit `id`.
fn unit(id: &str) -> Box<dyn UnitDiff> {
    crate::registry()
        .into_iter()
        .find(|u| u.id() == id)
        .unwrap_or_else(|| panic!("no unit {id}"))
}

/// Two runs of `case`: the encoded row of a plain run, and what the soundness measure found
/// and the bodies the runner handed over in a measured one.
fn replay(u: &dyn UnitDiff, case: &str) -> (Value, Vec<Soundness>, Vec<Captured>) {
    let c = regression_case(u, case);
    // the committed line from a run with nothing captured: measuring names the body's
    // geometry owners, which a runner may measure before recording them (local operation)
    let line = u.run_rust(&c).unwrap_or_else(|e| panic!("{case}: {e:?}"));
    crate::soundness::start();
    crate::dump::capture();
    let out = u.run_rust(&c);
    let bodies = crate::dump::take();
    let found = crate::soundness::take();
    if let Err(e) = out {
        panic!("{case}: {e:?}");
    }
    (encode(case, &line), found, bodies)
}

/// The edges of `b` that are not proved: an edge with a curve is proved when
/// `curve_on_surfaces` proves the curve within the edge's tolerance of both its faces (of
/// its one face for an edge on one face), or, with `at_ends`, when [`at_cylinder_end`]
/// proves it.
fn unproved(b: &Brep, at_ends: bool) -> Vec<u32> {
    let k = Kernel::default();
    let mut left = Vec::new();
    for e in brep_p1::edges(b, None).unwrap() {
        let Some(curve) = b.edge(e).unwrap().curve.as_ref() else {
            continue;
        };
        let tol = edge::tolerance(b, e).unwrap();
        let ivl = edge::interval(b, e).unwrap();
        let surfaces: Vec<_> = edge::faces(b, e, None)
            .unwrap()
            .into_iter()
            .map(|f| face_p2::surface(b, f).unwrap())
            .collect();
        let pair = match surfaces.as_slice() {
            [Some(s0), Some(s1)] => Some([*s0, *s1]),
            [Some(s0)] => Some([*s0, *s0]),
            _ => None,
        };
        let proved = pair.is_some_and(|pair| {
            curve_on_surfaces(&k, curve, ivl, pair, tol).unwrap_or(false)
                || at_ends && at_cylinder_end(&k, curve, ivl, pair[0], pair[1], tol)
                || at_ends && at_cylinder_end(&k, curve, ivl, pair[1], pair[0], tol)
        });
        if !proved {
            left.push(e.index());
        }
    }
    left
}

/// Whether `curve` over `ivl` is within `tol` of the bounded cylinder `cyl`, shown through the
/// plane `plane` that caps it, where `curve_on_surfaces` cannot show it directly: a circle on
/// the cylinder's end height. Its interval box of the curve's heights there is as wide as
/// its rounding of the rational arc, so the clamp to the cylinder's heights costs it a slack
/// of that size (`Shape::slack` in `curve_on_surfaces`).
///
/// With `Z` the cylinder's axis, `v(x) = (x - O) . Z / |Z|^2` the height and `[bot, top]`
/// its heights:
/// 1. `curve_on_surfaces` proves the curve within `tol / 4` of the cylinder evaluated out of
///    bounds (no height clamp): each `x` has a point `s` of it with `|s - x| <= tol / 4`, so
///    `|v(s) - v(x)| <= tol / (4 |Z|)`;
/// 2. it proves the curve within `tol / 4` of `plane`, normal `n`, through `P`:
///    `|(x - P) . n| <= |n| tol / 4`;
/// 3. so with `Z = n (n . Z) / |n|^2 + Zp`, `|v(x) - v(P)| <= beta` where
///    `beta = (|n . Z| tol / (4 |n|) + D |Zp|) / |Z|^2`, `D` bounding `|x - P|` over the
///    curve (its NURB's control points, whose hull holds it: the weights are positive);
/// 4. the surface is `O + v Z + R c(u)` (zero semi-angle, so `R` is constant), taken as its
///    formula as `curve_on_surfaces` takes it, so clamping `s` to `[bot, top]` moves it
///    along the axis by `|Z|` times its height's
///    excess, at most `beta + past + tol / (4 |Z|)` with `past` the distance of `v(P)` from
///    `[bot, top]`. So `x` is within `tol / 2 + (beta + past) |Z|` of the bounded cylinder,
///    which must be at most `tol` after a rounding allowance: each term is a sum of at most
///    a few dozen roundings of quantities at most `M` (the largest coordinate, radius or
///    height in play), so `1e-12` relative plus `1e-13 M` absolute covers it many times over.
///    It also covers the kernel clamping its height parameter rather than `v`: they differ by
///    `|R| |c . Z| / |Z|^2`, a few ulps of `|R|` for the frames `curve_on_surfaces` accepts.
fn at_cylinder_end(
    k: &Kernel,
    curve: &solidcore::curve::curve::Curve,
    ivl: solidcore::geom::extent1d::Extent1d,
    cyl: &Surface,
    plane: &Surface,
    tol: f64,
) -> bool {
    let (SurfaceKind::Cone(c), SurfaceKind::Plane(p)) = (cyl.kind(), plane.kind()) else {
        return false;
    };
    // the kinds `curve_on_surfaces` measures by their NURB, whose control points bound `D`
    // (it measures a line by its segment, which its base's span need not hold)
    if !matches!(curve.kind(), CurveKind::BSpline(_) | CurveKind::Ellipse(_)) {
        return false;
    }
    // a zero semi-angle: the surface's points at one angle differ by multiples of `Z`
    if c.semi_angle_deg() != 0.0 || c.rev().is_out_of_bounds_enabled() {
        return false;
    }
    let mut free = cyl.clone();
    if let SurfaceKind::Cone(c) = free.kind_mut() {
        c.set_out_of_bounds_enabled(true);
    }
    let quarter = tol / 4.0;
    if !curve_on_surfaces(k, curve, ivl, [&free, &free], quarter).unwrap_or(false)
        || !curve_on_surfaces(k, curve, ivl, [plane, plane], quarter).unwrap_or(false)
    {
        return false;
    }
    let Some(Ok((points, weights))) = curve
        .b_spline_base()
        .map(solidcore::nurbs::b_spline_curve::BSplineCurve::control_polygon)
    else {
        return false;
    };
    if weights.iter().any(|&w| w <= 0.0) {
        return false;
    }
    let pos = c.rev().position();
    let (o, z) = (pos.origin(), pos.z_axis());
    let zz = z.dot(z);
    let heights = cyl.step_uv_domain().v_interval();
    let (bot, top) = (heights.min(), heights.max());
    let pp = p.position();
    let (at, n) = (pp.origin(), pp.x_axis().cross(pp.y_axis()));
    let nn = n.dot(n);
    let d = points
        .iter()
        .map(|&x| (x - at).length())
        .fold(0.0, f64::max);
    let nz = n.dot(z);
    let zp = z - n * (nz / nn);
    let beta = (nz.abs() * quarter / nn.sqrt() + d * zp.length()) / zz;
    let hp = (at - o).dot(z) / zz;
    let past = (hp - top).max(bot - hp).max(0.0);
    let m = [
        o.length(),
        at.length(),
        d,
        bot.abs(),
        top.abs(),
        c.base_radius().abs(),
        1.0,
    ]
    .into_iter()
    .fold(0.0, f64::max);
    let bound = 2.0 * quarter + (beta + past) * zz.sqrt();
    let allowance = 1e-12 * bound + 1e-13 * m;
    bound + allowance <= tol
}

/// The type code of an exact circle (`SmCircle`).
const CIRCLE: i64 = 14021;

/// In an [`ONE_CIRCLE`] row: every circle edge of `b` is closed (one vertex at both ends),
/// so no circle is split into arcs.
fn assert_one_circle(case: &str, b: &Brep) {
    for e in brep_p1::edges(b, None).unwrap() {
        let Some(curve) = b.edge(e).unwrap().curve.as_ref() else {
            continue;
        };
        if curve.type_code() == CIRCLE {
            let v = edge::vertices(b, e, None).unwrap();
            assert_eq!(
                v.len(),
                1,
                "{case}: circle edge {} has vertices {v:?}",
                e.index()
            );
        }
    }
}

/// Whether two closed intervals meet.
fn overlap((a, b): (f64, f64), (c, d): (f64, f64)) -> bool {
    a <= d && c <= b
}

/// An outward shell of a box removes the original box from a larger one. The larger box
/// extends by one wall thickness along the opened face's axis and two along the other axes.
/// The generated boxes have sides `2s`, `3s`, `4s` and a wall of `0.05s`.
fn outward_box_shell_volume(unit: &str, case: &str) -> Option<f64> {
    if unit != OFFSET_UNIT {
        return None;
    }
    match case {
        // x opening, s = 0.1: (2.05 * 3.1 * 4.1 - 24) * s^3
        "gen0013" => Some(0.002_055_5),
        // y opening, s = 0.01: (2.1 * 3.05 * 4.1 - 24) * s^3
        "gen0054" | "gen0226" => Some(0.000_002_260_5),
        // z opening, s = 0.01: (2.1 * 3.1 * 4.05 - 24) * s^3
        "gen0195" => Some(0.000_002_365_5),
        _ => None,
    }
}

/// The copied-edge proof from #29349 brings the eight original box edges off the opening
/// rim and the four far-side corners within the result's tolerance limit. Test #59 still
/// reports the twelve outer edges and the four edges on the original rim. Test #82 still
/// reports the eight outer corners and four original rim corners. Those reports stop the
/// check before `AssertValid`, which supplies the last line.
fn outward_box_shell_checks(lines: &[String]) -> bool {
    let edges = lines
        .iter()
        .filter(|line| line.starts_with("SmBrep::Test #59 "))
        .count();
    let vertices = lines
        .iter()
        .filter(|line| line.starts_with("SmBrep::Test #82 "))
        .count();
    let skipped = lines
        .iter()
        .filter(|line| line.as_str() == "AssertValid skipped: ValidatePointers failed")
        .count();
    (edges, vertices, skipped) == (16, 12, 1) && lines.len() == edges + vertices + skipped
}

/// Asserts each of `rows` of unit `id` (module docs, steps 1 to 4).
fn assert_rows(id: &str, rows: &[Row]) {
    let u = unit(id);
    let mut failures = Vec::new();
    for row in rows {
        let case = row.case;
        let (encoded, found, bodies) = replay(u.as_ref(), case);
        match (&row.fact, found.as_slice()) {
            (None, []) => {}
            (Some(_), []) if CROSSING_INSETS.contains(&case) => {
                if let Err(why) = crossing_inset_refused(&encoded) {
                    failures.push(format!("{case}: {why}"));
                }
            }
            (Some(main), [now]) => {
                let box_shell_volume = outward_box_shell_volume(id, case);
                let checks_match = if box_shell_volume.is_some() {
                    now.check
                        .as_ref()
                        .is_ok_and(|lines| outward_box_shell_checks(lines))
                } else {
                    now.check.as_ref().ok().map(Vec::len) == main.lines
                };
                if now.sound() != main.sound || !checks_match || now.manifold != main.manifold {
                    failures.push(format!("{case}: soundness {}", now.line()));
                }
                let mut counts = main.counts;
                if ONE_CIRCLE.contains(&case) {
                    counts[1] -= 1;
                    counts[2] -= 1;
                }
                if now.counts != counts {
                    failures.push(format!("{case}: counts {:?}", now.counts));
                }
                let volume = match &now.volume {
                    Some(VolumeSign::Positive(e)) => Some((e.lo, e.hi)),
                    _ => None,
                };
                match (main.volume, volume) {
                    (None, None) => {}
                    (Some(m), Some(n)) if overlap(m, n) => {}
                    (m, n) => failures.push(format!("{case}: volume {n:?} against main's {m:?}")),
                }
                if let Some(expected) = box_shell_volume {
                    if !volume.is_some_and(|(lo, hi)| (lo..=hi).contains(&expected)) {
                        failures.push(format!(
                            "{case}: volume {volume:?} does not enclose {expected}"
                        ));
                    }
                }
            }
            (m, n) => failures.push(format!(
                "{case}: {} soundness measures against main's {}",
                n.len(),
                usize::from(m.is_some())
            )),
        }
        if bodies.len() != row.unproved.len() {
            failures.push(format!("{case}: {} bodies", bodies.len()));
        }
        for (c, &main) in bodies.iter().zip(row.unproved) {
            let b = c.brep.as_ref().unwrap_or_else(|e| panic!("{case}: {e}"));
            // main's count is `curve_on_surfaces`' alone; where that is 0, it stays 0 with
            // `at_cylinder_end` too, so either way the two counts are by the same measure
            let mut left = unproved(b, false);
            if left.len() > main && main == 0 {
                left = unproved(b, true);
            }
            if left.len() > main {
                failures.push(format!(
                    "{case}: {} {}: unproved {left:?}, main {main}",
                    c.label, c.n
                ));
            }
            if ONE_CIRCLE.contains(&case) {
                assert_one_circle(case, b);
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn offset_rows_keep_mains_facts() {
    assert_rows(OFFSET_UNIT, &OFFSET);
}

#[test]
fn local_operation_rows_keep_mains_facts() {
    assert_rows("topology.brep_local_operation", &LOCAL);
}

/// The shell mass properties `[area, volume, mass]` of [`FILLET`]'s rows on main.
const FILLET_MAIN_MASS: [(&str, [f64; 3]); 2] = [
    (
        "real-box-fillet1v-r3-shell-closed",
        [3516.2566310324937, 3485.973445725496, 3485.973445725496],
    ),
    (
        "real-box-fillet4v-r3-shell-closed",
        [3457.026524130091, 3431.893782901762, 3431.893782901762],
    ),
];

/// The record's mass accuracy (`brep_mass_properties`' relative accuracy 1e-4).
const MASS_ACCURACY: f64 = 1e-4;

/// Asserts that the new value `n` and main's `o` are each within the record's accuracy of
/// the certified enclosure `[lo, hi]` of the true value, and that the enclosure is narrow
/// enough to say so: `|n - o| / 2 + (hi - lo)` within that accuracy (as
/// `tests/moved_mass_rows` classifies an EQUAL entry).
fn assert_mass_within_accuracy(what: &str, o: f64, n: f64, lo: f64, hi: f64) {
    let scale = o.abs().max(n.abs());
    let allowed = MASS_ACCURACY * scale;
    for x in [o, n] {
        assert!(
            lo - allowed <= x && x <= hi + allowed,
            "{what}: {x} beyond [{lo}, {hi}]"
        );
    }
    assert!(
        (n - o).abs() / 2.0 + (hi - lo) <= allowed,
        "{what}: enclosure [{lo}, {hi}] too wide for {o} against {n}"
    );
}

/// [`FILLET`]'s rows (module docs, steps 1 to 5).
#[test]
fn fillet_rows_keep_mains_facts_and_mass_within_accuracy() {
    let id = "blend.fillet_executive_p3";
    assert_rows(id, &FILLET);
    let u = unit(id);
    for (case, main) in FILLET_MAIN_MASS {
        let (encoded, _, bodies) = replay(u.as_ref(), case);
        let now: Vec<f64> = encoded["values"]["shell_mass_properties"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        let [c] = bodies.as_slice() else {
            panic!("{case}: {} bodies", bodies.len());
        };
        let mut b = c.brep.as_ref().unwrap().clone_standing_for_self().unwrap();
        let k = Kernel::default();
        let e = enclose_mass_properties(&k, &mut b, 1e-5).unwrap();
        assert_mass_within_accuracy(case, main[0], now[0], e.area.lo, e.area.hi);
        for i in [1, 2] {
            assert_mass_within_accuracy(case, main[i], now[i], e.volume.lo, e.volume.hi);
        }
    }
}

/// One [`Row`] as `main_facts.rs` writes it: `case`'s soundness facts and the unproved edge
/// count of each captured body, as this tree measures them.
fn row_line(u: &dyn UnitDiff, case: &str) -> String {
    let (_, found, bodies) = replay(u, case);
    let fact = match found.as_slice() {
        [] => "None".to_string(),
        [s] => {
            let volume = match &s.volume {
                Some(VolumeSign::Positive(e)) => format!("Some(({:?}, {:?}))", e.lo, e.hi),
                _ => "None".to_string(),
            };
            format!(
                "Some(Fact {{ sound: {}, lines: {:?}, manifold: {:?}, counts: {:?}, volume: {volume} }})",
                s.sound(),
                s.check.as_ref().ok().map(Vec::len),
                s.manifold,
                s.counts,
            )
        }
        many => panic!("{case}: {} soundness measures", many.len()),
    };
    let unproved: Vec<usize> = bodies
        .iter()
        .map(|c| {
            unproved(
                c.brep.as_ref().unwrap_or_else(|e| panic!("{case}: {e}")),
                false,
            )
            .len()
        })
        .collect();
    format!("    Row {{ case: {case:?}, fact: {fact}, unproved: &{unproved:?} }},\n")
}

/// Writes `main_facts.rs` (to `$WR495_FACTS_OUT`) as this tree measures [`FILLET`]'s,
/// [`OFFSET`]'s and [`LOCAL`]'s cases. Run on main (`$MAIN_SHA`), with this module, `lib.rs`'s
/// line for it, the runners' `crate::dump::body` hooks it reads and this branch's
/// `offset/curve_on_surfaces.rs` (the measure [`unproved`] uses) copied in, it writes the
/// committed file: the kernel is main's but for that file, so the facts are main's, counted by
/// this branch's measure. Main's `keeps_old_edge` calls the file too; its one change cuts a
/// crease crossing whose parameter rounds onto a segment's end at that end, where main left a
/// piece of no length that no halving proves; no other crossing is cut differently (`git diff origin/main -- <those files> | git apply` in a worktree at main, then
/// `cargo test --profile goldens -p goldens --lib -- --ignored --exact wr495_rows::main_facts`).
#[test]
#[ignore = "generator: run on main with this module's hooks"]
fn main_facts() {
    use std::fmt::Write as _;
    let out = std::env::var("WR495_FACTS_OUT").expect("WR495_FACTS_OUT");
    let sha = std::env::var("MAIN_SHA").expect("MAIN_SHA");
    let mut s = format!(
        "// Main's facts of each moved row, measured on main {sha} by `wr495_rows::main_facts`\n\
         // (see the module docs), with this branch's `curve_on_surfaces`, so both sides are\n\
         // counted by one measure. Generated: do not edit.\n"
    );
    let units: [(&str, &str, &[Row]); 3] = [
        ("FILLET", "blend.fillet_executive_p3", &FILLET),
        ("OFFSET", OFFSET_UNIT, &OFFSET),
        ("LOCAL", "topology.brep_local_operation", &LOCAL),
    ];
    for (name, id, rows) in units {
        let u = unit(id);
        let n = rows.len();
        writeln!(
            s,
            "\n/// `{id}`'s moved rows.\nconst {name}: [Row; {n}] = ["
        )
        .expect("written");
        for row in rows {
            s.push_str(&row_line(u.as_ref(), row.case));
        }
        s.push_str("];\n");
    }
    std::fs::write(&out, s).expect("written");
}
