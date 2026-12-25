// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::composite_curve::p1` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::COMPOSITE_CURVE_TYPE;
use crate::curve::curve::p2::CURV_BASE_TYPE;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::curve::CurveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::ObjectKey;
use crate::geom::attribute;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{self, Bounded};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, vector_project_to_plane,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{self, ObjectRef};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BoundingBoxRequest, BoundingBoxes, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;

pub const OP: &str = "curve::composite_curve::p1::CompositeCurve";
pub const OP_NEW: &str = "curve::composite_curve::p1::CompositeCurve::with_curves";
pub const OP_KNOTS: &str = "curve::composite_curve::p1::CompositeCurve::knots";
pub const OP_BOX: &str = "curve::composite_curve::p1::CompositeCurve::calculate_bounding_box";
pub const OP_APPROX: &str = "curve::composite_curve::p1::CompositeCurve::approximate_curve";
pub const OP_ORIENT: &str =
    "curve::composite_curve::p1::CompositeCurve::compute_projected_loop_orientation";
pub const OP_BUILD: &str = "curve::composite_curve::p1::CompositeCurve::build_composites_from_curves";
pub const OP_CORNER: &str = "curve::composite_curve::p1::create_corner";

// ---- type codes -----------------------------------------------------------------------

/// `SmCompositeCurve_TYPE` (`CURV_BASE_TYPE + 32`).
pub const TYPE: i64 = COMPOSITE_CURVE_TYPE;
/// `SmCompositeCurve::GetTypeString`.
pub const TYPE_STRING: &str = "SmCompositeCurve_TYPE";
/// `SmCompositeCurve::GetClassString`.
pub const CLASS_STRING: &str = "SmCompositeCurve";

/// `SmCompositeCurveRegion_TYPE` (`CURV_BASE_TYPE + 38`).
pub const REGION_TYPE: i64 = CURV_BASE_TYPE + 38;
/// `SmCompositeCurveRegion::GetTypeString`.
pub const REGION_TYPE_STRING: &str = "SmCompositeCurveRegion_TYPE";
/// `SmCompositeCurveRegion::GetClassString`.
pub const REGION_CLASS_STRING: &str = "SmCompositeCurveRegion";

/// `SmCompositeCurveSegment_TYPE` (`CURV_BASE_TYPE + 40`).
pub const SEGMENT_TYPE: i64 = CURV_BASE_TYPE + 40;
/// `SmCompositeCurveSegment::GetTypeString`.
pub const SEGMENT_TYPE_STRING: &str = "SmCompositeCurveSegment_TYPE";
/// `SmCompositeCurveSegment::GetClassString`.
pub const SEGMENT_CLASS_STRING: &str = "SmCompositeCurveSegment";

/// `SmOffsetMapAttribute_TYPE` (`CURV_BASE_TYPE + 200`).
pub const OFFSET_MAP_ATTRIBUTE_TYPE: i64 = CURV_BASE_TYPE + 200;

/// `SmCompositeCurve::IsKindOf`: `SmCompositeCurve_TYPE` or a base type of
/// `SmCurve`.
#[must_use]
pub fn is_kind_of(t: i64) -> bool {
    t == TYPE || crate::curve::curve::p2::is_kind_of(t)
}

/// `SmCompositeCurveRegion::IsKindOf`: `SmCompositeCurveRegion_TYPE` or a base type
/// of `SmAObject`.
#[must_use]
pub const fn region_is_kind_of(t: i64) -> bool {
    t == REGION_TYPE || a_object::is_kind_of(t)
}

// ---- SmOffsetMapAttribute -------------------------------------------------------------

/// The attribute recording where an offset curve came from (`SmOffsetMapAttribute`,
/// attribute id `SM_AI_OFFSETMAP`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffsetMapAttribute {
    /// `SmAttribute::m_lAttributeID`.
    pub attribute_id: u64,
    /// `m_bCornerOffset`: the curve is a corner (fills the gap between two offsets).
    pub corner_offset: bool,
    /// `m_bLeftHandOffset`: the curve is a left hand offset.
    pub left_hand_offset: bool,
    /// `m_lCompositeIndex`: index of the originating composite curve.
    pub composite_index: u64,
    /// `m_lCurve`: index of the originating curve in its composite.
    pub curve: u64,
    /// `m_lOtherCurve`: for a corner, the index of the other curve.
    pub other_curve: u64,
    /// `m_pOriginator`: the curve that was offset.
    pub originator: Option<ObjectRef>,
    /// `m_dApproxErr`: largest error of the offset approximation.
    pub approx_err: f64,
}

impl OffsetMapAttribute {
    /// `SmOffsetMapAttribute(lAttributeID, bCornerOffset, bLeftHandOffset,
    /// lCompositeIndex, lCurve, lOtherCurve, pOrigCurve, dApproxErr)`.
    #[must_use]
    pub const fn new(
        attribute_id: u64,
        corner_offset: bool,
        left_hand_offset: bool,
        composite_index: u64,
        curve: u64,
        other_curve: u64,
        originator: Option<ObjectRef>,
        approx_err: f64,
    ) -> Self {
        Self {
            attribute_id,
            corner_offset,
            left_hand_offset,
            composite_index,
            curve,
            other_curve,
            originator,
            approx_err,
        }
    }

    /// `GetCornerOffset`.
    #[must_use]
    pub const fn corner_offset(&self) -> bool {
        self.corner_offset
    }

    /// `GetCurve`.
    #[must_use]
    pub const fn curve(&self) -> u64 {
        self.curve
    }

    /// `GetOtherCurve`.
    #[must_use]
    pub const fn other_curve(&self) -> u64 {
        self.other_curve
    }

    /// `GetOrigCurve`.
    #[must_use]
    pub const fn orig_curve(&self) -> Option<ObjectRef> {
        self.originator
    }

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        OFFSET_MAP_ATTRIBUTE_TYPE
    }

    /// `GetTypeString`.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmOffsetMapAttribute_TYPE"
    }

    /// `IsKindOf`: `SmOffsetMapAttribute_TYPE` or a base type of `SmAttribute`.
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        t == OFFSET_MAP_ATTRIBUTE_TYPE
            || t == attribute::type_code::ATTRIBUTE
            || object::is_kind_of(t)
    }
}

/// Result of [`CompositeCurve::approximate_curve`].
#[derive(Debug, Clone)]
pub struct CompositeApproximation {
    /// `rpNewBSplineCurve`: the joined approximation, `None` when the join is not a
    /// valid curve (C0 in its interior).
    pub curve: Option<BSplineCurve>,
    /// `rdMaxGap3d`: the largest interior end gap or segment approximation error.
    pub max_gap: f64,
}

/// A curve waiting for its composite: an input item or a new gap line.
#[derive(Debug)]
pub enum Pending {
    Item(usize),
    Line(BSplineCurve),
}

// ---- offset corners -------------------------------------------------------------------

/// The corner shapes of the offsetters (`SmOffsetCornerType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum OffsetCornerType {
    /// `SM_OC_LINEAR_EXTENSION`: two lines from the offset ends to the
    /// intersection of their linear extensions.
    LinearExtension = 0,
    /// `SM_OC_FILLET_CORNER`: an arc centred on the original vertex.
    FilletCorner = 1,
    /// `SM_OC_LINEAR_CHAMFER`: the extension lines trimmed by a chamfer line.
    LinearChamfer = 2,
    /// `SM_OC_CURVE_EXTENSION` (SolidCraft change, tangency-labs/smlib 54148db): each
    /// offset continues as its own curve to where the two meet. Only
    /// `PrimitiveCreation::create_taper_extrude` takes it: there each wall continues as
    /// its own surface (a line's plane, an arc's cone) and neighbouring walls meet along
    /// their intersection. The offsetters refuse it.
    CurveExtension = 3,
}

/// The two curves of a chamfer intersection, named by their solutions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerHandle(pub u8, pub Extent1d);

impl SolutionObject for CornerHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}

/// The parameters along the linear extensions (`dT1` from `p1` along `v1`, `dT2`
/// from `p2` along `v2`) of the corner's extension lines.
pub fn extension_params(p1: Point3, v1: Vec3, p2: Point3, v2: Vec3) -> Result<(f64, f64)> {
    let mut t1 = 0.0;
    let mut t2 = 0.0;
    if v1.length_squared() > EFF_ZERO_SQ && v2.length_squared() > EFF_ZERO_SQ {
        (t1, t2) = line_line_closest_point(p1, v1, p2, v2)?;
    } else if v1.length_squared() > EFF_ZERO_SQ {
        t1 = line_closest_point(p1, v1, p2);
    } else {
        t2 = line_closest_point(p2, v2, p1);
    }
    Ok((t1, t2))
}

/// The curve handle of [`curve_classify`]'s point solves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrigHandle(pub Extent1d);

impl SolutionObject for OrigHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

// ---- sorted break lists ---------------------------------------------------------------

/// `sm_TrimFirstBreak`: puts `value` into the increasing `breaks` as the first
/// entry, removing the entries before it (an entry `SM_ARE_SAME` as `value` is
/// replaced); a `value` above every entry leaves only itself.
pub fn trim_first_break(breaks: &mut Vec<f64>, value: f64) {
    for ii in 0..breaks.len() {
        let Some(&b) = breaks.get(ii) else {
            break;
        };
        // replace repeated values
        if are_same(value, b) {
            if let Some(slot) = breaks.get_mut(ii) {
                *slot = value;
            }
            breaks.drain(..ii);
            return;
        }

        // insert prior to first value larger than NewDouble
        if value < b {
            breaks.insert(ii, value);
            breaks.drain(..ii);
            return;
        }
    }

    // larger than all entries - replace array
    breaks.clear();
    breaks.push(value);
}

/// `sm_TrimLastBreak`: puts `value` into the increasing `breaks` as the last entry,
/// removing the entries after it (an entry `SM_ARE_SAME` as `value` is replaced); a
/// `value` above every entry is appended.
pub fn trim_last_break(breaks: &mut Vec<f64>, value: f64) {
    for ii in 0..breaks.len() {
        let Some(&b) = breaks.get(ii) else {
            break;
        };
        // replace repeated values
        if are_same(value, b) {
            if let Some(slot) = breaks.get_mut(ii) {
                *slot = value;
            }
            breaks.truncate(ii + 1);
            return;
        }

        // insert prior to first value larger than NewDouble
        if value < b {
            breaks.insert(ii, value);
            breaks.truncate(ii + 1);
            return;
        }
    }

    // larger than all entries - add to end of array
    breaks.push(value);
}

/// `sm_InsertSortedBreaks`: inserts `value` into the increasing `breaks` before the
/// first larger entry, unless an entry is `SM_ARE_SAME` as it.
pub fn insert_sorted_breaks(breaks: &mut Vec<f64>, value: f64) {
    for ii in 0..breaks.len() {
        let Some(&b) = breaks.get(ii) else {
            break;
        };
        // skip repeated values
        if are_same(value, b) {
            return;
        }

        if value < b {
            breaks.insert(ii, value);
            return;
        }
    }

    // larger than all entries - add to end of array
    breaks.push(value);
}

/// Maps a non-empty sub-interval `comp_tgt` of a segment's composite span
/// `[comp_start, comp_end]` back onto the segment's natural interval `seg_ivl`,
/// reversing within `seg_ivl` when `!same_sense` (`WR-34`).
fn map_composite_sub_interval(
    comp_start: f64,
    comp_end: f64,
    comp_tgt: Extent1d,
    seg_ivl: Extent1d,
    same_sense: bool,
) -> Extent1d {
    let seg_min = seg_ivl.min();
    let seg_max = seg_ivl.max();
    if same_sense {
        let map_forward = |t: f64| {
            if t <= comp_start {
                seg_min
            } else if t >= comp_end {
                seg_max
            } else if comp_start == seg_min {
                seg_ivl.clamp_value(t)
            } else {
                seg_ivl.clamp_value(seg_min + (t - comp_start))
            }
        };
        Extent1d::from_min_max(map_forward(comp_tgt.min()), map_forward(comp_tgt.max()))
    } else {
        let map_reversed = |t: f64| {
            if t <= comp_start {
                seg_max
            } else if t >= comp_end {
                seg_min
            } else {
                seg_ivl.clamp_value(seg_max - (t - comp_start))
            }
        };
        Extent1d::from_min_max(map_reversed(comp_tgt.max()), map_reversed(comp_tgt.min()))
    }
}

/// Intersects `interval` with a segment's composite span starting at
/// `next_comp_start` (or `seg_ivl.min()` for the first valid segment), advances
/// `next_comp_start`, and maps the overlap onto `seg_ivl` (`WR-34`).
pub fn fixed_segment_target_interval(
    seg_ivl: Extent1d,
    same_sense: bool,
    interval: Extent1d,
    next_comp_start: &mut Option<f64>,
) -> Extent1d {
    if seg_ivl.has_negative_length() {
        return Extent1d::new();
    }
    let (comp_start, comp_end) = if let Some(start) = *next_comp_start {
        (start, start + seg_ivl.length())
    } else {
        (seg_ivl.min(), seg_ivl.max())
    };
    *next_comp_start = Some(comp_end);
    let Ok(comp_tgt) = Extent1d::from_min_max(comp_start, comp_end).intersect(&interval) else {
        return Extent1d::new();
    };
    map_composite_sub_interval(comp_start, comp_end, comp_tgt, seg_ivl, same_sense)
}
