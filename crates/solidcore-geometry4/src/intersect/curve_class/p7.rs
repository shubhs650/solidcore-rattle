// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p7` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::native_affine::exact_four_products_zero;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::eff_zero_ang_rad;
use crate::geom::tol::scaled_zero;
use crate::geom::tol::ScaledZero;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::intersect::point_class::Precedence;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

use super::p1::missing_defect;
use super::p1::IntervalPosition;
use super::p1::TouchData;
use super::p1::PC_NO_OBJECT;

const OP_INDEX: &str = "intersect::curve_class::p7::point_class_by_index";
pub const OP_COLLAPSE: &str = "intersect::curve_class::p7::collapse_interval";
pub const OP_COIN: &str = "intersect::curve_class::p7::are_coincident_maybe";
pub const OP_FACE: &str = "intersect::curve_class::p7::classify_face_interval";
pub const OP_FILLET: &str = "intersect::curve_class::p7::set_do_filleting_geometry";
pub const OP_GEOM: &str = "intersect::curve_class::p7";

/// `SM_UNDEF_ULONG`: the loop index of a touch found without a target list.
pub const UNDEF_LOOP_INDEX: u64 = 123_456_789;

/// The verdict of [`CurveClassification::are_coincident_maybe`] (upstream `SmBoolean`
/// `FALSE`, `TRUE`, `UNSURE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CoincidentMaybe {
    /// `FALSE`: not a coincident-maybe case, or not a fixable one.
    No,
    /// `TRUE`: a fixable coincident-maybe case (remove the reported interval end).
    Fixable,
    /// `UNSURE`: an edge classification whose object is not an edge.
    Unsure,
}

impl CoincidentMaybe {
    /// The upstream value (`FALSE` 0, `TRUE` 1, `UNSURE` 2).
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::No => 0,
            Self::Fixable => 1,
            Self::Unsure => 2,
        }
    }
}

// ---- classify face interval ------------------------------------------------------------

/// The classification data `ClassifyFaceInterval` reads besides the interval.
pub struct FaceIntervalContext<O> {
    pub doing_fillets: bool,
    pub curve: Option<O>,
    pub uv_curve1: Option<O>,
    pub src_zone_tol_3d: f64,
    pub face: O,
    pub old_face: Option<O>,
    pub do_point_classify: bool,
    pub uv_space_okay: bool,
    pub face_index: Option<u64>,
}

/// The answer of a face query on an interval end: inside the face, and whether the
/// answer is to be doubted (`bPossibleProblem`).
#[derive(Debug, Clone, Copy, Default)]
pub struct EndInside {
    pub inside: bool,
    pub possible_problem: bool,
}

pub fn bad_boundary() -> SolidError {
    SolidError::invalid_input(OP_INDEX, "boundary index out of range")
}

pub fn empty_classification(op: &'static str) -> SolidError {
    SolidError::invalid_input(op, "empty classification")
}

/// A read-only adapter: `EdgeCurveOnClassify` and `Point3DClassify` run on a copy of
/// the face's B-rep (#614); `PointClassify` runs over the unchanged topology (a UV trim
/// it would make defers); `FindVertexSector` defers until the caller gives mutable
/// access ([`CurveClassification::classify_face_interval_mut`]).
pub struct ReadOnly<'g, G>(pub &'g G);

/// The error of a `Point3DClassify` whose face or classified entity the adapter
/// cannot resolve.
pub fn unresolved_3d() -> SolidError {
    // DISPATCH GAP: the adapter cannot resolve the face handle to its `Brep` face
    // (`ClassGeometry::topology_entity`) or a classified entity back to a handle.
    SolidError::unported("SmFace::Point3DClassify", "query.face_p1")
}

/// The error of a `PointClassify` whose face or classified entity the adapter cannot
/// resolve.
pub fn unresolved_uv() -> SolidError {
    // DISPATCH GAP: the adapter cannot resolve the face handle to its `Brep` face
    // (`ClassGeometry::topology_entity`) or a classified entity back to a handle.
    SolidError::unported("SmFace::PointClassify", "query.face_p2")
}

/// Not upstream (#27212): what one curve and one seam edge are compared under in
/// [`SeamProofs`]: the classification's curve (its handle), the seam edge, and the
/// intersection tolerance the run is proved within. The edge's curve and interval are
/// those of the edge handle over the geometry `CleanupAndValidate` reads, which it does not
/// change.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SeamRun<O> {
    /// The handle of the classification's curve (`None` only for a classification with no
    /// curve, which `AreCoincidentMaybe` refuses before it asks).
    pub curve: Option<O>,
    /// The seam edge.
    pub edge: O,
    /// The radius the run is proved within.
    pub tolerance: f64,
}
