// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p4` has in this crate, besides all that the crates below have under this name.


#[cfg(doc)]
use crate::curve::curve::p2::FindCurveDistanceExtrema;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::unitize_tangent;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::line::Line;
use crate::error::curve::{CurveFailure, FunctionGap, PropertyOption};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, tol3d};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::{max2, max4, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};

pub const OP_CHAIN: &str = "curve::curve::p4::fix_chain_curves_list";
pub const OP_EFO: &str = "curve::curve::p4::CurvePropertyEfo::evaluate";
pub const OP_TAN: &str = "curve::curve::p4::CcTangentIntEnfo::static_evaluate";
pub const OP_DIST_AT: &str = "curve::curve::p4::CpDistAtEnfo::evaluate";

/// The link chosen so far in one scan of [`fix_chain_curves_list`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Link {
    /// `pNextCrv == NULL` (no link yet).
    None,
    /// The curve at this input index.
    Index(usize),
}

/// Result of [`analytic_curve_intersect`].
#[derive(Debug, Clone, PartialEq)]
pub struct AnalyticIntersection<O> {
    /// Intersections found (`start.parameters`: `[this param, other param]`).
    pub solutions: Vec<Solution<O>>,
    /// Whether the general curve/curve intersector must be called.
    pub needs_more_intersections: bool,
}

/// The objects of the plane intersection's solutions: the curve and the plane with
/// their natural interval and UV domain (upstream's objects are the curve and the
/// plane, whose parameter intervals `IdenticalSolutions` reads; nothing else reads
/// them).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlaneHandle {
    Curve(Extent1d),
    Plane(Extent2d),
}

impl SolutionObject for PlaneHandle {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve(_) => ObjectKind::Curve,
            Self::Plane(_) => ObjectKind::Surface,
        }
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        match self {
            Self::Curve(ivl) => Some(*ivl),
            Self::Plane(_) => None,
        }
    }

    fn natural_uv_domain(&self) -> Option<Extent2d> {
        match self {
            Self::Curve(_) => None,
            Self::Plane(domain) => Some(*domain),
        }
    }
}

// ---- validity -----------------------------------------------------------------------------

/// `SmCurve::AssertValid` of a curve of dimension `dim` and class `class_string`
/// (`GetClassString`) owned by `owner`, reporting for the object `key` into `list`:
/// the `SmAObject` checks (unless `level_given`), then test 0, the owner is `NULL`,
/// an edge, edge use, surface of extrusion or revolution, curve in volume, offset
/// curve or curve on surface, or (2D curves) a face. `true` when every check passes.
///
/// # Errors
///
/// Those of [`AssertReport::new`].
pub fn assert_valid_base(
    owner: Option<ObjectRef>,
    dim: u64,
    class_string: &'static str,
    list: Option<&mut AssertArray>,
    level_given: bool,
    key: ObjectKey,
) -> Result<bool> {
    // check base class validity
    let mut rtn = true;

    // call the base class AssertValid
    rtn &= if level_given {
        true
    } else {
        a_object::assert_valid(false)
    };

    // check type of SmCurve::m_pOwner
    let owner_ok = owner.is_none_or(|o| {
        matches!(
            o.type_code,
            labels::EDGE_TYPE
                | labels::EDGEUSE_TYPE
                | labels::SURF_OF_EXTRUSION_TYPE
                | labels::SURF_OF_REVOLUTION_TYPE
                | super::p2::CRV_IN_VOLUME_TYPE
                | super::p2::OFFSET_CURVE_TYPE
                | super::p2::CRV_ON_SURF_TYPE
                // IsKindOf(SmCrvOnSurf_TYPE) of an SmTangentField owner
                | super::p2::TANGENT_FIELD_TYPE
        ) || (dim == 2 && o.type_code == labels::FACE_TYPE)
    });
    rtn &= if owner_ok {
        if let Some(l) = list {
            l.set_last_add(false);
        }
        true
    } else {
        if let Some(l) = list {
            let r = AssertReport::new(ReportSpec {
                reporter: Some(key),
                test_index: 0,
                test_class: labels::CURVE_TYPE,
                owner: Some(key),
                owner_type: labels::CURVE_TYPE,
                owner_type_string: Some(class_string),
                other: None,
                other_type: 0,
                other_type_string: Some("NULL"),
                tol3d: tol3d(UNDEF_DOUBLE),
                value: UNDEF_DOUBLE,
                list_index: 0,
                message: None,
            })?;
            l.add_unique_delete_duplicate(r);
        }
        false
    };

    // all done
    Ok(rtn)
}
