// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Tolerance policy (`SmTol`): typed tolerance values, model-size based default
//! tolerances, zone / intersection / approximation tolerances, scaled zeros, simple
//! tolerance predicates, and the pointer-pair container `SmRelation`.
//!
//! Upstream: `source/SMLib/inc/SmTol.h`, `source/SMLib/src/SmTol.cpp`,
//! `source/SMLib/inc/SmRelation.h`.
//!
//! | Rust                                   | Upstream                                       |
//! |----------------------------------------|------------------------------------------------|
//! | [`tol3d`]                              | `SmTol3d(double)`, `SmScaledZero(double)`, `SmTol2d(double)`, `SmTol1d(double)`, every `operator=(double)` of `SM_TOL_CALLS`, `SmTol3d::operator=(const SmTol3d)` |
//! | [`zone_tol3d`]                         | `SmZoneTol3d(double)`                          |
//! | [`xsect_tol3d`]                        | `SmXSectTol3d(double)`                         |
//! | [`approx_tol3d`]                       | `SmApproxTol3d(double)`                        |
//! | [`tol_mul`]                            | `operator*=(SmTol3d&, double)`                 |
//! | (plain `f64`)                          | `operator double&`, `operator const double&` of every tolerance class |
//! | [`SmallTopoType`]                      | `SmSmallTopoType`                              |
//! | [`size_estimate_to_zone_tol_3d`]       | `SmTol::SizeEstimateToZoneTol3d`               |
//! | [`in_tol`]                             | `SmTol::InTol(double, const SmTol3d&)`         |
//! | [`is_zero`], [`is_zero_squared`], [`is_zero_to_tol`] | `SM_IS_ZERO`, `SM_IS_ZERO_SQUARED`, `SM_IS_ZERO_TO_TOL` (`SmMath.h`) |
//! | [`are_same`], [`are_same_to_tol`]      | `SM_ARE_SAME`, `SM_ARE_SAME_TO_TOL` (`SmMath.h`) |
//! | [`calc_face_zone_tol_3d`]              | `SmTol::CalcFaceZoneTol3d(const SmContext*)`   |
//! | [`calc_edge_zone_tol_3d`]              | `SmTol::CalcEdgeZoneTol3d(double, double, SmZoneTol3d*, const SmContext*)` |
//! | [`calc_vertex_zone_tol_3d`]            | `SmTol::CalcVertexZoneTol3d(double, double, SmZoneTol3d*, const SmContext*)` |
//! | [`eff_zero`], [`eff_zero_sq`], [`eff_zero_param`], [`eff_zero_ang_rad`] | `SmTol::GetEffZero`, `GetEffZeroSq`, `GetEffZeroParam`, `GetEffZeroAngRad` |
//! | [`xsect_tol_3d_from_zones`]            | `SmTol::GetXSectTol3d(const SmZoneTol3d&, const SmZoneTol3d&)` |
//! | [`contact_tol_3d`]                     | not upstream (WR-787, #15429): when circles a hair less than tangent touch |
//! | [`within_contact_tol`]                 | not upstream: the one reading of a contact at the tolerance, shared by every contact site |
//! | [`coincidence_tol_3d`], [`coincidence_reach_3d`], [`within_coincidence_tol`] | not upstream: when two places are one, the larger of the contact tolerance and the two zone tolerances |
//! | [`zone_reach_3d`]                      | not upstream: when two places are one within a body's own tolerance, no contact floor |
//! | [`ang_tol_rad`]                        | `SmTol::GetAngTolRad()`                        |
//! | [`lean_sine`], [`leans_within`]        | not upstream: when a face or direction counts as along (or square to) another, from a length tolerance over its reach, not a fixed angle |
//! | [`model_size_estimate`]                | `SmTol::GetModelSizeEstimate()`                |
//! | [`context_model_size_estimate`]        | `SmTol::GetModelSizeEstimate(const SmContext&)` |
//! | [`set_context_model_size_estimate`]    | `SmTol::SetModelSizeEstimate(SmContext&, double)` |
//! | [`are_parallel`]                       | `SmTol::AreParallel`                           |
//! | [`are_perpendicular`]                  | `SmTol::ArePerpendicular`                      |
//! | [`is_zero_speed`]                      | `SmTol::IsZeroSpeed`                           |
//! | [`is_degenerate_vec3`]                 | `SmTol::IsDegenerate(const SmVector3d, SmXSectTol3d*)` |
//! | [`gap_gain`]                           | `SmTol::GetGapGain`                            |
//! | [`zone_tol_3d`]                        | `SmTol::GetZoneTol3d(SmSmallTopoType)` (system) |
//! | [`context_zone_tol_3d`]                | `SmTol::GetZoneTol3d(const SmContext*, SmSmallTopoType)` |
//! | [`approx_tol_3d`]                      | `SmTol::GetApproxTol3d(SmSmallTopoType)`       |
//! | [`context_approx_tol_3d`]              | `SmTol::GetApproxTol3d(const SmContext*, SmSmallTopoType)` |
//! | [`xsect_tol_3d`]                       | `SmTol::GetXSectTol3d(SmSmallTopoType)`        |
//! | [`context_xsect_tol_3d`]               | `SmTol::GetXSectTol3d(const SmContext*, SmSmallTopoType)` |
//! | [`scaled_zero`], [`scaled_zero_sq`], [`scaled_zero_sqrt`] | `SmTol::GetScaledZero()`, `GetScaledZeroSq()`, `GetScaledZeroSqrt()` |
//! | [`ScaledZero`] (`f64`, [`Vec2`], [`Vec3`], [`Extent1d`], `Extent2d`, [`Extent3d`], `PseudoBox`) | `SmTol::GetScaledZero(const double)`, `(const SmVector2d&)`, `(const SmVector3d&)`, `(const SmExtent1d&)`, `(const SmExtent2d&)` (impl in `geom::extent2d`), `(const SmExtent3d&)`, `(const SmPseudoBox&)` (impl in `geom::pseudo_box`) |
//! | [`scaled_zero_of_equations`]           | `SmTol::GetScaledZero(const SmEvalNFunctionsObject&)` |
//! | [`scaled_zero_of_volume`]              | `SmTol::GetScaledZero(const SmVolume&)`        |
//! | [`scaled_zero_of_curve`]               | `SmTol::GetScaledZero(const SmCurve&)` (CO-PORTED by `intersect.surface_drop_lib_p3`) |
//! | [`brep_model_size_estimate`], [`set_brep_model_size_estimate`] | `SmTol::GetModelSizeEstimate(const SmBrep&)`, `SmTol::SetModelSizeEstimate(SmBrep&, double)` |
//! | [`brep_large_small_size_ratio`], [`set_brep_large_small_size_ratio`] | `SmTol::GetLargeSmallSizeRatio(const SmBrep&)`, `SmTol::SetLargeSmallSizeRatio(SmBrep&, double)` |
//! | [`brep_size_zone_tol_3d`], [`brep_size_calc_gap_zone_tol_3d`] | not upstream: `SmTol::GetZoneTol3d(const SmContext*, ..)`, `CalcEdgeZoneTol3d` and `CalcVertexZoneTol3d(.., const SmContext*)` asked of a B-rep's context, from the B-rep's own model size estimate |
//! | [`brep_zone_tol_3d`], [`brep_approx_tol_3d`], [`brep_xsect_tol_3d`] | `SmTol::GetZoneTol3d(const SmBrep*, SmSmallTopoType)`, `GetApproxTol3d(const SmBrep*, ..)`, `GetXSectTol3d(const SmBrep*, ..)` |
//! | [`brep_calc_face_zone_tol_3d`], [`brep_calc_edge_zone_tol_3d`], [`brep_calc_vertex_zone_tol_3d`] | `SmTol::CalcFaceZoneTol3d(SmBrep*)`, `CalcEdgeZoneTol3d(double, double, SmBrep*, SmZoneTol3d*)`, `CalcVertexZoneTol3d(double, double, SmBrep*, SmZoneTol3d*)` |
//! | [`scaled_zero_of_brep`]                | `SmTol::GetScaledZero(const SmBrep&)`          |
//! | [`map_to_1d`]                          | `SmTol::MapTo1d(SmTol3d&, SmVector3d&, const SmExtent1d&)` |
//! | [`map_to_1d_on_curve`]                 | `SmTol::MapTo1d(SmTol3d&, double, const SmCurve&)` (PR #136 round 2) |
//! | [`is_degenerate_curve`], [`zone_tol_3d_of_curve`] | `SmTol::IsDegenerate(const SmCurve*, SmExtent1d, SmXSectTol3d*)`, the `SmCurve` branch of `SmTol::GetZoneTol3d(const SmObject*)` |
//! | [`scaled_zero_sq_of`], [`scaled_zero_sqrt_of`] | unary `GetScaledZeroSq<cA>`, `GetScaledZeroSqrt<cA>` |
//! | [`scaled_zero2`], [`scaled_zero_sq2`], [`scaled_zero_sqrt2`] | binary `GetScaledZero<cA,cB>`, `...Sq`, `...Sqrt` |
//! | [`scaled_zero3`], [`scaled_zero_sq3`], [`scaled_zero_sqrt3`] | tertiary templates     |
//! | [`scaled_zero4`], [`scaled_zero_sq4`], [`scaled_zero_sqrt4`] | quaternary templates   |
//! | [`Relation`]                           | `SmRelation<TYPE1, TYPE2>`                     |
//! | [`Relation::new`]                      | `SmRelation(const SmContext&, SmRelationCardinalityType)` |
//! | [`Relation::cardinality`]              | `m_eCardinality` (`GetType`/`GetTypeString`/`IsKindOf` are RTTI, see below) |
//! | [`Relation::relate_pair`]              | `RelatePair`                                   |
//! | [`Relation::relate_to_many`]           | `RelateToMany`                                 |
//! | [`Relation::remove_all`]               | `RemoveAll`                                    |
//! | [`Relation::remove_pair`]              | `RemovePair`                                   |
//! | [`Relation::second`]                   | `GetSecond`                                    |
//! | [`Relation::seconds`]                  | `GetSeconds`                                   |
//! | [`Relation::firsts`]                   | `GetFirsts`                                    |
//! | [`Relation::all_firsts`]               | `GetAllFirsts`                                 |
//! | [`Relation::all_seconds`]              | `GetAllSeconds`                                |
//! | [`Cardinality`]                        | `SmRelationCardinalityType`                    |
//!
//! System state: upstream keeps the system tolerances in thread-local statics
//! (`s_ZoneTol3d`, `s_TolGapGain`, `s_ModelSizeEstimate`, `s_LargeSmallSizeRatio`);
//! here they are the [`Tolerances`] of the [`Kernel`] (`zone_tol_3d`, `tol_gap_gain`,
//! `model_size_estimate`, `large_small_size_ratio`). The `const SmContext*` overloads
//! take an `Option<&`[`Context`]`>` (`None` = null pointer: the system value; usually
//! `Some(&k.context)`). Note that the context overloads ignore the small-topology
//! flag, as upstream does.
//!
//! Not here yet (they need types of later units; see the `UNPORTED` markers below):
//! every overload taking an `SmObject`, `SmCurve`, `SmSurface`, `SmVolume`,
//! `SmPseudoBox`, `SmBrepData`, a topology
//! entity, a classification / interval object, or `SmEvalNFunctionsObject`.
//!
//! Deviations:
//! - The tolerance classes (`SmTol3d`, `SmZoneTol3d`, ...) are plain `f64` values; their
//!   converting constructors are the functions [`tol3d`], [`zone_tol3d`],
//!   [`xsect_tol3d`] and [`approx_tol3d`], applied exactly where upstream converts a
//!   `double` into a tolerance class (a return statement, a cast, an initialisation),
//!   so that `fabs` and the `SM_USE_DEFAULT` substitution happen at the same places.
//! - Optional pointer arguments become `Option<f64>` holding the pointee's value.
//! - `SmRelation`: upstream stores pairs in `std::unordered_map` / `std::unordered_set`
//!   keyed by pointer, so `GetSeconds`, `GetAllFirsts` and `GetAllSeconds` come out in
//!   an unspecified, address-dependent order. [`Relation`] keeps keys in `BTreeMap`s /
//!   `BTreeSet`s and returns them sorted. `RelatePair`'s null
//!   checks have no Rust counterpart; its `SM_ERR` status is
//!   [`GeomFailure`](crate::error::geom::GeomFailure) with code 1001. `GetSecond`'s `SE(SM_ERR)` for an
//!   ambiguous key is a no-op in the release build; [`Relation::second`] returns
//!   `None` there as upstream returns `NULL`. `GetType`, `GetTypeString`, `IsKindOf`
//!   (the `SmObject` run-time type system) are replaced by Rust's static types.
//! - `SM_ASSERT*`, `WARN`, `ERR_MSG` and `SM_DEBUG_CODE` blocks are not ported (they do
//!   not change results in the release build).
//! - The `SmBrep` overloads take the [`Brep`] by reference (a null `SmBrep*`
//!   dereferences upstream); the B-rep's context is the kernel context.
//! - A B-rep's model size estimate and size ratio are its own: setting them does not
//!   write the kernel context (upstream's `SmBrep::SetThisModelSizeEstimate` and
//!   `SetThisLargeSmallSizeRatio` pass them on to the B-rep's context, there one
//!   model's; the kernel context is every B-rep's default, set only by its caller).
//!   [`scaled_zero_of_brep`] returns the error of `SmBrep::CalculateBoundingBox`
//!   (`query::brep::calculate_bounding_box`) where upstream ignores the status and
//!   takes the scaled zero of whatever box the call left.
pub(crate) use ::solidcore_base::geom::tol::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Tolerances;
use crate::math::{
    max2, max3, max4, min2, rad_to_deg, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ,
    EFF_ZERO_SQRT, PI,
};
use crate::nurbs::math::gamma;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

// The SmBrep overloads (GetModelSizeEstimate / SetModelSizeEstimate /
// GetLargeSmallSizeRatio / SetLargeSmallSizeRatio(SmBrep&), GetZoneTol3d /
// GetApproxTol3d / GetXSectTol3d(const SmBrep*), CalcFaceZoneTol3d(SmBrep*),
// CalcEdgeZoneTol3d / CalcVertexZoneTol3d(.., SmBrep*, ..) and GetScaledZero(const
// SmBrep&)) are the `brep_*` functions below.
// UNPORTED(geom.tol) (the owner in the port's unit call graph; every call site of
// these overloads carries this tag): SmTol::GetZoneTol3d(const
// SmObject*), SmTol::GetZoneTol3d(const SmBrepData*), SmTol::GetApproxTol3d(const
// SmObject*), SmTol::GetXSectTol3d(const SmObject*, const SmObject*, ..),
// SmTol::GetZoneTol3d_ForXSectResult(const SmObject*, const SmObject*),
// SmTol::IsDegenerate(const SmObject*), SmTol::IsClosed(const SmObject*),
// SmTol::GetScaledZero(const SmObject&) dispatch on IsKindOf over SmTopology (the
// virtual GetTolerance: the base is topology::topology::Topology::tolerance, the
// overrides belong to SmVertex, SmEdge, SmFace, SmEdgeuse), SmSurface/SmCurve
// (GetFace/GetEdge), SmBrep, SmBrepData and SmCurveClassification; those classes have
// no Rust object type yet: an `SmObject*` handle needs its owning B-rep arena, which
// these signatures do not carry. The SmBrep arm itself is brep_zone_tol_3d, and the
// adapters that do hold the arena dispatch the other arms themselves (e.g.
// topology::brep_cache's object_zone_tol_3d).
// SmTol::IsDegenerate(const SmCurve*, SmExtent1d, ..) is is_degenerate_curve,
// SmTol::MapTo1d(SmTol3d&, double, const SmCurve&) is map_to_1d_on_curve and
// SmTol::GetScaledZero(const SmCurve&) is scaled_zero_of_curve (PR #136). The edge branch
// of GetZoneTol3d(const SmObject*) for a curve owned by an edge is
// UNPORTED(topology.edge): SmEdge::GetTolerance; justified: findings.md intersect.surface_drop_lib_p3 (a bare curve holds only its owner's handle).
// CO-PORTED in intersect.curve_class_p1: SmTol::MapTo2d(const SmTol3d&, double, const
// SmCurve&, const SmSurface&) is surface::surface::p1::map_to_2d_on_curve (its UV-curve
// and 3D branches; the SmCrvOnSurf branch is Unported there).
// CO-PORTED in intersect.curve_class_p3 / _p7: SmTol::IsDegenerate(const SmCurve*,
// SmExtent1d, SmXSectTol3d*) and SmTol::IsClosed(const SmObject*, SmXSectTol3d*) for a
// curve, with the tolerance given, are intersect::curve_class::p3::curve_is_degenerate and
// intersect::curve_class::p7's tol_is_closed_curve (private).
// CO-PORTED in surface.surface_p1: SmTol::MapTo2d(const SmTol3d&, const SmVector2d&,
// [const SmVector2d&,] const SmSurface&), SmTol::GetScaledZero(const SmSurface&) and
// the SmSurface branch of SmTol::GetZoneTol3d(const SmObject*) are
// surface::surface::p1::{map_to_2d, map_to_2d_dir, scaled_zero_of_surface, zone_tol_3d}.
// SmTol::GetSrcZoneTol3d / GetObjZoneTol3d of SmCurveClassification / SmCurveInterval
// and SmTol::GetScaledZero(const SmCurveInterval&) are
// intersect::curve_class::src_zone_tol_3d_of / interval_obj_zone_tol_3d and the
// ScaledZero impl of intersect::curve_class::CurveInterval; SmTol::SetZoneTol3d of a
// classification is CurveClassification::set_src_zone_tol_3d.
// SmTol::GetSrcZoneTol3d / GetObjZoneTol3d / GetXSectTol3d of SmPointClassification
// are intersect::point_class::PointClassification::src_zone_tol_3d / obj_zone_tol_3d /
// xsect_tol_3d.
// SmTol::GetSrcZoneTol3d / GetObjZoneTol3d of SmLineSegClassification /
// SmPolyPointClassification / SmLineSegInterval: those classes have no Rust type (their
// constructors are outside the in-scope call graph).
// SmTol::GetAngTolRad(const SmFilletSolver*) is blend::fillet_solver::p1::tol_ang_tol_rad.
// The SmFilletCorner branch of GetApproxTol3d(SmObject*) is
// blend::fillet_corner::p3::FilletCorner::this_approx_tol_3d (GetThisApproxTol3d);
// the other GetApproxTol3d / GetAngTolRad overloads of algorithm objects (SmHCR,
// SmPolyIntersector, SmSurfaceIntersector, SmSurfaceTracer, SmTopologyIntersector,
// SmOffsetGeometryCreation) belong with those objects' units.
// UNPORTED(topology.vertex): SmTol::GetScaledZero(const SmVertex&) (SmVertex::GetPoint).
// UNPORTED(topology.edge): SmTol::GetScaledZero(const SmEdge&) (SmEdge::GetCurve).
// UNPORTED(topology.face_p2): SmTol::GetScaledZero(const SmFace&) (SmFace::GetSurface).
// SmTol::GetScaledZero(const SmRegion&) and (const SmShell&) (SmTol.cpp:1394-1395) are not
// ported: nothing calls them yet. Each is the scaled zero of one box, now
// query::face::p1::calculate_region_bounding_box / calculate_shell_bounding_box (query.face_p1);
// geom cannot call query, so port them beside those when a caller needs them.
// SmTol::UpdateObjectTolerance(SmTopology*, double, double, SmBoolean) is
// update_object_tolerance below (CO-PORTED in boolean.topology_intersector_p1).

/// `SM_USE_DEFAULT`: sentinel meaning "use the current system value".
pub const USE_DEFAULT: f64 = 9876543.21;
/// `SM_UNINIT_TOL`: sentinel of an uninitialised tolerance.
pub const UNINIT_TOL: f64 = 1.23456e-61;
/// `SM_MODEL_SIZE_ESTIMATE`: default model size estimate.
pub const MODEL_SIZE_ESTIMATE: f64 = 50.0;
/// `SM_LARGE_SMALL_SIZE_RATIO`: default large/small topology size ratio.
pub const LARGE_SMALL_SIZE_RATIO: f64 = 1000.0;
/// `SM_ZONE_TOL_3D`: default zone tolerance.
pub const ZONE_TOL_3D: f64 = 1.0e-5;
/// `SM_TOL_GAP_GAIN`: over-size factor above an object's largest gap.
pub const TOL_GAP_GAIN: f64 = 1.1;
/// `SM_ANG_TOL_DEG`: angle tolerance in degrees.
pub const ANG_TOL_DEG: f64 = 0.5;
/// `SM_ANG_TOL_RAD` = `SM_ANG_TOL_DEG * SM_PI / 180.0`.
pub const ANG_TOL_RAD: f64 = ANG_TOL_DEG * PI / 180.0;

/// `operator*=(SmTol3d&, double)`: `tol * d` (no `fabs`, as upstream).
#[must_use]
pub fn tol_mul(tol: f64, d: f64) -> f64 {
    tol * d
}

/// Control flags for small-topology tolerances (`SmSmallTopoType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum SmallTopoType {
    /// `SM_ST_NORMAL_SIZE`: normal (large) scale unless the object says otherwise.
    #[default]
    NormalSize,
    /// `SM_ST_SMALL_SIZE`: small ("pinhole in a battleship") scale unless the object
    /// says otherwise.
    SmallSize,
    /// `SM_ST_FORCE_NORMAL_SIZE`: always normal scale.
    ForceNormalSize,
    /// `SM_ST_FORCE_SMALL_SIZE`: always small scale.
    ForceSmallSize,
    /// `SM_ST_NO_CHANGE`: no-action value for `SetZoneTol3d`.
    NoChange,
}

impl SmallTopoType {
    /// Upstream enum value (`SM_ST_NORMAL_SIZE` = 0 .. `SM_ST_NO_CHANGE` = 4).
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::NormalSize => 0,
            Self::SmallSize => 1,
            Self::ForceNormalSize => 2,
            Self::ForceSmallSize => 3,
            Self::NoChange => 4,
        }
    }

    /// The flag with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::NormalSize),
            1 => Some(Self::SmallSize),
            2 => Some(Self::ForceNormalSize),
            3 => Some(Self::ForceSmallSize),
            4 => Some(Self::NoChange),
            _ => None,
        }
    }

    /// `eIsSmall == SM_ST_SMALL_SIZE || eIsSmall == SM_ST_FORCE_SMALL_SIZE`.
    pub const fn is_small(self) -> bool {
        matches!(self, Self::SmallSize | Self::ForceSmallSize)
    }
}

// ---- model size and system tolerances ----------------------------------------------

/// Maps a model size estimate to a default zone tolerance
/// (`SmTol::SizeEstimateToZoneTol3d`):
///
/// | size estimate      | zone tolerance |
/// |--------------------|----------------|
/// | `0.00005 - 0.005`  | `1e-7`         |
/// | `0.005 - 0.5`      | `1e-6`         |
/// | `0.5 - 500`        | `1e-5`         |
/// | `500 - 50000`      | `1e-4`         |
/// | `50000 - 5e6`      | `1e-3`         |
///
/// and `10^floor(log10(|size|) / 2) * 1e-5` outside those ranges; [`USE_DEFAULT`]
/// means [`MODEL_SIZE_ESTIMATE`]. (The `SmZoneTol3d` conversions of the result never
/// see `SM_USE_DEFAULT` and only apply `fabs`.)
#[must_use]
pub fn size_estimate_to_zone_tol_3d(size: f64) -> f64 {
    if size == USE_DEFAULT {
        size_estimate_to_zone_tol_3d(MODEL_SIZE_ESTIMATE)
    } else if (0.5..=500.0).contains(&size) {
        1.0e-5
    } else if (500.0..=50000.0).contains(&size) {
        1.0e-4
    } else if (0.005..=0.5).contains(&size) {
        1.0e-6
    } else if (50000.0..=5e6).contains(&size) {
        1.0e-3
    } else if (0.00005..=0.005).contains(&size) {
        1.0e-7
    } else {
        tol3d(det::powf(10f64, (det::log10(size.abs()) / 2.0).floor()) * 1.0e-5)
    }
}

/// Sets a context's model size estimate and returns its new zone tolerance
/// (`SmTol::SetModelSizeEstimate(SmContext&, double)`).
pub fn set_context_model_size_estimate(ctx: &mut Context, model_size_estimate: f64) -> f64 {
    ctx.set_this_model_size_estimate(model_size_estimate)
}

/// How many units in the last place of a vertex's largest coordinate
/// [`vertex_tol_covering_gap`] pads a vertex's 3D gap by: a bound on how far the body check's
/// own measure of the gap can differ from the measure the tolerance was raised from.
///
/// Both measures are `|C(t) - V|`, the distance from the vertex point `V` to its edge curve's
/// end point, on the same numbers (the body record round-trips every `f64` exactly); they
/// differ only in how `C(t)` is evaluated (before the record and after its read-back, through
/// another path). So they differ by at most the distance between the two evaluated points,
/// plus the rounding of the distance itself (a few `eps` of the gap, nothing at this scale):
/// - one evaluation's error per coordinate is at most `16 (2p + 2) eps M` for a polynomial
///   curve of degree `p` with largest control point coordinate `M`
///   (`nurbs::nurbs_crv::crv_point_error`'s derivation); at `p = 3` (the cubic B-spline
///   and Hermite edges the shell, offset and intersection fits make) that is `128 eps M`;
/// - two evaluations: twice that per coordinate; three coordinates into a distance: `sqrt(3)`;
/// - `M` taken as at most twice the vertex's largest coordinate `|V|` (the control points next
///   to an edge's end are of the size of the point they make there, which is within the gap of
///   `V`), and `eps x <= 2 ulp(x)` for every positive `x`: `eps M <= 4 ulp(|V|)`;
///
/// in all `2 * sqrt(3) * 128 * 4 ulp(|V|) = 1773.6 ulp(|V|)`, rounded up to `2^11`. An edge
/// end at a clamped end is its end control point, evaluated exactly, so most measures agree to
/// the bit; T-5008's disagreed by `8.8e-16` at `|V| = 143`, `0.031 ulp(143)`. An edge whose
/// control points are much larger than its vertex (a vertex near the origin on a long edge)
/// can exceed the pad's assumption; it still gets the pad, never less than the gap's double
/// that was set before.
pub const GAP_REMEASURE_ULPS: f64 = 2048.0;

/// The vertex tolerance that covers a 3D gap `gap` of the vertex at `at`, as the body check
/// measures it again: twice (the check passes a vertex gap up to half the vertex tolerance)
/// the gap padded by [`GAP_REMEASURE_ULPS`] units in the last place of the vertex's largest
/// coordinate. Twice the gap alone failed the check by a rounding error about half the time
/// (T-5008: a gap of `8.48852828326681e-6` re-measured `8.8e-16` larger at coordinates of 143,
/// against half its tolerance `8.4885282823895e-6`).
#[must_use]
pub fn vertex_tol_covering_gap(gap: f64, at: Vec3) -> f64 {
    let size = at.x.abs().max(at.y.abs()).max(at.z.abs());
    if !size.is_finite() {
        return 2.0 * gap;
    }
    let ulp = crate::geom::certified::next_up(size) - size;
    2.0 * (gap + GAP_REMEASURE_ULPS * ulp)
}

/// Whether `gap` is past `bound`: larger than it, or a value with no finite certificate
/// (a NaN gap or bound). Equality is within, as the bound includes its edge. An infinite
/// bound is no refusal (imported data has no certificate to check against).
#[must_use]
pub fn gap_past_bound(gap: f64, bound: f64) -> bool {
    if gap.is_nan() || bound.is_nan() {
        return true;
    }
    gap > bound
}

/// Whether `distance`, a length that decides a contact (how far two circles, or a circle
/// and a line in its plane, overlap past touching; how far a plane dips into a cylinder or
/// stands off a cone's generator; how far apart such curves lie all round), is within the
/// contact tolerance `contact`: not proved past it. Not upstream: the one reading of the
/// contact rule, shared by every site that decides a contact
/// (`circle_coplanar_circle_intersect_in_contact` and
/// `line_coplanar_circle_intersect_distinct` in `geom::geom_utility`, which the walls, the
/// rims and the curve/surface classifier call with [`contact_tol_3d`]; a plane's section
/// of a cylinder or a cone touching a side of the plane's domain,
/// `Plane::make_new_plane_ellipse_in_contact`, with it too; and the plane's tangent line
/// on a cylinder or a cone, `Cone::intersect_with_plane`, with the faces' zone
/// tolerance), as two points are one unless proved apart
/// (`ProtoTopologyManager::find_proto_vertex_within`).
///
/// Each site decides one contact from its own copies of the two curves: an edge's curve,
/// a face pair's intersection curve, a surface's osculating circle. They are the same
/// curves computed by different constructions, so their coordinates differ by a few
/// roundings of their size, and a length read off them differs by that much from site to
/// site. Read sharply, a contact at the tolerance (a boss placed exactly the tolerance over
/// a rim) touched at one site and crossed at another, 9.99999999962e-6 against
/// 1.0000000000673e-5; and where every site crossed, the vertices on the two sides of the
/// lens were one point by their tolerances while the curves between them crossed. So a
/// distance at the tolerance is within it, and so is one up to `γ_32` of `size` past it,
/// `size` the largest coordinate a point of either curve has: the overlap's own arithmetic
/// (a projection, a distance and two sums, about fifteen roundings) and as many again for
/// the constructions of the copies (sixteen failing booleans of the stress corpus read
/// their copies at most 3.3 unit roundoffs of `size` apart). A distance proved past the
/// tolerance by more than that is past it at every site.
#[must_use]
pub fn within_contact_tol(distance: f64, contact: f64, size: f64) -> bool {
    distance <= contact_reach(contact, size)
}

/// The greatest length [`within_contact_tol`] takes to be within `contact`: for a test that
/// takes a tolerance instead of a length.
#[must_use]
pub fn contact_reach(contact: f64, size: f64) -> f64 {
    contact + rounding_of_copies(size)
}

/// How far a distance read off two copies of the same geometry can stand past the true
/// one by rounding alone: `γ_32` of `size`, the largest coordinate a point of either copy
/// has ([`within_contact_tol`] derives it). Shared by the contact and the coincidence rule,
/// so both read a length at their tolerance the same way.
pub fn rounding_of_copies(size: f64) -> f64 {
    gamma(32) * size.abs()
}

/// The largest distance at which two places held to tolerance `zone` are one place: that
/// tolerance and the rounding of the copies past it, `size` the largest coordinate of either
/// place. Not upstream. For a site where the body's own tolerances decide, so the contact
/// tolerance ([`coincidence_tol_3d`]'s floor, which keeps a contact between two operands'
/// curves and a coincidence of them in agreement) does not apply: the side test of an edge
/// use, where a sample of the edge dropped onto its face's surface meets a side of that
/// surface's domain, `zone` the larger of the two tolerances. A NaN zone tolerance gives
/// NaN, within which nothing lies.
#[must_use]
pub fn zone_reach_3d(zone: f64, size: f64) -> f64 {
    zone + rounding_of_copies(size)
}

/// The system angle tolerance in radians (`SmTol::GetAngTolRad()`, `SM_ANG_TOL_RAD`).
#[must_use]
pub fn ang_tol_rad() -> f64 {
    ANG_TOL_RAD
}

/// `SM_EFF_ZERO` as a scaled zero (`SmTol::GetEffZero`).
#[must_use]
pub fn eff_zero() -> f64 {
    tol3d(EFF_ZERO)
}

/// `SM_EFF_ZERO_SQ` as a scaled zero (`SmTol::GetEffZeroSq`).
#[must_use]
pub fn eff_zero_sq() -> f64 {
    tol3d(EFF_ZERO_SQ)
}

/// `SM_EFF_ZERO_PARAM` as a scaled zero (`SmTol::GetEffZeroParam`): the smallest
/// distance between distinct parameter values.
#[must_use]
pub fn eff_zero_param() -> f64 {
    tol3d(EFF_ZERO_PARAM)
}

/// `SM_EFF_ZERO_RAD` as a scaled zero (`SmTol::GetEffZeroAngRad`).
#[must_use]
pub fn eff_zero_ang_rad() -> f64 {
    tol3d(EFF_ZERO_RAD)
}

/// `SM_IS_ZERO(a)`: `|a| <=` [`scaled_zero`] (`SmMath.h`).
#[must_use]
pub fn is_zero(a: f64) -> bool {
    in_tol(a, scaled_zero())
}

/// `SM_IS_ZERO_TO_TOL(a, tol)`: `|a| <= |tol|` (`SmMath.h`).
#[must_use]
pub fn is_zero_to_tol(a: f64, tol: f64) -> bool {
    in_tol(a, tol3d(tol))
}

/// `SM_ARE_SAME(a, b)`: `|a - b| <=` the larger scaled zero of `a` and `b`
/// (`SmMath.h`).
#[must_use]
pub fn are_same(a: f64, b: f64) -> bool {
    in_tol(a - b, scaled_zero2(&a, &b))
}

/// `SM_ARE_SAME_TO_TOL(a, b, tol)`: `|a - b| <= |tol|` (`SmMath.h`).
#[must_use]
pub fn are_same_to_tol(a: f64, b: f64, tol: f64) -> bool {
    in_tol(a - b, tol3d(tol))
}

/// True when `speed` is zero relative to the size `max_pos_dimension`:
/// `|speed| < override` or, without override, `|speed| < SM_EFF_ZERO * (1 + |max|)`
/// (`SmTol::IsZeroSpeed`).
#[must_use]
pub fn is_zero_speed(
    speed: f64,
    max_pos_dimension: f64,
    override_scaled_zero: Option<f64>,
) -> bool {
    speed.abs()
        < match override_scaled_zero {
            Some(z) => z,
            None => EFF_ZERO * (1.0 + max_pos_dimension.abs()),
        }
}

/// True when `v1` and `v2` are parallel within the angle tolerance (the override in
/// radians, else [`ang_tol_rad`]) (`SmTol::AreParallel`).
#[must_use]
pub fn are_parallel(v1: Vec3, v2: Vec3, override_ang_tol_rad: Option<f64>) -> bool {
    let ang = override_ang_tol_rad.unwrap_or_else(ang_tol_rad);
    v1.is_parallel_to(v2, rad_to_deg(ang))
}

/// True when `v1` and `v2` are perpendicular within the angle tolerance (the override
/// in radians, else [`ang_tol_rad`]) (`SmTol::ArePerpendicular`).
#[must_use]
pub fn are_perpendicular(v1: Vec3, v2: Vec3, override_ang_tol_rad: Option<f64>) -> bool {
    let ang = override_ang_tol_rad.unwrap_or_else(ang_tol_rad);
    v1.is_perpendicular_to(v2, rad_to_deg(ang))
}

/// The sine of the largest lean a face or direction may have off another (off square to it, or
/// off along it) over `reach` and still count as exactly along (or square): `tol / reach`, so the
/// lean moves the far end of the reach by at most `tol`, never a fixed angle. A wall `reach` tall
/// leaning by an angle whose sine is `s` stands `reach s` off upright at its top: half a degree is
/// 8.7 mm on a 1 m wall, far past any length tolerance, and only a lean this small is within it.
///
/// A reach under `tol` reads as `tol` (a sine of 1: nothing that short can lean out of
/// tolerance); a reach that is not a number reads as unbounded (a sine of 0: only exactly along).
#[must_use]
pub fn lean_sine(reach: f64, tol: f64) -> f64 {
    let reach = if reach.is_nan() {
        f64::INFINITY
    } else {
        reach.max(tol)
    };
    tol / reach
}

/// Whether a lean whose sine is `sine` stays within `tol` over `reach` ([`lean_sine`]): the one
/// test of whether a wall is upright, a face square to a direction or two faces parallel, for
/// every site that places geometry as if they were exactly so.
#[must_use]
pub fn leans_within(sine: f64, reach: f64, tol: f64) -> bool {
    sine.abs() <= lean_sine(reach, tol)
}

// ---- parameter-space mapping ------------------------------------------------------

/// Maps the 3D tolerance `tol` to a curve's parameter space at a point with first
/// derivative `deriv`: `tol / |deriv|`, or `natural_interval.length() / 100` where the
/// derivative is (near) zero (`SmTol::MapTo1d(SmTol3d&, SmVector3d&, const
/// SmExtent1d&)`). `tol` is the value of an `SmTol3d` (already `fabs`).
#[must_use]
pub fn map_to_1d(tol: f64, deriv: Vec3, natural_interval: &Extent1d) -> f64 {
    let scaled_zero = scaled_zero();
    let deriv_size = deriv.length();
    tol3d(if deriv_size < scaled_zero {
        natural_interval.length() / 100.0
    } else {
        tol / deriv_size
    })
}

// ---- scaled zeros ------------------------------------------------------------------

/// The default scaled zero, `SM_EFF_ZERO` (`SmTol::GetScaledZero()`).
#[must_use]
pub fn scaled_zero() -> f64 {
    tol3d(EFF_ZERO)
}

/// `SM_EFF_ZERO_SQRT` (`SmTol::GetScaledZeroSqrt()`).
#[must_use]
pub fn scaled_zero_sqrt() -> f64 {
    tol3d(EFF_ZERO_SQRT)
}

/// Values with a size-relative numerical zero (the unary `SmTol::GetScaledZero`
/// overloads): `SM_EFF_ZERO * (1 + size)`.
pub trait ScaledZero {
    /// The scaled zero of `self`.
    fn scaled_zero(&self) -> f64;
}

impl ScaledZero for f64 {
    /// `SmTol::GetScaledZero(const double)`: `SM_EFF_ZERO * (1 + |d|)`.
    fn scaled_zero(&self) -> f64 {
        tol3d(EFF_ZERO * (1.0 + self.abs()))
    }
}

impl ScaledZero for Vec2 {
    /// `SmTol::GetScaledZero(const SmVector2d&)`: `SM_EFF_ZERO * (1 + max |coord|)`.
    fn scaled_zero(&self) -> f64 {
        tol3d(EFF_ZERO * (1.0 + self.max_dimension()))
    }
}

impl ScaledZero for Vec3 {
    /// `SmTol::GetScaledZero(const SmVector3d&)`: `SM_EFF_ZERO * (1 + max |coord|)`.
    fn scaled_zero(&self) -> f64 {
        tol3d(EFF_ZERO * (1.0 + self.max_dimension()))
    }
}

impl ScaledZero for Extent1d {
    /// `SmTol::GetScaledZero(const SmExtent1d&)`: `SM_EFF_ZERO * (1 + max |end|)`.
    fn scaled_zero(&self) -> f64 {
        tol3d(EFF_ZERO * (1.0 + self.max_dimension()))
    }
}

impl ScaledZero for Extent3d {
    /// `SmTol::GetScaledZero(const SmExtent3d&)`: `SM_EFF_ZERO * (1 + max |coord|)`
    /// over both corners.
    fn scaled_zero(&self) -> f64 {
        tol3d(EFF_ZERO * (1.0 + max2(self.min().max_dimension(), self.max().max_dimension())))
    }
}

/// `SmTol::GetScaledZero(const SmEvalNFunctionsObject&)`: the equation set's own
/// scaled zero ([`EvalNFunctions::scaled_zero`]) as a tolerance (`fabs`).
#[must_use]
pub fn scaled_zero_of_equations<E: EvalNFunctions + ?Sized>(equations: &E) -> f64 {
    tol3d(equations.scaled_zero())
}

/// Square of the scaled zero of `a` (unary `SmTol::GetScaledZeroSq<cA>`).
#[must_use]
pub fn scaled_zero_sq_of<A: ScaledZero + ?Sized>(a: &A) -> f64 {
    let r = a.scaled_zero();
    tol3d(r * r)
}

/// Square root of the scaled zero of `a` (unary `SmTol::GetScaledZeroSqrt<cA>`).
#[must_use]
pub fn scaled_zero_sqrt_of<A: ScaledZero + ?Sized>(a: &A) -> f64 {
    tol3d(sm_sqrt(a.scaled_zero()))
}

/// Largest scaled zero of two values (binary `SmTol::GetScaledZero<cA, cB>`).
#[must_use]
pub fn scaled_zero2<A: ScaledZero + ?Sized, B: ScaledZero + ?Sized>(a: &A, b: &B) -> f64 {
    max2(a.scaled_zero(), b.scaled_zero())
}

/// Square of [`scaled_zero2`] (binary `SmTol::GetScaledZeroSq<cA, cB>`).
#[must_use]
pub fn scaled_zero_sq2<A: ScaledZero + ?Sized, B: ScaledZero + ?Sized>(a: &A, b: &B) -> f64 {
    let r = scaled_zero2(a, b);
    tol3d(r * r)
}

/// Square root of [`scaled_zero2`] (binary `SmTol::GetScaledZeroSqrt<cA, cB>`).
#[must_use]
pub fn scaled_zero_sqrt2<A: ScaledZero + ?Sized, B: ScaledZero + ?Sized>(a: &A, b: &B) -> f64 {
    tol3d(sm_sqrt(scaled_zero2(a, b)))
}

/// Largest scaled zero of three values (tertiary `SmTol::GetScaledZero<cA, cB, cC>`).
#[must_use]
pub fn scaled_zero3<A, B, C>(a: &A, b: &B, c: &C) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
{
    max3(a.scaled_zero(), b.scaled_zero(), c.scaled_zero())
}

/// Square of [`scaled_zero3`] (tertiary `SmTol::GetScaledZeroSq`).
#[must_use]
pub fn scaled_zero_sq3<A, B, C>(a: &A, b: &B, c: &C) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
{
    let r = scaled_zero3(a, b, c);
    tol3d(r * r)
}

/// Square root of [`scaled_zero3`] (tertiary `SmTol::GetScaledZeroSqrt`).
#[must_use]
pub fn scaled_zero_sqrt3<A, B, C>(a: &A, b: &B, c: &C) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
{
    tol3d(sm_sqrt(scaled_zero3(a, b, c)))
}

/// Largest scaled zero of four values (quaternary `SmTol::GetScaledZero`).
#[must_use]
pub fn scaled_zero4<A, B, C, D>(a: &A, b: &B, c: &C, d: &D) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
    D: ScaledZero + ?Sized,
{
    max4(
        a.scaled_zero(),
        b.scaled_zero(),
        c.scaled_zero(),
        d.scaled_zero(),
    )
}

/// Square of [`scaled_zero4`] (quaternary `SmTol::GetScaledZeroSq`).
#[must_use]
pub fn scaled_zero_sq4<A, B, C, D>(a: &A, b: &B, c: &C, d: &D) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
    D: ScaledZero + ?Sized,
{
    let r = scaled_zero4(a, b, c, d);
    tol3d(r * r)
}

/// Square root of [`scaled_zero4`] (quaternary `SmTol::GetScaledZeroSqrt`).
#[must_use]
pub fn scaled_zero_sqrt4<A, B, C, D>(a: &A, b: &B, c: &C, d: &D) -> f64
where
    A: ScaledZero + ?Sized,
    B: ScaledZero + ?Sized,
    C: ScaledZero + ?Sized,
    D: ScaledZero + ?Sized,
{
    tol3d(sm_sqrt(scaled_zero4(a, b, c, d)))
}

// ---- SmRelation ----------------------------------------------------------------------

/// Cardinality of a [`Relation`] (`SmRelationCardinalityType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Cardinality {
    /// `SM_RC_ONE_TO_ONE`: each first and each second in at most one pair.
    OneToOne,
    /// `SM_RC_ONE_TO_MANY`: each second has at most one first.
    OneToMany,
    /// `SM_RC_MANY_TO_ONE`: each first has at most one second.
    ManyToOne,
    /// `SM_RC_MANY_TO_MANY`: unrestricted (upstream default).
    #[default]
    ManyToMany,
}

impl Cardinality {
    /// Upstream enum value (`SM_RC_ONE_TO_ONE` = 0 .. `SM_RC_MANY_TO_MANY` = 3).
    #[must_use]
    pub const fn code(self) -> i32 {
        match self {
            Self::OneToOne => 0,
            Self::OneToMany => 1,
            Self::ManyToOne => 2,
            Self::ManyToMany => 3,
        }
    }

    /// The cardinality with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::OneToOne),
            1 => Some(Self::OneToMany),
            2 => Some(Self::ManyToOne),
            3 => Some(Self::ManyToMany),
            _ => None,
        }
    }
}

/// A many-to-many (or restricted) relation between values of `A` and `B`, typically
/// entity ids (`SmRelation<TYPE1, TYPE2>`).
///
/// Both directions are indexed. Query results are sorted by key (upstream: hash
/// order).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Relation<A, B> {
    first_to_second: BTreeMap<A, BTreeSet<B>>,
    second_to_first: BTreeMap<B, BTreeSet<A>>,
    cardinality: Cardinality,
}

impl<A: Ord + Copy, B: Ord + Copy> Default for Relation<A, B> {
    fn default() -> Self {
        Self::new(Cardinality::default())
    }
}

impl<A: Ord + Copy, B: Ord + Copy> Relation<A, B> {
    /// An empty relation with the given cardinality (`SmRelation(crContext,
    /// eCardinality)`).
    #[must_use]
    pub const fn new(cardinality: Cardinality) -> Self {
        Self {
            first_to_second: BTreeMap::new(),
            second_to_first: BTreeMap::new(),
            cardinality,
        }
    }

    /// The cardinality restriction (`m_eCardinality`).
    #[must_use]
    pub const fn cardinality(&self) -> Cardinality {
        self.cardinality
    }

    /// Relates `first` with `second` (`RelatePair`). Relating an existing pair again
    /// is a no-op when the cardinality allows it.
    ///
    /// # Errors
    ///
    /// [`GeomFailure`](crate::error::geom::GeomFailure) with code 1001 (`SM_ERR`) when the pair would violate
    /// the cardinality; nothing is changed then.
    pub fn relate_pair(&mut self, first: A, second: B) -> Result<()> {
        let has_second = self.first_to_second.contains_key(&first);
        let has_first = self.second_to_first.contains_key(&second);
        let violates = match self.cardinality {
            Cardinality::OneToOne => has_first || has_second,
            Cardinality::OneToMany => has_first,
            Cardinality::ManyToOne => has_second,
            Cardinality::ManyToMany => false,
        };
        if violates {
            return Err(SolidError::geom(
                "geom::tol::Relation::relate_pair",
                GeomFailure::PairBreaksCardinality,
            ));
        }
        self.first_to_second
            .entry(first)
            .or_default()
            .insert(second);
        self.second_to_first
            .entry(second)
            .or_default()
            .insert(first);
        Ok(())
    }

    /// Relates `first` with each of `seconds` in order (`RelateToMany`).
    ///
    /// # Errors
    ///
    /// The first [`Relation::relate_pair`] error; the pairs before it stay related.
    pub fn relate_to_many(&mut self, first: A, seconds: &[B]) -> Result<()> {
        for &second in seconds {
            self.relate_pair(first, second)?;
        }
        Ok(())
    }

    /// Removes every pair (`RemoveAll`).
    pub fn remove_all(&mut self) {
        self.first_to_second.clear();
        self.second_to_first.clear();
    }

    /// Removes a pair from both directions (`RemovePair`). Empty keys are removed.
    /// As upstream, succeeds without changing anything when both keys exist but
    /// belong to different pairs.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either key is absent; nothing is changed then.
    pub fn remove_pair(&mut self, first: A, second: B) -> Result<()> {
        if !self.first_to_second.contains_key(&first) || !self.second_to_first.contains_key(&second)
        {
            return Err(SolidError::geom(
                "geom::tol::Relation::remove_pair",
                GeomFailure::PairNotRelated,
            ));
        }
        if let Some(seconds) = self.first_to_second.get_mut(&first) {
            seconds.remove(&second);
            if seconds.is_empty() {
                self.first_to_second.remove(&first);
            }
        }
        if let Some(firsts) = self.second_to_first.get_mut(&second) {
            firsts.remove(&first);
            if firsts.is_empty() {
                self.second_to_first.remove(&second);
            }
        }
        Ok(())
    }

    /// The only second related to `first`, or `None` when there is none or more than
    /// one (`GetSecond`).
    #[must_use]
    pub fn second(&self, first: A) -> Option<B> {
        let set = self.first_to_second.get(&first)?;
        if set.len() == 1 {
            set.iter().next().copied()
        } else {
            None
        }
    }

    /// Every second related to `first`, sorted (`GetSeconds`).
    #[must_use]
    pub fn seconds(&self, first: A) -> Vec<B> {
        self.first_to_second
            .get(&first)
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default()
    }

    /// Every first related to `second`, sorted (`GetFirsts`).
    #[must_use]
    pub fn firsts(&self, second: B) -> Vec<A> {
        self.second_to_first
            .get(&second)
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default()
    }

    /// Every first that is in a pair, sorted (`GetAllFirsts`).
    #[must_use]
    pub fn all_firsts(&self) -> Vec<A> {
        self.first_to_second.keys().copied().collect()
    }

    /// Every second that is in a pair, sorted (`GetAllSeconds`).
    #[must_use]
    pub fn all_seconds(&self) -> Vec<B> {
        self.second_to_first.keys().copied().collect()
    }
}

// ---- object tolerance updates ------------------------------------------------------------------

pub const OP_UPDATE: &str = "geom::tol::update_object_tolerance";

/// A status upstream ignores, except the errors that cannot be ignored here: unported
/// callees and undefined behaviour upstream.
pub fn ignore_soft<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e @ (SolidError::Unported { .. } | SolidError::InvalidInput { .. })) => Err(e),
        Err(_) => Ok(None),
    }
}

/// The topology object `SmTol::UpdateObjectTolerance` is given.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopologyToUpdate {
    /// An `SmVertex`.
    Vertex(VertexId),
    /// An `SmEdge`.
    Edge(EdgeId),
    /// An `SmFace`.
    Face(FaceId),
}
