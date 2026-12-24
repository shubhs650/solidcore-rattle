// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tol` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::tol::*;
use crate::methods::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::Curve;
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::{Kernel, Tolerances};
use crate::math::{
    max2, max3, max4, min2, rad_to_deg, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ,
    EFF_ZERO_SQRT, PI,
};
use crate::nurbs::math::gamma;
use crate::surface::volume::Volume;
use crate::topology::{Brep, EdgeId, FaceId, VertexId};

/// `SmZoneTol3d(double)`: [`USE_DEFAULT`] becomes the system zone tolerance, then
/// `fabs`.
#[must_use]
pub fn zone_tol3d(k: &Kernel, d: f64) -> f64 {
    tol3d(if d == USE_DEFAULT {
        k.tolerances.zone_tol_3d
    } else {
        d
    })
}

/// `SmXSectTol3d(double)`: [`USE_DEFAULT`] becomes twice the system zone tolerance,
/// then `fabs`.
#[must_use]
pub fn xsect_tol3d(k: &Kernel, d: f64) -> f64 {
    tol3d(if d == USE_DEFAULT {
        k.tolerances.zone_tol_3d * 2.0
    } else {
        d
    })
}

/// `SmApproxTol3d(double)`: [`USE_DEFAULT`] becomes half the system zone tolerance,
/// then `fabs`.
#[must_use]
pub fn approx_tol3d(k: &Kernel, d: f64) -> f64 {
    tol3d(if d == USE_DEFAULT {
        k.tolerances.zone_tol_3d / 2.0
    } else {
        d
    })
}

/// The system model size estimate (`SmTol::GetModelSizeEstimate()`).
#[must_use]
pub fn model_size_estimate(k: &Kernel) -> f64 {
    k.tolerances.model_size_estimate
}

/// A context's model size estimate, the system one if it has none
/// (`SmTol::GetModelSizeEstimate(const SmContext&)`).
#[must_use]
pub fn context_model_size_estimate(k: &Kernel, ctx: &Context) -> f64 {
    ctx.this_model_size_estimate(k)
}

/// The gap gain: the over-size factor that keeps an object's zone tolerance a little
/// larger than half its largest gap (`SmTol::GetGapGain`).
#[must_use]
pub fn gap_gain(k: &Kernel) -> f64 {
    k.tolerances.tol_gap_gain
}

/// The system zone tolerance (`SmTol::GetZoneTol3d(SmSmallTopoType)`): multiplied by
/// the large/small size ratio for small topology.
#[must_use]
pub fn zone_tol_3d(k: &Kernel, small: SmallTopoType) -> f64 {
    let t: &Tolerances = &k.tolerances;
    if t.zone_tol_3d == UNINIT_TOL {
        // upstream: smos_AssertErrorMessage(.., "Uninit-Tol", ..)
        zone_tol3d(k, UNINIT_TOL)
    } else if small.is_small() {
        zone_tol3d(k, zone_tol3d(k, t.large_small_size_ratio) * t.zone_tol_3d)
    } else {
        t.zone_tol_3d
    }
}

/// The context zone tolerance (`SmTol::GetZoneTol3d(const SmContext*,
/// SmSmallTopoType)`): the context's own zone tolerance, or the system one for `None`
/// (a null context); `small` is ignored, as upstream.
#[must_use]
pub fn context_zone_tol_3d(k: &Kernel, ctx: Option<&Context>, _small: SmallTopoType) -> f64 {
    let z = k.tolerances.zone_tol_3d;
    if z == UNINIT_TOL {
        zone_tol3d(k, UNINIT_TOL)
    } else {
        ctx.map_or(z, Context::this_zone_tol_3d)
    }
}

/// The system approximation tolerance, half the zone tolerance
/// (`SmTol::GetApproxTol3d(SmSmallTopoType)`).
#[must_use]
pub fn approx_tol_3d(k: &Kernel, small: SmallTopoType) -> f64 {
    approx_tol3d(k, 0.5 * zone_tol_3d(k, small))
}

/// The context approximation tolerance (`SmTol::GetApproxTol3d(const SmContext*,
/// SmSmallTopoType)`; `None` = null context).
#[must_use]
pub fn context_approx_tol_3d(k: &Kernel, ctx: Option<&Context>, small: SmallTopoType) -> f64 {
    approx_tol3d(k, 0.5 * context_zone_tol_3d(k, ctx, small))
}

/// The system intersection tolerance, twice the zone tolerance
/// (`SmTol::GetXSectTol3d(SmSmallTopoType)`).
#[must_use]
pub fn xsect_tol_3d(k: &Kernel, small: SmallTopoType) -> f64 {
    xsect_tol3d(k, 2.0 * zone_tol_3d(k, small))
}

/// The context intersection tolerance (`SmTol::GetXSectTol3d(const SmContext*,
/// SmSmallTopoType)`; `None` = null context).
#[must_use]
pub fn context_xsect_tol_3d(k: &Kernel, ctx: Option<&Context>, small: SmallTopoType) -> f64 {
    xsect_tol3d(k, 2.0 * context_zone_tol_3d(k, ctx, small))
}

/// The intersection tolerance of two objects with zone tolerances `zone1`, `zone2`:
/// their sum (`SmTol::GetXSectTol3d(const SmZoneTol3d&, const SmZoneTol3d&)`).
#[must_use]
pub fn xsect_tol_3d_from_zones(k: &Kernel, zone1: f64, zone2: f64) -> f64 {
    xsect_tol3d(k, zone1 + zone2)
}

/// The bound a construction certifies for the distance between two stored entities that
/// both stand for the same exact entity (validity §8): each is within its own zone
/// tolerance of the exact one, so their distance is at most the sum. The imprint and the
/// boolean's tolerance update may write a tolerance at most this; a measured gap above it
/// refutes one of the two certificates and is a refusal, never a larger tolerance. The
/// literal `δ + ε₁ + ε₂` of the rule replaces the sum when a construction carries its δ;
/// the sum is the bound its inputs prove today ([`xsect_tol_3d_from_zones`] rounds it).
#[must_use]
pub fn constructed_gap_bound(k: &Kernel, zone1: f64, zone2: f64) -> f64 {
    xsect_tol_3d_from_zones(k, zone1, zone2)
}

/// The tolerance up to which two circles or parallel cylinders, or a circle and a line in
/// its plane, that overlap past touching touch on the boolean's path (read by
/// [`within_contact_tol`]): the system zone
/// tolerance, 1e-5 by default. Not upstream (WR-787, #15429, #14599): one value for every
/// site that decides the contact (the walls, the rims, the curve/surface classifier),
/// whatever tolerances earlier operations grew the edges and faces to, so the same two
/// holes give the same topology whatever came before. The touching point midway lies δ/2 from each operand, so below it the
/// point lies within the approximation tolerance (half the zone tolerance) of both, as
/// the intersection curves through it do. At the intersection tolerance (twice the zone
/// tolerance) two through holes overlapping by 1.02e-5 to 1.99e-5 came out a valid solid
/// that kept the second tool whole, as a void.
#[must_use]
pub fn contact_tol_3d(k: &Kernel) -> f64 {
    zone_tol_3d(k, SmallTopoType::NormalSize)
}

/// The tolerance within which two places coincide (are one place), for two objects with
/// zone tolerances `zone1` and `zone2`: the larger of the contact tolerance
/// ([`contact_tol_3d`]) and the two zone tolerances. Not upstream: one rule for every site
/// that decides whether two places on two objects are one (as the sites move to it, a curve
/// along an edge and two points one vertex; where a body's own tolerances decide, as for a
/// sample of an edge on a side of its face's domain, [`zone_reach_3d`]), in place of
/// the intersection tolerance, the two zone tolerances' sum, that upstream reads there.
///
/// A zone tolerance is how far an object's stored geometry may stand from the place it
/// stands for: within it of an object, a place is on the object, by that object's own
/// statement. Two places farther apart than both objects' zone tolerances are on neither
/// by either object's statement, so nothing makes them one; the sum makes them one up to
/// twice the tolerance, where neither object says so. The contact rule already reads two
/// circles that far into each other (past the contact tolerance, the system zone
/// tolerance) as two crossings, two places; at the sum, an edge and a curve 1.5e-5 beside
/// it are one place where the tolerance is 1e-5, and a groove that deep cut into a block
/// comes out as no groove at all while a site still reads the sum (docs/booleans.md §10,
/// the coincidence rule in migration). With every site on the larger
/// tolerance, a place is decided once: within the larger of the two objects' tolerances
/// (and never under the contact tolerance, so a contact and a coincidence agree), one;
/// past it, two. An object whose tolerance an earlier operation grew keeps it: whatever
/// lies within it is on it. Read by [`within_coincidence_tol`], at the tolerance or a
/// rounding of the copies past it, as [`within_contact_tol`] reads a contact.
#[must_use]
pub fn coincidence_tol_3d(k: &Kernel, zone1: f64, zone2: f64) -> f64 {
    // A NaN zone tolerance stays NaN (`f64::max` would pass over it and let the other
    // tolerance stand): no distance is within it, so an object whose tolerance is unknown
    // is never made one with another place, as the two tolerances' sum read it before
    if zone1.is_nan() || zone2.is_nan() {
        return f64::NAN;
    }
    contact_tol_3d(k).max(zone1).max(zone2)
}

/// The largest distance at which two places coincide ([`coincidence_tol_3d`]): the
/// tolerance and the rounding of the copies past it, `size` the largest coordinate of
/// either place, as [`within_contact_tol`] reads a contact. For a site that compares in
/// its own measure (a band mapped onto a surface's parameters) rather than a distance.
#[must_use]
pub fn coincidence_reach_3d(k: &Kernel, zone1: f64, zone2: f64, size: f64) -> f64 {
    coincidence_tol_3d(k, zone1, zone2) + rounding_of_copies(size)
}

/// Whether two places `distance` apart, on objects with zone tolerances `zone1` and
/// `zone2`, coincide: `distance` is within [`coincidence_reach_3d`]. Not upstream: the
/// one reading of the coincidence rule ([`coincidence_tol_3d`]). A NaN distance, or a NaN
/// zone tolerance, is apart.
#[must_use]
pub fn within_coincidence_tol(
    k: &Kernel,
    distance: f64,
    zone1: f64,
    zone2: f64,
    size: f64,
) -> bool {
    distance <= coincidence_reach_3d(k, zone1, zone2, size)
}

// ---- topology zone tolerances from gaps --------------------------------------------

/// A face's zone tolerance: the context zone tolerance
/// (`SmTol::CalcFaceZoneTol3d(const SmContext*)`; `None` = null context).
#[must_use]
pub fn calc_face_zone_tol_3d(k: &Kernel, ctx: Option<&Context>) -> f64 {
    context_zone_tol_3d(k, ctx, SmallTopoType::NormalSize)
}

/// An edge's zone tolerance from its largest edge/edge and edge/face gaps
/// (`SmTol::CalcEdgeZoneTol3d(double, double, SmZoneTol3d*, const SmContext*)`;
/// `None` = null context):
/// `max(def, max_face_zone_tol?, gain * edge_edge_gap / 2, gain * edge_face_gap - def)`
/// where `def` is the context zone tolerance and `gain` the [`gap_gain`].
#[must_use]
pub fn calc_edge_zone_tol_3d(
    k: &Kernel,
    edge_edge_max_gap: f64,
    edge_face_max_gap: f64,
    max_face_zone_tol: Option<f64>,
    ctx: Option<&Context>,
) -> f64 {
    calc_gap_zone_tol(
        k,
        edge_edge_max_gap,
        edge_face_max_gap,
        max_face_zone_tol,
        context_zone_tol_3d(k, ctx, SmallTopoType::NormalSize),
    )
}

/// A vertex's zone tolerance from its largest vertex/edge and vertex/face gaps
/// (`SmTol::CalcVertexZoneTol3d(double, double, SmZoneTol3d*, const SmContext*)`;
/// `None` = null context); same formula as
/// [`calc_edge_zone_tol_3d`].
#[must_use]
pub fn calc_vertex_zone_tol_3d(
    k: &Kernel,
    vertex_edge_max_gap: f64,
    vertex_face_max_gap: f64,
    max_edge_zone_tol: Option<f64>,
    ctx: Option<&Context>,
) -> f64 {
    calc_gap_zone_tol(
        k,
        vertex_edge_max_gap,
        vertex_face_max_gap,
        max_edge_zone_tol,
        context_zone_tol_3d(k, ctx, SmallTopoType::NormalSize),
    )
}

/// Shared body of `CalcEdgeZoneTol3d` / `CalcVertexZoneTol3d`, with the default `def` given
/// (the healer asks it at a body tolerance it has not set yet).
pub fn calc_gap_zone_tol(
    k: &Kernel,
    gap_1d: f64,
    gap_2d: f64,
    max_up: Option<f64>,
    def: f64,
) -> f64 {
    let gain = gap_gain(k);
    let r = match max_up {
        Some(up) => max4(def, up, gain * gap_1d / 2.0, gain * gap_2d - def),
        None => max3(def, gain * gap_1d / 2.0, gain * gap_2d - def),
    };
    zone_tol3d(k, r)
}

// ---- B-rep tolerances ---------------------------------------------------------------

/// A B-rep's model size estimate, its context's when it has none
/// (`SmTol::GetModelSizeEstimate(const SmBrep&)`: `GetThisModelSizeEstimate()` with
/// its default `bChaseDefaults = TRUE`).
#[must_use]
pub fn brep_model_size_estimate(k: &Kernel, b: &Brep) -> f64 {
    b.this_model_size_estimate(k, true)
}

/// Sets a B-rep's model size estimate, on that B-rep alone, and returns the B-rep's new
/// zone tolerance (`SmTol::SetModelSizeEstimate(SmBrep&, double)`; upstream default
/// [`USE_DEFAULT`]).
pub fn set_brep_model_size_estimate(b: &mut Brep, model_size_estimate: f64) -> f64 {
    b.set_this_model_size_estimate(model_size_estimate)
}

/// The zone tolerance of a B-rep's model size estimate (not upstream, which reads it
/// from the B-rep's context, there one model's): [`size_estimate_to_zone_tol_3d`] of
/// the estimate the B-rep stores, and the context zone tolerance
/// ([`context_zone_tol_3d`] of the kernel context, what the caller configured) for a
/// B-rep that stores [`USE_DEFAULT`] (and while the system zone tolerance is
/// uninitialised, as the context form answers then). Unlike [`brep_zone_tol_3d`] it
/// does not follow the B-rep tolerance where it was set apart from the estimate.
#[must_use]
pub fn brep_size_zone_tol_3d(k: &Kernel, b: &Brep) -> f64 {
    let stored = b.this_model_size_estimate(k, false);
    if stored == USE_DEFAULT || k.tolerances.zone_tol_3d == UNINIT_TOL {
        context_zone_tol_3d(k, Some(&k.context), SmallTopoType::NormalSize)
    } else {
        size_estimate_to_zone_tol_3d(stored)
    }
}

/// An edge's or a vertex's zone tolerance from its largest gaps, in a B-rep, before
/// the B-rep tolerance is settled: as [`calc_edge_zone_tol_3d`] and
/// [`calc_vertex_zone_tol_3d`] with [`brep_size_zone_tol_3d`] as the default.
#[must_use]
pub fn brep_size_calc_gap_zone_tol_3d(
    k: &Kernel,
    max_gap_1d: f64,
    max_gap_2d: f64,
    b: &Brep,
    max_up_zone_tol: Option<f64>,
) -> f64 {
    calc_gap_zone_tol(
        k,
        max_gap_1d,
        max_gap_2d,
        max_up_zone_tol,
        brep_size_zone_tol_3d(k, b),
    )
}

/// A B-rep's large/small size ratio, its context's (else the system's) when it has
/// none (`SmTol::GetLargeSmallSizeRatio(const SmBrep&)`).
#[must_use]
pub fn brep_large_small_size_ratio(k: &Kernel, b: &Brep) -> f64 {
    b.this_large_small_size_ratio(k, true)
}

/// Sets a B-rep's large/small size ratio, on that B-rep alone
/// (`SmTol::SetLargeSmallSizeRatio(SmBrep&, double)`; upstream default
/// [`USE_DEFAULT`]).
pub fn set_brep_large_small_size_ratio(b: &mut Brep, large_small_size_ratio: f64) {
    b.set_this_large_small_size_ratio(large_small_size_ratio);
}

/// A B-rep's zone tolerance (`SmTol::GetZoneTol3d(const SmBrep*, SmSmallTopoType)`):
/// `SmBrep::GetTolerance` as a zone tolerance; `small` is ignored, as upstream.
#[must_use]
pub fn brep_zone_tol_3d(k: &Kernel, b: &Brep, _small: SmallTopoType) -> f64 {
    let tol = b.tolerance();
    if tol == UNINIT_TOL {
        // upstream: smos_AssertErrorMessage(.., "Uninit-Tol", ..)
        zone_tol3d(k, UNINIT_TOL)
    } else {
        zone_tol3d(k, tol)
    }
}

/// A B-rep's approximation tolerance, half its zone tolerance
/// (`SmTol::GetApproxTol3d(const SmBrep*, SmSmallTopoType)`).
#[must_use]
pub fn brep_approx_tol_3d(k: &Kernel, b: &Brep, small: SmallTopoType) -> f64 {
    approx_tol3d(k, 0.5 * brep_zone_tol_3d(k, b, small))
}

/// A B-rep's intersection tolerance, twice its zone tolerance
/// (`SmTol::GetXSectTol3d(const SmBrep*, SmSmallTopoType)`).
#[must_use]
pub fn brep_xsect_tol_3d(k: &Kernel, b: &Brep, small: SmallTopoType) -> f64 {
    xsect_tol3d(k, 2.0 * brep_zone_tol_3d(k, b, small))
}

/// A face's zone tolerance in a B-rep: the B-rep zone tolerance
/// (`SmTol::CalcFaceZoneTol3d(SmBrep*)`).
#[must_use]
pub fn brep_calc_face_zone_tol_3d(k: &Kernel, b: &Brep) -> f64 {
    brep_zone_tol_3d(k, b, SmallTopoType::NormalSize)
}

/// An edge's zone tolerance in a B-rep from its largest edge/edge and edge/face gaps
/// (`SmTol::CalcEdgeZoneTol3d(double, double, SmBrep*, SmZoneTol3d*)`): as
/// [`calc_edge_zone_tol_3d`] with the B-rep zone tolerance as the default.
#[must_use]
pub fn brep_calc_edge_zone_tol_3d(
    k: &Kernel,
    edge_edge_max_gap: f64,
    edge_face_max_gap: f64,
    b: &Brep,
    max_face_zone_tol: Option<f64>,
) -> f64 {
    calc_gap_zone_tol(
        k,
        edge_edge_max_gap,
        edge_face_max_gap,
        max_face_zone_tol,
        brep_zone_tol_3d(k, b, SmallTopoType::NormalSize),
    )
}

/// A vertex's zone tolerance in a B-rep from its largest vertex/edge and vertex/face
/// gaps (`SmTol::CalcVertexZoneTol3d(double, double, SmBrep*, SmZoneTol3d*)`): as
/// [`calc_vertex_zone_tol_3d`] with the B-rep zone tolerance as the default.
#[must_use]
pub fn brep_calc_vertex_zone_tol_3d(
    k: &Kernel,
    vertex_edge_max_gap: f64,
    vertex_face_max_gap: f64,
    b: &Brep,
    max_edge_zone_tol: Option<f64>,
) -> f64 {
    calc_gap_zone_tol(
        k,
        vertex_edge_max_gap,
        vertex_face_max_gap,
        max_edge_zone_tol,
        brep_zone_tol_3d(k, b, SmallTopoType::NormalSize),
    )
}

/// True when `v` is shorter than the intersection tolerance (the override, else the
/// system [`xsect_tol_3d`]) (`SmTol::IsDegenerate(const SmVector3d, SmXSectTol3d*)`).
#[must_use]
pub fn is_degenerate_vec3(k: &Kernel, v: Vec3, override_xsect_tol: Option<f64>) -> bool {
    let tol = match override_xsect_tol {
        Some(t) => t,
        None => xsect_tol_3d(k, SmallTopoType::NormalSize),
    };
    v.is_zero(tol)
}

/// `SmTol::MapTo1d(SmTol3d&, double, const SmCurve&)`: [`map_to_1d`] at the first
/// derivative of `curve` at `param` (`Evaluate(param, 1, TRUE, ..)`, its status ignored
/// upstream) and the curve's natural interval. `tol` is the value of an `SmTol3d`.
///
/// # Errors
///
/// Those of the curve evaluation (upstream ignores its status and then reads the unset
/// derivative; [`SolidError::Unported`] always propagates).
pub fn map_to_1d_on_curve(k: &Kernel, tol: f64, param: f64, curve: &Curve) -> Result<f64> {
    // evaluate CurvePt
    let pd = curve.evaluate(k, param, 1, true, true)?;
    let deriv = pd.get(1).copied().ok_or(SolidError::InvalidInput {
        operation: "geom::tol::map_to_1d_on_curve",
        reason: "no first derivative",
    })?;

    // pass the call along
    Ok(map_to_1d(tol, deriv, &curve.natural_interval()))
}

/// The `SmCurve` branch of `SmTol::GetZoneTol3d(const SmObject*)`: the tolerance of the
/// curve's edge, else the system zone tolerance. The edge's tolerance is the one
/// recorded on the curve ([`Curve::owner_zone_tol_3d`]; an edge's curve from
/// [`crate::topology::edge::evaluation_curve`] carries it).
///
/// # Errors
///
/// [`SolidError::Unported`]: `SmEdge::GetTolerance` (`topology.edge`) for a curve that
/// defines an edge's shape and carries no recorded tolerance (borrowed from its edge
/// record), and the owner chain of a generated curve or UV trim curve (whose owners are
/// not reachable from a bare curve).
pub fn zone_tol_3d_of_curve(k: &Kernel, curve: &Curve) -> Result<f64> {
    // the edge's tolerance, recorded on the curve by a caller holding the edge
    if let Some(zone_tol_3d) = curve.owner_zone_tol_3d() {
        return Ok(zone_tol_3d);
    }
    let mut chain = false;
    let edge = curve.edge(|_| {
        chain = true;
        None
    })?;
    if edge.is_some() {
        // UNPORTED(topology.edge): SmEdge::GetTolerance; justified: findings.md intersect.surface_drop_lib_p3
        // (the curve holds no recorded tolerance: a caller with the B-rep passes
        // topology::edge::evaluation_curve's copy, which carries the edge's)
        // Proof (unreachable): callers are geom::tol::is_degenerate_curve (tests only) and
        // offset_geometry_creation (an unowned arc copy, the system branch); 0 hits in the
        // green difftest sweep.
        return Err(SolidError::unported(
            "SmEdge::GetTolerance",
            "topology.edge",
        ));
    }
    if chain {
        // UNPORTED(topology.edge): SmCurve::GetEdge through the owning curves and edge uses (the owner-chain resolver needs the B-rep arena); justified: findings.md intersect.surface_drop_lib_p3
        // Proof (unreachable): callers are geom::tol::is_degenerate_curve (tests only) and
        // offset_geometry_creation (an unowned arc copy, the system branch); 0 hits in the
        // green difftest sweep.
        return Err(SolidError::unported("SmCurve::GetEdge", "topology.edge"));
    }
    Ok(zone_tol_3d(k, SmallTopoType::NormalSize))
}

/// `SmTol::IsDegenerate(const SmCurve*, SmExtent1d, SmXSectTol3d*)`: the curve over
/// `interval` is shorter than the intersection tolerance (`override_xsect_tol`, else
/// twice-zone from [`zone_tol_3d_of_curve`]). A missing curve is degenerate.
///
/// # Errors
///
/// Those of [`zone_tol_3d_of_curve`] and [`Curve::is_degenerate`].
pub fn is_degenerate_curve(
    k: &Kernel,
    curve: Option<&Curve>,
    interval: &Extent1d,
    override_xsect_tol: Option<f64>,
) -> Result<bool> {
    let Some(curve) = curve else {
        return Ok(true);
    };
    let zone = zone_tol_3d_of_curve(k, curve)?;
    let xsect = override_xsect_tol.unwrap_or_else(|| xsect_tol_3d_from_zones(k, zone, zone));
    curve.is_degenerate(k, xsect, Some(interval))
}

/// `SmTol::GetScaledZero(const SmVolume&)`: `100 * SM_EFF_ZERO` for an unbounded
/// parameter domain; for a bounded one the scaled zero of the out-space bounding box
/// of the domain (`EvaluateBoundingBox`, status ignored: on a failure the box holds
/// whatever was written before it, possibly nothing, as upstream).
///
/// The bounded branch is compared on unit-weight trilinear B-spline volumes in
/// the `geom.tol` difftest unit. Those fixtures do not cover higher-degree or
/// rational volumes.
/// # Errors
///
/// [`SolidError::Unported`] from the volume; the undefined cases of
/// `EvaluateBoundingBox` ([`SolidError::Unsupported`]).
pub fn scaled_zero_of_volume(k: &Kernel, volume: &Volume) -> Result<f64> {
    let param_domain = volume.natural_param_domain()?;
    if param_domain.is_bounded() {
        let mut out_box = Extent3d::new();
        let r = volume.evaluate_bounding_box(
            k,
            &param_domain,
            None,
            Some(&mut out_box),
            None,
            None,
            None,
            true,
        );
        crate::surface::volume::p2::ignore_read(r)?;
        return Ok(out_box.scaled_zero());
    }
    Ok(tol3d(100.0 * EFF_ZERO))
}

/// `SmTol::GetScaledZero(const SmCurve&)`: the binary scaled zero of the curve's mid
/// point and its approximate length (3 samples) over its natural interval.
///
/// # Errors
///
/// Those of `ApproximateLength` and `EvaluatePoint` (upstream ignores the point's
/// status and then reads an unset point; [`SolidError::Unported`] always propagates).
pub fn scaled_zero_of_curve(k: &Kernel, curve: &Curve) -> Result<f64> {
    let ivl = curve.natural_interval();
    let length = curve.approximate_length(k, &ivl, 3, false)?.0;
    let pnt = curve.evaluate_point(k, ivl.evaluate(0.5))?;
    Ok(scaled_zero2(&pnt, &length))
}

/// `SmFace::GetEdges(rEdges)`.
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}

/// The current tolerance of `topo`.
pub fn topology_tolerance(b: &Brep, topo: TopologyToUpdate) -> Result<f64> {
    match topo {
        TopologyToUpdate::Vertex(v) => crate::topology::vertex::tolerance(b, v),
        TopologyToUpdate::Edge(e) => crate::topology::edge::tolerance(b, e),
        TopologyToUpdate::Face(f) => crate::topology::face::p2::tolerance(b, f),
    }
}
