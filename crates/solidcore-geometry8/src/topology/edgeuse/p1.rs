// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::edgeuse::p1::*;
pub(crate) use ::solidcore_geometry6::topology::edgeuse::p1::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{context_xsect_tol_3d, SmallTopoType, ZONE_TOL_3D};
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, GapFunction};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{
    topology as topo, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    ObjectHandle, RegionId, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// `GetMaxEdgeFaceGap`: the cached largest edge/face gap of a loop edge use
/// (calculated first when `force_calc` or not cached); `None` for other edge uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] and
/// [`SolidError::InvalidInput`] from the calculation (its status is ignored, as
/// upstream).
pub fn max_edge_face_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    force_calc: bool,
) -> Result<Option<EdgeFaceGap>> {
    // no work - no Gap
    if !has_edge_face_gap(b, eu)? {
        return Ok(None);
    }
    if force_calc || !b.edgeuse(eu)?.max_edge_face_gap.is_init() {
        ignore_status(calc_max_edge_face_gap(k, b, eu, true))?;
    }
    Ok(Some(b.edgeuse(eu)?.max_edge_face_gap))
}

/// `CalcMaxEdgeFaceGap`: the largest gap between the edge's curve and the face's
/// surface (the longest sample of an `SmCrvSrfGapFunction` with 20 samples over the
/// edge interval), cached on the edge use and its mate when `cache` (the caches are
/// reset first). Non-loop edge uses have no such gap: the reset gap is returned.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no face, edge, curve or surface); `SM_ERR` for a
/// degenerate edge interval; those of [`GapFunction::max_gap_sample`] and
/// [`EdgeFaceGap::set`] ([`SolidError::Unported`]: the surface drop).
pub fn calc_max_edge_face_gap(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    cache: bool,
) -> Result<EdgeFaceGap> {
    // init output
    let out = EdgeFaceGap::new();

    // Get Mate (Mates share the same gaps)
    let mate_eu = mate(b, eu)?;

    // when asked - clear cache
    if cache {
        b.edgeuse_mut(eu)?.max_edge_face_gap.reset();
        if let Some(m) = mate_eu {
            b.edgeuse_mut(m)?.max_edge_face_gap.reset();
        }
    }

    // no work - no VertexEdge Gap
    if !has_edge_face_gap(b, eu)? {
        return Ok(out);
    }

    // Locals for Edge/UVTrimCurve gap calc
    let e = edge(b, eu)?.ok_or_else(|| null("CalcMaxEdgeFaceGap: edge use without edge"))?;
    let f = face(b, eu)?.ok_or_else(|| null("CalcMaxEdgeFaceGap: edge use without face"))?;

    // avoid infinite loop - don't call SmTol::GetXSectTol3d(pEdge,pFace); the context
    // tolerance is only used for the gap function
    let xsect_tol = context_xsect_tol_3d(k, None, SmallTopoType::NormalSize);

    // construct gap function
    let interval = b.edge(e)?.interval;
    if interval.min() == interval.max() {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::DegenerateEdgeInterval,
        ));
    }
    // (not upstream: a round's rail on its own face is bounded by the net's certificate,
    // with no drop onto the exact definition, [`blend_rail_gap`])
    if let Some(rail) = blend_rail_gap(k, b, eu)? {
        let gap = EdgeFaceGap {
            gap_3d: rail.gap_3d,
            edgeuse: Some(eu),
            edge_t: rail.edge_t,
            face_uv: rail.face_uv,
        };
        if cache {
            b.edgeuse_mut(eu)?.max_edge_face_gap = gap;
            if let Some(m) = mate_eu {
                let r = b.edgeuse_mut(m)?;
                r.max_edge_face_gap = gap;
                r.max_edge_face_gap.set_edgeuse(Some(m));
            }
        }
        return Ok(gap);
    }
    // (not upstream: the sample is a function of the edge's curve and interval, the surface
    // and the kernel's tolerances, so one taken of the same content before, by the fit
    // tolerance or the model check, is taken again from the kernel's memo, #20158)
    let key = crate::topology::edgeuse::p3::gap_sample_key(k, b, e, f)?;
    let memo = || {
        k.caches
            .fit_gap_memo
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    };
    let remembered = key.and_then(|key| memo().sample(key));
    let (edge_t, face_uv) = if let Some(at) = remembered {
        at
    } else {
        let curve = b
            .edge(e)?
            .curve
            .as_ref()
            .ok_or_else(|| null("CalcMaxEdgeFaceGap: edge without curve"))?;
        let surface = b
            .face(f)?
            .surface
            .as_ref()
            .ok_or_else(|| null("CalcMaxEdgeFaceGap: face without surface"))?;
        let at = max_gap_sample_at(k, xsect_tol, curve, &interval, surface)?;
        if let Some(key) = key {
            memo().insert_sample(key, at);
        }
        at
    };

    // set Edge/Face gap - assigns m_pEdgeuse, m_dEdgeT and m_sFaceUV and computes the
    // gap
    let gap = EdgeFaceGap::with(k, b, Some(eu), edge_t, Some(face_uv))?;
    if cache {
        b.edgeuse_mut(eu)?.max_edge_face_gap = gap;
        // keep Mate gaps current
        if let Some(m) = mate_eu {
            let r = b.edgeuse_mut(m)?;
            r.max_edge_face_gap = gap;
            r.max_edge_face_gap.set_edgeuse(Some(m));
        }
    }

    // all done
    Ok(gap)
}

/// The largest-gap sample (edge parameter, face parameters) of `curve` over `interval` on
/// `surface`: the longest of an `SmCrvSrfGapFunction` with 20 samples, as
/// [`calc_max_edge_face_gap`] takes it.
pub fn max_gap_sample_at(
    k: &Kernel,
    xsect_tol: f64,
    curve: &Curve,
    interval: &Extent1d,
    surface: &Surface,
) -> Result<(f64, Point2)> {
    let mut gf = GapFunction::crv_srf(xsect_tol, curve, interval, surface, 20);
    // get max gap sample - forces lazy evaluation
    let sample = *gf.max_gap_sample(k, false)?;
    Ok((sample.this_param().x, sample.other_param()))
}

// ---- file-static helpers ------------------------------------------------------------------

/// `sm_CalcDistAndDev`: for a point dropped onto a surface, its distance along the
/// surface normal and its deviation in the normal plane (`want_dev`), or the
/// solution's value as the distance (without `want_dev`). Both are `-1` when the
/// solution's first object is not a surface or the normal is undefined. `surface_of`
/// resolves a surface handle.
///
/// # Errors
///
/// [`SolidError::Unported`] from the surface evaluations. Their other failures give no
/// distance (`-1`, as the fork, tangency-labs/smlib 666242b; WR-264), where upstream
/// measures from unset derivatives or a failed normal.
pub fn calc_dist_and_dev<'s, O: SolutionObject>(
    k: &Kernel,
    pt: Point3,
    sol: &Solution<O>,
    surface_of: impl FnOnce(O) -> Option<&'s Surface>,
    want_dev: bool,
) -> Result<(f64, Option<f64>)> {
    if !want_dev {
        return Ok((sol.start.solution_value, None));
    }

    // pDev is not Null.
    let mut dist = -1.0;
    let mut dev = -1.0;

    let srf = sol
        .objects
        .first()
        .copied()
        .flatten()
        .filter(|o| o.kind().is_kind_of(ObjectKind::Surface))
        .and_then(surface_of);
    let Some(srf) = srf else {
        return Ok((dist, Some(dev)));
    };

    // Find distance (along surface normal) and deviation (in normal plane).
    let [u, v, ..] = sol.start.parameters;
    let uv = Point2::new(u, v);
    let derivs = evaluate_1st_derivatives(k, srf, uv, Side::Left, Side::Left);
    // tangency-labs/smlib 666242b: no distance without the derivatives
    let Some((s_pt, s_su, s_sv)) = crate::error::ignored(derivs)? else {
        return Ok((dist, Some(dev)));
    };

    let mut norm = s_su.cross(s_sv);
    let mag = norm.length();
    if mag > EFF_ZERO {
        norm /= mag;
    } else {
        let n = srf.evaluate_normal(k, uv, Side::Left, Side::Left);
        // tangency-labs/smlib 666242b: no distance without the normal
        let Some(n) = crate::error::ignored(n)? else {
            return Ok((dist, Some(dev)));
        };
        norm = n;
        if norm.length() < 0.5 {
            return Ok((dist, Some(dev)));
        }
    }

    let diff = pt - s_pt;
    let dot = diff.dot(norm);
    dist = dot.abs();

    let d3d_dist = diff.length();

    // Pythagorean:
    dev = if dist >= d3d_dist {
        0.0 // (Shouldn't happen, just a check for Sqrt.)
    } else {
        crate::geom::vector3d::sqrt(d3d_dist * d3d_dist - dist * dist)
    };

    Ok((dist, Some(dev)))
}
