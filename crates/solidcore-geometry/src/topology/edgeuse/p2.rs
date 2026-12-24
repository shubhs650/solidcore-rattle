// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::AttributeStore;
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::SolutionEnd;
use crate::geom::tol::{contact_tol_3d, zone_reach_3d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::p7::drop_points_to_tangent_plane;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1::brep_handle;
use crate::topology::edgeuse::p1::drop_curve_fail;
use crate::topology::edgeuse::p1::edge;
use crate::topology::edgeuse::p1::edge_brep;
use crate::topology::edgeuse::p1::face;
use crate::topology::edgeuse::p1::faceuse;
use crate::topology::edgeuse::p1::mate;
use crate::topology::edgeuse::p1::orientation;
use crate::topology::edgeuse::p1::radial;
use crate::topology::edgeuse::p1::set_uv_trim_curve;
use crate::topology::edgeuse::p1::uv_trim_curve;
use crate::topology::edgeuse::p1::UvTrimCurveArg;
use crate::topology::edgeuse::p3::{create_uv_trim_curve, evaluate_binormal, BinormalOptions};
use crate::topology::topology as topo;
use crate::topology::{Brep, EdgeuseId, ObjectHandle};

pub const OP: &str = "topology::edgeuse::p2";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- unported callees -------------------------------------------------------------------

/// The outputs of `SmEdgeuse::EvaluateBinormal` / `EvaluateBinormalStepOff`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BinormalEval {
    /// `rBinormalPoint`: the 3D point (on the edge, or the step-off point).
    pub point: Point3,
    /// `rBinormal`: the binormal (unit at the edge; `normal × tangent` at a step-off
    /// point).
    pub binormal: Vec3,
    /// `pOptEdgeuseTangent`: the (non-unit) edge use tangent.
    pub tangent: Vec3,
    /// `pOptEdgeuseFaceNormal` / `pOptFaceuseNormal`: the face use normal.
    pub face_normal: Vec3,
    /// `pOptUVParameter` / `pOptStepOffUV`: the surface parameters of the point.
    pub uv: Point2,
}

/// `pE->SetTolerance(tolerance)` of the edge use's edge (`SmEdge::SetTolerance` with
/// its default arguments).
fn edge_set_tolerance(b: &mut Brep, eu: EdgeuseId, tolerance: f64) -> Result<()> {
    let e = edge(b, eu)?.ok_or_else(|| null("SetTolerance: edge use without edge"))?;
    crate::topology::edge::set_tolerance(b, e, tolerance, true, true)
}

/// The outputs of [`check_and_set_uv_trim_curve`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CheckAndSetUvTrimCurve {
    /// `rdMaxDistToSurf`: the distance between the edge curve and the UV curve on
    /// the surface, set only when the curve was good enough.
    pub max_dist_to_surf: Option<f64>,
    /// `rbTrimReplaced`: the curve is now the edge use's UV trim curve.
    pub trim_replaced: bool,
}

/// `CheckAndSetUVTrimCurve`: attaches `uv_trim_curve` when the edge curve and the
/// curve traced on the face's surface are close: their 8-sample distance is below
/// `100 *` the B-rep tolerance or a tenth of the edge's approximate length (then
/// measured precisely unless it is below a thousandth of the B-rep tolerance). With
/// `adjust_tolerances`, when the edge tolerance is below twice that distance, a
/// re-dropped UV curve replaces it if it is more than twice as close, else the edge
/// tolerance grows. Otherwise the old UV trim curve (and drop-curve record) is put
/// back.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (no face, surface, edge, edge curve, mate, B-rep);
/// the first distance measurement's error (returned after the old curve is restored);
/// errors of the precise measurement; [`SolidError::Unported`] for a non-B-spline
/// surface (`curve.crv_on_surf`), `CreateUVTrimCurve`'s deferred callees and
/// `SmEdge::SetTolerance` (`topology.edge`).
pub fn check_and_set_uv_trim_curve(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    uv_trim_curve_in: Curve,
    adjust_tolerances: bool,
    opt_drop_curve_fail: Option<&mut DropCurveFail<ObjectHandle>>,
) -> Result<CheckAndSetUvTrimCurve> {
    // init output
    let mut out = CheckAndSetUvTrimCurve {
        max_dist_to_surf: None,
        trim_replaced: false,
    };

    // locals
    uv_trim_curve(b, eu)?;
    let f = face(b, eu)?.ok_or_else(|| null("CheckAndSetUVTrimCurve: edge use without face"))?;
    let e = edge(b, eu)?.ok_or_else(|| null("CheckAndSetUVTrimCurve: edge use without edge"))?;

    // save a copy of OldDropCurveFail data
    let old_drop_curve_fail = match drop_curve_fail(b, eu)?.0 {
        Some(old) => {
            let mut copy = DropCurveFail::default();
            copy.assign(old);
            copy.brep = brep_handle(b, eu)?;
            Some(copy)
        }
        None => None,
    };

    // attach pUVTrimCurve to this Edgeuse (FALSE = don't delete existing UVTrimCurve)
    let old_uv_trim_curve = set_uv_trim_curve(
        b,
        eu,
        UvTrimCurveArg::New(Box::new(uv_trim_curve_in)),
        0.0,
        false,
        opt_drop_curve_fail,
    )?;
    let uv_copy = uv_trim_curve(b, eu)?
        .0
        .ok_or_else(|| null("CheckAndSetUVTrimCurve: attached curve missing"))?
        .clone_for_evaluation()?;

    // define the 3D curve for the UVCurve projected through the Surface
    let surface = b
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("CheckAndSetUVTrimCurve: face without surface"))?;
    let map_3d = CrvOnSurf::new(k, uv_copy, surface.clone_for_evaluation()?, None, 0)?;
    let natural = map_3d.natural_interval();
    let map_3d = Curve::from(map_3d);
    let edge_rec = b.edge(e)?;
    let interval = edge_rec.interval;
    let edge_curve = edge_rec
        .curve
        .as_ref()
        .ok_or_else(|| null("CheckAndSetUVTrimCurve: edge without curve"))?;

    // find approx max dist between edge and 3d Projection of UVCurve through the
    // Surface using 8 sample points
    let rtn = edge_curve.curve_max_distance_between(
        k,
        &interval,
        &map_3d,
        natural.min(),
        natural.max(),
        8,
        None,
    );
    let mut first_err = None;
    match rtn {
        Err(err) if err.is_unported_or_cancelled() => return Err(err),
        Err(err) => first_err = Some(err),
        // when MaxDist was computed without hiccups (the incorrect-direction flag is
        // set on every path a sampled measurement takes)
        Ok(md) if md.incorrect_dir == Some(false) => {
            let mut max_dist_to_surf = md.distance;
            let brep_tol = edge_brep(b, e)?
                .ok_or_else(|| null("CheckAndSetUVTrimCurve: edge without B-rep"))?
                .tolerance();

            // remember when EdgeCurve/UVTrimcurve distance is very close
            let precise_curve = max_dist_to_surf < brep_tol / 1000.00;

            // when the two curves are kind of close - mark the bUVGoodEnough bit as TRUE
            let mut uv_good_enough = max_dist_to_surf < brep_tol * 100.0;

            // give bad curves one last chance to be ok
            if !uv_good_enough {
                // check approx pEdgeCurve length with 10 sample points
                let (edge_length, _) = edge_curve.approximate_length(k, &interval, 10, false)?;

                // if max dist between curves is near the edge (based on edge length)
                if max_dist_to_surf < edge_length / 10.0 {
                    uv_good_enough = true;
                }
            }

            // when this UVCurve is GoodEnough and the curve is not Precise
            if uv_good_enough && !precise_curve {
                // find accurate max dist between edge and projected UVCurve
                let md2 = edge_curve.curve_max_distance_between(
                    k,
                    &interval,
                    &map_3d,
                    natural.min(),
                    natural.max(),
                    0,
                    None,
                )?;
                max_dist_to_surf = md2.distance;
                if md2.incorrect_dir != Some(false) {
                    uv_good_enough = false;
                }
            }

            // When UVTrimCurve is good enough
            if uv_good_enough {
                // save the max dist value for output
                out.max_dist_to_surf = Some(max_dist_to_surf);

                // when adjusting edge and face tolerances
                if adjust_tolerances {
                    let curr_tol = b.edge(e)?.tolerance;

                    // when edge tolerance is less than 2*max dist between curves
                    if curr_tol < 2.0 * max_dist_to_surf {
                        // Try reprojecting to get a better UV curve
                        let created = create_uv_trim_curve(k, b, eu, false, None)?;
                        let (mut tmp_max_dist_to_surf, tmp_uv_crv) =
                            (created.max_dist_to_surf, created.curve);
                        if max_dist_to_surf > tmp_max_dist_to_surf * 2.0 {
                            out.max_dist_to_surf = Some(max_dist_to_surf);
                            if !adjust_tolerances {
                                tmp_max_dist_to_surf = 0.0;
                            }
                            set_uv_trim_curve(
                                b,
                                eu,
                                UvTrimCurveArg::New(Box::new(tmp_uv_crv)),
                                tmp_max_dist_to_surf,
                                true,
                                None,
                            )?;
                        } else {
                            edge_set_tolerance(b, eu, 2.0 * max_dist_to_surf)?;
                        }
                    }
                }

                // done with this edgeuse - it has a good enough UVTrimCurve
                out.trim_replaced = true;
            }
        }
        Ok(_) => {}
    }

    // when UVTrimCurve was replaced - delete OldUVTrimCurve
    if !out.trim_replaced {
        // UV Curve was not very accurate - restore the old one
        let mut tgt_drop = old_drop_curve_fail;
        let arg = match old_uv_trim_curve {
            Some(c) => UvTrimCurveArg::New(Box::new(c)),
            None => UvTrimCurveArg::Null,
        };
        set_uv_trim_curve(b, eu, arg, 0.0, true, tgt_drop.as_mut())?;
    }

    match first_err {
        Some(err) => Err(err),
        None => Ok(out),
    }
}
