// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::curve_blend_sih` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::curve_blend_sih::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_geom::p1::{FilletBrep, FilletGeomId};
use crate::blend::fillet_intersector::{FilletSolverOps as IntersectorOps, HandlingAlgorithmType};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{EdgeId, EdgeuseId, FaceId};

/// `pFilletGeom->GetRail(ii)` (the rail must exist).
pub fn rail(pseudo: &FilletBrep, geom: FilletGeomId, ii: usize) -> Result<EdgeId> {
    pseudo
        .geom(geom)?
        .rails
        .get(ii)
        .copied()
        .flatten()
        .ok_or_else(|| undefined("fillet geometry without the rail"))
}

/// `(SmFilletEdgeuse*)pPrevRailEdge->GetPrimaryEdgeuse()->GetMate()`.
pub fn rail_mate(pseudo: &FilletBrep, rail_edge: EdgeId) -> Result<EdgeuseId> {
    let primary = eu::primary_edgeuse(pseudo.brep(), rail_edge)?
        .ok_or_else(|| undefined("rail without a primary edge use"))?;
    eu::mate(pseudo.brep(), primary)?.ok_or_else(|| undefined("rail edge use without a mate"))
}

/// `pPrevMateEU->GetUVTrimCurve()` as the `SmBSplineCurve` it is upstream (`None`
/// for `NULL`).
pub fn mate_uv_curve(pseudo: &FilletBrep, mate: EdgeuseId) -> Result<Option<BSplineCurve>> {
    Ok(pseudo
        .brep()
        .edgeuse(mate)?
        .uv_trim_curve
        .as_ref()
        .and_then(as_bspline)
        .cloned())
}

/// `pPrevRailEdge->GetCurve()` (the curve must exist).
pub fn rail_curve(pseudo: &FilletBrep, rail_edge: EdgeId) -> Result<Curve> {
    pseudo
        .brep()
        .edge(rail_edge)?
        .curve
        .clone()
        .ok_or_else(|| undefined("rail without a curve"))
}

/// Writes the synchronised and dampened `new_curves` back to the objects they are
/// upstream (the geometry's centre line, its rails' mate UV curves and rail
/// curves, which the output arrays also hold).
#[allow(clippy::too_many_arguments)]
pub fn store_new_curves(
    pseudo: &mut FilletBrep,
    geom: FilletGeomId,
    new_curves: &[BSplineCurve],
    slots: &[(usize, Slot)],
    curves_3d: &mut [BSplineCurve],
    uv_curves1: &mut [BSplineCurve],
    uv_curves2: &mut [BSplineCurve],
) -> Result<()> {
    for &(index, slot) in slots {
        let curve = new_curves
            .get(index)
            .ok_or_else(|| undefined("curve index"))?;
        match slot {
            Slot::Center => {
                pseudo.geom_mut(geom)?.center_line_curve = Some(Curve::from(curve.clone()));
                if let Some(out) = curves_3d.get_mut(0) {
                    out.clone_from(curve);
                }
            }
            Slot::Uv(rail, mate) => {
                store_mate_uv(pseudo, mate, curve)?;
                let out = if rail == 0 {
                    &mut *uv_curves1
                } else {
                    &mut *uv_curves2
                };
                if let Some(out) = out.get_mut(0) {
                    out.clone_from(curve);
                }
            }
            Slot::Rail(rail, edge) => {
                store_rail_curve(pseudo, edge, curve)?;
                if let Some(out) = curves_3d.get_mut(rail + 1) {
                    out.clone_from(curve);
                }
            }
        }
    }
    Ok(())
}

/// The in-place edit of the mate edge use's UV trim curve object.
pub fn store_mate_uv(pseudo: &mut FilletBrep, mate: EdgeuseId, curve: &BSplineCurve) -> Result<()> {
    store_in_place(
        &mut pseudo.brep_mut().edgeuse_mut(mate)?.uv_trim_curve,
        curve,
    );
    Ok(())
}

/// The in-place edit of the rail edge's curve object (no `SetCurve` notification).
pub fn store_rail_curve(
    pseudo: &mut FilletBrep,
    rail_edge: EdgeId,
    curve: &BSplineCurve,
) -> Result<()> {
    store_in_place(&mut pseudo.brep_mut().edge_mut(rail_edge)?.curve, curve);
    Ok(())
}
