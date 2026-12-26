// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::section_mitre` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::section_mitre::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::foot_on_surface;
use super::proved_trim::{held_in_domain, proved_trim_gap};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_geom::p1::{FilletBrep, FilletEdgeType, FilletGeomId, FilletVertexType};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::global_solver::SolverOperation;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::exact::ExactClass;
use crate::surface::procedural_blend::{BlendRef, NetScope};
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, VertexId};

/// The mitre `mitre` of `corner` between the two rounds of `pair` ([`section_pair`]), built
/// section by section and proved (module docs): the edge's curve through the stations, its
/// trims on both rounds, and X and S at the end stations.
///
/// # Errors
///
/// `Unsupported`, naming what failed, where the mitre's ends are not on the rounds' sides,
/// the rounds do not meet at a section or the curve is not proved within the corner's
/// tolerance of both rounds; [`crate::error::SolidError::NotFound`] for a dangling id;
/// those of the evaluations, the drops, the curve fits and the enclosure; cancellation.
#[allow(clippy::too_many_lines)] // one construction
pub fn section_mitre_curve(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    mitre: EdgeId,
    pair: SectionPair,
) -> Result<()> {
    let SectionPair {
        s,
        x,
        from_s,
        eus,
        geoms,
        surfaces: [surface0, surface1],
        order: _,
    } = pair;
    // rounds kept as their definitions: each evaluates as itself here, not as its net
    let _scope = NetScope::exact(k);
    let surfaces = [&surface0, &surface1];
    let tol = corner.approx_tol_3d;
    let x_pnt = pseudo.vertex_point(x)?;
    let s_pnt = pseudo.vertex_point(s)?;
    let agree = AGREE * (1.0 + x_pnt.max_dimension() + x_pnt.distance(s_pnt));

    // X and S on each round: on its sides across, one each
    let mut at_x = [Point2::default(); 2];
    let mut at_s = [Point2::default(); 2];
    for (ii, surface) in surfaces.into_iter().enumerate() {
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let (lo, hi) = (domain.min().y, domain.max().y);
        let side = |v: f64| {
            let reach = 1e-9 * (hi - lo);
            if (v - lo).abs() <= reach {
                Some(lo)
            } else if (v - hi).abs() <= reach {
                Some(hi)
            } else {
                None
            }
        };
        let mut found = [Point2::default(); 2];
        for (p, slot) in [x_pnt, s_pnt].into_iter().zip(&mut found) {
            let dropped =
                surface.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
            if !dropped.success || dropped.gap > tol {
                return Err(refused(NO_ENDS));
            }
            let Some(uv) = foot_on_surface(k, surface, p, dropped.result_uv)? else {
                return Err(refused(NO_ENDS));
            };
            let Some(v) = side(uv.y) else {
                return Err(refused(NO_ENDS));
            };
            *slot = Point2::new(uv.x, v);
        }
        let [x_uv, s_uv] = found;
        if x_uv.y == s_uv.y {
            return Err(refused(NO_ENDS));
        }
        if let (Some(x_slot), Some(s_slot)) = (at_x.get_mut(ii), at_s.get_mut(ii)) {
            *x_slot = x_uv;
            *s_slot = s_uv;
        }
    }
    let [x0, x1] = at_x;
    let [s0, s1] = at_s;
    // the station at t: 0 at X, 1 at S, the rounds' parameters across running together
    let station = |t: f64, guess: [f64; 2]| {
        let v = [x0.y + t * (s0.y - x0.y), x1.y + t * (s1.y - x1.y)];
        meet(k, surfaces, v, guess, agree)
    };
    let between = |t: f64, a: &Station, b: &Station, ta: f64, tb: f64| {
        let w = (t - ta) / (tb - ta);
        [
            a.uv[0].x + w * (b.uv[0].x - a.uv[0].x),
            a.uv[1].x + w * (b.uv[1].x - a.uv[1].x),
        ]
    };
    let (Some(first), Some(last)) = (station(0.0, [x0.x, x1.x])?, station(1.0, [s0.x, s1.x])?)
    else {
        return Err(refused(NO_STATION));
    };
    if first.point.distance(x_pnt) > tol || last.point.distance(s_pnt) > tol {
        return Err(refused(NO_ENDS));
    }

    // how the mitre leaves its two ends, as the edge runs (from S, against t)
    let dv = [s0.y - x0.y, s1.y - x1.y];
    let (Some(at_first), Some(at_last)) = (
        leaving(k, surfaces, &first, dv)?,
        leaving(k, surfaces, &last, dv)?,
    ) else {
        return Err(refused(NO_STATION));
    };
    let ends = |pick: &dyn Fn(&Leaving) -> Vec3| {
        if from_s {
            [pick(&at_last) * -1.0, pick(&at_first) * -1.0]
        } else {
            [pick(&at_first), pick(&at_last)]
        }
    };

    // the stations, doubled until the curves through them are proved on both rounds
    let mut count = 8;
    let (curve, uvs) = loop {
        let mut stations = vec![first];
        for ii in 1..count {
            let t = ii as f64 / count as f64;
            let prev = stations.last().copied().unwrap_or(first);
            let guess = between(t, &prev, &last, (ii - 1) as f64 / count as f64, 1.0);
            let Some(found) = station(t, guess)? else {
                return Err(refused(NO_STATION));
            };
            stations.push(found);
        }
        stations.push(last);
        // along the edge: from its start
        let ordered: Vec<(f64, Station)> = stations
            .iter()
            .enumerate()
            .map(|(ii, st)| (ii as f64 / count as f64, *st))
            .collect();
        let ordered: Vec<(f64, Station)> = if from_s {
            ordered
                .into_iter()
                .rev()
                .map(|(t, st)| (1.0 - t, st))
                .collect()
        } else {
            ordered
        };
        let through = |pick: &dyn Fn(&Station) -> Point3,
                       ends: [Vec3; 2],
                       dim: u64|
         -> Result<BSplineCurve> {
            let (params, points): (Vec<f64>, Vec<Point3>) =
                ordered.iter().map(|(t, st)| (*t, pick(st))).unzip();
            BSplineCurve::create_interpolating_curve_with_params(
                ParamMethod::ChordLength,
                dim,
                3,
                &points,
                &ends,
                None,
                false,
                Some(&params),
            )
        };
        let curve = Curve::from(through(&|st| st.point, ends(&|at| at.point), 3)?);
        let mut trims = Vec::with_capacity(2);
        for (ii, surface) in surfaces.into_iter().enumerate() {
            let mut trim = through(
                &|st| {
                    let uv = st.uv.get(ii).copied().unwrap_or_default();
                    Point3::new(uv.x, uv.y, 0.0)
                },
                ends(&|at| at.uv.get(ii).copied().unwrap_or_default()),
                2,
            )?;
            held_in_domain(&mut trim, &surface.natural_uv_domain_with_nurb(k)?)?;
            let trim = Curve::from(trim);
            let ivl = curve.natural_interval();
            if proved_trim_gap(k, surface, &trim, &curve, ivl, tol)?.is_none() {
                break;
            }
            trims.push(trim);
        }
        if let Ok(both) = <[Curve; 2]>::try_from(trims) {
            break (curve, both);
        }
        if count >= MOST {
            return Err(refused(NOT_PROVED));
        }
        count *= 2;
    };

    // S's place on the side edge, as the exact mitre notes it
    if let Some(EntityRef::Edgeuse(side_eu)) =
        pseudo.fillet_vertex(s)?.point_classification().object()
    {
        if let Some(side_edge) = eu1::edge(target, side_eu)? {
            if let Some(side_curve) = edge::curve(target, side_edge)? {
                let ivl = edge::interval(target, side_edge)?;
                let dropped = side_curve.drop_point(
                    k,
                    &ivl,
                    last.point,
                    None,
                    tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                if dropped.success {
                    pseudo
                        .fillet_vertex_mut(s)?
                        .set_original_t_param(dropped.parameter);
                }
            }
        }
    }
    set_edge_curve(pseudo.brep_mut(), mitre, Some(curve))?;
    pseudo.set_vertex_point(x, first.point)?;
    pseudo.set_vertex_point(s, last.point)?;
    let [uv0, uv1] = uvs;
    for ((eu, g), uv) in eus.into_iter().zip(geoms).zip([uv0, uv1]) {
        pseudo.set_edgeuse_uv_curve(eu, Some(uv), true, true)?;
        pseudo.geom_mut(g)?.add_side_fillet_edgeuse(eu);
    }
    pseudo
        .fillet_edge_mut(mitre)?
        .set_fillet_edge_type(FilletEdgeType::Precomputed);
    Ok(())
}
