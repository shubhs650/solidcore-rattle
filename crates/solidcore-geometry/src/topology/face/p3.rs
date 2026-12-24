// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};
use crate::mass::loop_moments::{
    pieces_length, projected_area_sign, sign_cuts, CoordinatePlane, LoopPiece,
};
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as qf2;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::topology_traverser::face_edges;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId,
};
use std::collections::BTreeMap;

const OP: &str = "topology::face::p3";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- calls into other units (some not ported yet) ---------------------------------------

/// `pEU->NormalizedEvaluate(t, bUV, rPoint, pOptFirstDeriv)` (default
/// `bOkToMakeUVTrimCurve`): the point and, with `want_deriv`, the first derivative.
pub fn normalized_evaluate(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    uv: bool,
    want_deriv: bool,
) -> Result<(Point3, Option<Vec3>)> {
    let r = eu3::normalized_evaluate(k, b, eu, t, uv, want_deriv, true)?;
    Ok((r.point, r.first_deriv))
}

/// `pEU->GetOrCreateUVTrimCurve(rpUVCurve, pdOptDistToSurf)` (default
/// `bOKToMakeUVTrimCurve`, no `pdOptDeviation`; `pdOptDistToSurf` non-null with
/// `want_dist`): the returned status and `*pdOptDistToSurf` (`-1` for an existing curve
/// without a cached gap, and when not asked for). The curve is then
/// [`eu1::uv_trim_curve`].
fn get_or_create_uv_trim_curve(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    want_dist: bool,
) -> Result<(Result<()>, f64)> {
    let r = eu3::get_or_create_uv_trim_curve(k, b, eu, want_dist, false, true)?;
    Ok((r.status, r.dist_to_surf))
}

/// `GetUpwardLoopuses(sLoopuses)` (default arguments).
fn upward_loopuses(b: &Brep, f: FaceId) -> Result<Vec<LoopuseId>> {
    crate::topology::face::p4::upward_loopuses(b, f, false, None)
}

/// `this->GetBrep() ? this->GetBrep()->GetTolerance() : 0.0`.
fn brep_tolerance(b: &Brep, f: FaceId) -> Result<f64> {
    Ok(crate::topology::face::p4::brep(b, f)?.map_or(0.0, Brep::tolerance))
}

pub fn surface_of(b: &Brep, f: FaceId) -> Result<&Surface> {
    face2::surface(b, f)?.ok_or_else(|| null("face without surface"))
}

pub fn edge_curve(b: &Brep, e: EdgeId) -> Result<&Curve> {
    b.edge(e)?
        .curve
        .as_ref()
        .ok_or_else(|| null("edge without curve"))
}

// ---- loop orientation ---------------------------------------------------------------------

/// `sm_lLoopOrientationSampleLimit`: the sample budget of the 3D walk of
/// [`compute_loop_orientation`], shared by all its angular passes.
const LOOP_ORIENTATION_SAMPLE_LIMIT: usize = 65536;

/// `smos_Min(a, b)`: `a < b ? a : b`.
fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SmLoopOrientationSample`: the raw drop stays in the surface domain; the shifted UV
/// follows the loop continuously across periodic boundaries.
#[derive(Debug, Clone, Copy)]
pub struct LoopOrientationSample {
    param: f64,
    raw_uv: Point2,
    uv: Point2,
    shift: Vec2,
}

impl Default for LoopOrientationSample {
    fn default() -> Self {
        // `SmPoint2d` / `SmVector2d` default-construct to `SM_UNDEF_DOUBLE`
        Self {
            param: 0.0,
            raw_uv: Point2::UNDEF,
            uv: Point2::UNDEF,
            shift: Vec2::UNDEF,
        }
    }
}

/// `SmLoopOrientationSampler`: state shared by the sampling and refinement helpers. The
/// sample budget spans all angular passes; area, error and bounds are reset for each pass.
struct LoopOrientationSampler<'a> {
    k: &'a Kernel,
    surface: &'a Surface,
    face_tol: f64,
    face_domain: Extent2d,
    surf_domain: Extent2d,
    width: f64,
    height: f64,
    closed_u: bool,
    closed_v: bool,
    samples: usize,
    angle: f64,
    area: f64,
    error: f64,
    base: Point2,
    bounds: Extent2d,
}

impl LoopOrientationSampler<'_> {
    /// `SignedArea`: the dimensionless signed area of the triangle base-start-end.
    fn signed_area(&self, start: &LoopOrientationSample, end: &LoopOrientationSample) -> f64 {
        ((start.uv.x - self.base.x) / self.width) * ((end.uv.y - self.base.y) / self.height)
            - ((start.uv.y - self.base.y) / self.height) * ((end.uv.x - self.base.x) / self.width)
    }

    /// `Sample`: drops `curve(param)` onto the surface (guessing from `previous`'s raw
    /// UV) and follows `previous`'s period shift. `Ok(None)` when the sample budget is
    /// spent or the drop fails (upstream `FALSE` with a successful status).
    fn sample(
        &mut self,
        curve: &Curve,
        param: f64,
        previous: Option<&LoopOrientationSample>,
    ) -> Result<Option<LoopOrientationSample>> {
        self.samples += 1;
        if self.samples > LOOP_ORIENTATION_SAMPLE_LIMIT {
            return Ok(None);
        }
        let point = curve.evaluate_point(self.k, param)?;
        let drop = self.surface.drop_point::<NoObject>(
            self.k,
            point,
            &self.face_domain,
            &DropPointOptions {
                guess_uv: previous.map(|p| p.raw_uv),
                ..DropPointOptions::default()
            },
        )?;
        if !drop.success {
            return Ok(None);
        }
        let mut sample = LoopOrientationSample {
            param,
            raw_uv: drop.result_uv,
            uv: Point2::UNDEF,
            shift: Vec2::new(0.0, 0.0),
        };
        if let Some(previous) = previous {
            let mut prev_raw = previous.raw_uv;
            sample.shift = previous.shift;
            face2::check_seam_crossing(
                &mut prev_raw,
                sample.raw_uv,
                &self.surf_domain,
                self.closed_u,
                self.closed_v,
                &mut sample.shift,
            );
        }
        sample.uv = sample.raw_uv + sample.shift;
        self.bounds.add_point(sample.uv);
        Ok(Some(sample))
    }

    /// `Refine`: includes quarter points (a midpoint alone can miss an S-shaped
    /// excursion) and subdivides until each piece is flat, then sums the piece's area and
    /// error. `Ok(false)` when a sample fails or past depth 20 (upstream `FALSE` with a
    /// successful status).
    fn refine(
        &mut self,
        curve: &Curve,
        start: &LoopOrientationSample,
        end: &LoopOrientationSample,
        depth: u32,
    ) -> Result<bool> {
        let Some(quarter) = self.sample(
            curve,
            start.param + (end.param - start.param) * 0.25,
            Some(start),
        )?
        else {
            return Ok(false);
        };
        let Some(mid) = self.sample(
            curve,
            start.param + (end.param - start.param) * 0.5,
            Some(&quarter),
        )?
        else {
            return Ok(false);
        };
        let Some(three_quarter) = self.sample(
            curve,
            start.param + (end.param - start.param) * 0.75,
            Some(&mid),
        )?
        else {
            return Ok(false);
        };
        let chord = Vec2::new(
            (end.uv.x - start.uv.x) / self.width,
            (end.uv.y - start.uv.y) / self.height,
        );
        let length_sq = chord.length_squared();
        let mut deviation = 0.0;
        for test in [&quarter, &mid, &three_quarter] {
            let offset = Vec2::new(
                (test.uv.x - start.uv.x) / self.width,
                (test.uv.y - start.uv.y) / self.height,
            );
            let fraction = if length_sq > 0.0 {
                smos_max(
                    0.0,
                    smos_min(1.0, (chord.x * offset.x + chord.y * offset.y) / length_sq),
                )
            } else {
                0.0
            };
            let distance = (offset - chord * fraction).length();
            deviation = smos_max(deviation, distance);
        }
        let uv_tol = map_to_2d(self.k, self.face_tol, start.raw_uv, self.surface)?;
        let flatness = smos_max(
            uv_tol / smos_min(self.width, self.height),
            sm_sqrt(length_sq) * self.angle / 360.0,
        );
        if deviation > flatness {
            if depth >= 20 {
                return Ok(false);
            }
            return Ok(self.refine(curve, start, &quarter, depth + 1)?
                && self.refine(curve, &quarter, &mid, depth + 1)?
                && self.refine(curve, &mid, &three_quarter, depth + 1)?
                && self.refine(curve, &three_quarter, end, depth + 1)?);
        }
        // Sum local magnitudes so opposite bends cannot cancel the estimate.
        self.error += (self.signed_area(start, &quarter) + self.signed_area(&quarter, &mid)
            - self.signed_area(start, &mid))
        .abs()
            + (self.signed_area(start, &mid) + self.signed_area(&mid, end)
                - self.signed_area(start, end))
            .abs()
            + (self.signed_area(&mid, &three_quarter) + self.signed_area(&three_quarter, end)
                - self.signed_area(&mid, end))
            .abs();
        self.area += self.signed_area(start, &quarter)
            + self.signed_area(&quarter, &mid)
            + self.signed_area(&mid, &three_quarter)
            + self.signed_area(&three_quarter, end);
        Ok(true)
    }
}

/// The orientation of the closed UV loop of `uv_curves` (curve `i` taken backwards where
/// `senses[i]` is false) from the sign of its certified signed area
/// ([`loop_area_sign`]; first from the control polygons of the curves' Bézier pieces where
/// they decide it, [`crate::mass::loop_area::bezier_hull_area_sign`], the same sign without
/// a Taylor model per span): `Same` above 0, `Opposite` below, `Unknown` where the enclosure
/// holds 0 or a curve has no NURBS form. With `bounds`, it receives the samples of
/// upstream's `ComputeProjectedLoopOrientation` walk, as before (the box only; its
/// orientation is not used).
pub fn uv_loop_orientation(
    k: &Kernel,
    uv_curves: &[Curve],
    senses: &[bool],
    bounds: Option<&mut Extent2d>,
) -> Result<OrientType> {
    if let Some(b) = bounds {
        let normal = Vec3::new(0.0, 0.0, 1.0);
        match CompositeCurve::compute_projected_loop_orientation(
            k,
            uv_curves,
            senses,
            normal,
            Some(b),
        ) {
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            _ => {}
        }
    }
    let mut nurbs = Vec::new();
    for c in uv_curves {
        let Some(bs) = c.b_spline_base() else {
            return Ok(OrientType::Unknown);
        };
        nurbs.push(NurbsCurve::of(bs)?);
    }
    if senses.len() < nurbs.len() {
        return Err(null("ComputeLoopOrientation: fewer senses than curves"));
    }
    let lp: Vec<(&NurbsCurve, bool)> = nurbs.iter().zip(senses.iter().copied()).collect();
    // the control polygons first: a sign they decide is the area's, so the one certified
    if let Some(positive) = crate::mass::loop_area::bezier_hull_area_sign(&lp) {
        return Ok(if positive {
            OrientType::Same
        } else {
            OrientType::Opposite
        });
    }
    Ok(match loop_area_sign(k, &lp)? {
        LoopAreaSign::Positive(_) => OrientType::Same,
        LoopAreaSign::Negative(_) => OrientType::Opposite,
        LoopAreaSign::Undecided(_) => OrientType::Unknown,
    })
}

/// `ComputeLoopOrientation`: the orientation of loop `l` on the face: `Same` (counter-
/// clockwise in UV), `Opposite` (clockwise) or `Unknown`. A vertex loop is `Opposite`
/// without measuring an area. Without `do_3d_loop_computation`, the edge uses' existing
/// or generated UV trim curves decide when they form a connected loop, by the sign of the
/// loop's certified signed area (not upstream: upstream compares a sampled polygon's area
/// with its box's, which takes a thin loop far from the origin for zero area; #15107);
/// an undecided sign goes on to the 3D walk. Otherwise (or
/// when they do not decide) the defining 3D curves are sampled in passes of decreasing
/// angle tolerance (10, 1, 0.1 degrees), keeping every knot and tessellating each span
/// separately; the samples are dropped onto a copy of the surface and their signed UV
/// area is refined adaptively. Unresolved area, a failed drop, an exhausted sample budget
/// or a walk ending on another periodic copy of its start is `Unknown`. With
/// `uv_bounds`, it is reset and receives the UV bounds of the deciding walk.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology, a face without surface, an edge without curve, an edge loop without edge
/// uses on the UV path (upstream reads an empty array, UB-189); those of the surface
/// copy, knots, tessellations, evaluations and drops; [`SolidError::Unported`] (from
/// `GetOrCreateUVTrimCurve`).
#[allow(clippy::too_many_lines)] // one upstream routine
pub fn compute_loop_orientation(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    l: LoopId,
    mut uv_bounds: Option<&mut Extent2d>,
    do_3d_loop_computation: bool,
) -> Result<OrientType> {
    // init output
    if let Some(bounds) = uv_bounds.as_deref_mut() {
        *bounds = Extent2d::new();
    }

    // get Loopuses
    let (lu1, _lu2) = lu1::loop_loopuses(b, l)?;

    // VertexLoops are InnerLoops
    if lu1::is_vertex_loopuse(b, lu1)? {
        return Ok(OrientType::Opposite);
    }

    // arrive here for EdgeLoop type Loops - Work from the Edgeuses of pLU1.
    let edgeuses = lu1::edgeuses(b, lu1, None, None)?;

    // Integrate UVArea within the loop by walking the UVTrimCurves to determine its
    // orientation. The normal path can use or create derived trims. An explicit 3D
    // request skips this path even when cached trims are present.
    let mut uv_curves: Vec<Curve> = Vec::new();
    let mut senses: Vec<bool> = Vec::new();
    let mut uv_curves_ok = !do_3d_loop_computation;

    // for every Loop->Edgeuse
    for (ii, &eu) in edgeuses.iter().enumerate() {
        if !uv_curves_ok {
            break;
        }
        let ok = get_or_create_uv_trim_curve(k, b, eu, false)?.0.is_ok();
        let uv_curve = eu1::uv_trim_curve(b, eu)?.0.cloned();

        // no work - UVTrimCurve is missing - go try the 3d algorithm
        let Some(uv_curve) = uv_curve.filter(|_| ok) else {
            uv_curves_ok = false; // If a problem with any uv curve, force 3d computation.
            break;
        };

        // build UVTrimCurve data arrays
        uv_curves.push(uv_curve);
        senses.push(eu1::orientation(b, eu)? == OrientType::Same);

        // Check if UVTrimCurves are connected in UV space (not always near
        // singularities). If not, then don't use uv curves - try 2d algorithm
        if ii > 0 {
            let prev = edgeuses
                .get(ii - 1)
                .copied()
                .ok_or_else(|| null("ComputeLoopOrientation: no previous edge use"))?;
            if !face2::are_connected(k, b, prev, eu, true, false)?.connected {
                uv_curves_ok = false;
                break;
            }
        }
    }

    // Check LastEdge-to-FirstEdge UVSpace end-to-end connectedness.
    if uv_curves_ok {
        let (Some(&last), Some(&first)) = (edgeuses.last(), edgeuses.first()) else {
            return Err(null("ComputeLoopOrientation: loop use without edge uses"));
        };
        if !face2::are_connected(k, b, last, first, true, false)?.connected {
            uv_curves_ok = false;
        }
    }

    // when all the UVTrimCurves are available, connected, and form a closed loop
    if uv_curves_ok {
        // Not upstream (#15107): the sign of the loop's certified signed area, not a
        // sampled polygon's area against its box (a thin loop far from the origin has an
        // area far below its box's and came out zero area).
        match uv_loop_orientation(k, &uv_curves, &senses, uv_bounds.as_deref_mut()) {
            Ok(o) if o != OrientType::Unknown => return Ok(o),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            // a failure or an undecided sign falls through to the 3D walk
            _ => {}
        }
    }

    // Work from defining geometry. In particular, TRUE must not trust cached trims.
    loop_orientation_3d(k, b, f, &edgeuses, uv_bounds)
}

/// Not upstream: the orientation of a loop on a planar face from the sign of its certified signed
/// area ([`projected_area_sign`]): its edge uses' 3D curves (each on its edge's range, in the
/// edge use's sense) seen along the axis the plane's natural normal is nearest, so that no
/// coordinate is rotated or rounded. A planar loop seen along an axis has its area times the
/// normal's component along it, so the sign there, times that component's, is the sign about
/// the normal, which the plane's linear UV map keeps. The side is taken only when the area
/// clears `2 tol L` (`tol` the B-rep's tolerance, `L` a bound on the length of the edges on
/// their ranges, [`pieces_length`]): edges within their tolerance of where they are, and out
/// of the plane by as much, can move the area by about that, so a thinner loop (a sliver
/// whose side is not defined at the tolerance) is the walk's to decide, as before. `None`
/// (the walk decides) for that, a face that is not a plane, a loop of lines only (a polygon,
/// which the walk takes at its corners, more cheaply), an edge with no B-spline form, or an
/// enclosure that does not decide within [`sign_cuts`] bisections, so that the sign costs
/// about what the walk does or less. A loop of a skin's section face (a few dozen lines and
/// arcs) took the walk a millisecond and more.
pub fn planar_loop_orientation(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    edgeuses: &[EdgeuseId],
) -> Result<Option<OrientType>> {
    let surface = surface_of(b, f)?;
    if !matches!(
        surface.kind(),
        crate::surface::surface::p2::SurfaceKind::Plane(_)
    ) || edgeuses.is_empty()
    {
        return Ok(None);
    }
    let domain = face2::uv_domain(b, f)?;
    let Ok(normal) = surface.evaluate_normal(k, domain.evaluate(0.5, 0.5), Side::Left, Side::Left)
    else {
        return Ok(None);
    };
    let n = [normal.x, normal.y, normal.z];
    let Some(plane) = CoordinatePlane::facing(n) else {
        return Ok(None);
    };
    let (_, along) = plane.split(n);
    // a polygon: the walk's
    let mut all_lines = true;
    for &eu in edgeuses {
        let Some(edge) = eu1::edge(b, eu)? else {
            return Ok(None);
        };
        if !matches!(edge_curve(b, edge)?.kind(), CurveKind::Line(_)) {
            all_lines = false;
            break;
        }
    }
    if all_lines {
        return Ok(None);
    }
    let mut curves = Vec::new();
    for &eu in edgeuses {
        let Some(edge) = eu1::edge(b, eu)? else {
            return Ok(None);
        };
        let spline = match edge_curve(b, edge)?.bspline_part(k) {
            Ok(Some(spline)) => spline,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => return Ok(None),
        };
        let Ok(curve) = NurbsCurve::of(&spline) else {
            return Ok(None);
        };
        let interval = edge::interval(b, edge)?;
        let forwards = eu1::orientation(b, eu)? == OrientType::Same;
        curves.push((curve, forwards, [interval.min(), interval.max()]));
    }
    let pieces: Vec<LoopPiece<'_>> = curves
        .iter()
        .map(|(curve, forwards, range)| LoopPiece {
            curve,
            forwards: *forwards,
            range: *range,
        })
        .collect();
    let loops = [pieces];
    let Some(length) = pieces_length(&loops)? else {
        return Ok(None);
    };
    let floor = 2.0 * b.tolerance() * length;
    if !floor.is_finite() {
        return Ok(None);
    }
    Ok(
        projected_area_sign(k, &loops, plane, floor, sign_cuts)?.map(|positive| {
            if positive == (along > 0.0) {
                OrientType::Same
            } else {
                OrientType::Opposite
            }
        }),
    )
}

/// Not upstream: the key of the 3D walk of a face loop ([`loop_orientation_walk`]), the digest
/// of all it reads: face `f`'s surface, tolerance and parameter domain
/// ([`check_memo::surface_id`]); for each of `edgeuses` in order its sense and its edge's curve,
/// interval and tolerance ([`check_memo::edge_geometry_id`]); the B-rep's tolerance, which sets
/// the floor of the planar shortcut ([`planar_loop_orientation`]); all under the kernel's inputs
/// ([`check_memo::salt`]). The walk reads no vertex position and not the face's sense on its
/// surface. Its answer is a function of these alone (its sample budget and passes are
/// constants), so a loop met again with the same content walks to the same answer: a blend's
/// candidate results, refused and built again with other edges, carry the same corner patch,
/// each walked again at seconds a time. `None` when the memo is off, or a part has no digest (a
/// blend's own definition).
pub fn loop_walk_key(k: &Kernel, b: &Brep, f: FaceId, edgeuses: &[EdgeuseId]) -> Option<ContentId> {
    let mut d = Digest::new();
    d.tag(0x100F);
    d.hashed(&check_memo::salt(k, false)?);
    d.hashed(&check_memo::surface_id(b, f)?);
    d.f64(b.tolerance());
    d.usize(edgeuses.len());
    for &eu in edgeuses {
        d.hashed(&eu1::orientation(b, eu).ok()?);
        d.hashed(&check_memo::edge_geometry_id(b, eu1::edge(b, eu).ok()??)?);
    }
    Some(d.finish())
}

/// Upstream's `SmOrientType` code of `o`, as the check memo keeps it.
const fn orient_code(o: OrientType) -> u8 {
    match o {
        OrientType::Unknown => 0,
        OrientType::Same => 1,
        OrientType::Opposite => 2,
    }
}

/// The orientation of upstream's `SmOrientType` code `code` ([`orient_code`]).
const fn orient_of_code(code: u8) -> OrientType {
    match code {
        1 => OrientType::Same,
        2 => OrientType::Opposite,
        _ => OrientType::Unknown,
    }
}

/// The defining-geometry walk of [`compute_loop_orientation`] over the loop's edge uses
/// ([`loop_orientation_walk`]). Not upstream: without `uv_bounds` asked for, an answer the walk
/// gave before for the same content is taken ([`loop_walk_key`]); the walk reads nothing else
/// and changes nothing, so its answer is the same.
pub fn loop_orientation_3d(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    edgeuses: &[EdgeuseId],
    uv_bounds: Option<&mut Extent2d>,
) -> Result<OrientType> {
    let key = if uv_bounds.is_none() {
        loop_walk_key(k, b, f, edgeuses)
    } else {
        None
    };
    if let Some(found) = key.and_then(|key| check_memo::loop_walk(k, key)) {
        return Ok(orient_of_code(found));
    }
    #[cfg(feature = "test-support")]
    tests::LOOP_WALKS.with(|n| n.set(n.get() + 1));
    let found = loop_orientation_walk(k, b, f, edgeuses, uv_bounds)?;
    if let Some(key) = key {
        check_memo::keep_loop_walk(k, key, orient_code(found));
    }
    Ok(found)
}

/// The defining-geometry walk itself (upstream's).
#[allow(clippy::too_many_lines)] // one upstream routine
fn loop_orientation_walk(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    edgeuses: &[EdgeuseId],
    mut uv_bounds: Option<&mut Extent2d>,
) -> Result<OrientType> {
    // (not upstream) a loop on a plane, its UV bounds not asked for: its signed area, when
    // that settles the side, without sampling and projecting it into UV
    if uv_bounds.is_none() {
        if let Some(orientation) = planar_loop_orientation(k, b, f, edgeuses)? {
            return Ok(orientation);
        }
    }
    let surf_copy = surface_of(b, f)?.copy(k)?;
    let face_domain = face2::uv_domain(b, f)?;
    let width = face_domain.x_length();
    let height = face_domain.y_length();
    if width <= 0.0 || height <= 0.0 || edgeuses.is_empty() {
        return Ok(OrientType::Unknown);
    }
    let surf_domain = surf_copy.natural_uv_domain_with_nurb(k)?;
    let closed_u = surf_copy
        .is_closed(k, &surf_domain, SurfParamType::U, None, false)?
        .0;
    let closed_v = surf_copy
        .is_closed(k, &surf_domain, SurfParamType::V, None, false)?
        .0;
    let mut sampler = LoopOrientationSampler {
        k,
        surface: &surf_copy,
        face_tol: face2::tolerance(b, f)?,
        face_domain,
        surf_domain,
        width,
        height,
        closed_u,
        closed_v,
        samples: 0,
        angle: 0.0,
        area: 0.0,
        error: 0.0,
        base: Point2::UNDEF,
        bounds: Extent2d::new(),
    };

    // Use dimensionless UV area, translated near the loop to avoid cancellation.
    // Error estimates below are refinement differences, not certified bounds.
    let area_floor = 1e-8;
    let mut angle = 10.0;
    while angle >= 0.1 {
        sampler.angle = angle;
        sampler.area = 0.0;
        sampler.error = 0.0;
        let mut first = LoopOrientationSample::default();
        let mut previous = LoopOrientationSample::default();
        let mut have_point = false;
        sampler.bounds.init();
        for &eu in edgeuses {
            let edge = eu1::edge(b, eu)?.ok_or_else(|| null("edge use without edge"))?;
            let curve = edge_curve(b, edge)?;
            let interval = edge::interval(b, edge)?;
            if interval.length() <= 0.0 {
                return Ok(OrientType::Unknown);
            }

            // Never step over an entire knot span, even when its parameter width is tiny.
            // Tessellate independently within each span and retain knots.
            let (knots, _) = curve.knots_with_status(k, Some(&interval))?.into_result()?;
            let mut breaks = vec![interval.min()];
            for &knot in &knots {
                if breaks.last().is_some_and(|&last| knot > last) && knot < interval.max() {
                    breaks.push(knot);
                }
            }
            breaks.push(interval.max());
            let mut params = vec![interval.min()];
            for span_ends in breaks.windows(2) {
                let &[span_min, span_max] = span_ends else {
                    continue;
                };
                let span = Extent1d::from_min_max(span_min, span_max);
                // no chord-height tolerance, the pass's angle tolerance, at least 3 segments
                let span_params = curve.tessellate(k, &span, 0.0, angle, 3)?.parameters;
                for &param in &span_params {
                    if params.last().is_some_and(|&last| param > last) && param < span.max() {
                        params.push(param);
                    }
                }
                params.push(span.max());
                if params.len() > LOOP_ORIENTATION_SAMPLE_LIMIT {
                    return Ok(OrientType::Unknown);
                }
            }

            let same = eu1::orientation(b, eu)? == OrientType::Same;
            let n = params.len();
            let param_at = |i: usize| -> Result<f64> {
                params
                    .get(if same { i } else { n - 1 - i })
                    .copied()
                    .ok_or_else(|| null("ComputeLoopOrientation: sample out of range"))
            };
            let Some(mut start) =
                sampler.sample(curve, param_at(0)?, have_point.then_some(&previous))?
            else {
                return Ok(OrientType::Unknown);
            };
            if have_point {
                sampler.area += sampler.signed_area(&previous, &start);
            } else {
                first = start;
                sampler.base = start.uv;
                have_point = true;
            }
            for i in 1..n {
                let Some(end) = sampler.sample(curve, param_at(i)?, Some(&start))? else {
                    return Ok(OrientType::Unknown);
                };
                if !sampler.refine(curve, &start, &end, 0)? {
                    return Ok(OrientType::Unknown);
                }
                start = end;
            }
            previous = start;
        }
        if let Some(bounds) = uv_bounds.as_deref_mut() {
            *bounds = sampler.bounds;
        }
        // A closed 3D loop can wind around a periodic direction without closing in
        // continuous UV. Do not assign an orientation from that open path. Compare
        // endpoints, not just the shift: a walk from the low boundary to the high
        // boundary can span a period without any raw seam jump.
        if (sampler.closed_u
            && (previous.uv.x - first.uv.x).abs() > 0.5 * sampler.surf_domain.x_length())
            || (sampler.closed_v
                && (previous.uv.y - first.uv.y).abs() > 0.5 * sampler.surf_domain.y_length())
        {
            return Ok(OrientType::Unknown);
        }
        sampler.area += sampler.signed_area(&previous, &first);
        // Not upstream (fork tangency-labs/smlib 54ca3e0, WR-561): the floor is relative to
        // the loop's own bounding box (dimensionless too), so a small hole in a large face
        // is oriented as a large one is; a box with no width or no height bounds no area.
        let box_u = sampler.bounds.x_length() / sampler.width;
        let box_v = sampler.bounds.y_length() / sampler.height;
        if !(box_u > EFF_ZERO && box_v > EFF_ZERO) {
            angle /= 10.0;
            continue;
        }
        let floor = area_floor * box_u * box_v;
        if sampler.area.abs() > 8.0 * sampler.error + floor {
            return Ok(if sampler.area > 0.0 {
                OrientType::Same
            } else {
                OrientType::Opposite
            });
        }
        angle /= 10.0;
    }
    // Unresolved area, failed projection, or exhausted refinement stays UNKNOWN.
    Ok(OrientType::Unknown)
}

// ---- UV trim curves -----------------------------------------------------------------------

/// The gap statistics of [`create_uv_trim_curves`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct UvTrimCurveGaps {
    /// `rdMeanCurveSurfaceGap`: average new UV trim curve/surface distance.
    pub mean_curve_surface_gap: f64,
    /// `rdMaxCurveSurfaceGap`: largest UV trim curve/surface distance.
    pub max_curve_surface_gap: f64,
    /// `rdMean3DVertexGap`: average vertex/edge use start distance.
    pub mean_3d_vertex_gap: f64,
    /// `rdMax3DVertexGap`: largest vertex/edge use start distance.
    pub max_3d_vertex_gap: f64,
    /// `rdMeanPSCurveCurveGap`: average UV gap between an edge use and its clockwise
    /// neighbour.
    pub mean_ps_curve_curve_gap: f64,
    /// `rdMaxPSCurveCurveGap`: largest such UV gap.
    pub max_ps_curve_curve_gap: f64,
}

/// `CreateUVTrimCurves`: gives every edge use of the face a UV trim curve (the best of
/// `opt_uv_curves` with their orientations when given, else a new drop), closes small
/// UV gaps between consecutive edge uses away from poles, and with
/// `adjust_tolerances` raises vertex tolerances to twice their 3D gap, padded by
/// [`crate::geom::tol::GAP_REMEASURE_ULPS`] (not upstream: exactly twice). Returns the gap
/// statistics.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology or surface; those of the curve searches, edits and evaluations;
/// [`SolidError::Unported`] (`GetUpwardLoopuses`, `GetBrep`; from `NormalizedEvaluate`
/// and `GetOrCreateUVTrimCurve`).
pub fn create_uv_trim_curves(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    adjust_tolerances: bool,
    opt_uv_curves: Option<(&mut [Option<Curve>], &[OrientType])>,
) -> Result<UvTrimCurveGaps> {
    create_uv_trim_curves_notified(k, b, f, adjust_tolerances, opt_uv_curves, None)
}

/// [`create_uv_trim_curves`] whose UV trim curve edits notify through `env`: the end
/// point moves of `sm_FixUVTrimCurves` ([`face2::fix_uv_trim_curves_notified`]). The
/// other geometry edits on the way (`EditParameterization` of the curves
/// `DropIsoCurve` builds, before any edge use owns them) still notify nobody.
///
/// # Errors
///
/// Those of [`create_uv_trim_curves`]; those of the notifications.
pub fn create_uv_trim_curves_notified(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    adjust_tolerances: bool,
    opt_uv_curves: Option<(&mut [Option<Curve>], &[OrientType])>,
    env: Option<&mut NotifyEnv<'_>>,
) -> Result<UvTrimCurveGaps> {
    // queried before the surface owner is cleared, as upstream: the surface is still
    // face-owned, so `GetSingularities`' approximation tolerance
    // (`SmTol::GetApproxTol3d(this)`) is the face's
    let pre = PreRescue {
        uv_domain: face2::uv_domain(b, f)?,
        srf_poles: surface_of(b, f)?
            .get_singularities_of_face(k, face2::tolerance(b, f)?, false, false)?
            .singular,
        srf_uv_domain: surface_of(b, f)?.natural_uv_domain_with_nurb(k)?,
    };
    let surface = surface_of(b, f)?;
    let rescue = face2::RescueSurfaceOwner::new(surface);
    if let Some(s) = b.face_mut(f)?.surface.as_mut() {
        s.set_owner(None);
    }
    // (recorded on the B-rep: a nested `smsurf_GetSurfaceCache` of the face's surface
    // then finds no face, so it does not build the face's UV trim curves itself)
    b.begin_surface_owner_cleared(f);
    let result = create_uv_trim_curves_body(k, b, f, adjust_tolerances, opt_uv_curves, &pre, env);
    // SmRescueSurfaceOwner's destructor restores the owner on every return
    b.end_surface_owner_cleared(f);
    if let Some(s) = b.face_mut(f)?.surface.as_mut() {
        rescue.restore(s);
    }
    // the face's tolerance may have changed while the surface had no owner
    b.sync_face_surface_tolerance(f)?;
    result
}

/// The face and surface values `CreateUVTrimCurves` reads before it clears the surface
/// owner.
pub struct PreRescue {
    uv_domain: Extent2d,
    srf_poles: u32,
    srf_uv_domain: Extent2d,
}

#[allow(clippy::too_many_lines)] // one upstream routine
fn create_uv_trim_curves_body(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    adjust_tolerances: bool,
    mut opt_uv_curves: Option<(&mut [Option<Curve>], &[OrientType])>,
    pre: &PreRescue,
    mut env: Option<&mut NotifyEnv<'_>>,
) -> Result<UvTrimCurveGaps> {
    let mut mean_cs_gap = 0.0;
    let mut max_cs_gap = 0.0_f64;
    let mut mean_cc_gap = 0.0;
    let mut max_cc_gap = 0.0_f64;
    let mut mean_3d_gap = 0.0;
    let mut max_3d_gap = 0.0_f64;
    let mut count_3d: u64 = 0;
    let mut total_dropped: u64 = 0;

    let PreRescue {
        uv_domain,
        srf_poles,
        srf_uv_domain,
    } = *pre;

    let loopuses = upward_loopuses(b, f)?;
    for lu in loopuses {
        let edgeuses = lu1::edgeuses(b, lu, None, None)?;
        for &eu in &edgeuses {
            total_dropped += 1;

            let Some(e) = eu1::edge(b, eu)? else {
                continue;
            };
            if eu1::uv_trim_curve(b, eu)?.0.is_some() {
                continue;
            }

            let mut found: Option<Curve> = None;
            if let Some((cands, orients)) = opt_uv_curves.as_mut() {
                let bb: &Brep = b;
                found = face2::find_best_uv_curve(k, bb, surface_of(bb, f)?, eu, cands, orients)?;

                if let Some(uv_curve) = found.take() {
                    if !adjust_tolerances || edge_curve(b, e)?.is_kind_of(CRV_ON_SURF_TYPE) {
                        // TRUE = delete existing UVTrimCurve (status ignored upstream)
                        ignore_status(eu1::set_uv_trim_curve(
                            b,
                            eu,
                            eu1::UvTrimCurveArg::New(Box::new(uv_curve)),
                            0.0,
                            true,
                            None,
                        ))?;
                        continue;
                    }

                    let r = eu2::check_and_set_uv_trim_curve(
                        k,
                        b,
                        eu,
                        uv_curve.clone(),
                        adjust_tolerances,
                        None,
                    )?;
                    if r.trim_replaced {
                        let d = r
                            .max_dist_to_surf
                            .ok_or_else(|| null("CreateUVTrimCurves: distance not set"))?;
                        mean_cs_gap += d;
                        max_cs_gap = smos_max(max_cs_gap, d);
                        continue;
                    }
                    found = Some(uv_curve);
                }
            }

            if found.is_some() {
                // TRUE = delete existing UVTrimCurve (status ignored upstream)
                ignore_status(eu1::set_uv_trim_curve(
                    b,
                    eu,
                    eu1::UvTrimCurveArg::Null,
                    0.0,
                    true,
                    None,
                ))?;
            }

            let (status, max_dist_to_surf) = get_or_create_uv_trim_curve(k, b, eu, true)?;
            status?;

            mean_cs_gap += smos_max(0.0, max_dist_to_surf); // This can come back -1.0.
            max_cs_gap = smos_max(max_cs_gap, max_dist_to_surf);
        }

        for &eu in &edgeuses {
            let cw = eu1::cw_edgeuse(b, eu)?
                .ok_or_else(|| null("CreateUVTrimCurves: edge use without CW edge use"))?;
            let vu = eu1::vertexuse(b, eu)?
                .ok_or_else(|| null("CreateUVTrimCurves: edge use without vertex use"))?;
            let v = vu1::vertex(b, vu)?
                .ok_or_else(|| null("CreateUVTrimCurves: vertex use without vertex"))?;

            let mut uv_pnt0 = normalized_evaluate(k, b, eu, 0.0, true, false)?.0;
            let mut uv_pnt1 = normalized_evaluate(k, b, cw, 1.0, true, false)?.0;

            let mut uv_gap_size = uv_pnt0.distance(uv_pnt1);

            let uv_scaled_zero = EFF_ZERO * (1.0 + uv_pnt0.max_dimension());
            let u_scaled_zero = EFF_ZERO * (1.0 + uv_pnt0.x.abs());
            let v_scaled_zero = EFF_ZERO * (1.0 + uv_pnt0.y.abs());
            let mut gap_at_pole = false;

            if uv_gap_size > uv_scaled_zero {
                let uv0 = Point2::new(uv_pnt0.x, uv_pnt0.y);
                let uv1 = Point2::new(uv_pnt1.x, uv_pnt1.y);

                let (u0, v0) =
                    srf_uv_domain.classify_point(uv0, u_scaled_zero, Some(v_scaled_zero));
                let (u1, v1) =
                    srf_uv_domain.classify_point(uv1, u_scaled_zero, Some(v_scaled_zero));
                let start = |t: ExtentPointType| {
                    matches!(t, ExtentPointType::Start | ExtentPointType::Both)
                };
                let end =
                    |t: ExtentPointType| matches!(t, ExtentPointType::End | ExtentPointType::Both);
                gap_at_pole = (srf_poles & SS_UMIN != 0 && start(u0) && start(u1))
                    || (srf_poles & SS_UMAX != 0 && end(u0) && end(u1))
                    || (srf_poles & SS_VMIN != 0 && start(v0) && start(v1))
                    || (srf_poles & SS_VMAX != 0 && end(v0) && end(v1));

                if !gap_at_pole {
                    let eu_edge = eu1::edge(b, eu)?
                        .ok_or_else(|| null("CreateUVTrimCurves: edge use without edge"))?;
                    let cw_edge = eu1::edge(b, cw)?
                        .ok_or_else(|| null("CreateUVTrimCurves: edge use without edge"))?;
                    // smos_4Max(a, b, c, d) = smos_Max(smos_Max(a, b), smos_Max(c, d))
                    let tol_3d = smos_max(
                        smos_max(brep_tolerance(b, f)?, b.vertex(v)?.tolerance),
                        smos_max(b.edge(eu_edge)?.tolerance, b.edge(cw_edge)?.tolerance),
                    );

                    // status ignored upstream, passed on by the fork
                    let fixed = face2::fix_uv_trim_curves_notified(
                        k,
                        b,
                        eu,
                        cw,
                        v,
                        tol_3d,
                        uv_gap_size,
                        &uv_domain,
                        env.as_deref_mut(),
                    )?;

                    if fixed {
                        uv_pnt0 = normalized_evaluate(k, b, eu, 0.0, true, false)?.0;
                        uv_pnt1 = normalized_evaluate(k, b, cw, 1.0, true, false)?.0;
                        uv_gap_size = uv_pnt0.distance(uv_pnt1);
                    }
                }
            }

            mean_cc_gap += if gap_at_pole { 0.0 } else { uv_gap_size };
            max_cc_gap = smos_max(max_cc_gap, uv_gap_size);

            // A tangent field has no positional endpoint to compare with a vertex.
            let e = eu1::edge(b, eu)?
                .ok_or_else(|| null("CreateUVTrimCurves: edge use without edge"))?;
            if !matches!(edge_curve(b, e)?.kind(), CurveKind::TangentField(_)) {
                let pnt_3d0 = normalized_evaluate(k, b, eu, 0.0, false, false)?.0;
                let gap_3d = pnt_3d0.distance(b.vertex(v)?.point);
                mean_3d_gap += gap_3d;
                count_3d += 1;
                max_3d_gap = smos_max(max_3d_gap, gap_3d);

                // Below twice the gap the check refuses the vertex: it is raised to twice the
                // gap padded so that the body check's own measure of the gap (on the read-back
                // body) passes too, `GAP_REMEASURE_ULPS`.
                if adjust_tolerances && b.vertex(v)?.tolerance < 2.0 * gap_3d {
                    let cover =
                        crate::geom::tol::vertex_tol_covering_gap(gap_3d, b.vertex(v)?.point);
                    vertex::set_tolerance(b, v, cover, true, true)?;
                }
            }
        }
    }

    let n = total_dropped as f64;
    Ok(UvTrimCurveGaps {
        mean_curve_surface_gap: mean_cs_gap / n,
        max_curve_surface_gap: max_cs_gap,
        mean_3d_vertex_gap: if count_3d == 0 {
            0.0
        } else {
            mean_3d_gap / count_3d as f64
        },
        max_3d_vertex_gap: max_3d_gap,
        mean_ps_curve_curve_gap: mean_cc_gap / n,
        max_ps_curve_curve_gap: max_cc_gap,
    })
}

#[cfg(feature = "test-support")]
#[allow(clippy::unwrap_used)]
pub mod tests {

    use crate::curve::curve::Curve;
    use crate::error::EntityRef;
    use crate::geom::attribute::AttributeStore;
    use crate::geom::context::{Context, NotifyCallback};
    use crate::geom::object::{NotifyOperation, ObjectRef};
    use crate::kernel::Kernel;
    use crate::math::det;
    use crate::primitive::api_curves::{create_arc, create_line_segment};
    use crate::topology::edge::NotifyEnv;
    use crate::topology::loopuse::notify_ref;
    use crate::topology::topology::NotifyRecords;
    use std::cell::Cell;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::Arc;

    thread_local! {
        /// Walks over a face's edge uses for its notifications ([`super::notify`]).
        pub static EDGE_USE_WALKS: Cell<u64> = const { Cell::new(0) };
        /// Vertex uses a face's notifications pass the notice to ([`super::notify_loops`]).
        pub static VERTEX_USE_NOTICES: Cell<u64> = const { Cell::new(0) };
        /// 3D walks of a face loop run ([`super::loop_orientation_3d`]).
        pub static LOOP_WALKS: Cell<u64> = const { Cell::new(0) };
    }
}
