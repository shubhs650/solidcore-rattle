// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
pub(crate) use ::solidcore_brep1::topology::face::p4::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{self, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, HealerOpType, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CrvDirOnFaceType, CurveClassification, CurveInterval};
use crate::intersect::curve_class::p5::MergedTopology;
use crate::intersect::curve_class::p5::PartialMergeError;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::profile::profile_scope;
use crate::query::face::p2::face_cache_tree;
use crate::query::face::p2::face_surface_cache;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::CurveOnClassifyCache;
use crate::query::face::p2::FaceSurfaceCache;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::p5::{within_a_pole, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::surface::surface::p8::{FaceSolveCache, HeldSolveCache};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1::SeamProblem;
use crate::topology::face::p2::review_start_and_stop_on_seam_crv_classifies;
use crate::topology::face::p2::UvLineHandle;
use crate::topology::loopuse::{self, AttributeFilter};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId};

/// Whether an error is one upstream's ignored status cannot hide: an unported callee, or
/// the port's report of a null dereference or dangling id.
pub const fn must_propagate(e: &SolidError) -> bool {
    matches!(
        e,
        SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }
            | SolidError::NotFound { .. }
    )
}

// ---- line intersection -----------------------------------------------------------------

/// The intervals of [`face_classify_uv_line`] (over `topology::face::p2`'s UV line
/// handles).
pub type UvLineIntervals = Vec<CurveInterval<UvLineHandle>>;

/// The position, oriented unit normal and area scale of a face at one parameter.
pub struct FaceSurfaceSample {
    /// Position on the surface definition.
    pub point: Point3,
    /// Unit normal in the chosen face use's sense.
    pub normal: Vec3,
    /// Length of the cross product of the surface derivatives.
    pub jacobian: f64,
}

/// The class of the UV point `uv` of face `f` (`SmFace::PointClassify(uv, tol, true,
/// true, pc)` into a classification of tolerance `tol`, status ignored).
pub fn classify_uv_point(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    uv: Point2,
    tol: f64,
    trim_cache: Option<&mut TrimSrfCache<EntityRef>>,
) -> Result<PointClassType> {
    let mut pc = PointClassification::new(tol);
    let opts = PointClassifyOptions {
        src_zone_tol_3d: tol,
        do_boundary_intersections: true,
        use_uv_classification: true,
        trim_cache,
        ..PointClassifyOptions::default()
    };
    match point_classify(k, b, f, uv, &mut pc, opts) {
        Err(e) if must_propagate(&e) => Err(e),
        _ => Ok(pc.point_class()),
    }
}

/// The face's trimmed surface cache as its surface's line solve fetches it
/// (`smsurf_GetSurfaceCache(pSurface)`), named by `surface` in the solve.
pub struct FaceLineCache<'b, O> {
    pub b: &'b mut Brep,
    pub f: FaceId,
    pub surface: O,
    /// The face surface's cache, once fetched; given back to the surface after the
    /// solve.
    pub trim: Option<FaceSurfaceCache>,
    /// Whether the fast drop's trim test runs, once decided
    /// ([`crate::intersect::point_class::live_face_fast_drop_test`]).
    pub fast_drop_on: Option<bool>,
}

impl<O: SolutionObject> FaceSolveCache<O> for FaceLineCache<'_, O> {
    fn build(&mut self, k: &Kernel) -> Result<SurfaceCache<O>> {
        // the face's trimmed cache (kept on the surface), its tree built (GetTree); the
        // surface needs a name in the cache's object space: after the build every
        // node's `mBA_pSurface` is the cache surface (the polar boxes of the leaf solves
        // are computed on it)
        let mut lease = face_surface_cache(k, self.b, self.f)?;
        let built = face_cache_tree(k, self.b, self.f, &mut lease.cache);
        let surface = self.surface;
        let solve_cache = built.and_then(|()| {
            let mut c = lease.cache.base().map_handles(|_| Ok(surface))?;
            c.set_surface_handle(Some(surface));
            Ok(c)
        });
        self.trim = Some(lease);
        solve_cache
    }

    fn point_test(&mut self, k: &Kernel, uv: Point2) -> Result<bool> {
        let trim = &self
            .trim
            .as_ref()
            .ok_or_else(|| null("GlobalLineIntersect: point test without cache"))?
            .cache;
        // PointTest(uv, ok, NULL, NULL): the face's zone tolerance
        let (ok, _) = trim.point_test_in(
            k,
            &mut BrepCacheFace {
                b: &mut *self.b,
                f: self.f,
            },
            uv,
            None,
        )?;
        Ok(ok)
    }

    fn fast_drop_test(&mut self, k: &Kernel, uv: Point2, src_tol: f64) -> Result<bool> {
        // the test runs as the cache the solve holds says (the face's surface has no cache
        // to look at while the solve holds it)
        if self.fast_drop_on.is_none() {
            if let Some(lease) = &self.trim {
                let base = lease.cache.base();
                self.fast_drop_on = Some(
                    !self.b.is_surface_owner_cleared(self.f)
                        && lease.trimmed
                        && base.point_test_enabled
                        && !base.face_was_modified,
                );
            }
        }
        crate::intersect::point_class::live_face_fast_drop_test(
            k,
            self.b,
            self.f,
            &mut self.fast_drop_on,
            uv,
            src_tol,
        )
    }
}

// ---- vertex sector ---------------------------------------------------------------------

/// `SmClassifyProblem` (`SmCurveClass.h`), co-ported by `query.face_p1`.
pub(crate) use crate::query::face::p1::ClassifyProblem;

/// The inputs of [`find_vertex_sector`] (`FindVertexSector`'s arguments).
#[derive(Debug, Clone, Copy)]
pub struct FindVertexSectorArgs<'a> {
    /// `cpVertex`: the face vertex the curve crosses.
    pub vertex: VertexId,
    /// `cr3DCurve`: the curve being classified (a 2D curve is lifted onto the face's
    /// surface).
    pub curve: &'a Curve,
    /// `cpUVCurve`: the optional associated UV curve.
    pub uv_curve: Option<&'a Curve>,
    /// `dCurveParameterAtVertex`: the curve parameter at the vertex crossing.
    pub param_at_vertex: f64,
    /// `dCurveParameterIvlEnd`: the limit of the curve parameter examined.
    pub param_ivl_end: f64,
    /// `eCurveOrientation`: [`OrientType::Same`] classifies the curve forwards from the
    /// vertex, [`OrientType::Opposite`] backwards.
    pub orientation: OrientType,
    /// `sZoneTol3d`: the zone tolerance of the curve's source object.
    pub zone_tol_3d: f64,
    /// `bValidateSector`: test every sector (`false`: take a single sector as is).
    pub validate_sector: bool,
    /// `bUVSpaceOkay` (upstream default `TRUE`): UV space classification may be tried.
    pub uv_space_okay: bool,
}

/// What [`find_vertex_sector`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct VertexSector {
    /// `rpVUOfSector`: the vertex use (on the upward face use) whose sector holds the
    /// curve, `None` when the curve is not inside the face.
    pub vertexuse: Option<VertexuseId>,
    /// `rbPossibleProblem`: the answer cannot be trusted for important decisions.
    pub possible_problem: bool,
    /// `reClassifyProblem`: why, when [`VertexSector::possible_problem`].
    pub problem: ClassifyProblem,
}

/// `SmFace::SectorClassifyCurveOn(eu1, p1, tol1, SAME, eu2, p2, tol2, OPPOSITE, curve,
/// ivl, orient, tol, singular, uv, ...)`: `(inside, problem, cause)`.
#[allow(clippy::too_many_arguments)]
fn sector_classify_curve_on(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    eu1: EdgeuseId,
    eu1_param: f64,
    eu1_tol: f64,
    eu2: EdgeuseId,
    eu2_param: f64,
    eu2_tol: f64,
    curve: &Curve,
    interval: &Extent1d,
    orientation: OrientType,
    zone_tol_3d: f64,
    on_singularity: bool,
    singular_uv: Point2,
    uv_space_okay: bool,
) -> Result<(bool, bool, ClassifyProblem)> {
    use crate::query::face::p3::{self as qf3, SectorClassifyInput, SectorEdgeuse};
    let r = qf3::sector_classify_curve_on(
        k,
        b,
        f,
        &SectorClassifyInput {
            eu1: SectorEdgeuse {
                edgeuse: eu1,
                param: eu1_param,
                zone_tol_3d: eu1_tol,
                orientation: OrientType::Same,
            },
            eu2: SectorEdgeuse {
                edgeuse: eu2,
                param: eu2_param,
                zone_tol_3d: eu2_tol,
                orientation: OrientType::Opposite,
            },
            curve,
            curve_interval: *interval,
            curve_orientation: orientation,
            curve_zone_tol_3d: zone_tol_3d,
            on_singularity,
            singularity_uv: singular_uv,
            uv_space_okay,
        },
    )?;
    Ok((r.inside, r.possible_problem, r.problem))
}

/// `smos_Min(a, b)`: `a < b ? a : b`.
fn min_of(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max(a, b)`: `a > b ? a : b`.
fn max_of(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `SmTol::GetZoneTol3d(GetSurface())`: the face's tolerance when the surface has a
/// face (a face's surface is owned by that face), else the system zone tolerance.
pub fn surface_zone_tol_3d(k: &Kernel, b: &Brep, f: FaceId, surface: &Surface) -> Result<f64> {
    if surface.face()?.is_some() {
        super::p2::tolerance(b, f)
    } else {
        Ok(tol::zone_tol_3d(k, SmallTopoType::NormalSize))
    }
}

/// `GetSingularities(&poles)` of the face's surface (status ignored, keeping
/// [`SolidError::Unported`]): the singular sides and the four pole points (undefined
/// where not singular). A face-owned surface takes its tolerance from the face.
fn surface_singularities(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    surface: &Surface,
) -> Result<(u64, [Point3; 4])> {
    let r = if surface.face()?.is_some() {
        surface.get_singularities_of_face(k, super::p2::tolerance(b, f)?, true, false)
    } else {
        surface.get_singularities(k, true, false)
    };
    match r {
        Ok(s) => Ok((
            u64::from(s.singular),
            s.pole_points.unwrap_or([Vec3::UNDEF; 4]),
        )),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        // a failing evaluation inside it leaves its initial outputs (SM_SS_NONE)
        Err(_) => Ok((SS_NONE, [Vec3::UNDEF; 4])),
    }
}

/// `GetSurface()->IsSingularity(uv, rDir)` (defaults `SM_EFF_ZERO`, `FALSE`), with the
/// singular sides of a face-owned surface computed from the face's tolerance.
fn surface_is_singularity(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    surface: &Surface,
    uv: Point2,
) -> Result<(bool, SurfParamType)> {
    let s = if surface.face()?.is_some() {
        let (sides, poles) = surface_singularities(k, b, f, surface)?;
        surface.is_singularity_with_poles(k, uv, sides, Some(&poles), EFF_ZERO, false)?
    } else {
        surface.is_singularity(k, uv, EFF_ZERO, false)?
    };
    Ok((s.singular, s.direction))
}

/// `NormalizedEvaluate(t, TRUE, rPnt, NULL, bUVSpaceOkay)`'s UV point.
fn eu_uv_at(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    uv_space_okay: bool,
) -> Result<Point2> {
    let p = eu3::normalized_evaluate(k, b, eu, t, true, false, uv_space_okay)?.point;
    Ok(Point2::new(p.x, p.y))
}

/// The closure state `FindVertexSector` computes once: `IsClosed` of the face's UV
/// domain in each direction and the seam curves `CreateSeamCurve` builds.
pub struct Closure {
    closed_u: bool,
    closed_v: bool,
    seam_u: Option<Curve>,
    seam_v: Option<Curve>,
}

fn closure_of(k: &Kernel, surface: &Surface, uv_domain: &Extent2d) -> Result<Closure> {
    let closed_u = surface
        .is_closed(k, uv_domain, SurfParamType::U, None, false)?
        .0;
    let closed_v = surface
        .is_closed(k, uv_domain, SurfParamType::V, None, false)?
        .0;
    let seam_u = surface
        .create_seam_curve(k, SurfParamType::U, closed_u)?
        .map(Curve::from);
    let seam_v = surface
        .create_seam_curve(k, SurfParamType::V, closed_v)?
        .map(Curve::from);
    Ok(Closure {
        closed_u,
        closed_v,
        seam_u,
        seam_v,
    })
}

/// `pSeam->DropPoint(natural interval, point, NULL, tol, NULL, bSuccess, t, rdDist,
/// SM_SO_MINIMIZE)`'s distance (status ignored: `dist` stays as it was), upstream
/// dereferencing a null seam curve.
fn seam_distance(
    k: &Kernel,
    seam: Option<&Curve>,
    point: Point3,
    tol: f64,
    dist: f64,
) -> Result<f64> {
    let seam = seam.ok_or_else(|| null("FindVertexSector: closed surface without seam curve"))?;
    match seam.drop_point(
        k,
        &seam.natural_interval(),
        point,
        None,
        tol,
        None,
        SolverOperation::Minimize,
    ) {
        Ok(d) => Ok(d.distance),
        Err(e) if must_propagate(&e) => Err(e),
        Err(_) => Ok(dist),
    }
}

/// The face's surface, which upstream dereferences.
fn face_surface(b: &Brep, f: FaceId) -> Result<Surface> {
    b.face(f)?
        .surface
        .clone()
        .ok_or_else(|| null("FindVertexSector: face without surface"))
}

/// `FindVertexSector`: for a curve on the face that crosses face vertex
/// `args.vertex`, the sector of the upward face use's vertex uses at the vertex the
/// curve segment (from `args.param_at_vertex` towards `args.param_ivl_end` in
/// `args.orientation`) runs into; `None` when it is not inside the face. A single
/// sector is taken without work unless `args.validate_sector` (or it is a strut or a
/// loop vertex use); otherwise each sector is tested, skipping those on the other side
/// of a seam, and the curve is classified against its two edge uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a 2D
/// curve on a face without surface, a
/// vertex use without edge use, an edge use without edge or CW edge use, a closed
/// surface without seam curve, and a curve tangent upstream reads uninitialised; the
/// errors of the evaluations upstream checks (`SER`); [`SolidError::Unported`]
/// (module docs).
#[allow(clippy::too_many_lines)]
pub fn find_vertex_sector(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    args: FindVertexSectorArgs<'_>,
) -> Result<VertexSector> {
    let FindVertexSectorArgs {
        vertex: v,
        curve: curve_3d,
        uv_curve,
        param_at_vertex,
        param_ivl_end,
        orientation,
        zone_tol_3d,
        validate_sector,
        uv_space_okay,
    } = args;
    // the double becomes the `SmZoneTol3d` parameter: `fabs`, and `SM_USE_DEFAULT` -> the
    // system zone tolerance
    let zone_tol_3d = tol::zone_tol3d(k, zone_tol_3d);

    // work in 3d: when cr3DCurve's domain_dim == 2, use it as an SmCrvOnSurf object
    let lifted;
    let curve: &Curve = if curve_3d.dim() == 2 {
        let surface = b
            .face(f)?
            .surface
            .as_ref()
            .ok_or_else(|| null("FindVertexSector: face without surface"))?
            .clone_for_evaluation()?;
        lifted = Curve::from(CrvOnSurf::new(
            k,
            curve_3d.clone_for_evaluation()?,
            surface,
            None,
            0,
        )?);
        &lifted
    } else {
        curve_3d
    };

    // initialize output
    let mut out = VertexSector::default();

    // get curve interval to be classified, determined by CurveOrientation (SetMinMax's
    // status is ignored: a reversed pair leaves the natural interval)
    let natural = curve_3d.natural_interval();
    let mut ivl = natural;
    let _ = if orientation == OrientType::Same {
        ivl.set_min_max(param_at_vertex, min_of(param_ivl_end, natural.max()))
    } else {
        ivl.set_min_max(max_of(param_ivl_end, natural.min()), param_at_vertex)
    };

    // get upward faceuse and face domain
    let upward_fu = b.face(f)?.faceuse;
    let uv_domain = b.face(f)?.uv_domain;

    // let sTestVU = all Vertexuses that share the upward faceuse
    let mut test_vu: Vec<VertexuseId> = Vec::new();
    for vu in vertex::vertexuses(b, v)? {
        if vertexuse::faceuse(b, vu)? == upward_fu {
            test_vu.push(vu);
        }
    }

    // low work - no sectors on upward face
    let [first, ..] = test_vu[..] else {
        return Ok(out);
    };

    // low work: one sector on upward face and (no need to validate, or a strut, or a
    // loop vertexuse) - use single sector as the classification
    if test_vu.len() == 1
        && (!validate_sector
            || vertexuse::is_strut_vertexuse(b, first)?
            || vertexuse::is_loop_vertexuse(b, first)?)
    {
        out.vertexuse = Some(first);
        return Ok(out);
    }

    // get 3DCurve SurfaceUVPoint when given cpUVCurve
    let mut vertex_uv = Point2::new(0.0, 0.0);
    if let Some(uvc) = uv_curve {
        let p = uvc.evaluate_point(k, param_at_vertex)?;
        vertex_uv = Point2::new(p.x, p.y);
    }

    // get TestDist = 1/4 min_dimension(Face->UVdomain)
    let domain_size = uv_domain.size();
    let test_dist_uv = 0.25 * min_of(domain_size.x, domain_size.y);

    // locals for no UVTrimCurve inputs
    let mut checked_poles = false;
    // (not upstream): preserve the natural UV domain across candidate vertexuses once
    // fetched alongside `checked_poles`, so later singular vertexuses without UV trim
    // curves do not evaluate `eu1_uv` against an empty domain.
    let mut surf_domain = Extent2d::new();
    let mut closure: Option<Closure> = None;
    let mut singularities = SS_NONE;
    let mut vertex_point = Point3::new(0.0, 0.0, 0.0);
    let mut pole_points = [Vec3::UNDEF; 4];

    // for every Vertex->Vertexuse connected to this Face->UpwardFaceuse
    for &vu in &test_vu {
        // locals
        let vertex_zone_tol_3d = vertex::tolerance(b, v)?;

        // low work: Vertex is a loopVertexuse - all curves map to this sector
        if vertexuse::is_loop_vertexuse(b, vu)? {
            out.vertexuse = Some(vu);
            return Ok(out);
        }

        // else Vertexuse is an EdgeVertexuse - get Edgeuse and its locals for this vertex
        let eu1 = vertexuse::edgeuse(b, vu)?
            .ok_or_else(|| null("FindVertexSector: vertex use without edge use"))?;
        let e1 = b
            .edgeuse(eu1)?
            .edge
            .ok_or_else(|| null("FindVertexSector: edge use without edge"))?;
        let eu1_same = b.edgeuse(eu1)?.orientation == OrientType::Same;
        let e1_interval = b.edge(e1)?.interval;
        let eu1_param = if eu1_same {
            e1_interval.min()
        } else {
            e1_interval.max()
        };
        let has_uv_trim_curve = eu1::uv_trim_curve(b, eu1)?.0.is_some();
        let mut on_singularity = false;
        let on_seam;
        let mut missing_seam_u = false;
        let mut missing_seam_v = false;
        let mut sing_dir = SurfParamType::Unknown;
        let mut dist_uv = 0.0;
        let mut eu1_uv = Point2::new(0.0, 0.0);

        // get UVDist to 3DCurve->UVPoint
        if has_uv_trim_curve {
            // get pEU1EndPoint->SurfaceUVPoint at edgeuse start
            eu1_uv = eu_uv_at(k, b, eu1, 0.0, uv_space_okay)?;

            // get UVDist to 3DCurve->UVPoint
            dist_uv = if uv_curve.is_some() {
                vertex_uv.distance(eu1_uv)
            } else {
                0.0
            };

            // If uv dist is large, check for closed Edge in 3d, running from seam to seam.
            if dist_uv > test_dist_uv {
                let surface = face_surface(b, f)?;
                let tol = surface_zone_tol_3d(k, b, f, &surface)?;
                if surface.is_on_seam(k, eu1_uv, Some(tol))?.on_seam {
                    // Evaluate at other end of pEU1.
                    let eu1_uv2 = eu_uv_at(k, b, eu1, 1.0, uv_space_okay)?;
                    let dist_uv2 = if uv_curve.is_some() {
                        vertex_uv.distance(eu1_uv2)
                    } else {
                        0.0
                    };
                    if dist_uv2 < test_dist_uv {
                        eu1_uv = eu1_uv2;
                        dist_uv = dist_uv2;
                    }
                }
            }

            // remember when Surface is singular at pEU1EndPoint->SurfaceUVPOINT. Not
            // upstream (#32208): only where the vertex is at a pole, within the larger of
            // the zone tolerance (the one the branch below compares pole distances with)
            // and its own tolerance (`within_a_pole`); a vertex beside the pole has its
            // own sectors.
            let surface = face_surface(b, f)?;
            (on_singularity, sing_dir) = surface_is_singularity(k, b, f, &surface, eu1_uv)?;
            // (a point singular in no direction failed its evaluations and stays singular)
            if on_singularity && sing_dir != SurfParamType::Neither {
                if !checked_poles {
                    checked_poles = true;
                    (singularities, pole_points) = surface_singularities(k, b, f, &surface)?;
                    vertex_point = vertex::point(b, v)?;
                    surf_domain = surface.natural_uv_domain_with_nurb(k)?;
                }
                let tol = max_of(zone_tol_3d, vertex_zone_tol_3d);
                if !within_a_pole(vertex_point, singularities, &pole_points, tol) {
                    on_singularity = false;
                    sing_dir = SurfParamType::Neither;
                }
            }
            if on_singularity {
                out.possible_problem = true;
                out.problem = ClassifyProblem::VertexOnSingularity;
            }

            // look for broken Brep condition - sector includes a missing Seam
            let m = vertexuse::is_sector_missing_seam(k, b, vu, uv_space_okay)?;
            on_seam = m.missing;
            missing_seam_u = m.u;
            missing_seam_v = m.v;
        } else {
            // just find bIsOnSingularity and bIsOnSeam with 3d checks
            let mut min_pole_dist_sq = BIG_DOUBLE;
            let surface = face_surface(b, f)?;

            // just once - get pole and vertex positions
            if !checked_poles {
                checked_poles = true;
                (singularities, pole_points) = surface_singularities(k, b, f, &surface)?;
                vertex_point = vertex::point(b, v)?;
                surf_domain = surface.natural_uv_domain_with_nurb(k)?;
            }

            // just once - get closed status
            if closure.is_none() {
                closure = Some(closure_of(k, &surface, &uv_domain)?);
            }

            // When the surface has poles - get 3d dist to poles
            let pole_sides = [
                (SS_UMIN, 0usize, 0.0, 0.5),
                (SS_VMIN, 1, 0.5, 0.0),
                (SS_UMAX, 2, 1.0, 0.5),
                (SS_VMAX, 3, 0.5, 1.0),
            ];
            for (side, i, nu, nv) in pole_sides {
                if singularities & side != 0 {
                    let pole = pole_points.get(i).copied().unwrap_or(Vec3::UNDEF);
                    let dist_sq = pole.distance_squared(vertex_point);
                    if min_pole_dist_sq > dist_sq {
                        min_pole_dist_sq = dist_sq;
                    }
                    eu1_uv = surf_domain.evaluate(nu, nv);
                }
            }

            // when 3dPoint is at pole
            if min_pole_dist_sq < zone_tol_3d * zone_tol_3d {
                on_singularity = true;
                out.possible_problem = true;
                out.problem = ClassifyProblem::VertexOnSingularity;
            }

            // when surface has seam - check point/Seam distance
            let c = closure
                .as_ref()
                .ok_or_else(|| null("FindVertexSector: closure state"))?;
            let xsect_tol_3d = tol::xsect_tol_3d_from_zones(k, zone_tol_3d, vertex_zone_tol_3d);
            let mut dist_u = 0.0;
            let mut dist_v = 0.0;
            if c.closed_u {
                dist_u = seam_distance(k, c.seam_u.as_ref(), vertex_point, xsect_tol_3d, dist_u)?;
            }
            if c.closed_v {
                dist_v = seam_distance(k, c.seam_v.as_ref(), vertex_point, xsect_tol_3d, dist_v)?;
            }
            on_seam =
                (c.closed_u && dist_u < xsect_tol_3d) || (c.closed_v && dist_v < xsect_tol_3d);
        } // end find bIsOnSingularity with 3d checks

        // get this loop's Edgeuse->neighbor and its param for this vertex
        let eu_cw = eu1::cw_edgeuse(b, eu1)?
            .ok_or_else(|| null("FindVertexSector: edge use without CW edge use"))?;
        let e_cw = b
            .edgeuse(eu_cw)?
            .edge
            .ok_or_else(|| null("FindVertexSector: CW edge use without edge"))?;
        let e_cw_interval = b.edge(e_cw)?.interval;
        let (eu_cw_param, eu_cw_t) = if b.edgeuse(eu_cw)?.orientation == OrientType::Same {
            (e_cw_interval.max(), 1.0)
        } else {
            (e_cw_interval.min(), 0.0)
        };
        // the neighbour's UV point (status ignored; only the debug drawing reads it)
        match eu3::normalized_evaluate(k, b, eu_cw, eu_cw_t, true, false, uv_space_okay) {
            Err(e) if must_propagate(&e) => return Err(e),
            _ => {}
        }

        // low work: vertex is a strut VertexUse - all curves map to this sector
        if eu1::radial(b, eu1)? == Some(eu_cw) {
            out.vertexuse = Some(vu);
            return Ok(out);
        }

        // when the 3DCurve and the vertexuse->Edgeuse both have UVTrimCurves
        if has_uv_trim_curve && uv_curve.is_some() {
            // skip vertices with different UVValues (they will only be face boundaries)
            // except for UV Values considered the same on Singular surfaces
            if uv_domain.is_point_on_boundary(eu1_uv, EFF_ZERO_SQRT).0
                && dist_uv > test_dist_uv
                && (!on_singularity
                    || (sing_dir == SurfParamType::V
                        && (vertex_uv.x - eu1_uv.x).abs() > 100.0 * EFF_ZERO_SQRT)
                    || (sing_dir == SurfParamType::U
                        && (vertex_uv.y - eu1_uv.y).abs() > 100.0 * EFF_ZERO_SQRT))
                && (!on_seam || (!missing_seam_u && !missing_seam_v))
            {
                continue;
            }
        } else if test_vu.len() > 1 {
            // skip vertex uses whose edgeuse normalXbinormal planes do not contain the
            // 3dCurve tangent
            if closure.is_none() {
                let surface = face_surface(b, f)?;
                closure = Some(closure_of(k, &surface, &uv_domain)?);
            }
            let c = closure
                .as_ref()
                .ok_or_else(|| null("FindVertexSector: closure state"))?;

            // When the face has seams, it is possible to look at a vertexuse on another part
            // of the seam; skip vertexuses whose edgeuse tangent-binormal plane does not
            // contain the 3D curve tangent. At a surface singularity such as a cone apex
            // (`on_singularity`), there is no single tangent plane across azimuths — each
            // generatrix has its own surface normal — so let `sector_classify_curve_on`
            // classify the sector via its singularity projection instead.
            if (c.closed_u || c.closed_v) && !on_singularity {
                // get associated edgeuse/face plane orientation in the tangent and binormal vectors
                let bn = eu3::evaluate_binormal(
                    k,
                    b,
                    eu1,
                    eu1_param,
                    !uv_space_okay,
                    &BinormalOptions::default(),
                )?;

                // get the curve tangent at the vertex parameter (status ignored upstream,
                // which then reads the tangent uninitialised)
                let pv = match curve.evaluate(k, param_at_vertex, 1, true, true) {
                    Ok(pv) => pv,
                    Err(e) if must_propagate(&e) => return Err(e),
                    Err(_) => {
                        return Err(null("FindVertexSector: curve tangent left uninitialised"));
                    }
                };
                let tangent = pv
                    .get(1)
                    .copied()
                    .ok_or_else(|| null("FindVertexSector: curve tangent left uninitialised"))?;

                // check the angle between the edgeuse/face plane and the curve tangent
                let normal = bn.tangent.cross(bn.binormal);

                // skip vertexuses associated with edgeuse/face planes that do not contain the 3dCurve tangent
                if !tangent.is_perpendicular_to(normal, 2.0) {
                    continue;
                }
            }
        }

        // find out if the curve is in or out of this face sector
        let (inside_face, my_problem, classify_problem) = sector_classify_curve_on(
            k,
            b,
            f,
            eu1,
            eu1_param,
            vertex_zone_tol_3d,
            eu_cw,
            eu_cw_param,
            vertex_zone_tol_3d,
            curve,
            &ivl,
            orientation,
            zone_tol_3d,
            on_singularity,
            eu1_uv,
            uv_space_okay,
        )?;

        // Pass on SectorClassifyCurveOn problem classification status
        if my_problem {
            out.possible_problem = true;
            out.problem = classify_problem;
        }

        if inside_face {
            // Yes we found the correct sector
            out.vertexuse = Some(vu);
            return Ok(out);
        }
    } // end iter every Vertexuse

    // If make it to here no valid sector found.
    Ok(out)
}

// ---- seam check ------------------------------------------------------------------------

/// Indices of the U seam curve's and its UV curve's temporary handles
/// ([`ClassObject::temporary`]).
pub const SEAM_U_TEMPS: (usize, usize) = (0, 1);
/// Indices of the V seam curve's and its UV curve's temporary handles.
pub const SEAM_V_TEMPS: (usize, usize) = (2, 3);

/// The inputs of [`has_seam_problem`] after the face (`HasSeamProblem`'s optional
/// arguments).
pub struct HasSeamProblemOptions<'a, O: LoopObject + 'static> {
    /// `bOuterLoopOnly`: only classify against the outer loop (upstream default
    /// `FALSE`).
    pub outer_loop_only: bool,
    /// `pOptPeriodicU`: known U periodicity, `None` to test.
    pub periodic_u: Option<bool>,
    /// `pOptPeriodicV`: known V periodicity, `None` to test.
    pub periodic_v: Option<bool>,
    /// `pOptFaceProps`: pre-cached face properties (stage 2), `None` for a local set.
    pub face_props: Option<&'a mut FaceProps<O>>,
}

impl<O: LoopObject + 'static> Default for HasSeamProblemOptions<'_, O> {
    fn default() -> Self {
        Self {
            outer_loop_only: false,
            periodic_u: None,
            periodic_v: None,
            face_props: None,
        }
    }
}

/// What [`has_seam_problem`] found.
#[derive(Debug, Clone)]
pub struct SeamCheck<O> {
    /// The return value: a seam is crossed or missing.
    pub has_problem: bool,
    /// `rCrvClassU`: the U seam (constant `u`) against the face.
    pub class_u: CurveClassification<O>,
    /// `rCrvClassV`: the V seam against the face.
    pub class_v: CurveClassification<O>,
    /// `reCrossedSeam`, `reMissingSeam`, `reNearMissSeam`.
    pub problem: SeamProblem,
    /// The curves `class_u`'s temporaries 0 and 1 name (upstream's classification owns
    /// its seam curve); `None` when the U seam was not classified here.
    pub seam_u: Option<SeamCurves>,
    /// The curves `class_v`'s temporaries 2 and 3 name.
    pub seam_v: Option<SeamCurves>,
}

/// A seam curve [`has_seam_problem`] classified, and its UV curve.
#[derive(Debug, Clone)]
pub struct SeamCurves {
    /// The seam curve on the surface (`m_cpCurve`).
    pub curve: Curve,
    /// Its UV curve (`m_cpUVCurve1`).
    pub uv_curve: Curve,
}

/// `SM_SP_BOTH` / `U` / `V` / `NEITHER` of two flags.
pub const fn sp_of(u: bool, v: bool) -> SurfParamType {
    match (u, v) {
        (true, true) => SurfParamType::Both,
        (true, false) => SurfParamType::U,
        (false, true) => SurfParamType::V,
        (false, false) => SurfParamType::Neither,
    }
}

/// Whether a classification is one interval with every point class unknown.
pub fn no_xsect<O: ClassObject + 'static>(c: &CurveClassification<O>) -> Result<bool> {
    if c.size() != 1 {
        return Ok(false);
    }
    let i = c.at(0)?;
    Ok(i.start.point_class() == PointClassType::Unknown
        && i.mid.point_class() == PointClassType::Unknown
        && i.end.point_class() == PointClassType::Unknown)
}

/// Marks the single interval of `c` as inside face `face` (`SetClassObject(SM_PC_FACE,
/// this)` at its start, middle and end).
pub fn mark_in_face<O: ClassObject + 'static>(c: &mut CurveClassification<O>, face: O) -> Result<()> {
    let i = c.at_mut(0)?;
    i.start.set_class_object(PointClassType::Face, Some(face));
    i.mid.set_class_object(PointClassType::Face, Some(face));
    i.end.set_class_object(PointClassType::Face, Some(face));
    Ok(())
}

/// Embed the UV definition as (u,v,0). In particular, a 2D native spline stores
/// NOZ, not zero, in its homogeneous z coordinate. Changing only that coordinate
/// preserves its exact x,y map, knots and weights; no projected fit is involved.
pub fn uv_trim_in_xy(trim: &Curve) -> Result<Option<Curve>> {
    if let crate::curve::curve::CurveKind::Line(line) = trim.kind() {
        let mut line = line.clone_exact_bounded();
        line.convert_to_2d()?;
        line.convert_to_3d()?;
        return Ok(Some(Curve::from(line)));
    }
    let Some(base) = trim.b_spline_base().filter(|base| base.gw_nurb().is_some()) else {
        return Ok(None);
    };
    let mut base = base.clone_exact();
    base.convert_to_3d()?;
    Ok(Some(Curve::from(base)))
}

pub fn varying_coordinate(point: Point3, direction: SurfParamType) -> f64 {
    if direction == SurfParamType::U {
        point.y
    } else {
        point.x
    }
}

/// An inward enclosure of the varying span covered by both seam lines. A trim
/// inside it cannot miss a finite segment while crossing its infinite seam line.
pub fn covered_seam_span(lines: &[Curve; 2], direction: SurfParamType) -> Option<(f64, f64)> {
    use crate::geom::certified::{next_down, next_up};

    let mut span = (f64::NEG_INFINITY, f64::INFINITY);
    for line in lines {
        let ends = line.piece_hull_points(&line.natural_interval())?;
        let (a, ea) = *ends.first()?;
        let (b, eb) = *ends.last()?;
        let lo = next_up(varying_coordinate(a, direction) + ea);
        let hi = next_down(varying_coordinate(b, direction) - eb);
        if !(ea.is_finite()
            && ea >= 0.0
            && eb.is_finite()
            && eb >= 0.0
            && lo.is_finite()
            && hi.is_finite()
            && lo < hi)
        {
            return None;
        }
        span = (span.0.max(lo), span.1.min(hi));
    }
    (span.0 < span.1).then_some(span)
}

/// Whole-curve identity in parameter space. A line has a constant coordinate;
/// every homogeneous control coefficient of a rational trim satisfies X = c W
/// (or Y = c W). Expansion arithmetic proves the equality without rounding it.
pub fn trim_on_seam(trim: &Curve, direction: SurfParamType, fixed: f64) -> bool {
    let axis = usize::from(direction != SurfParamType::U);
    trim_has_constant_coordinate(trim, axis, fixed)
}

fn trim_has_constant_coordinate(trim: &Curve, axis: usize, fixed: f64) -> bool {
    use crate::geom::expansion;
    use crate::nurbs::math::NOW;

    let interval = trim.natural_interval();
    if !(interval.min().is_finite()
        && interval.max().is_finite()
        && interval.length().is_finite()
        && interval.min() < interval.max())
    {
        return false;
    }
    let coordinate = |p: Point3| p.component(axis);
    if let crate::curve::curve::CurveKind::Line(line) = trim.kind() {
        let canonical = line.canonical_unit();
        let step = line.step_interval();
        return step.min().is_finite()
            && step.max().is_finite()
            && step.length().is_finite()
            && canonical.scale.is_finite()
            && canonical.point.x.is_finite()
            && canonical.point.y.is_finite()
            && canonical.vector.x.is_finite()
            && canonical.vector.y.is_finite()
            && coordinate(canonical.point) == fixed
            && coordinate(canonical.vector) == 0.0;
    }
    let Some(net) = trim.b_spline_base().and_then(|base| base.gw_nurb()) else {
        return false;
    };
    if net.counts_are_valid().is_err()
        || net.cpts().len() <= net.degree()
        || crate::nurbs::nurbs_crv::nonempty_spans(net.knots(), net.degree(), net.n()).is_none()
    {
        return false;
    }
    net.cpts().iter().all(|p| {
        let weight = if p.w == NOW { 1.0 } else { p.w };
        let value = coordinate(Point3::new(p.x, p.y, p.z));
        weight.is_finite()
            && weight > 0.0
            && p.x.is_finite()
            && p.y.is_finite()
            && expansion::product(fixed, weight)
                .is_some_and(|product| expansion::is_zero(&expansion::sub(&[value], &product)))
    })
}

// ---- B-rep classification handles ------------------------------------------------------

/// Operation name of [`BrepSeamObjects`].
pub const OP_SEAM_OBJECTS: &str = "topology::face::p4::BrepSeamObjects";

/// The identity of edge `e`'s curve of type `type_code` made by a seam merge: the
/// edge's [`loopuse::notify_ref`] key in a kind of its own.
pub fn merge_curve_ref(e: EdgeId, type_code: i64) -> ObjectRef {
    ObjectRef {
        type_code,
        key: ObjectKey(1 + (11_u64 << 32) + u64::from(e.index())),
    }
}

// ---- AssertValid helpers (sm_GetLoopSampleUVPoint, sm_AssertTestFace37) -------------------

/// `sm_GetLoopSampleUVPoint(pLoop, rUVPoint)` (file static of `SmFace.cpp`): the UV
/// point at the middle (`NormalizedEvaluate(0.5, TRUE, ..)`) of the first edge use of
/// the loop that evaluates; `None` for a vertex loop and a loop whose edge uses all
/// fail (a missing UV trim curve is made, as upstream).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the loop's edge-use walk;
/// [`SolidError::Unported`] from the evaluation (its other failures move on to the next
/// edge use, as upstream).
fn loop_sample_uv_point(k: &Kernel, b: &mut Brep, l: LoopId) -> Result<Option<Point2>> {
    let edgeuses = match b.loop_(l)?.loopuse {
        Some(lu) => eu1::loopuse_edgeuses(b, lu)?,
        None => Vec::new(),
    };
    for eu in edgeuses {
        match eu3::normalized_evaluate(k, b, eu, 0.5, true, false, true) {
            Ok(e) => return Ok(Some(Point2::new(e.point.x, e.point.y))),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => (),
        }
    }

    // arrive here for VertexLoops and Loops with no usable UVTrimCurve
    Ok(None)
}

/// `sm_AssertTestFace37(pFace)` (`SmFace::AssertValid` test 37): whether every inner
/// loop of the face lies inside its outer loop (the first loop) and outside every other
/// inner loop, judged at one sample UV point per inner loop (`loop_sample_uv_point`)
/// with `SmLoop::ContainsUVPoint` to the face tolerance mapped to UV. An inner loop
/// outside or on the boundary of the outer loop, or inside another inner loop, fails;
/// a face with fewer than two loops, an inner loop without a sample point and an
/// unknown containment pass.
///
/// Not upstream (with `Kernel::memoize_curve_caches`): an inner loop whose
/// winding hull (`query::loop::WindingHull`) excludes the sample point is not
/// walked for it, since its walk cannot answer inside there and cannot fail or edit the
/// B-rep; the result is the same, and a face with many inner loops no longer walks
/// every one of them from every other's sample point.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a face
/// without surface that has a sampled inner loop (upstream dereferences null); those
/// of [`crate::query::loop::contains_uv_point`] and `MapTo2d`.
pub fn assert_test_face37(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<bool> {
    use crate::geom::point_set::PointContainment;
    use crate::query::r#loop::{contains_uv_point, lacks_uv_trim, WindingHull};
    const INNER_LOOP_INDEX_THRESHOLD: usize = 8;

    // locals
    let loops = super::p2::loops(b, f, false, None)?;
    let num_loops = loops.len();

    // no work - a Face with fewer than 2 Loops has no nesting to check
    if num_loops < 2 {
        return Ok(true);
    }

    // the OuterLoop is the first Loop in the Faceuse Loopuse list
    let Some(&outer_loop) = loops.first() else {
        return Ok(true);
    };

    let zone_tol_3d = super::p2::tolerance(b, f)?;

    // (not upstream) the loops' winding hulls, none without the memos, and which loops
    // lack a UV trim: only such a loop may have a trim made (and its edge edited) when
    // it is sampled or walked, so the hulls are taken again after that before they are
    // read. With more than 8 inner loops, a 2D UV SpatialIndex over conservatively padded
    // inner-loop hulls prunes inner-loop pairs from O(L²) to O(L log L) while visiting
    // every non-excluded candidate in exact ascending loop order.
    let use_hulls = k.memoize_curve_caches;
    let hulls_of = |b: &Brep| -> Vec<(Option<WindingHull>, bool)> {
        loops
            .iter()
            .map(|&l| (WindingHull::of(k, b, l), lacks_uv_trim(b, l)))
            .collect()
    };
    let mut hulls: Vec<(Option<WindingHull>, bool)> =
        if use_hulls { hulls_of(&*b) } else { Vec::new() };
    let mut hull_index: Option<crate::topology::brep::validation::spatial::SpatialIndex> = None;
    let mut cached_nat_domain: Option<Option<Extent2d>> = None;
    let mut stale = false;
    let may_build = |hulls: &[(Option<WindingHull>, bool)], i: usize| {
        hulls.get(i).is_none_or(|&(_, lacking)| lacking)
    };

    // for every InnerLoop
    for (ii, &inner_loop) in loops.iter().enumerate().skip(1) {
        let sampled = loop_sample_uv_point(k, b, inner_loop)?;
        stale |= use_hulls && may_build(&hulls, ii);
        let Some(sample_uv) = sampled else {
            continue; // inconclusive - nothing to classify
        };

        let uv_tol = {
            let surface = b.face(f)?.surface.as_ref().ok_or_else(|| {
                SolidError::invalid_input(OP, "AssertTestFace37: face without surface")
            })?;
            crate::surface::surface::p1::map_to_2d(k, zone_tol_3d, sample_uv, surface)?
        };

        // every InnerLoop must lie inside the OuterLoop
        let containment = contains_uv_point(k, b, outer_loop, None, sample_uv, uv_tol)?.containment;
        stale |= use_hulls && may_build(&hulls, 0);
        if containment == PointContainment::Outside || containment == PointContainment::OnBoundary {
            return Ok(false);
        }

        if stale {
            hulls = hulls_of(&*b);
            hull_index = None;
            cached_nat_domain = None;
            stale = false;
        }

        // (not upstream) whether the sample is on a side of the surface's natural
        // domain, as the walk first tests it: only a sample off the sides is excluded
        let on_domain_side = if use_hulls {
            let nat_domain = *cached_nat_domain.get_or_insert_with(|| {
                let face = b.face(f).ok()?;
                let surface = face.surface.as_ref()?.clone_for_evaluation().ok()?;
                surface.natural_uv_domain_with_nurb(k).ok()
            });
            on_natural_domain_side_cached(k, b, f, sample_uv, zone_tol_3d, uv_tol, nat_domain)
                .unwrap_or(true)
        } else {
            true
        };

        // no InnerLoop may lie inside another InnerLoop
        let mut fallback_start: Option<usize> = Some(1);
        if use_hulls
            && !on_domain_side
            && num_loops > INNER_LOOP_INDEX_THRESHOLD + 1
            && sample_uv.x.is_finite()
            && sample_uv.y.is_finite()
        {
            let q_pad = 2e-6 * (1.0 + sample_uv.x.abs().max(sample_uv.y.abs()));
            if q_pad.is_finite() {
                let index = hull_index.get_or_insert_with(|| build_winding_hull_index(&hulls));
                let query = crate::geom::extent3d::Extent3d::from_point(Point3::new(
                    sample_uv.x,
                    sample_uv.y,
                    0.0,
                ));
                let candidates = index.boxes_in_box(&query, q_pad);
                fallback_start = None;
                for slot in candidates {
                    let jj = slot + 1;
                    if jj == ii {
                        continue;
                    }
                    let Some(&other) = loops.get(jj) else {
                        continue;
                    };
                    let excluded = hulls
                        .get(jj)
                        .and_then(|&(h, _)| h)
                        .is_some_and(|h| h.excludes(sample_uv, on_domain_side));
                    if excluded {
                        continue;
                    }
                    let inside = contains_uv_point(k, b, other, None, sample_uv, uv_tol)?
                        .containment
                        == PointContainment::Inside;
                    stale |= may_build(&hulls, jj);
                    if inside {
                        return Ok(false);
                    }
                    if stale {
                        // A walk lazily built a trim and may have altered hulls; finish the
                        // remaining inner loops via the direct scan after refreshing hulls.
                        fallback_start = Some(jj + 1);
                        break;
                    }
                }
            }
        }

        if let Some(start) = fallback_start {
            for (jj, &other) in loops.iter().enumerate().skip(start) {
                if jj == ii {
                    continue;
                }
                if stale {
                    hulls = hulls_of(&*b);
                    hull_index = None;
                    cached_nat_domain = None;
                    stale = false;
                }
                let excluded = hulls
                    .get(jj)
                    .and_then(|&(h, _)| h)
                    .is_some_and(|h| h.excludes(sample_uv, on_domain_side));
                if excluded {
                    continue;
                }
                let inside = contains_uv_point(k, b, other, None, sample_uv, uv_tol)?.containment
                    == PointContainment::Inside;
                stale |= use_hulls && may_build(&hulls, jj);
                if inside {
                    return Ok(false);
                }
            }
        }
    }

    // arrive here when all InnerLoops are properly nested
    Ok(true)
}

/// Conservatively padded 2D UV box for `WindingHull` matching `WindingHull::excludes`'s
/// `1e-6 * (1 + span + max(|lo|, |hi|) + |x|)` tolerance (factor 2× on both stored box and
/// query margin so IEEE-754 rounding never drops a non-excluded hull). Non-finite hulls
/// return `None` so `SpatialIndex` treats them as unbounded.
fn winding_hull_box(
    h: crate::query::r#loop::WindingHull,
) -> Option<crate::geom::extent3d::Extent3d> {
    let (lo, hi) = h.bounds();
    if !(lo.x.is_finite() && lo.y.is_finite() && hi.x.is_finite() && hi.y.is_finite()) {
        return None;
    }
    let pad_u = 2e-6 * (1.0 + (hi.x - lo.x) + lo.x.abs().max(hi.x.abs()));
    let pad_v = 2e-6 * (1.0 + (hi.y - lo.y) + lo.y.abs().max(hi.y.abs()));
    let (min_x, max_x) = (lo.x - pad_u, hi.x + pad_u);
    let (min_y, max_y) = (lo.y - pad_v, hi.y + pad_v);
    (min_x.is_finite()
        && max_x.is_finite()
        && min_y.is_finite()
        && max_y.is_finite()
        && min_x <= max_x
        && min_y <= max_y)
        .then(|| crate::geom::extent3d::Extent3d::from_bounds(min_x, min_y, 0.0, max_x, max_y, 0.0))
}

/// Builds a 2D UV `SpatialIndex` over inner loops `hulls[1..]`.
fn build_winding_hull_index(
    hulls: &[(Option<crate::query::r#loop::WindingHull>, bool)],
) -> crate::topology::brep::validation::spatial::SpatialIndex {
    crate::topology::brep::validation::spatial::SpatialIndex::new(
        hulls
            .iter()
            .skip(1)
            .map(|&(h, _)| h.and_then(winding_hull_box)),
    )
}

/// Not upstream: whether `uv` lies on a side of the natural domain of face `f`'s
/// surface at the UV tolerance `SmLoop::ContainsUVPoint` maps the face's tolerance to
/// there (its first test, reusing the cached natural domain and already-mapped `uv_tol`
/// when `face.tolerance` matches `zone_tol_3d`); `None` where a step fails (the walk then
/// returns that failure itself).
fn on_natural_domain_side_cached(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    uv: Point2,
    zone_tol_3d: f64,
    uv_tol: f64,
    natural_domain: Option<Extent2d>,
) -> Option<bool> {
    let domain = natural_domain?;
    let face = b.face(f).ok()?;
    let tol_uv = if face.tolerance.to_bits() == zone_tol_3d.to_bits() {
        uv_tol
    } else {
        let surface = face.surface.as_ref()?.clone_for_evaluation().ok()?;
        crate::surface::surface::p1::map_to_2d(k, face.tolerance, uv, &surface).ok()?
    };
    Some(domain.point_boundaries(uv, tol_uv) != 0)
}
