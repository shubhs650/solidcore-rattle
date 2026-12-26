// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
use crate::methods::*;

use crate::curve::curve::p5::CurveMemoKey;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::labels;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{
    BoundaryHandler, EvalNFunctions, LocalSolveNd, TerminationReason,
};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{approx_tol3d, approx_tol_3d, SmallTopoType};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, max3, min2, rad_to_deg, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ,
    EFF_ZERO_SQRT,
};
use crate::nurbs::b_spline_surface::LocationType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use std::sync::Mutex;

use super::fold_certificate::{FoldCertificate, NotProvedReason};
use super::p1::evaluate_normal_section as smsurf_evaluate_normal_section;
use super::p1::MAX_STEP_RATIO;
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::GeometricProperties;
use super::p4::NoObject;
use super::{Surface, SurfaceKind};

/// The tolerance a surface is solved at, `SmTol::GetApproxTol3d(const SmObject*)` of a
/// surface: half the zone tolerance of its face (`SmSurface::GetFace()->GetTolerance()`),
/// the system one for a surface without face.
///
/// A [`Surface`] holds only an owner handle, not the B-rep, so the face's tolerance
/// (`SmFace::GetTolerance`, `topology.face_p2`) is passed by a caller that has the face:
/// `face_tolerance` is `Some` for a surface known to be that face's own surface, and the
/// zone tolerance of the face is then used whether or not the handle is set. Otherwise
/// a surface with a face uses the tolerance its B-rep cached on it
/// ([`Surface::owner_zone_tol_3d`]).
pub fn surface_approx_tol_3d(
    k: &Kernel,
    surface: &Surface,
    face_tolerance: Option<f64>,
) -> Result<f64> {
    if let Some(zone) = face_tolerance {
        // SmApproxTol3d(.5 * GetZoneTol3d(pSurf)), the face's stored zone tolerance
        return Ok(approx_tol3d(k, 0.5 * zone));
    }
    // SmTol::GetApproxTol3d(this) = .5 * GetZoneTol3d(this): GetFace() ? its tolerance
    // : the system's (a surface owned by an offset with no face uses the latter)
    // the face's tolerance cached on the surface by its B-rep; a bare face handle
    // without it stays UNPORTED(topology.face_p2): SmFace::GetTolerance
    // (`Surface::face_zone_tol_3d`); the face props pass it through
    // `get_singularities_of_face`
    // Proof (unreachable): a B-rep face's surface carries the face tolerance
    // (Brep::sync_face_surface_tolerance invariant, see Surface::face_zone_tol_3d); 0 hits
    // in the green difftest sweep.
    if let Some(zone) = surface.face_zone_tol_3d()? {
        return Ok(approx_tol3d(k, 0.5 * zone));
    }
    Ok(approx_tol_3d(k, SmallTopoType::NormalSize))
}

/// `GetOutOfBoundsEnabled` of a surface that is an `SmBSplineSurface` (a B-spline
/// surface, a plane, an analytic kind or a surface of revolution or extrusion); `None` for the other kinds
/// (`SM_CAST_NONNULL_PTR(SmBSplineSurface, ..)` is null, so `SmTemporaryChangeValue`
/// changes a local instead). An `SmSTEPSurface` is an `SmSurface`, not a B-spline surface.
pub fn out_of_bounds_enabled(surface: &Surface) -> Option<bool> {
    match surface.kind() {
        SurfaceKind::BSpline(s) => Some(s.is_out_of_bounds_enabled()),
        SurfaceKind::ProceduralBlend(pb) => {
            let s = pb.net();
            Some(s.is_out_of_bounds_enabled())
        }
        SurfaceKind::BallPatch(bp) => {
            let s = bp.net();
            Some(s.is_out_of_bounds_enabled())
        }
        SurfaceKind::Plane(s) => Some(s.is_out_of_bounds_enabled()),
        SurfaceKind::Cone(s) => Some(s.rev().is_out_of_bounds_enabled()),
        SurfaceKind::Sphere(s) => Some(s.base().is_out_of_bounds_enabled()),
        SurfaceKind::Torus(s) => Some(s.base().is_out_of_bounds_enabled()),
        SurfaceKind::SurfOfRevolution(s) => Some(s.is_out_of_bounds_enabled()),
        SurfaceKind::SurfOfExtrusion(s) => Some(s.is_out_of_bounds_enabled()),
        SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_) => None,
    }
}

/// Sets the `m_bOutOfBoundsEnabled` member of a B-spline based surface (no-op for other
/// kinds). Only the `SmBSplineSurface` member changes, as `SmTemporaryChangeValue`
/// through `GetOutOfBoundsEnabled()` does: a surface of revolution's generator keeps its
/// own flag (the virtual `SmSurfOfRevolution::SetOutOfBoundsEnabled` is not called).
pub fn set_out_of_bounds_enabled(surface: &mut Surface, enabled: bool) {
    match surface.kind_mut() {
        SurfaceKind::BSpline(s) => *s.out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::ProceduralBlend(pb) => {
            let s = pb.net_mut();
            *s.out_of_bounds_enabled_mut() = enabled;
        }
        SurfaceKind::BallPatch(bp) => *bp.net_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::Plane(s) => s.set_out_of_bounds_enabled(enabled),
        SurfaceKind::Cone(s) => *s.rev.base_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::Sphere(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::Torus(s) => *s.base.base_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::SurfOfRevolution(s) => *s.base_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::SurfOfExtrusion(s) => *s.base_mut().out_of_bounds_enabled_mut() = enabled,
        SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_) => {}
    }
}

/// A copy of `surface` that evaluates out of bounds, when it is a B-spline based
/// surface that does not already (the `SmTemporaryChangeValue` of a `const` surface).
/// Upstream changes the flag on the surface itself, so this is an evaluation copy
/// ([`Surface::clone_for_evaluation`]: knots exactly as they are, owner kept), not the
/// copy constructor, whose knot fix-up can move near-coincident knots.
///
/// # Errors
///
/// Those of [`Surface::clone_for_evaluation`] (a geometry graph nested too deep).
pub fn out_of_bounds_copy(surface: &Surface) -> Result<Option<Surface>> {
    if out_of_bounds_enabled(surface) == Some(false) {
        let mut copy = surface.clone_for_evaluation()?;
        set_out_of_bounds_enabled(&mut copy, true);
        Ok(Some(copy))
    } else {
        Ok(None)
    }
}

/// The key of a memoised [`Surface::get_singularities`] result (not upstream): the kernel
/// inputs of the search ([`CurveMemoKey::of_kernel`]), the bits of the approximation
/// tolerance it compares the samples with, and which pole data it was asked for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SingularitiesKey {
    kernel: CurveMemoKey,
    approx_tol: u64,
    pole_points: bool,
    pole_normals: bool,
}

impl SingularitiesKey {
    /// The key of a search on `surface`, or `None` when it must not be memoised: the
    /// memo is off ([`Kernel::memoize_curve_caches`]), the tolerance cannot be had, or the
    /// surface is not a pure value. B-spline, plane, cone, sphere and torus surfaces are
    /// searched on their own value only (the kinds the boundary curve memo of
    /// `CoincidenceCheck` takes too); the other kinds hold curves, other surfaces or
    /// volumes with state of their own.
    pub fn of(
        k: &Kernel,
        surface: &Surface,
        face_tolerance: Option<f64>,
        pole_points: bool,
        pole_normals: bool,
    ) -> Option<Self> {
        let pure_kind = matches!(
            surface.kind(),
            SurfaceKind::BSpline(_)
                | SurfaceKind::Plane(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_)
        );
        if !pure_kind {
            return None;
        }
        let kernel = CurveMemoKey::of_kernel(k)?;
        let approx_tol = surface_approx_tol_3d(k, surface, face_tolerance).ok()?;
        Some(Self {
            kernel,
            approx_tol: approx_tol.to_bits(),
            pole_points,
            pole_normals,
        })
    }
}

/// The memo of a surface's singular sides (not upstream: upstream samples the four
/// natural boundaries again on every `GetSingularities`, which the checks of a body ask
/// for once per edge use and per vertex sector). It lives in the [`Surface`] value; a
/// copy starts an empty one and an edit through `&mut Surface` replaces it. The search
/// is a function of the surface value and the key, so a hit gives what a fresh search
/// gives. Only a search that succeeded is kept (a cancelled one is not), and at most
/// [`SINGULARITIES_MEMO_ENTRIES`] of them.
#[derive(Default)]
pub struct SingularitiesMemo(Mutex<Vec<(SingularitiesKey, Singularities)>>);

impl core::fmt::Debug for SingularitiesMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("SingularitiesMemo")
    }
}

impl SingularitiesMemo {
    /// An empty memo.
    pub const fn new() -> Self {
        Self(Mutex::new(Vec::new()))
    }

    pub fn get(&self, key: &SingularitiesKey) -> Option<Singularities> {
        let entries = self.0.lock().ok()?;
        entries.iter().find(|(k, _)| k == key).map(|(_, s)| *s)
    }

    pub fn put(&self, key: &SingularitiesKey, found: &Singularities) {
        if let Ok(mut entries) = self.0.lock() {
            if entries.len() < SINGULARITIES_MEMO_ENTRIES && !entries.iter().any(|(k, _)| k == key)
            {
                entries.push((*key, *found));
            }
        }
    }

    /// How many results the memo keeps.
    #[cfg(feature = "test-support")]
    pub fn len(&self) -> usize {
        self.0.lock().map_or(0, |e| e.len())
    }
}

impl Surface {

    /// The face that owns this surface directly (`GetOwner()` when it is an `SmFace`),
    /// whose `RemoveUVTrimCurves` `CoverCoincidentSurface` runs.
    pub fn face_owner(&self) -> Option<ObjectRef> {
        self.owner().filter(|o| o.type_code == labels::FACE_TYPE)
    }
}

/// Whether `surface` sweeps a planar generator round an axis, its STEP u the sweep angle in
/// degrees, and inverts in closed form over its own sweep: a cone or a sphere, or a torus or
/// surface of revolution with a planar generator. A sphere's two faces split along a meridian
/// (a half-sphere cap the boolean leaves in two) cover each other across the turn, as a split
/// cone's do.
pub fn sweeps_in_closed_form(surface: &Surface) -> bool {
    match surface.kind() {
        SurfaceKind::Cone(_) | SurfaceKind::Sphere(_) => true,
        SurfaceKind::Torus(s) => s.base().planar_generator,
        SurfaceKind::SurfOfRevolution(s) => s.planar_generator,
        _ => false,
    }
}

/// Not upstream (#23441): the sweep angles `CoverCoincidentSurface` searches on a cone, or a
/// torus or surface of revolution with a planar generator: every turn of 360 degrees that
/// holds the surface's own angles, `[max - 360, min + 360]`. Its maximum analytic domain is
/// the turn `[0, 360]`, so a face of the same surface lying just below the surface's own
/// angle 0 (the other half of a cone split into two faces along a generator, at -180 to 0)
/// could not be covered; the cover stays within one turn. `None` for every other kind. Asked
/// only under `Caches::cover_across_sweeps`.
pub fn sweep_turn_window(surface: &Surface) -> Option<Extent1d> {
    if !sweeps_in_closed_form(surface) {
        return None;
    }
    let own = surface.step_uv_domain().u_interval();
    (own.length() < 360.0).then(|| Extent1d::from_min_max(own.max() - 360.0, own.min() + 360.0))
}
