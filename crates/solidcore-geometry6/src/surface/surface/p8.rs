// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
use crate::methods::*;

use super::p1::is_node_valid;
use super::p1::LentSurfaceCache;
use super::p1::OperandDomain;
use super::p1::SolveOperands;
use super::p2::original_surface;
use super::p2::CrossSectionValues;
use super::p2::DerivSurfDefinition;
use super::p2::Surface;
use super::p2::SurfaceKind;
use super::p2::TangencyType;
use super::p4::NoObject;
use super::p5::DropPointOptions;
use super::p6::SampleOptions;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::curve_cache::CurveCache;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, line_plane_intersect_uv};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolveRequest;
use crate::geom::global_solver::SolverOperation;
use crate::geom::interval_vector::{cross, dot};
use crate::geom::local_solve_nd::TerminationReason;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::solution_array::{
    Contact, OperandObject, SideRecord, Solution, SolutionArray, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::surface::plane::Coincidence;
use crate::surface::surface_cache::p1::{SolveModes, SurfaceCache};
use crate::surface::surface_cache::BezierPatch;
use std::borrow::Cow;
use std::sync::OnceLock;

/// A surface's solve cache kept by a caller across [`Surface::global_line_intersect_held`]
/// calls (upstream keeps one cache on each surface): `None` until the first call
/// builds it, then the outcome of that build.
pub type HeldSolveCache<O> = Option<Result<SurfaceCache<O>>>;

/// Where `GlobalLineIntersect` takes its surface cache from.
pub enum LineCacheSource<'c, O: Copy + PartialEq> {
    /// Built for this call.
    Fresh,
    /// The caller's cache of the surface (its tree is built if it has none).
    Caller(&'c mut SurfaceCache<O>),
    /// Built on the first call and kept by the caller.
    Held(&'c mut HeldSolveCache<O>),
    /// Built by the caller, which can reach the surface's face.
    Face(&'c mut (dyn FaceSolveCache<O> + 'c)),
}

/// The cache of a face's surface as a caller holding the face gives it to a solve:
/// upstream's `smsurf_GetSurfaceCache` returns the face's trimmed cache
/// (`SmTrimSrfCache`), whose virtual `PointTest` classifies a potential solution
/// against the face.
pub trait FaceSolveCache<O> {
    /// `smsurf_GetSurfaceCache` of the face's surface, its tree built: the trimmed
    /// cache with every handle naming the solve's surface object (the line solve
    /// reads only node classes, boxes and patches).
    ///
    /// # Errors
    ///
    /// Those of the cache build.
    fn build(&mut self, k: &Kernel) -> Result<SurfaceCache<O>>;

    /// `SmTrimSrfCache::PointTest(uv, ok, NULL, NULL)` of the built cache: whether
    /// `uv` classifies to the face, one of its edges or vertices (true when point
    /// testing is off or the face was modified).
    ///
    /// # Errors
    ///
    /// Those of `SmFace::PointClassify`.
    fn point_test(&mut self, k: &Kernel, uv: Point2) -> Result<bool>;

    /// The fast drop's trim test of the face's surface in a point solve the line solve
    /// makes on it (`pFace->PointClassify(uv, src_tol, TRUE, FALSE, ..)` in
    /// `SmSurface::GlobalPointSolve`, upstream through the surface's `GetFace`): whether
    /// the solution at `uv` is kept (true when the test does not run: the cache is not
    /// trimmed, point testing is off or the face was modified).
    ///
    /// # Errors
    ///
    /// Those of `SmFace::PointClassify` that upstream does not ignore.
    fn fast_drop_test(&mut self, k: &Kernel, uv: Point2, src_tol: f64) -> Result<bool>;
}

/// The B-spline part of a curve of a kind derived from `SmBSplineCurve`.
pub fn b_spline_part(curve: &Curve) -> Option<&BSplineCurve> {
    match curve.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        _ => None,
    }
}

/// The 3D side curves of the natural UV trim loop of `surface` over `domain`
/// (`CreateNaturalUVTrimCurves(ctx, domain, SM_SP_V, FALSE, ..)`); the status is
/// not checked upstream.
/// The key of a memoised [`trim_curves`] result (not upstream): the kernel inputs of the
/// build ([`CurveMemoKey::of_kernel`]) and the domain's bits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundaryMemoKey {
    kernel: CurveMemoKey,
    domain: [u64; 4],
}

impl BoundaryMemoKey {
    /// The key of `trim_curves(k, surface, domain)`, or `None` when it must not be
    /// memoised: the memo is off, or the surface is not a pure value. B-spline, plane,
    /// cone, sphere and torus surfaces build their sides from their own value (their
    /// `CreateIsoParametricCurve` overrides read nothing else); the other kinds hold
    /// curves, other surfaces or volumes, or approximate through the base body.
    pub fn of(k: &Kernel, surface: &Surface, domain: &Extent2d) -> Option<Self> {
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
        Some(Self {
            kernel: CurveMemoKey::of_kernel(k)?,
            domain: [
                domain.min().x.to_bits(),
                domain.min().y.to_bits(),
                domain.max().x.to_bits(),
                domain.max().y.to_bits(),
            ],
        })
    }
}

/// One memoised [`trim_curves`] result.
#[derive(Debug)]
pub struct BoundaryMemoEntry {
    pub key: BoundaryMemoKey,
    pub curves: Vec<Option<Curve>>,
}

/// The memo of a surface's natural boundary curves for `CoincidenceCheck` (not
/// upstream: upstream makes the four curves again for every check, here every face
/// pair of a boolean). It lives in the [`Surface`] value and is filled once; a copy
/// starts an empty one and an edit through `&mut Surface` replaces it. The curves are a
/// function of the surface value and the key, so a hit gives what a fresh build gives,
/// and the curves carry their own curve cache memos, so their caches are built once
/// too. Lent by reference: the check only reads the curves. One entry per live surface,
/// freed with it; no `unsafe`, and the surface stays `Send`. The entry is boxed so the
/// memo adds only a small cell, not the whole entry, to every `Surface` value.
///
/// Its second cell keeps the digest of the surface's exact net
/// ([`Surface::exact_net_digest`]) under the same rules: filled once, empty in a copy,
/// replaced by an edit. (It lives here, not in a field of its own, so the surface's `Debug`
/// text, which some goldens hash, stays as it was.)
#[derive(Default)]
pub struct BoundaryMemo(
    pub OnceLock<Box<BoundaryMemoEntry>>,
    pub OnceLock<crate::geom::content::ContentId>,
);

impl core::fmt::Debug for BoundaryMemo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // the memo is not part of the surface's observable state
        f.write_str("BoundaryMemo")
    }
}

impl BoundaryMemo {
    /// An empty memo.
    pub const fn new() -> Self {
        Self(OnceLock::new(), OnceLock::new())
    }
}

// ---- SmSurface members ------------------------------------------------------------------------

// A common ruling can pass both the curvature and binormal tests even
// when the profiles separate across the overlap. Only use the generator
// proof on the domain it covers.
pub fn extrusions_touch_only_at_boundary(a: &Surface, b: &Surface, tol: f64) -> bool {
    let (SurfaceKind::SurfOfExtrusion(a), SurfaceKind::SurfOfExtrusion(b)) = (a.kind(), b.kind())
    else {
        return false;
    };
    let ((Some(c), ea), (Some(d), eb)) = (a.canonical(), b.canonical()) else {
        return false;
    };
    a.step_uv_domain().u_interval() == c.natural_interval()
        && b.step_uv_domain().u_interval() == d.natural_interval()
        && crate::surface::bspline_coincide::extrusion::tangent_end(c, ea, d, eb, tol).is_some()
}

/// A regular cone's rulings preclude a shared open patch with a torus. This also covers
/// cylinders: their rulings are parallel to the axis. For a cone, the direction of each
/// ruling has a unit axial component and a radial component in the placement's XY plane.
/// Outward-rounded determinants certify that neither placement collapses its surface.
///
/// In the torus frame the ruling is still a line `P + t D` with `D != 0`.
/// Substitution into the torus implicit equation leaves `|D|^4` as the coefficient
/// of `t^4`. The coefficient stays positive when the contact has matching curvatures,
/// so no interval of a ruling lies on the torus.
pub fn cone_and_torus_are_distinct(a: &Surface, b: &Surface) -> bool {
    let ((SurfaceKind::Cone(cone), SurfaceKind::Torus(torus))
    | (SurfaceKind::Torus(torus), SurfaceKind::Cone(cone))) = (a.kind(), b.kind())
    else {
        return false;
    };
    if !(cone.rev.planar_generator && torus.base.planar_generator) {
        return false;
    }
    let enclosed = |v: Vec3| [v.x, v.y, v.z].map(Ivl::from);
    [&cone.rev.position, &torus.base.position]
        .into_iter()
        .all(|frame| {
            let normal = cross(enclosed(frame.x_axis()), enclosed(frame.y_axis()));
            let determinant = dot(normal, enclosed(frame.z_axis()));
            determinant.is_finite() && determinant.mig() > 0.0
        })
}

/// Methods of [`Revolved`] that need more than its own crate has.
pub trait RevolvedInGeometry6Part2: Sized {
    fn cone(c: &crate::surface::cone::p1::Cone) -> Self;
}

impl RevolvedInGeometry6Part2 for Revolved {
    /// The cone's axis, radius and slope.
    fn cone(c: &crate::surface::cone::p1::Cone) -> Self {
        Self {
            origin: c.rev.position.origin(),
            axis: Some(c.rev.position.z_axis()),
            radius: c.base_radius(),
            slope: c.tan_semi_angle(),
        }
    }
}

impl Surface {

    /// Not upstream (WR-755): whether two quadrics of one kind (cone and cylinder, sphere,
    /// torus) are the same surface within `tol_3d` inside the box `region`, decided from
    /// their definitions, not by sampling. `None` for any other pair: two planes (their
    /// gap is measured by the plane's own check), a kind with no definition to compare,
    /// and two different kinds. Different kinds are never one surface, but where they
    /// touch tangentially they can stay within `tol_3d` of each other over a patch (a
    /// sphere cap thinner than the tolerance on a plane, #2412), which a comparison of
    /// definitions cannot see.
    ///
    /// - Cone (a cylinder is a cone of semi-angle 0): coaxial lines within `tol_3d` at the
    ///   box's diagonal away (parallel in either sense), and radii that differ by at most
    ///   `tol_3d` at both ends of the box along the axis (a radius is linear in the height).
    ///   Both nappes are one surface, so the radius and slope may both flip sign.
    /// - Sphere: centres and radii within `tol_3d`.
    /// - Torus: coaxial, centres and both radii within `tol_3d`. A torus whose major
    ///   radius is within `tol_3d` of 0 is the sphere of its minor radius and is
    ///   compared with spheres as such.
    ///
    /// Two cones, or two spheres, that fail that comparison are still the same surface
    /// inside `region` when an enclosed bound on their separation over the parts of
    /// `region` that may hold them keeps them within `tol_3d` there (not upstream): two arcs drawn through the same end points about centres a little apart
    /// (cylinders whose axes part by 8.4e-5) stay within 1e-10 of each other over the
    /// sliver they share, though not over their whole circles.
    #[must_use]
    pub fn same_analytic_surface(
        &self,
        other: &Self,
        tol_3d: f64,
        region: &Extent3d,
    ) -> Option<bool> {
        let tol = tol_3d.abs();
        let reach = region.size().length();
        // The sphere a surface is, as (centre, radius): a sphere, or a torus with no hole.
        let ball = |s: &Self| match s.kind() {
            SurfaceKind::Sphere(p) => Some((p.base.position.origin(), p.radius)),
            SurfaceKind::Torus(t) if t.major_radius.abs() <= tol => {
                Some((t.base.position.origin(), t.minor_radius))
            }
            _ => None,
        };
        match (self.kind(), other.kind()) {
            (SurfaceKind::Cone(a), SurfaceKind::Cone(b)) => {
                let agree = coaxial_cones_agree(
                    (&a.rev.position, a.base_radius(), a.tan_semi_angle()),
                    (&b.rev.position, b.base_radius(), b.tan_semi_angle()),
                    tol,
                    region,
                );
                Some(
                    agree == Some(true)
                        || revolved_within(Revolved::cone(a), Revolved::cone(b), tol, region),
                )
            }
            (SurfaceKind::Torus(a), SurfaceKind::Torus(b)) => {
                if a.major_radius.abs() <= tol || b.major_radius.abs() <= tol {
                    return Some(
                        ball(self)
                            .zip(ball(other))
                            .is_some_and(|(x, y)| balls_agree(x, y, tol)),
                    );
                }
                Some(tori_agree(
                    (&a.base.position, a.major_radius, a.minor_radius),
                    (&b.base.position, b.major_radius, b.minor_radius),
                    tol,
                    reach,
                ))
            }
            // A sphere against a sphere or a hole-less torus; any other pair is left to the
            // caller.
            _ => ball(self).zip(ball(other)).map(|(x, y)| {
                balls_agree(x, y, tol)
                    || revolved_within(Revolved::ball(x), Revolved::ball(y), tol, region)
            }),
        }
    }

    /// Not upstream: whether `other` is of another kind than this surface among plane, cone
    /// (a cylinder is a cone of semi-angle 0), sphere and torus. Two such surfaces share no
    /// region: where they touch tangentially they part as the square of the distance from
    /// the contact, and they count as one only over a patch on which they stay within the
    /// tolerance (a sphere cap thinner than it on a plane), which is a distance for the
    /// caller to measure, never a property of their directions at the contact. `false` for
    /// two surfaces of one kind ([`Surface::same_analytic_surface`] compares those), for a
    /// kind with no definition to compare, and for a sphere against a torus (a torus with no
    /// hole is a sphere).
    #[must_use]
    pub fn is_other_analytic_kind(&self, other: &Self) -> bool {
        // plane, cone, then the two a torus with no hole joins
        let rank = |s: &Self| match s.kind() {
            SurfaceKind::Plane(_) => Some(0_u8),
            SurfaceKind::Cone(_) => Some(1),
            SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => Some(2),
            _ => None,
        };
        rank(self).zip(rank(other)).is_some_and(|(a, b)| a != b)
    }
}

/// `SM_CURVE_ENABLE_OUTOFBOUNDS` for the B-spline part of `curve` (kept for the rest
/// of the scope upstream; this copy of the curve is local).
pub fn enable_out_of_bounds(curve: &mut Curve) {
    match curve.kind_mut() {
        CurveKind::BSpline(c) => c.set_out_of_bounds_enabled(true),
        CurveKind::Line(c) => c.base_mut().set_out_of_bounds_enabled(true),
        CurveKind::Ellipse(c) => c.base_mut().set_out_of_bounds_enabled(true),
        CurveKind::Hyperbola(c) => c.base_mut().set_out_of_bounds_enabled(true),
        CurveKind::Parabola(c) => c.base_mut().set_out_of_bounds_enabled(true),
        _ => {}
    }
}
