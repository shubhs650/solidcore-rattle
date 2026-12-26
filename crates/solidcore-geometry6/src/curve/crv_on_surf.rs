// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_on_surf` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::crv_on_surf::*;

use std::sync::{Mutex, MutexGuard, PoisonError};

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::knots_ignoring_status;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::KnotsWithStatus;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p5::CurveMemoKey;
use crate::curve::curve::p6::CurveHandle;
use crate::curve::curve::p6::DroppedPoint;
use crate::curve::curve_cache::CurveCache;
use crate::curve::line::Line;
use crate::curve::tangent_field::{TangentFieldCurve, TangentFieldMembers};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_same;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType};

/// A curve on a surface (`SmCrvOnSurf`): `C(t) = S(uv(t))` for a 2D parameter-space
/// curve `uv` and a surface `S`. Its "knots" are the UV curve's knots plus the
/// parameters where it crosses the surface's knot lines (cached once computed); a
/// B-spline approximation of the 3D curve is cached on demand.
#[derive(Debug)]
pub struct CrvOnSurf {
    /// `m_pUVCurve`: the parameter-space curve (image dimension 2).
    pub uv_curve: Box<Curve>,
    /// `m_pSurface`: the base surface.
    pub surface: Box<Surface>,
    /// `m_vUVDomain`: the domain of interest on the surface.
    pub uv_domain: Extent2d,
    /// `m_bNeedBreaks`, `m_vBreaks`: mutable even in upstream's const queries (a
    /// [`Mutex`] rather than a `RefCell`, so that the curve stays `Sync` and a B-rep
    /// can share its edge arenas through an `Arc` while staying `Send`).
    pub break_cache: Mutex<BreakCache>,
    /// `m_lOwnerFlag`: 0 shares both parts, 1 owns (a copy of) the curve, 2 owns copies
    /// of both, 3 owns both originals.
    pub owner_flag: u64,
    /// Whether upstream's UV curve and surface name this object as their owner
    /// (`GetOwner() == this`): the constructor links what owner flags 1..3 / 2..3 own
    /// and the copy constructor what it copies; the UV-line constructor, `SetUVCurve`
    /// (for the new curve) and `ReadFromDB` link nothing.
    pub owner_links: (bool, bool),
    /// `m_pBSApproxCurve`, `m_dMaxGap3d`, `m_bParametrizationMatches`: mutable even
    /// in upstream's const queries, as `break_cache`.
    pub approx_cache: Mutex<ApproxCache>,
    /// The curve cache of the base-class drop's global solve, kept on this object as
    /// upstream's `SmCacheMgr` keeps one per curve (not a field upstream), with the
    /// kernel state it was built under (`CurveMemoKey::of_kernel`). A copy starts
    /// without one; every edit of the curve drops it.
    pub curve_cache: Mutex<Option<(CurveMemoKey, CurveCache<CurveHandle>)>>,
}

/// An exact copy as a separate curve (the [`Curve`] copy constructor's): as upstream's
/// copy constructor, which deep-copies the surface when the curve owns its UV curve or
/// surface (owner flags 1 to 3), the copy's surface then gets its own NURB cells; with
/// flag 0 both curves name the same surface upstream and the cells stay shared. The
/// cached approximation is copied with the copy constructor's knot fix-up
/// (`m_pBSApproxCurve->Copy()`).
impl Clone for CrvOnSurf {
    fn clone(&self) -> Self {
        let mut c = self.clone_exact_shared();
        if matches!(self.owner_flag, 1..=3) {
            c.surface.detach_nurb_cells();
        }
        // the copy constructor's SetOwner of what it copies
        let owns_curve = matches!(self.owner_flag, 1..=3);
        c.owner_links = (owns_curve, owns_curve);
        let approx = c.approx_cache_mut();
        if let Some(bs) = approx.bs_approx.take() {
            approx.bs_approx = Some(Box::new(bs.copy()));
        }
        c
    }
}

impl CrvOnSurf {
    /// An exact copy that stands for this curve (an evaluation copy): the surface
    /// shares its NURB cells with this curve's surface.
    pub fn clone_exact_shared(&self) -> Self {
        // All factories and replacement paths validate the complete graph first.
        Self {
            uv_curve: Box::new(self.uv_curve.clone_exact_bounded()),
            surface: Box::new(self.surface.clone_exact_bounded()),
            uv_domain: self.uv_domain,
            break_cache: Mutex::new(self.lock_break_cache().clone()),
            owner_flag: self.owner_flag,
            owner_links: self.owner_links,
            approx_cache: Mutex::new(self.lock_approx_cache().clone_exact()),
            curve_cache: Mutex::new(None),
        }
    }
}

impl CrvOnSurf {
    /// An exact evaluation copy retaining both NURBS objects and all cache flags.
    /// `depth` is the UV curve's depth in the shared `MAX_GEOMETRY_NESTING` (32)
    /// geometry traversal.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            uv_curve: Box::new(self.uv_curve.clone_for_evaluation_depth(depth)?),
            surface: Box::new(self.surface.clone_exact_bounded()),
            uv_domain: self.uv_domain,
            break_cache: Mutex::new(self.lock_break_cache().clone()),
            owner_flag: self.owner_flag,
            owner_links: self.owner_links,
            approx_cache: Mutex::new(self.lock_approx_cache().clone_exact()),
            curve_cache: Mutex::new(None),
        })
    }

    /// The break cache, locked only for the access (a poisoned lock is recovered: the
    /// cache is written whole).
    pub fn lock_break_cache(&self) -> MutexGuard<'_, BreakCache> {
        self.break_cache
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// The approximation cache, locked only for the access (as the break cache).
    pub fn lock_approx_cache(&self) -> MutexGuard<'_, ApproxCache> {
        self.approx_cache
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }

    pub fn approx_cache_mut(&mut self) -> &mut ApproxCache {
        self.approx_cache
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner)
    }

    pub fn curve_cache_mut(&mut self) -> &mut Option<(CurveMemoKey, CurveCache<CurveHandle>)> {
        self.curve_cache
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner)
    }

    /// Takes the break and approximation caches of `copy`, an exact copy of this curve
    /// that a const query ran on: upstream's const queries write them on the curve
    /// itself. The curve cache lent to the copy ([`Self::drop_point_ref_as`]) comes back
    /// with them.
    pub fn keep_caches_of(&self, copy: Self) {
        *self.lock_break_cache() = copy
            .break_cache
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner);
        *self.lock_approx_cache() = copy
            .approx_cache
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner);
        if let Some(kept) = copy
            .curve_cache
            .into_inner()
            .unwrap_or_else(PoisonError::into_inner)
        {
            *self
                .curve_cache
                .lock()
                .unwrap_or_else(PoisonError::into_inner) = Some(kept);
        }
    }

    /// `SmCrvOnSurf_TYPE` (`CURV_BASE_TYPE + 48`).
    pub const TYPE: i64 = CRV_ON_SURF_TYPE;

    /// The empty object of `ReadFromDB` (`SmCrvOnSurf()`), on the given parts.
    pub fn bare(uv_curve: Curve, surface: Surface, owner_flag: u64) -> Result<Self> {
        Surface::check_curve_evaluation_copy_depth(&uv_curve, 1)?;
        surface.check_evaluation_copy_depth(1)?;
        Ok(Self {
            uv_curve: Box::new(uv_curve),
            surface: Box::new(surface),
            uv_domain: Extent2d::new(),
            break_cache: Mutex::new(BreakCache {
                need_breaks: true,
                breaks: Vec::new(),
            }),
            owner_flag,
            owner_links: (false, false),
            approx_cache: Mutex::new(ApproxCache {
                bs_approx: None,
                max_gap_3d: BIG_DOUBLE,
                parametrization_matches: false,
            }),
            curve_cache: Mutex::new(None),
        })
    }

    /// An empty object as `ReadFromDB` makes before reading (`SmCrvOnSurf()`), on the
    /// given parts: owner flag 0, the "inside out" domain, no caches.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if the complete geometry would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    pub fn empty(uv_curve: Curve, surface: Surface) -> Result<Self> {
        Self::bare(uv_curve, surface, 0)
    }

    // ---- simple access --------------------------------------------------------------

    /// The parameter-space curve (`GetUVCurve`).
    #[must_use]
    pub fn uv_curve(&self) -> &Curve {
        &self.uv_curve
    }

    /// Mutable parameter curve for faithful in-place B-spline base editing.
    pub fn uv_curve_mut(&mut self) -> &mut Curve {
        *self.curve_cache_mut() = None;
        &mut self.uv_curve
    }

    /// The base surface (`GetBaseSurface`).
    #[must_use]
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The domain of interest on the surface (`GetUVDomain`).
    #[must_use]
    pub const fn uv_domain(&self) -> &Extent2d {
        &self.uv_domain
    }

    /// Whether the UV curve and the surface name this object as their owner
    /// (`GetOwner() == this`; see the `owner_links` field).
    #[must_use]
    pub const fn owner_links(&self) -> (bool, bool) {
        self.owner_links
    }

    /// The owner flag (`m_lOwnerFlag`).
    #[must_use]
    pub const fn owner_flag(&self) -> u64 {
        self.owner_flag
    }

    /// Whether the break cache still has to be computed (`m_bNeedBreaks`).
    #[must_use]
    pub fn need_breaks(&self) -> bool {
        self.lock_break_cache().need_breaks
    }

    /// A snapshot of the cached breaks (`m_vBreaks`). Returning owned values keeps
    /// callers from holding a cache borrow across a knot query.
    #[must_use]
    pub fn breaks(&self) -> Vec<f64> {
        self.lock_break_cache().breaks.clone()
    }

    /// Loads the break cache (`m_bNeedBreaks`, `m_vBreaks`), as `ReadFromDB` does.
    pub fn set_breaks_cache(&mut self, need_breaks: bool, breaks: Vec<f64>) {
        // the knots the curve cache was built over may change
        let cache = self.lock_break_cache();
        let same = cache.need_breaks == need_breaks && cache.breaks == breaks;
        drop(cache);
        if !same {
            *self.curve_cache_mut() = None;
        }
        *self
            .break_cache
            .get_mut()
            .unwrap_or_else(PoisonError::into_inner) = BreakCache {
            need_breaks,
            breaks,
        };
    }

    /// An exact copy of the cached B-spline approximation (`m_pBSApproxCurve`), if any.
    #[must_use]
    pub fn bs_approx(&self) -> Option<BSplineCurve> {
        self.lock_approx_cache()
            .bs_approx
            .as_deref()
            .map(BSplineCurve::clone_exact)
    }

    /// The approximation's largest sampled deviation (`GetBSApproxMaxGap3d`).
    #[must_use]
    pub fn bs_approx_max_gap_3d(&self) -> f64 {
        self.lock_approx_cache().max_gap_3d
    }

    /// Whether the approximation was made matching the parameterisation
    /// (`m_bParametrizationMatches`).
    #[must_use]
    pub fn parametrization_matches(&self) -> bool {
        self.lock_approx_cache().parametrization_matches
    }

    /// Replaces the UV curve (`SetUVCurve`); the caches are kept, as upstream.
    ///
    /// # Errors
    ///
    /// `InvalidInput` if the replacement would nest deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING); leaves
    /// the curve and its caches unchanged on failure.
    pub fn set_uv_curve(&mut self, uv_curve: Curve) -> Result<()> {
        Surface::check_curve_evaluation_copy_depth(&uv_curve, 1)?;
        *self.uv_curve = uv_curve;
        *self.curve_cache_mut() = None;
        // (no SetOwner of the new curve)
        self.owner_links.0 = false;
        Ok(())
    }

    /// `IsAnalytic`: never.
    #[must_use]
    pub const fn is_analytic(&self) -> bool {
        false
    }

    /// `IsBounded`: the UV curve's.
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.uv_curve.is_bounded()
    }

    /// `GetNaturalInterval`: the UV curve's.
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        self.uv_curve.natural_interval()
    }

    /// Image-space dimension (`GetDim`): always 3.
    #[must_use]
    pub const fn dim(&self) -> u64 {
        3
    }

    /// `GetDegree` (not overridden: the `SmCurve` default, 3).
    #[must_use]
    pub const fn degree(&self) -> usize {
        3
    }

    /// `GetType`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `GetTypeString`.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmCrvOnSurf_TYPE"
    }

    /// `GetClassString`.
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmCrvOnSurf"
    }

    /// `IsKindOf`: `SmCrvOnSurf_TYPE` or a base type.
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || curve_is_kind_of(t)
    }

    /// `operator==`: equal UV curves, equal surfaces and the same domains (each within
    /// its scaled zero) (`SmCurve::operator==` holds: same type, dimension 3).
    ///
    /// # Errors
    ///
    /// Those of the UV curve comparison.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // check equivalence of these objects
        let mut rtn = true;
        rtn &= self.uv_curve.approx_eq(k, &other.uv_curve)?;
        rtn &= self.surface.approx_eq(k, &other.surface)?;
        rtn &= self.uv_domain.are_same(&other.uv_domain);
        Ok(rtn)
    }

    // ---- the B-spline approximation -------------------------------------------------

    /// A [`Curve`] wrapping a copy of this object (upstream's `this` for the base-class
    /// calls): the curve on surface itself, or (`derived`) the `SmTangentField` this
    /// object is the base of, so that the virtual calls reach the derived overrides.
    pub fn as_curve(&self, derived: Option<TangentFieldMembers>) -> Curve {
        match derived {
            None => Curve::from(self.clone()),
            Some(m) => Curve::from(TangentFieldCurve::from_parts(self.clone(), m)),
        }
    }
}
