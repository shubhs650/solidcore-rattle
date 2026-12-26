// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::surface::p1::*;
pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::a_object::{CacheId, ObjectCacheType};
use crate::geom::assert_array::labels::FACE_TYPE;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{directional_derivs, vec_lin_comb_two_vectors};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{Branch, GlobalSolver, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue};
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{
    is_zero_to_tol, scaled_zero2, tol3d, zone_tol_3d as kernel_zone_tol_3d, ScaledZero,
    SmallTopoType, ANG_TOL_RAD,
};
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use std::borrow::Cow;

#[cfg(feature = "test-support")]
use crate::math::EFF_ZERO_DEG;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::certificate::axis_foot;
use crate::nurbs::certificate::Collapse;
use crate::nurbs::certificate::OnCircle;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::plane::Plane;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{
    SolveModes, SurfaceCache, SurfaceCacheOptions, SurfaceCacheState,
};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

use super::p2::check_geometry_nesting;
use super::p2::cs_are_perpen_disjoint;
use super::p2::evaluate_geometric;
use super::p2::original_surface;
use super::p2::DropCurveFail;
use super::p2::NestedGeometry;
use super::p2::STEP_SURFACE_TYPE;
use super::p2::SURF_OF_EXTRUSION_TYPE;
use super::p2::SURF_OF_REVOLUTION_TYPE;
use super::{Surface, SurfaceContinuities, SurfaceKind};

// ---- SmSTEPSurface --------------------------------------------------------------------

/// A surface evaluated in the STEP parameterisation of another surface
/// (`SmSTEPSurface`): its domain is the base surface's STEP domain and its
/// evaluations are the base surface's `EvaluateSTEP` / `EvaluateSTEPPoint`.
#[derive(Debug, Clone)]
pub struct StepSurface {
    /// `m_pSurface`: the base surface (`None` after the empty constructor).
    surface: Option<Box<Surface>>,
    /// `m_bOwnsSurface`.
    owns_surface: bool,
}

impl StepSurface {
    /// A bounded, exact evaluation copy; the nesting limit is checked by Surface.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        let surface = self
            .surface
            .as_deref()
            .map(|s| s.clone_for_evaluation_depth(depth).map(Box::new))
            .transpose()?;
        Ok(Self {
            surface,
            owns_surface: self.owns_surface,
        })
    }

    /// Exact evaluation copy; the caller validates the complete geometry graph first.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            surface: self
                .surface
                .as_deref()
                .map(|s| Box::new(s.clone_exact_bounded())),
            owns_surface: self.owns_surface,
        }
    }

    /// The base surface, mutable, for [`Surface::detach_nurb_cells`].
    pub(crate) fn nested_surfaces_mut(&mut self) -> Vec<&mut Surface> {
        self.surface.as_deref_mut().into_iter().collect()
    }

    /// `GetTypeString()`.
    pub const TYPE_STRING: &'static str = "SmSTEPSurface_TYPE";
    /// `GetClassString()`.
    pub const CLASS_STRING: &'static str = "SmSTEPSurface";

    /// `SmSTEPSurface(rSurface, bOwnsSurface)`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `surface` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    pub fn new(surface: Surface, owns_surface: bool) -> Result<Self> {
        check_geometry_nesting(
            NestedGeometry::Surface(&surface),
            1,
            "surface::surface::p1::StepSurface::new",
        )?;
        Ok(Self {
            surface: Some(Box::new(surface)),
            owns_surface,
        })
    }

    /// The empty constructor for I/O (`SmSTEPSurface()`): no base surface.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            surface: None,
            owns_surface: false,
        }
    }

    /// The base surface (`m_pSurface`).
    #[must_use]
    pub fn surface(&self) -> Option<&Surface> {
        self.surface.as_deref()
    }

    /// `m_bOwnsSurface`.
    #[must_use]
    pub const fn owns_surface(&self) -> bool {
        self.owns_surface
    }

    /// The base surface, or `InvalidInput` where upstream dereferences a null
    /// `m_pSurface`.
    pub fn base(&self) -> Result<&Surface> {
        self.surface.as_deref().ok_or(SolidError::invalid_input(
            OP_STEP,
            "STEP surface without base surface",
        ))
    }

    /// `GetType()`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        STEP_SURFACE_TYPE
    }

    /// `GetTypeString()`.
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        Self::TYPE_STRING
    }

    /// `GetClassString()`.
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        Self::CLASS_STRING
    }

    /// `IsKindOf`: `SmSTEPSurface_TYPE` or a base type of `SmSurface`.
    #[must_use]
    pub const fn is_kind_of(t: i64) -> bool {
        t == STEP_SURFACE_TYPE || super::p2::is_kind_of(t)
    }

    /// The base surface's STEP domain (`GetNaturalUVDomain`; an uninitialised domain
    /// without base surface).
    #[must_use]
    pub fn natural_uv_domain(&self) -> Extent2d {
        self.surface
            .as_deref()
            .map_or_else(Extent2d::new, Surface::step_uv_domain)
    }

    /// The base surface's STEP domain (`GetDomainWithContinuity`: the continuity, the
    /// point and the vector are not used).
    ///
    /// # Errors
    ///
    /// `InvalidInput` without base surface.
    pub fn domain_with_continuity(&self) -> Result<Extent2d> {
        Ok(self.base()?.step_uv_domain())
    }

    /// `operator==`: the same type (`SmSurface::operator==`) and equal base
    /// surfaces (both missing, or equal by their `operator==`).
    ///
    /// # Errors
    ///
    /// Those of the base surfaces' [`Surface::approx_eq`].
    pub fn approx_eq(&self, k: &Kernel, other: &Surface) -> Result<bool> {
        let SurfaceKind::Step(o) = other.kind() else {
            // first check the base: a different type
            return Ok(false);
        };
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(o)) {
            return Ok(true);
        }

        // check equivalence of these objects
        match (self.surface.as_deref(), o.surface.as_deref()) {
            (None, None) => Ok(true),
            (Some(a), Some(b)) => Ok(core::ptr::eq(core::ptr::from_ref(a), core::ptr::from_ref(b)) || a.approx_eq(k, b)?),
            _ => Ok(false),
        }
    }

    /// `SetContext`: nothing to set (the kernel is passed to the calls that need it).
    pub const fn set_context(&mut self) {}

    /// `WriteToDB`, the record [`StepSurface::read_from_db`] reads: the base surface's
    /// type header and record, as a surface nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for the empty surface (upstream dereferences its
    /// null base); those of [`write_surface_at`] for the base.
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let base = self.surface.as_deref().ok_or_else(|| {
            SolidError::invalid_input(OP_STEP, "STEP surface without a base surface")
        })?;

        // base surface
        if db.file_type() == FileType::Ascii {
            db.out_str(" SmSTEPSurface->baseSurface \n");
        }
        db.write_type(base.type_code(), None);
        write_surface_at(base, db, version, depth + 1)
    }
}

/// The tree step of `CacheMakeOrValidate(SM_OC_TRIMSRF, ..)` on a cache the port has
/// just made: `build` builds the tree unless the context is doing a Boolean operation,
/// which delays it until the first `GetTree`. Nothing else decides it: in particular
/// not whether a cache of the surface was made before.
pub fn trim_srf_cache_tree<O: Copy + PartialEq>(
    k: &Kernel,
    cache: &mut TrimSrfCache<O>,
    build: impl FnOnce(&mut TrimSrfCache<O>) -> Result<()>,
) -> Result<()> {
    // when we are not doing a boolean operation
    //  - during a boolean operation delay surface cache tree construction
    //    until some function calls SmSurfaceCache::GetTree()
    if k.context.doing_boolean() {
        Ok(())
    } else {
        // build the surface subdivision tree annotated with UVTrimBoundary
        // classifications
        build(cache)
    }
}

/// A surface's cache handed to a solve that reads it
/// ([`SurfaceSolveContext::lend_surface_cache`]).
#[allow(clippy::large_enum_variant)] // the owned cache moves by value, as `build_surface_cache` returns it
pub enum LentSurfaceCache<O: Copy + PartialEq> {
    /// A cache this solve owns, as [`SurfaceSolveContext::build_surface_cache`]
    /// returns it.
    Owned(SurfaceCache<O>),
    /// The one copy of a context's kept cache that the context hands to each reader in
    /// turn: it has its tree, and reading it leaves it as it was
    /// ([`SurfaceCache::reads_leave_unchanged`]), so each reader reads what a copy of
    /// its own would hold.
    Shared(std::sync::Arc<SurfaceCache<O>>),
}

impl<O: Copy + PartialEq> core::ops::Deref for LentSurfaceCache<O> {
    type Target = SurfaceCache<O>;

    fn deref(&self) -> &SurfaceCache<O> {
        match self {
            Self::Owned(cache) => cache,
            Self::Shared(cache) => cache,
        }
    }
}

// ---- the SmSurface members of this unit ---------------------------------------------------

impl Surface {
    /// `SmSurface::operator==`: the same object or the same type.
    #[must_use]
    pub fn base_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // when objects are equivalent
        self.type_code() == other.type_code()
    }

    /// The virtual `operator==`: [`Surface::base_eq`], then the kind's members.
    ///
    /// # Errors
    ///
    /// Those of the kinds' comparisons.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }
        match (self.kind(), other.kind()) {
            (SurfaceKind::CurveBounded(s), _) => s.approx_eq(k, other),
            (SurfaceKind::Step(s), _) => s.approx_eq(k, other),
            (SurfaceKind::OffsetSurface(s), _) => s.approx_eq(k, other),
            // SmBSplineSurface::operator==: SmSurface::operator== first
            (SurfaceKind::BSpline(a), SurfaceKind::BSpline(b)) => Ok(a.approx_eq(b)),
            // the fork's SmBallPatch::operator== (f8e6709): the net's, then the sphere
            (SurfaceKind::BallPatch(a), SurfaceKind::BallPatch(b)) => Ok(a.approx_eq(b)),
            // SmPlane::operator==: SmBSplineSurface::operator== first
            (SurfaceKind::Plane(a), SurfaceKind::Plane(b)) => Ok(a.approx_eq(b)),
            (SurfaceKind::Cone(a), SurfaceKind::Cone(b)) => Ok(a.approx_eq(b)),
            (SurfaceKind::SurfOfRevolution(a), SurfaceKind::SurfOfRevolution(b)) => {
                a.approx_eq(k, b)
            }
            (SurfaceKind::SurfOfExtrusion(a), SurfaceKind::SurfOfExtrusion(b)) => a.approx_eq(k, b),
            (SurfaceKind::SrfInVolume(a), SurfaceKind::SrfInVolume(b)) => a.approx_eq(k, b),
            (SurfaceKind::Sphere(a), SurfaceKind::Sphere(b)) => Ok(a.approx_eq(b)),
            (SurfaceKind::Torus(a), SurfaceKind::Torus(b)) => Ok(a.approx_eq(b)),
            _ => Ok(false),
        }
    }

    /// Sets the owner and returns the previous one (`SetOwner`). A different owner
    /// drops the cached face tolerance ([`Surface::owner_zone_tol_3d`]): the B-rep
    /// records the new face's ([`Surface::set_owner_zone_tol_3d`]).
    pub fn set_owner(&mut self, new_owner: Option<ObjectRef>) -> Option<ObjectRef> {
        // (notify when pNewOwner is NULL or a Face: the object layer's notify)
        let old = core::mem::replace(self.owner_mut(), new_owner);
        if old == new_owner {
            // the bases this surface owns reach the face through it
            self.update_owned_bases();
        } else {
            // (also passes the face down to the bases this surface owns)
            self.set_owner_zone_tol_3d(None);
        }
        old
    }

    /// The face whose shape this surface defines (`GetFace`): the owner when it is a
    /// face; for a surface owner (the base of an owning `SmOffsetSurface`) the face that
    /// owner's own owner chain reaches, which the owning surface hands down (it holds
    /// this surface by value, see [`Surface::set_owner`]); `None` without owner or for a
    /// curve owner.
    ///
    /// # Errors
    ///
    /// None at present (kept fallible for the owner kinds still to come).
    pub fn face(&self) -> Result<Option<ObjectRef>> {
        // when the surface has an owner
        let Some(owner) = self.owner() else {
            return Ok(None);
        };
        // When surface defines a face's or a CFace's shape
        if owner.type_code == FACE_TYPE {
            return Ok(Some(owner));
        }
        // GenSurface owners can be another Surface (SmSrfInVolume, SmOffsetSurface -
        // continue looking for a Face owner) or a Curve (stop looking)
        if is_surface_type(owner.type_code) {
            // the owning surface holds this one by value and keeps the face its own
            // owner chain reaches here
            return Ok(self.owner_chain_face());
        }
        Ok(None)
    }

    /// Whether the surface is one of the supported analytic kinds: a plane, a surface
    /// of extrusion or of revolution (`IsAnalytic`).
    ///
    /// # Errors
    ///
    /// Those of [`Surface::is_kind_of`].
    pub fn is_analytic(&self) -> Result<bool> {
        Ok(self.is_kind_of(super::p2::PLANE_TYPE)?
            || self.is_kind_of(SURF_OF_EXTRUSION_TYPE)?
            || self.is_kind_of(SURF_OF_REVOLUTION_TYPE)?)
    }
}

/// `sm_IsPointValid`: whether a potential solution at `uv` should be kept: always
/// unless the tree (owner kind `owner`) is a surface cache's, then the cache's point
/// test.
pub fn is_point_valid<O: Copy + PartialEq>(
    owner: Option<TreeOwner>,
    cache: &SurfaceCache<O>,
    uv: Point2,
) -> Result<bool> {
    // keep all points when SurfaceNode has no trim boundaries
    if !is_surface_cache_owner(owner) {
        return Ok(true);
    }
    cache.point_test(uv)
}

/// `sm_IsNodeValid`: false only when `node` of a surface cache's tree (owner kind
/// `owner`) is classified outside its face while the solve's point testing (`modes`)
/// is on and the cache is current.
///
/// # Errors
///
/// `InvalidInput` for a node without surface data where the class is read (upstream
/// reads the data pointer as an `SmBezierAux2d`).
pub fn is_node_valid<O: Copy + PartialEq>(
    owner: Option<TreeOwner>,
    cache: &SurfaceCache<O>,
    modes: SolveModes,
    node: &TreeNode<O>,
) -> Result<bool> {
    // no work - TreeNode is not part of a SurfaceCache (signals)
    if !is_surface_cache_owner(owner) {
        return Ok(true);
    }

    // when testing is off or cache is not current
    if !modes.point_test_enabled || cache.face_was_modified || !cache.have_t_surface_cache {
        // return TRUE so this node won't be culled
        return Ok(true);
    }
    // return FALSE = outside face, TRUE = in/on face
    match &node.data {
        NodeData::Surface(aux) => Ok(aux.node_class != NodeClass::Outside),
        _ => Err(SolidError::invalid_input(
            "surface::surface::p1::is_node_valid",
            "surface cache node without surface data",
        )),
    }
}

/// Whether the surface tree node `node` lies wholly inside its face (not upstream): its
/// trim classification is inside, or no point can be rejected by the face (a tree no
/// surface cache owns, the solve's point test, `modes`, off, or a trimmed cache whose
/// surface has no face: it keeps every point whatever built it,
/// [`SurfaceCache::point_test_with_under`]). Otherwise a cache that is not current
/// classifies no node while the face's point test still filters points, so its nodes are
/// not inside.
/// [`is_node_valid`] keeps a node on the face's border too; this tells the two apart for
/// the certified line pass, whose component in a border node may straddle the trim.
///
/// # Errors
///
/// A surface cache node without surface data.
pub fn is_node_inside<O: Copy + PartialEq>(
    owner: Option<TreeOwner>,
    cache: &SurfaceCache<O>,
    modes: SolveModes,
    node: &TreeNode<O>,
) -> Result<bool> {
    if !is_surface_cache_owner(owner) || !modes.point_test_enabled {
        return Ok(true);
    }
    // (no face, so no trim to straddle; a face the cache cannot name stays undecided)
    if cache.trimmed_dispatch && matches!(cache.face(), Ok(None)) {
        return Ok(true);
    }
    if cache.face_was_modified || !cache.have_t_surface_cache {
        return Ok(false);
    }
    match &node.data {
        NodeData::Surface(aux) => Ok(aux.node_class == NodeClass::Inside),
        _ => Err(SolidError::invalid_input(
            "surface::surface::p1::is_node_inside",
            "surface cache node without surface data",
        )),
    }
}

/// Whether `gen` is a circle: an ellipse of the circle class whose radii are equal (exactly:
/// a circle-class ellipse whose radii differ is bounded as a NURB).
pub fn is_exact_circle(gen: &Curve) -> bool {
    matches!(gen.kind(), CurveKind::Ellipse(e) if e.is_circle_class() && e.x_radius() == e.y_radius())
}
