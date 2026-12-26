// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::offset_surface::*;

use crate::math::det;
use core::f64::consts::PI;
use core::ptr;
use core::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::curve::curve::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{are_same, is_zero};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{min3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_adv::p1::{eval_pt_derivs_unbounded, UnboundedExtension};
use crate::nurbs::srf_adv::p3::ExtendContinuity;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p2::check_geometry_nesting;
use crate::surface::surface::p2::is_kind_of as surface_is_kind_of;
use crate::surface::surface::p2::NestedGeometry;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p2::OFFSET_SURFACE_TYPE;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_surface_at;

/// The implicit offset of a base surface by a signed distance along its unit normal
/// (`SmOffsetSurface`); a positive distance goes to the side of the natural normal.
///
/// When extension is allowed, points outside the base domain are evaluated on a
/// B-spline base extended to contain them (`m_pExtendedSurface`); otherwise they are
/// clamped to the domain.
#[derive(Debug)]
pub struct OffsetSurface {
    /// `m_dOffsetDistance`. Interior-mutable ([`F64Cell`]) so that a copy of a fillet solver's offset
    /// surface (the surface a fillet trace intersects) can follow the distance the
    /// solver sets on its own, as upstream's intersector and solver share one object
    /// ([`OffsetSurface::set_offset_distance`] takes `&self`).
    pub offset_distance: F64Cell,
    /// `m_bAllowExtension`.
    pub allow_extension: bool,
    /// `m_bOwnsSurface`.
    pub owns_surface: bool,
    /// `m_pSurface`: the base surface.
    pub surface: Box<Surface>,
    /// `m_pExtendedSurface`: the base extended for evaluation outside its domain.
    pub extended_surface: Option<Box<Surface>>,
    /// An extension a `&self` evaluator made: upstream stores it in `m_pExtendedSurface`
    /// at once through a `const` cast (`SmOffsetSurface.cpp:710-713`, `:1064-1068`), so
    /// it supersedes `extended_surface` until a `&mut self` method folds it in.
    pub pending_extension: PendingExtension,
    /// `m_bIsPeriodicOnU` (an `SmBoolean`: values read from a file are kept as read).
    pub is_periodic_on_u: i32,
    /// `m_bIsPeriodicOnV`.
    pub is_periodic_on_v: i32,
    /// `m_lSingularities`: `SS_NONE` or an or of `SS_UMIN`, `SS_VMIN`, `SS_UMAX`,
    /// `SS_VMAX`.
    pub singularities: u32,
}

/// A field-wise copy (the Rust `Clone`, also standing for the same object in a
/// temporary): [`Surface`]'s `Clone` resets an owner, so the base's owner state (owned
/// by this offset or kept from its caller) is copied explicitly.
impl Clone for OffsetSurface {
    fn clone(&self) -> Self {
        Self {
            offset_distance: F64Cell::new(self.offset_distance.get()),
            allow_extension: self.allow_extension,
            owns_surface: self.owns_surface,
            surface: Box::new(self.surface.clone_keeping_owner()),
            extended_surface: self
                .with_current_extension(|e| e.map(|e| Box::new(e.clone_keeping_owner()))),
            pending_extension: PendingExtension::default(),
            is_periodic_on_u: self.is_periodic_on_u,
            is_periodic_on_v: self.is_periodic_on_v,
            singularities: self.singularities,
        }
    }
}

/// The extension an [`OffsetSurface`]'s `&self` evaluators made (upstream's `const`
/// evaluators write `m_pExtendedSurface`). A `Cell`-like slot (`take`/`set` through
/// `&self`) over a [`Mutex`] so that the surface stays `Sync` (see [`F64Cell`]); no lock
/// is held while geometry runs, and a poisoned lock is recovered (its value is a whole
/// `Option` either way).
#[derive(Default)]
pub struct PendingExtension(Mutex<Option<Box<Surface>>>);

impl PendingExtension {
    fn take(&self) -> Option<Box<Surface>> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner).take()
    }

    pub fn set(&self, e: Option<Box<Surface>>) {
        *self.0.lock().unwrap_or_else(PoisonError::into_inner) = e;
    }

    fn get_mut(&mut self) -> &mut Option<Box<Surface>> {
        self.0.get_mut().unwrap_or_else(PoisonError::into_inner)
    }
}

impl core::fmt::Debug for PendingExtension {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let e = self.take();
        let r = f.debug_tuple("PendingExtension").field(&e).finish();
        self.set(e);
        r
    }
}

impl From<OffsetSurface> for Surface {
    fn from(s: OffsetSurface) -> Self {
        Self::new(SurfaceKind::OffsetSurface(s))
    }
}

/// The extended base surface during one evaluation: the stored `m_pExtendedSurface`
/// until an evaluation through `&self` made a new one (`made`, the pending extension).
pub struct Extension<'a> {
    pub stored: Option<&'a Surface>,
    pub made: Option<Box<Surface>>,
}

impl Extension<'_> {
    /// `m_pExtendedSurface` as the evaluation sees it now.
    pub fn current(&self) -> Option<&Surface> {
        self.made.as_deref().or(self.stored)
    }
}

/// `SM_CAST_PTR(SmBSplineSurface, surface)`: the B-spline kinds (planes, surfaces of
/// revolution, cones, spheres and tori are `SmBSplineSurface`s).
pub fn is_b_spline_kind(surface: &Surface) -> bool {
    matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
    )
}

impl OffsetSurface {
    /// `GetTypeString()`.
    pub const TYPE_STRING: &'static str = "SmOffsetSurface_TYPE";
    /// `GetClassString()`.
    pub const CLASS_STRING: &'static str = "SmOffsetSurface";

    /// The base surface when this offset owns it (whose owner it then is).
    pub(crate) fn owned_base_mut(&mut self) -> Option<&mut Surface> {
        if self.owns_surface {
            Some(&mut self.surface)
        } else {
            None
        }
    }

    // ---- type queries -------------------------------------------------------------------

    /// `GetType()`.
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        OFFSET_SURFACE_TYPE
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

    /// `IsKindOf`: `SmOffsetSurface_TYPE` or a base type of `SmSurface`.
    #[must_use]
    pub const fn is_kind_of(t: i64) -> bool {
        t == OFFSET_SURFACE_TYPE || surface_is_kind_of(t)
    }

    // ---- members ------------------------------------------------------------------------

    /// `GetOffsetDistance`.
    #[must_use]
    pub fn offset_distance(&self) -> f64 {
        self.offset_distance.get()
    }

    /// `SetOffsetDistance`.
    pub fn set_offset_distance(&self, offset_distance: f64) {
        self.offset_distance.set(offset_distance);
    }

    /// `m_bAllowExtension`.
    #[must_use]
    pub const fn allow_extension(&self) -> bool {
        self.allow_extension
    }

    /// `SetAllowExtension`.
    pub fn set_allow_extension(&mut self, allow_extension: bool) {
        self.allow_extension = allow_extension;
    }

    /// `m_bOwnsSurface`.
    #[must_use]
    pub const fn owns_surface(&self) -> bool {
        self.owns_surface
    }

    /// `GetBaseSurface`.
    #[must_use]
    pub fn base_surface(&self) -> &Surface {
        &self.surface
    }

    /// The base surface, mutably: for a caller's temporary change of the shared base's
    /// state (`SmTemporaryChangeValue` on its `GetOutOfBoundsEnabled()`), which that
    /// caller restores.
    pub fn base_surface_mut(&mut self) -> &mut Surface {
        &mut self.surface
    }

    /// The stored `m_pExtendedSurface` only. **Not `GetExtendedBaseSurface`:** an
    /// extension a `&self` evaluator made since the last `&mut self` call (a plain
    /// B-spline surface, pending) is not included; use
    /// [`OffsetSurface::with_extended_base_surface`] for upstream's value. (The two
    /// nesting walks over it are unaffected: a pending extension is a leaf at the depth
    /// of the base surface they always visit.)
    #[must_use]
    pub fn extended_base_surface(&self) -> Option<&Surface> {
        self.extended_surface.as_deref()
    }

    /// `GetExtendedBaseSurface`: runs `f` on the surface upstream's
    /// `m_pExtendedSurface` holds now (the pending extension, else the stored one).
    /// `f` must not evaluate this offset (it would not see the pending extension).
    pub fn with_extended_base_surface<T>(&self, f: impl FnOnce(Option<&Surface>) -> T) -> T {
        self.with_current_extension(f)
    }

    /// Runs `f` on the surface upstream's `m_pExtendedSurface` holds now: the pending
    /// extension, else the stored one.
    pub fn with_current_extension<T>(&self, f: impl FnOnce(Option<&Surface>) -> T) -> T {
        let pending = self.pending_extension.take();
        let r = f(pending.as_deref().or(self.extended_surface.as_deref()));
        self.pending_extension.set(pending);
        r
    }

    /// Runs an evaluation body with the current extension; an extension it makes
    /// becomes the pending one (upstream stores it at once, through a `const` cast).
    ///
    /// Invariant: the pending extension is taken out of its slot while `f` runs, so
    /// `f` must not call a `&self` method of this same offset (it would see only the
    /// stored extension, and an extension it made would be overwritten when this one is
    /// put back). Today's bodies (`point_with`, `evaluate_with`, `step_inversion_with`)
    /// only evaluate the base or the extension objects.
    pub fn with_extension<T>(&self, f: impl FnOnce(&mut Extension<'_>) -> T) -> T {
        let mut ext = Extension {
            stored: self.extended_surface.as_deref(),
            made: self.pending_extension.take(),
        };
        let r = f(&mut ext);
        self.pending_extension.set(ext.made);
        r
    }

    /// Stores a pending extension in `m_pExtendedSurface`.
    pub fn fold_pending_extension(&mut self) {
        if let Some(m) = self.pending_extension.get_mut().take() {
            self.extended_surface = Some(m);
        }
    }

    /// Takes the current extension (pending, else stored) of `other`, another copy of
    /// the same upstream object, when it covers a different domain than this one's
    /// current extension (`other` having none leaves this one's): the copies stand for
    /// one `SmOffsetSurface`, whose `m_pExtendedSurface` the last extension made sets.
    /// The extension is copied into the pending slot.
    pub fn follow_extension_of(&self, other: &Self) {
        // (kernel-free; an extension is made from the offset's NURB, never lazy)
        let theirs = other.with_current_extension(|e| e.map(Surface::natural_uv_domain_if_built));
        if theirs.is_none() {
            return;
        }
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        let mine = self.with_current_extension(|e| e.map(Surface::natural_uv_domain_if_built));
        if theirs != mine {
            let copy =
                other.with_current_extension(|e| e.map(|e| Box::new(e.clone_keeping_owner())));
            self.pending_extension.set(copy);
        }
    }

    /// Takes over an extension `other` (a copy of this offset that ran an inherited
    /// `SmSurface` body) made since it was copied: upstream runs that body on this
    /// object, whose `m_pExtendedSurface` it sets.
    pub fn keep_extension_made_by(&self, other: &Self) {
        if let Some(m) = other.pending_extension.take() {
            self.pending_extension.set(Some(m));
        }
    }

    /// Takes over the current extension of `other`, a copy of this offset (a copy
    /// takes the current extension) that was evaluated in its place, pending or stored:
    /// upstream evaluates this object, whose `m_pExtendedSurface` then holds it.
    pub fn take_extension_of(&mut self, other: &Self) {
        let current =
            other.with_current_extension(|e| e.map(|e| Box::new(e.clone_keeping_owner())));
        *self.pending_extension.get_mut() = None;
        self.extended_surface = current;
    }

    /// `m_bIsPeriodicOnU` and `m_bIsPeriodicOnV` (`SmBoolean` values).
    #[must_use]
    pub const fn is_periodic(&self) -> [i32; 2] {
        [self.is_periodic_on_u, self.is_periodic_on_v]
    }

    /// `m_lSingularities` (`GetSingularities()` of the offset class).
    #[must_use]
    pub const fn singularities(&self) -> u32 {
        self.singularities
    }

    /// Not upstream (check-once): the content digest of what this offset reads besides its
    /// base: the distance, whether it may extend its base, its periodicity and singularities,
    /// and the extension it holds now (pending, else stored; an evaluation past the base's
    /// domain reads it), through `extension` ([`Surface`]'s content or evaluation digest). The
    /// caller writes the base. Whether it owns its base says who frees it, not what it is.
    pub(crate) fn content_head(
        &self,
        d: &mut crate::geom::content::Digest,
        extension: impl FnOnce(&Surface, &mut crate::geom::content::Digest) -> Option<()>,
    ) -> Option<()> {
        let Self {
            offset_distance,
            allow_extension,
            owns_surface: _,
            surface: _,
            extended_surface: _,
            pending_extension: _,
            is_periodic_on_u,
            is_periodic_on_v,
            singularities,
        } = self;
        d.tag(0x000F_F5E7);
        d.f64(offset_distance.get());
        d.bool(*allow_extension);
        d.hashed(is_periodic_on_u);
        d.hashed(is_periodic_on_v);
        d.hashed(singularities);
        self.with_current_extension(|e| {
            d.bool(e.is_some());
            e.map_or(Some(()), |e| extension(e, d))
        })
    }

    /// `GetDegree`: always 3.
    #[must_use]
    pub const fn degree(&self) -> usize {
        3
    }

    /// `SetContext`: nothing to set (the kernel is passed to the calls that need it).
    pub const fn set_context(&mut self) {}

    /// `GetNaturalUVDomain`: the extended surface's domain when there is one, else the
    /// base surface's.
    #[must_use]
    pub fn natural_uv_domain(&self) -> Extent2d {
        self.with_current_extension(|e| domain_with(&self.surface, e))
    }

    /// `operator==`: an offset surface (`SmSurface::operator==`) with the same distance
    /// (to the scaled zero), equal base surfaces, and the same periodicity flags and
    /// singularities.
    ///
    /// # Errors
    ///
    /// Those of the base surfaces' [`Surface::approx_eq`].
    pub fn approx_eq(&self, k: &Kernel, other: &Surface) -> Result<bool> {
        // first check the base
        let SurfaceKind::OffsetSurface(o) = other.kind() else {
            return Ok(false);
        };
        // low work
        if ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(o)) {
            return Ok(true);
        }

        // check equivalence of these objects
        if !is_zero(self.offset_distance.get() - o.offset_distance.get()) {
            return Ok(false);
        }
        let (a, b): (&Surface, &Surface) = (&self.surface, &o.surface);
        if !(ptr::eq(core::ptr::from_ref(a), core::ptr::from_ref(b)) || a.approx_eq(k, b)?) {
            return Ok(false);
        }
        Ok(self.is_periodic_on_u == o.is_periodic_on_u
            && self.is_periodic_on_v == o.is_periodic_on_v
            && self.singularities == o.singularities)
    }

    // ---- new surfaces ---------------------------------------------------------------------

    /// The fork's `SmOffsetSurface::ContinuesAsItself` (tangency-labs/smlib@db4a655):
    /// whether `surface` continues as itself past its domain ([`Self::continue_as_itself`]):
    /// a cylinder, cone, sphere or torus.
    #[must_use]
    pub fn continues_as_itself(surface: &Surface) -> bool {
        matches!(
            surface.kind(),
            SurfaceKind::Cone(_) | SurfaceKind::Sphere(_) | SurfaceKind::Torus(_)
        )
    }

    /// Exact evaluation copy (no knot fix-up) that takes the current extension, pending
    /// or stored, as main's copy does; the caller validates the complete geometry graph
    /// first.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        let surface = Box::new(self.surface.clone_exact_bounded());
        let extended_surface =
            self.with_current_extension(|e| e.map(|e| Box::new(e.clone_exact_bounded())));
        Self {
            offset_distance: F64Cell::new(self.offset_distance.get()),
            allow_extension: self.allow_extension,
            owns_surface: self.owns_surface,
            surface,
            extended_surface,
            pending_extension: PendingExtension::default(),
            is_periodic_on_u: self.is_periodic_on_u,
            is_periodic_on_v: self.is_periodic_on_v,
            singularities: self.singularities,
        }
    }

    /// The base surface and the stored extension, mutable, for
    /// [`Surface::detach_nurb_cells`] (a pending extension is not reached: an exact
    /// copy has folded it into the stored one).
    pub(crate) fn nested_surfaces_mut(&mut self) -> Vec<&mut Surface> {
        let mut v = vec![self.surface.as_mut()];
        if let Some(e) = self.extended_surface.as_deref_mut() {
            v.push(e);
        }
        v
    }

    /// A copy for evaluation: the members as they are, the base and extended
    /// surfaces copied exactly (no knot fix-up), `depth` the wrapper nesting
    /// already walked.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        let surface = Box::new(self.surface.clone_for_evaluation_depth(depth)?);
        let extended_surface = self.with_current_extension(|e| {
            e.map(|e| e.clone_for_evaluation_depth(depth).map(Box::new))
                .transpose()
        })?;
        Ok(Self {
            offset_distance: F64Cell::new(self.offset_distance.get()),
            allow_extension: self.allow_extension,
            owns_surface: self.owns_surface,
            surface,
            extended_surface,
            pending_extension: PendingExtension::default(),
            is_periodic_on_u: self.is_periodic_on_u,
            is_periodic_on_v: self.is_periodic_on_v,
            singularities: self.singularities,
        })
    }

    /// The base surface (or a nested offset's base) and the total distance
    /// (upstream's nested-offset check of `EvaluatePoint` / `EvaluatePlainOrSimple`).
    pub fn nested_base(&self, operation: &'static str) -> Result<(&Surface, f64)> {
        let mut surface: &Surface = &self.surface;
        let mut offset_distance = self.offset_distance.get();

        // when base surface is also an offset surface
        if let SurfaceKind::OffsetSurface(off) = surface.kind() {
            // use the nested surface and combine offsets
            surface = &off.surface;
            if matches!(surface.kind(), SurfaceKind::OffsetSurface(_)) {
                // Should not be nesting offset surfaces
                return Err(SolidError::surface(
                    operation,
                    SurfaceFailure::OffsetNestedTooDeep,
                ));
            }
            offset_distance += off.offset_distance.get();
        }
        Ok((surface, offset_distance))
    }

    /// `WriteToDB`: writes the offset distance, the extension and periodicity flags
    /// and whether there is an extended surface, then the base surface and the
    /// extended surface (if any), each with its type header. `depth` is this
    /// surface's nesting depth (see [`write_surface_at`]).
    ///
    /// # Errors
    ///
    /// Those of [`write_surface_at`] for the base and extended surfaces.
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let ascii = db.file_type() == FileType::Ascii;
        let distance = self.offset_distance.get();
        let allow = i32::from(self.allow_extension);
        self.with_current_extension(|extended| {
            let has_extended = i32::from(extended.is_some());
            if ascii {
                db.out_f64(distance);
                db.out_str(" SmOffsetSurface Offset Distance \n");
                db.out_i64(allow.into());
                db.out_str(" SmOffsetSurface Allow Extension \n");
                db.out_i64(self.is_periodic_on_u.into());
                db.out_str(" SmOffsetSurface PeriodicOnU \n");
                db.out_i64(self.is_periodic_on_v.into());
                db.out_str(" SmOffsetSurface PeriodicOnV \n");
                db.out_i64(has_extended.into());
                db.out_str(" SmOffsetSurface HasExtendedSurface \n");
            } else {
                db.write_double(distance);
                db.write_boolean(allow);
                db.write_boolean(self.is_periodic_on_u);
                db.write_boolean(self.is_periodic_on_v);
                db.write_boolean(has_extended);
            }

            if ascii {
                db.out_str(" OffsetSurface->BaseSurface \n");
            }
            db.write_type(self.surface.type_code(), None);
            write_surface_at(&self.surface, db, version, depth + 1)?;
            if let Some(e) = extended {
                if ascii {
                    db.out_str(" OffsetSurface->ExtendedSurface \n");
                }
                db.write_type(e.type_code(), None);
                write_surface_at(e, db, version, depth + 1)?;
            } else if ascii {
                db.out_str("Has No OffsetSurface->ExtendedSurface \n");
            }
            Ok(())
        })
    }
}

/// Check `surface` (at `depth`) and everything it owns, without recursion.
pub fn check_surface_nesting(surface: &Surface, depth: usize, op: &'static str) -> Result<()> {
    check_geometry_nesting(NestedGeometry::Surface(surface), depth, op)
}

/// `GetNaturalUVDomain` of an offset over `base` with `extended`.
pub fn domain_with(base: &Surface, extended: Option<&Surface>) -> Extent2d {
    // (kernel-free: OffsetSurface::natural_uv_domain_with_nurb is the lazy-safe form)
    extended.map_or_else(
        || base.natural_uv_domain_if_built(),
        Surface::natural_uv_domain_if_built,
    )
}

/// The fork's `sm_GeneratorIsCircle` (tangency-labs/smlib@43fd6b6): whether a surface of
/// revolution's generator is an arc of one circle, and if so that circle's centre (in the
/// first column's meridian plane) and the arc's angle. A circle's NURB spans are rational
/// quadratic arcs: per span (interior knots of multiplicity 2), end points `P0`, `P2` and
/// middle `P1` where the end tangents meet, `|P0 P1| = |P1 P2|`, and the middle weight over
/// the ends' geometric mean the cosine of half the span's angle, which is also half the
/// turn at `P1`. Every span on one circle: one centre and radius. (A round's cross section
/// revolved round a boss's axis, the surface SMLib's concave round of an arc is.)
pub fn generator_is_circle(rev: &SurfOfRevolution) -> Option<(Point3, f64)> {
    let turn = rot_turn(rev).ok()?;
    let l_gen = 1 - turn.rot;
    let e_gen = if l_gen == 0 {
        SurfParamType::U
    } else {
        SurfParamType::V
    };
    let b = rev.base();
    if b.degree(e_gen) != 2 {
        return None;
    }
    let net = b.control_point_net().ok()?;
    let (num_u, num_v) = (net.u_count, net.v_count);
    if net.points.len() != num_u * num_v
        || (!net.weights.is_empty() && net.weights.len() != net.points.len())
    {
        return None;
    }
    let (knots, mults) = b.knots(e_gen, None).ok()?;
    if knots.len() < 2 {
        return None;
    }
    for m in mults.iter().take(mults.len().saturating_sub(1)).skip(1) {
        if *m != 2 {
            return None;
        }
    }
    let spans = knots.len() - 1;
    let num = if l_gen == 0 { num_u } else { num_v };
    if num != 2 * spans + 1 {
        return None;
    }
    // the first column along the generator
    let at = |g: usize| -> Option<WeightedPoint> {
        let (i, j) = if l_gen == 0 { (g, 0) } else { (0, g) };
        let idx = i * num_v + j;
        let p = net.points.get(idx).copied()?;
        let w = if net.weights.is_empty() {
            1.0
        } else {
            net.weights.get(idx).copied()?
        };
        Some(WeightedPoint { p, w })
    };
    let mut centre = Point3::default();
    let mut angle = 0.0;
    let mut radius = 0.0;
    for sp in 0..spans {
        let (a, m, b) = (at(2 * sp)?, at(2 * sp + 1)?, at(2 * sp + 2)?);
        let la = (m.p - a.p).length();
        let lb = (b.p - m.p).length();
        let tol = 1.0e-9 * (1.0 + la + lb);
        if !gt(a.w, 0.0) || !gt(b.w, 0.0) || !gt(m.w, 0.0) || !gt(la, tol) || (la - lb).abs() > tol
        {
            return None;
        }
        let cos = m.w / (a.w * b.w).sqrt();
        if !gt(cos, 0.0) || !gt(1.0, cos) {
            return None;
        }
        let ta = (m.p - a.p).unitize().ok()?;
        let tb = (b.p - m.p).unitize().ok()?;
        // half the turn of the tangent at P1 is half the span's angle
        let d = ta.dot(tb);
        let d = if 1.0 < d { 1.0 } else { d };
        let d = if -1.0 > d { -1.0 } else { d };
        let half = 0.5 * det::acos(d);
        if (det::cos(half) - cos).abs() > 1.0e-9 {
            return None;
        }
        // the centre: from P0 square to its tangent, toward P2, a radius |P0 P1| / tan(half) away
        let inward = ((b.p - a.p) - ta * ta.dot(b.p - a.p)).unitize().ok()?;
        let r = la / det::tan(half);
        let c = a.p + inward * r;
        if sp == 0 {
            centre = c;
            radius = r;
        } else if c.distance(centre) > 1.0e-9 * (1.0 + radius)
            || (r - radius).abs() > 1.0e-9 * (1.0 + radius)
        {
            return None;
        }
        angle += 2.0 * half;
    }
    if angle > 0.0 {
        Some((centre, angle))
    } else {
        None
    }
}

/// The fork's `sm_GetRotTurn` (tangency-labs/smlib@b298cc2): the gap that closes the turn
/// split in two, one half past either end, each half into equal spans of a quarter turn
/// at most, each span the base domain's parameter length per radian.
///
/// # Errors
///
/// `SM_ERR` for an arc outside `(0, 360]` degrees or a rotation interval of no length.
pub fn rot_turn(rev: &SurfOfRevolution) -> Result<RotTurn> {
    // GetRotateParamExtent
    let domain = rev.base().natural_uv_domain();
    let (ivl, rot) = if rev.swap_uv() {
        (domain.v_interval(), 1)
    } else {
        (domain.u_interval(), 0)
    };
    let arc = (rev.end_angle_deg() - rev.start_angle_deg()) * (PI / 180.0);
    let length = ivl.max() - ivl.min();
    if !gt(arc, 0.0) || !le(arc, 2.0 * PI) || !gt(length, 0.0) {
        return Err(SolidError::surface(
            OP_EXTEND,
            SurfaceFailure::RevolutionArcOutOfRange,
        ));
    }
    let half_gap = PI - 0.5 * arc;
    let close = (half_gap / (0.5 * PI)).ceil() as usize;
    let angle = if close > 0 {
        half_gap / close as f64
    } else {
        0.5 * PI
    };
    let span = length / arc * angle;
    Ok(RotTurn {
        rot,
        angle,
        span,
        close,
        lo: ivl.min() + -(close as f64 * span),
        hi: ivl.max() + (close as f64 * span),
        min: ivl.min(),
        max: ivl.max(),
    })
}
