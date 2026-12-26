// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry6::surface::offset_surface::*;
pub(crate) use ::solidcore_geometry8::surface::offset_surface::*;
use crate::methods::*;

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
use crate::surface::surface::p2::{
    check_geometry_nesting, is_kind_of as surface_is_kind_of, NestedGeometry, SurfaceEvaluate,
    B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING, OFFSET_SURFACE_TYPE,
};
use crate::surface::surface::p7::base_evaluate_normal;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_surface_at;

/// Methods of [`OffsetSurface`] that need more than its own crate has.
pub trait OffsetSurfaceInGeometry9: Sized {
    fn evaluated_uv(&self, k: &Kernel, uv: Point2) -> Result<Point2>;
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d>;
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self>;
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
    ) -> Result<Surface>;
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes>;
    fn base_point_extending_for_call(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn signed_offset_along(&self, k: &Kernel, uv: Point2, base_normal: Vec3) -> Result<f64>;
    fn signed_offset_along_extending(
        &mut self,
        k: &Kernel,
        uv: Point2,
        base_normal: Vec3,
    ) -> Result<f64>;
    fn evaluate_normal_extending(
        &mut self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3>;
    fn signed_offset_along_with(
        &self,
        k: &Kernel,
        ext: &mut Extension<'_>,
        uv: Point2,
        base_normal: Vec3,
    ) -> Result<f64>;
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion_extending(
        &mut self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn step_inversion_with(
        &self,
        ext: &mut Extension<'_>,
        base: Result<(Point2, LocationType)>,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)>;
    fn swap_uv(&mut self, k: &Kernel) -> Result<()>;
    fn swap_uv_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut crate::surface::surface::p2::SurfaceEditNotify<'_>,
    ) -> Result<()>;
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl OffsetSurfaceInGeometry9 for OffsetSurface {
    /// Not upstream (SolidCraft #19679): the point at which [`OffsetSurface::evaluate_point`]
    /// reads its base (or the extension in its place) for `uv`: `uv` wrapped across a
    /// periodic seam, clamped to a singular side or to the domain, as that evaluation picks
    /// it. The offset point's foot is there: past a periodic seam, the base read at `uv`
    /// itself clamps to the seam where the offset wraps `uv` across it.
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::evaluate_point`]'s choice of surface (an offset nested
    /// twice, a base that must be extended and is no B-spline, the extension).
    fn evaluated_uv(&self, k: &Kernel, uv: Point2) -> Result<Point2> {
        self.with_extension(|ext| {
            let (base, _) = self.nested_base(OP_POINT)?;
            let (_use_ext, uv, _domain) = self.select_surface(k, ext, base, uv)?;
            Ok(uv)
        })
    }

    /// `GetMaxAnalyticDomain`: the base surface's.
    ///
    /// # Errors
    ///
    /// Those of the base surface's [`Surface::max_analytic_domain`].
    fn max_analytic_domain(&self, k: &Kernel) -> Result<Extent2d> {
        self.surface.max_analytic_domain(k)
    }

    /// `CreateMirrorSurface`: an offset of the mirrored base (owned by the new offset)
    /// and of the mirrored extension, if any. The distance changes sign, as the mirror
    /// reverses the base's orientation.
    ///
    /// # Errors
    ///
    /// Those of the base's and the extension's [`Surface::create_mirror_surface`] and of
    /// [`OffsetSurface::new`].
    fn create_mirror_surface(&self, k: &Kernel, mirror_plane: &Axis2Placement) -> Result<Self> {
        let mirror = self.surface.create_mirror_surface(k, mirror_plane)?;
        let mut off = Self::new(k, self.offset_distance.get(), mirror, true, SS_UNKNOWN)?;
        off.allow_extension = self.allow_extension;
        if let Some(e) = self.with_current_extension(|e| {
            e.map(|e| e.create_mirror_surface(k, mirror_plane))
                .transpose()
        })? {
            off.extended_surface = Some(Box::new(e));
        }
        // This needs to be done because mirror reverses orientation of the surface.
        off.offset_distance.set(-self.offset_distance.get());
        Ok(off)
    }

    /// The offset of this surface by `signed_offset_distance` more
    /// (`CreateOffsetSurface`; the approximation tolerance is not used): a copy of the
    /// base surface when the compound distance is below `SM_EFF_ZERO`, else an offset
    /// of a copy of the base by the compound distance.
    ///
    /// # Errors
    ///
    /// Those of the base surface's [`Surface::copy`] and of [`OffsetSurface::new`].
    fn create_offset_surface(
        &self,
        k: &Kernel,
        signed_offset_distance: f64,
    ) -> Result<Surface> {
        let surf_copy = self.surface.copy(k)?;
        let compound_dist = signed_offset_distance + self.offset_distance.get();
        if compound_dist.abs() < EFF_ZERO {
            return Ok(surf_copy);
        }
        Ok(Surface::from(Self::new(
            k,
            compound_dist,
            surf_copy,
            true,
            SS_UNKNOWN,
        )?))
    }

    /// The boxes of the offset over `uv_domain` (`CalculateBoundingBox`; `want` selects
    /// the normal, pseudo and polar boxes). A domain not contained in the base domain
    /// (to `SM_EFF_ZERO`) runs the base-class body on `this` (the surface holding this
    /// offset). Otherwise the base surface's three boxes are computed and, for a bounded
    /// polar box, every corner of the base's normal and pseudo boxes is moved by the
    /// offset distance along each boundary vector of its polar box; an unbounded polar
    /// box expands the base boxes by the distance. The polar box is the base's.
    ///
    /// # Errors
    ///
    /// Those of the base surface's [`Surface::calculate_bounding_box`] and of
    /// [`Surface::base_calculate_bounding_box`] (an owned base reaches this offset's face
    /// through its owner, so a face-owned B-spline-kind base's box is expanded by the
    /// face tolerance passed down to it, [`Surface::owner_zone_tol_3d`], as upstream asks
    /// that face; without it, `SmFace::GetTolerance`'s [`SolidError::Unported`]).
    fn calculate_bounding_box(
        &self,
        k: &Kernel,
        this: &Surface,
        uv_domain: &Extent2d,
        want: [bool; 3],
        expand_pos_boxes_by_zone_tol_3d: bool,
    ) -> Result<SurfaceBoxes> {
        self.calculate_bounding_box_with(
            k,
            this,
            uv_domain,
            want,
            expand_pos_boxes_by_zone_tol_3d,
            |base| {
                base.calculate_bounding_box(
                    k,
                    uv_domain,
                    [true, true, true],
                    expand_pos_boxes_by_zone_tol_3d,
                )
            },
        )
    }

    /// The base surface's point at `uv`, extended past its domain as the offset is, with no
    /// offset applied; an extension made serves this call only, as
    /// [`OffsetSurface::evaluate_point`] evaluates.
    ///
    /// # Errors
    ///
    /// Those of the base surface's evaluation and of its extension.
    fn base_point_extending_for_call(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        // a base that is itself an offset is evaluated as itself, with the offset it carries
        if matches!(self.surface.kind(), SurfaceKind::OffsetSurface(_)) {
            return self.surface.evaluate_point(k, uv);
        }
        self.with_extension(|ext| {
            let (surface, uv) = self.surface_in_use(k, ext, &self.surface, uv)?;
            surface.evaluate_point(k, uv)
        })
    }

    /// Not upstream: the signed offset distance from [`OffsetSurface::base_surface`] along
    /// `base_normal` (its unit normal at the evaluated UV point), without adding the offset to
    /// the base point and subtracting it back.
    ///
    /// Far from the origin, `(offset.evaluate_point(uv) - base.evaluate_point(uv)).dot(n)`
    /// rounds `base + d * norm` to the ULP of the base point's coordinates before subtracting
    /// `base` back off. Evaluating only the unit offset direction `norm` (the same normal
    /// [`OffsetSurface::evaluate_point`] steps along) and projecting `offset_distance * norm`
    /// onto `base_normal` keeps full `f64` precision at any distance from the origin.
    ///
    /// # Errors
    ///
    /// Same as [`OffsetSurface::evaluate_point`].
    fn signed_offset_along(&self, k: &Kernel, uv: Point2, base_normal: Vec3) -> Result<f64> {
        self.with_extension(|ext| self.signed_offset_along_with(k, ext, uv, base_normal))
    }

    /// [`OffsetSurface::signed_offset_along`], storing any extension it makes in
    /// `m_pExtendedSurface`.
    ///
    /// # Errors
    ///
    /// Same as [`OffsetSurface::signed_offset_along`].
    fn signed_offset_along_extending(
        &mut self,
        k: &Kernel,
        uv: Point2,
        base_normal: Vec3,
    ) -> Result<f64> {
        let r = self.signed_offset_along(k, uv, base_normal);
        self.fold_pending_extension();
        r
    }

    /// [`OffsetSurface::evaluate_normal`], storing an extension its evaluations make.
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::evaluate_normal`].
    fn evaluate_normal_extending(
        &mut self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<Vec3> {
        let domain = self.surface.natural_uv_domain_with_nurb(k)?;
        if domain.contains_point(uv, 0.0) {
            return self.surface.evaluate_normal(k, uv, u_side, v_side);
        }
        let own = self.with_extension(|ext| self.as_itself_normal(k, ext, uv, u_side, v_side));
        self.fold_pending_extension();
        if let Some(n) = own? {
            return Ok(n);
        }
        let pole = self.with_extension(|ext| self.clamped_pole_normal(k, ext, uv, u_side, v_side));
        self.fold_pending_extension();
        if let Some(n) = pole {
            return Ok(n);
        }
        self.with_evaluator(|eval| base_evaluate_normal(k, eval, uv, u_side, v_side))
    }

    fn signed_offset_along_with(
        &self,
        k: &Kernel,
        ext: &mut Extension<'_>,
        uv: Point2,
        base_normal: Vec3,
    ) -> Result<f64> {
        let (base, _) = self.nested_base(OP_POINT)?;
        let step = self.offset_distance.get();
        if step == 0.0 {
            return Ok(0.0);
        }
        let (surface, uv) = self.surface_in_use(k, ext, base, uv)?;
        let (_, du, dv) = surface.evaluate_1st_derivatives(k, uv, true, true)?;
        let mut norm = du.cross(dv);
        if norm.length_squared() < EFF_ZERO_SQ {
            norm = surface.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        }
        let norm = norm.unitize()?;
        let dot = norm.dot(base_normal);
        if dot.abs() >= 1.0 - EFF_ZERO_SQRT {
            Ok(if dot < 0.0 { -step } else { step })
        } else {
            Ok(step * dot)
        }
    }

    /// The parameter of `point_on_surf` in `anal_domain` and its location
    /// (`STEPInversion`): the base surface's inversion with the tolerance widened by the
    /// offset distance, retried on the extended surface (unwidened tolerance) when it
    /// fails or finds the point exterior; a result whose offset point (`EvaluatePoint`,
    /// which may extend the base for this call only, see
    /// [`OffsetSurface::step_inversion_extending`]) is farther than `tol_3d` from
    /// `point_on_surf` fails.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a result off the offset; those of the inversions and of
    /// [`OffsetSurface::evaluate_point`].
    fn step_inversion(
        &self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        let offset_tol = tol_3d + self.offset_distance.get().abs();
        let base = self
            .surface
            .step_inversion(k, anal_domain, point_on_surf, offset_tol, uv_guess);
        self.with_extension(|ext| {
            self.step_inversion_with(ext, base, k, anal_domain, point_on_surf, tol_3d, uv_guess)
        })
    }

    /// [`OffsetSurface::step_inversion`], storing an extension its `EvaluatePoint` makes,
    /// and, for an offset base, the one the base's inversion makes (upstream's `const`
    /// evaluators store it in the base offset).
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::step_inversion`].
    fn step_inversion_extending(
        &mut self,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        let offset_tol = tol_3d + self.offset_distance.get().abs();
        let base = match self.surface.kind_mut() {
            SurfaceKind::OffsetSurface(inner) => {
                inner.step_inversion_extending(k, anal_domain, point_on_surf, offset_tol, uv_guess)
            }
            _ => self
                .surface
                .step_inversion(k, anal_domain, point_on_surf, offset_tol, uv_guess),
        };
        let r = self.with_extension(|ext| {
            self.step_inversion_with(ext, base, k, anal_domain, point_on_surf, tol_3d, uv_guess)
        });
        self.fold_pending_extension();
        r
    }

    /// The body of [`OffsetSurface::step_inversion`] after the base surface's
    /// inversion (`base`), with the extension of the call.
    fn step_inversion_with(
        &self,
        ext: &mut Extension<'_>,
        base: Result<(Point2, LocationType)>,
        k: &Kernel,
        anal_domain: &Extent2d,
        point_on_surf: Point3,
        tol_3d: f64,
        uv_guess: Option<Point2>,
    ) -> Result<(Point2, LocationType)> {
        let mut result = base;
        let retry = match &result {
            Ok((_, location)) => *location == LocationType::Exterior,
            Err(e) if e.is_unported_or_cancelled() => return result,
            Err(_) => true,
        };
        if retry {
            if let Some(e) = ext.current() {
                result = e.step_inversion(k, anal_domain, point_on_surf, tol_3d, uv_guess);
            }
        }
        let (uv, location) = result?;
        let pt = self.point_with(k, ext, uv)?;
        if pt.distance(point_on_surf) > tol_3d {
            return Err(SolidError::surface(
                OP_INV,
                SurfaceFailure::InvertedPointOffOffset,
            ));
        }
        Ok((uv, location))
    }

    /// Swaps `u` and `v` of the extended and the owned base surface, negating the
    /// distance once (`SwapUV`). With an extension present, the base's swap keeps the
    /// extension's one negation, where upstream negates again and leaves the offset on
    /// the wrong side of its base (WR-164).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base surface is not owned (after the extended surface was
    /// swapped); those of [`Surface::swap_uv`].
    fn swap_uv(&mut self, k: &Kernel) -> Result<()> {
        self.swap_uv_notifying(k, &mut |_, _, _| Ok(()))
    }

    /// [`OffsetSurface::swap_uv`] with the extended and base surfaces' edit
    /// notifications sent through `notify` ([`Surface::swap_uv_notifying`]); the offset
    /// surface notifies nothing itself, as upstream.
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::swap_uv`] and of `notify`.
    fn swap_uv_notifying(
        &mut self,
        k: &Kernel,
        notify: &mut crate::surface::surface::p2::SurfaceEditNotify<'_>,
    ) -> Result<()> {
        self.fold_pending_extension();
        let mut swapped_extension = false;
        if let Some(e) = self.extended_surface.as_deref_mut() {
            e.swap_uv_notifying(k, notify)?;
            self.offset_distance.set(-self.offset_distance.get());
            swapped_extension = true;
        }
        if self.owns_surface {
            self.surface.swap_uv_notifying(k, notify)?;
            // WR-164: the extension's swap already negated the distance (the normal
            // flipped); negating again for the base leaves it on the wrong side.
            if !swapped_extension {
                self.offset_distance.set(-self.offset_distance.get());
            }
        } else {
            // Can not swap UV if I do not own the surface
            return Err(SolidError::surface(
                OP_EDIT,
                SurfaceFailure::BaseSurfaceNotOwned,
            ));
        }
        Ok(())
    }

    /// Trims to `trim_domain` (`TrimWithDomain`): corners outside the base domain are
    /// evaluated first (which may extend and store the extended surface); the extended
    /// surface is trimmed, and the owned base surface when the domain does not grow.
    /// `trim_domain` may be snapped by the trims.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base surface is not owned (after the other edits); those of
    /// the evaluations and of [`Surface::trim_with_domain`].
    fn trim_with_domain(&mut self, k: &Kernel, trim_domain: &mut Extent2d) -> Result<()> {
        self.fold_pending_extension();
        let base_domain = self.surface.natural_uv_domain_with_nurb(k)?;
        let mut gets_bigger = false;
        if !base_domain.contains_point(trim_domain.min(), 0.0) {
            self.evaluate_point_extending(k, trim_domain.min())?;
            gets_bigger = true;
        }
        if !base_domain.contains_point(trim_domain.max(), 0.0) {
            self.evaluate_point_extending(k, trim_domain.max())?;
            gets_bigger = true;
        }
        if let Some(e) = self.extended_surface.as_deref_mut() {
            e.trim_with_domain(k, trim_domain)?;
        }
        if self.owns_surface && !gets_bigger {
            self.surface.trim_with_domain(k, trim_domain)?;
        }
        if !self.owns_surface {
            return Err(SolidError::surface(
                OP_EDIT,
                SurfaceFailure::BaseSurfaceNotOwned,
            ));
        }
        Ok(())
    }

    /// Reads an offset surface written by `WriteToDB` (`ReadFromDB`): the distance, the
    /// extension and periodicity flags, whether an extended surface follows, then the
    /// base (and extended) surface records. The new offset owns its base; its
    /// singularities are the base's `GetSingularities` (not stored in the file).
    ///
    /// # Errors
    ///
    /// Those of the reader and of [`Surface::read_from_db`]; `InvalidInput` for an
    /// unreadable type header (undefined upstream) or nesting too deep; those of
    /// [`Surface::get_singularities`].
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        db.enter_nested(OP_READ)?;
        let result = read_body(k, db, version);
        db.leave_nested();
        result
    }
}

/// The body of [`OffsetSurface::read_from_db`].
fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<OffsetSurface> {
    let ascii = db.file_type() == FileType::Ascii;

    // read the members
    let (offset_distance, allow_extension, is_periodic_on_u, is_periodic_on_v, has_extended) =
        if ascii {
            let d = db
                .in_stream_mut()
                .and_then(InputStream::extract_double)
                .unwrap_or(0.0);
            db.go_to_next_line();
            let allow = ascii_bool(db);
            let pu = ascii_bool(db);
            let pv = ascii_bool(db);
            let has_ext = ascii_bool(db);
            (d, allow, pu, pv, has_ext)
        } else {
            let d = db.read_double()?;
            let allow = db.read_boolean()?;
            let pu = db.read_boolean()?;
            let pv = db.read_boolean()?;
            let has_ext = db.read_boolean()?;
            (d, allow, pu, pv, has_ext)
        };

    // base surface
    if ascii {
        db.go_to_next_line();
    }
    let base_type = read_surface_type(db)?;
    let base_surface = Surface::read_from_db(k, base_type, db, version)?;

    // extended surface
    if ascii {
        db.go_to_next_line();
    }
    let extended_surface = if has_extended != 0 {
        let extended_type = read_surface_type(db)?;
        Some(Box::new(Surface::read_from_db(
            k,
            extended_type,
            db,
            version,
        )?))
    } else {
        None
    };

    check_surface_nesting(&base_surface, 1, OP_READ)?;
    if let Some(extended) = extended_surface.as_deref() {
        check_surface_nesting(extended, 1, OP_READ)?;
    }
    // pOffsetSurface->m_pSurface->SetOwner(pOffsetSurface) (before the singularities)
    let mut base_surface = base_surface;
    base_surface.set_surface_owner(BASE_OWNER, None);
    // regen here - this data is not persistent
    let singularities = base_singularities(k, &base_surface)?;

    Ok(OffsetSurface {
        offset_distance: F64Cell::new(offset_distance),
        allow_extension: allow_extension != 0,
        owns_surface: true,
        surface: Box::new(base_surface),
        extended_surface,
        pending_extension: PendingExtension::default(),
        is_periodic_on_u,
        is_periodic_on_v,
        singularities,
    })
}

/// The parameters a surface whose offset continues as itself ([`extends_as_itself`])
/// holds each of its points at once, in `(u, v)`: each direction's interval and whether it
/// wraps there.
/// - Round the axis, the closed turn ([`RotTurn`]): past it the extension wraps like a
///   periodic direction (WR-650).
/// - Along a generator that is an arc of a circle (a torus's, or a revolved circle's), the
///   circle closed the same way: half the gap past either end, in the quarter-turn spans the
///   extension continues it by. The extension carries those spans on without end, so a
///   parameter past the closure names a point the closed circle already holds; that
///   direction is bounded there, not wrapped (its spans past the base are quarter turns, the
///   base's need not be). A line, a sphere's generator (ending in its poles) and a whole
///   circle keep their direction as it is (`None`).
///
/// `None` for a surface whose offset does not continue as itself.
///
/// # Errors
///
/// Those of reading the surface of revolution and its turn.
pub fn closed_turn(k: &Kernel, surface: &Surface) -> Result<Option<[Option<ClosedDirection>; 2]>> {
    if !extends_as_itself(k, surface) {
        return Ok(None);
    }
    let (rev, generator) = revolution_of(k, surface)?;
    let turn = rot_turn(rev)?;
    let mut out = [None, None];
    if let Some(slot) = out.get_mut(turn.rot) {
        *slot = Some((Extent1d::from_min_max(turn.lo, turn.hi), true));
    }
    let gen_angle = match generator {
        Generator::Circle { angle, .. } => Some(angle),
        Generator::Torus { .. } => Some(rev.step_uv_domain().size().y * (PI / 180.0)),
        Generator::Line | Generator::Sphere => None,
    };
    let domain = rev.base().natural_uv_domain();
    let gen_dir = 1 - turn.rot;
    let gen_ivl = if gen_dir == 0 {
        domain.u_interval()
    } else {
        domain.v_interval()
    };
    if let Some(angle) = gen_angle {
        let length = gen_ivl.max() - gen_ivl.min();
        if gt(angle, 0.0) && gt(2.0 * PI, angle) && gt(length, 0.0) {
            let half_gap = (2.0 * PI - angle) * 0.5 * (length / angle);
            if let Some(slot) = out.get_mut(gen_dir) {
                *slot = Some((
                    Extent1d::from_min_max(gen_ivl.min() - half_gap, gen_ivl.max() + half_gap),
                    false,
                ));
            }
        }
    }
    Ok(Some(out))
}
