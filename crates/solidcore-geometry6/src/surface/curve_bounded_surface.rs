// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve bounded (trimmed) surfaces: a basis surface with 3D and UV boundary curves,
//! used for IGES I/O. Evaluation passes every call along to the basis surface.
//!
//!
//! Upstream: `source/SMLib/src/SmCurveBoundedSurface.cpp`,
//! `source/SMLib/inc/SmCurveBoundedSurface.h`.
//!
//! | Rust                                                  | Upstream                                       |
//! |-------------------------------------------------------|------------------------------------------------|
//! | [`CurveBoundedSurface`]                               | `SmCurveBoundedSurface`                        |
//! | [`CurveBoundedSurface::new`]                          | `SmCurveBoundedSurface(rBasisSurface, cp3DBoundaries, cpUVBoundaries, bImplicitOuter)` |
//! | `Drop` (implicit)                                     | `~SmCurveBoundedSurface`                       |
//! | [`CurveBoundedSurface::approx_eq`]                    | `operator==`                                   |
//! | [`CurveBoundedSurface::natural_uv_domain`]            | `GetNaturalUVDomain`                           |
//! | [`CurveBoundedSurface::evaluate_normal`]              | `EvaluateNormal`                               |
//! | [`CurveBoundedSurface::evaluate`]                     | `Evaluate`                                     |
//! | [`CurveBoundedSurface::evaluate_simple`]              | `EvaluateSimple`                               |
//! | [`CurveBoundedSurface::evaluate_normal_at_singularity`] | `EvaluateNormalAtSingularity`                |
//! | [`CurveBoundedSurface::evaluate_geometric`]           | `EvaluateGeometric`                            |
//! | [`CurveBoundedSurface::evaluate_normal_section`]      | `EvaluateNormalSection`                        |
//! | [`CurveBoundedSurface::evaluate_point`]               | `EvaluatePoint`                                |
//! | [`CurveBoundedSurface::evaluate_step`]                | `EvaluateSTEP`                                 |
//! | [`CurveBoundedSurface::evaluate_step_point`]          | `EvaluateSTEPPoint`                            |
//! | [`CurveBoundedSurface::set_context`]                  | `SetContext`                                   |
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`CurveBoundedSurface::type_code`], [`CurveBoundedSurface::type_string`], [`CurveBoundedSurface::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`is_kind_of`], [`CurveBoundedSurface::is_kind_of`]   | `IsKindOf`                                     |
//! | [`CurveBoundedSurface::read_from_db`]                 | `ReadFromDB`                                   |
//! | [`CurveBoundedSurface::write_to_db`]                  | `WriteToDB`                                    |
//!
//! Deviations:
//! - **Nesting.** `new` returns `InvalidInput` when the basis or a boundary curve would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - Compound evaluation copies carry a depth counter checked by `Surface` against the same bound.
//! - **Ownership.** The surface owns its basis surface and boundary curves, as
//!   upstream (whose destructor deletes them): they are moved into
//!   [`CurveBoundedSurface::new`] (a missing upstream array is an empty `Vec`), and the
//!   boundary arrays hold curves, never null pointers. The accessors
//!   ([`CurveBoundedSurface::basis`], ...) are not upstream (the members are private).
//! - **Object model.** The surface is the [`SurfaceKind::CurveBounded`] kind of
//!   [`Surface`]; the `SmSurface` virtuals it does not override run the base-class
//!   defaults there. Its own overrides pass the call along to the basis surface.
//! - **Unported callees.** The basis surface's `EvaluateNormalAtSingularity`
//!   (`surface.surface_p5`) is not in the [`Surface`] dispatch yet: that call returns
//!   [`SolidError::Unported`]. The other basis-surface calls (`EvaluateSimple`,
//!   `EvaluateSTEP`, `EvaluateSTEPPoint`, `operator==`, `EvaluateGeometric`,
//!   `EvaluateNormalSection`) are wired.
//! - **`operator==`** keeps upstream's loop bound: the UV boundaries are compared over
//!   the number of 3D boundaries. Reading past the UV arrays (undefined upstream) ends
//!   the comparison with the elements compared so far.
//! - **`SetContext`** has nothing to set: the kernel is passed to the calls that need
//!   it.
//! - **`ReadFromDB`** (`WR-43`): each UV boundary is read with its own `lUVType`
//!   header and `bImplicitOuter` is forwarded to [`CurveBoundedSurface::new`]. Upstream
//!   reads the UV boundaries with the type of the last 3D boundary (`0`, not a curve
//!   type, when there is none) and drops the implicit-outer flag read from the stream
//!   (the surface gets `FALSE`). A failed ASCII extraction of a count or
//!   the flag stores `0` (C++11 `operator>>`). Not upstream: the read is bounded by
//!   [`DatabaseReader::enter_nested`] (a basis surface can be another curve bounded
//!   surface) and each boundary count by the bytes left in the stream
//!   ([`DatabaseReader::ensure_available`]); [`CurveBoundedSurface::write_to_db`] bounds
//!   nested basis and boundary writes by
//!   [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;

use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::{
    self as surface_p2, check_geometry_nesting, GeometricProperties, NestedGeometry, Surface,
    SurfaceKind,
};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::{write_curve_at, write_surface_at};

/// A trimmed surface (`SmCurveBoundedSurface`): a basis surface bounded by 3D curves
/// and their UV counterparts.
#[derive(Debug, Clone)]
pub struct CurveBoundedSurface {
    /// `m_pBasisSurface`.
    pub basis: Box<Surface>,
    /// `m_v3DBoundaries`.
    pub boundaries_3d: Vec<Curve>,
    /// `m_vUVBoundaries`.
    pub boundaries_uv: Vec<Curve>,
    /// `m_bImplicitOuter`.
    pub implicit_outer: bool,
}

impl From<CurveBoundedSurface> for Surface {
    fn from(s: CurveBoundedSurface) -> Self {
        Self::new(SurfaceKind::CurveBounded(s))
    }
}

impl CurveBoundedSurface {
    /// Exact evaluation copy; the caller validates the complete geometry graph first.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            basis: Box::new(self.basis.clone_exact_bounded()),
            boundaries_3d: self
                .boundaries_3d
                .iter()
                .map(Curve::clone_exact_bounded)
                .collect(),
            boundaries_uv: self
                .boundaries_uv
                .iter()
                .map(Curve::clone_exact_bounded)
                .collect(),
            implicit_outer: self.implicit_outer,
        }
    }

    /// The basis surface, mutable, for [`Surface::detach_nurb_cells`].
    pub(crate) fn nested_surfaces_mut(&mut self) -> Vec<&mut Surface> {
        vec![self.basis.as_mut()]
    }

    /// An evaluation copy retaining exact basis data, with Surface's `MAX_GEOMETRY_NESTING` bound.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            basis: Box::new(self.basis.clone_for_evaluation_depth(depth)?),
            boundaries_3d: self
                .boundaries_3d
                .iter()
                .map(|c| c.clone_for_evaluation_depth(depth))
                .collect::<Result<_>>()?,
            boundaries_uv: self
                .boundaries_uv
                .iter()
                .map(|c| c.clone_for_evaluation_depth(depth))
                .collect::<Result<_>>()?,
            implicit_outer: self.implicit_outer,
        })
    }

    /// A surface owning `basis` and the boundary curves (the constructor; the curves
    /// are assumed valid).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the basis or a boundary curve nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    pub fn new(
        basis: Surface,
        boundaries_3d: Vec<Curve>,
        boundaries_uv: Vec<Curve>,
        implicit_outer: bool,
    ) -> Result<Self> {
        check_geometry_nesting(NestedGeometry::Surface(&basis), 1, OP_NEW)?;
        for c in boundaries_3d.iter().chain(&boundaries_uv) {
            check_geometry_nesting(NestedGeometry::Curve(c), 1, OP_NEW)?;
        }
        Ok(Self {
            basis: Box::new(basis),
            boundaries_3d,
            boundaries_uv,
            implicit_outer,
        })
    }

    /// The basis surface.
    #[must_use]
    pub fn basis(&self) -> &Surface {
        &self.basis
    }

    /// The 3D boundary curves.
    #[must_use]
    pub fn boundaries_3d(&self) -> &[Curve] {
        &self.boundaries_3d
    }

    /// The UV boundary curves.
    #[must_use]
    pub fn boundaries_uv(&self) -> &[Curve] {
        &self.boundaries_uv
    }

    /// Whether the outer boundary is implicit (the basis surface's boundary).
    #[must_use]
    pub const fn implicit_outer(&self) -> bool {
        self.implicit_outer
    }

    // ---- type queries ---------------------------------------------------------------

    /// `SmCurveBoundedSurface_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        TYPE
    }

    /// `"SmCurveBoundedSurface_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        TYPE_STRING
    }

    /// `"SmCurveBoundedSurface"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        CLASS_STRING
    }

    /// True for `SmCurveBoundedSurface_TYPE` and its base types (`IsKindOf`).
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        is_kind_of(t)
    }

    /// Sets the context of the surface and its curves (`SetContext`): nothing to set.
    pub const fn set_context(&self) {}

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: the same object, or the base-class test and then equal basis
    /// surfaces, boundary counts, implicit-outer flags and boundary curves.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: `SmSurface::operator==` (`surface.surface_p1`) for
    /// a different object; those of [`Curve::approx_eq`].
    pub fn approx_eq(&self, k: &Kernel, other: &Surface) -> Result<bool> {
        // low work
        if let SurfaceKind::CurveBounded(o) = other.kind() {
            if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(o)) {
                return Ok(true);
            }
        }

        // first check the base
        let mut rtn = surface_base_eq(self, other);

        if rtn {
            // OK to cast
            let SurfaceKind::CurveBounded(o) = other.kind() else {
                return Ok(false);
            };

            // check equivalence of these objects
            rtn = (core::ptr::eq(core::ptr::from_ref(&*self.basis), core::ptr::from_ref(&*o.basis))
                || surface_eq(k, &self.basis, &o.basis)?)
                && self.boundaries_3d.len() == o.boundaries_3d.len()
                && self.boundaries_uv.len() == o.boundaries_uv.len()
                && self.implicit_outer == o.implicit_outer;

            // check the array elements
            if rtn {
                for (a, b) in self.boundaries_3d.iter().zip(&o.boundaries_3d) {
                    if !rtn {
                        break;
                    }
                    rtn &= core::ptr::eq(core::ptr::from_ref(a), core::ptr::from_ref(b)) || a.approx_eq(k, b)?;
                }

                // upstream bound: the number of 3D boundaries
                for ii in 0..self.boundaries_3d.len() {
                    if !rtn {
                        break;
                    }
                    let (Some(a), Some(b)) = (self.boundaries_uv.get(ii), o.boundaries_uv.get(ii))
                    else {
                        break;
                    };
                    rtn &= core::ptr::eq(core::ptr::from_ref(a), core::ptr::from_ref(b)) || a.approx_eq(k, b)?;
                }
            }
        }

        // all done
        Ok(rtn)
    }

    // ---- evaluation: passed along to the basis surface ------------------------------

    /// The basis surface's natural parameter domain (`GetNaturalUVDomain`).
    #[must_use]
    pub fn natural_uv_domain(&self) -> Extent2d {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        self.basis.natural_uv_domain_if_built()
    }

    /// The default `d3dTol` of [`Self::evaluate_normal_at_singularity`].
    pub const SINGULARITY_TOL: f64 = EFF_ZERO;

    /// Writes the surface in `SmCurveBoundedSurface::WriteToDB` format (`WriteToDB`):
    /// the 3D and UV boundary counts and implicit-outer flag, the basis surface (type
    /// header and record), then every 3D and every UV boundary curve (type and dimension
    /// header and record).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when nested deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING); those
    /// of [`write_surface_at`] and [`write_curve_at`].
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64) -> Result<()> {
        self.write_to_db_at(db, version, 0)
    }

    /// [`Self::write_to_db`] for a surface nested `depth` levels deep (the call of
    /// [`write_surface_at`]).
    ///
    /// # Errors
    ///
    /// Those of [`Self::write_to_db`].
    pub(crate) fn write_to_db_at(
        &self,
        db: &mut DatabaseWriter,
        version: u64,
        depth: usize,
    ) -> Result<()> {
        if depth > surface_p2::MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                OP_WRITE,
                "geometry nested too deeply",
            ));
        }
        let ascii = db.file_type() == FileType::Ascii;
        let implicit_outer = i32::from(self.implicit_outer);
        if ascii {
            db.out_u64(self.boundaries_3d.len() as u64);
            db.out_str(" SmCurveBoundedSurface Number of 3D Boundaries \n");
            db.out_u64(self.boundaries_uv.len() as u64);
            db.out_str(" SmCurveBoundedSurface Number of UV Boundaries \n");
            db.out_i64(implicit_outer.into());
            db.out_str(" SmCurveBoundedSurface Implicit Outer Flag \n");
        } else {
            db.write_long(self.boundaries_3d.len() as i64);
            db.write_long(self.boundaries_uv.len() as i64);
            db.write_boolean(implicit_outer);
        }

        // basis surface
        if ascii {
            db.out_str(" SmCurveBoundedSurface->BasisSurface \n");
        }
        db.write_type(self.basis.type_code(), None);
        write_surface_at(&self.basis, db, version, depth + 1)?;

        // every 3DBoundary curve
        for c in &self.boundaries_3d {
            db.write_type(c.type_code(), Some(c.dim()));
            write_curve_at(c, db, version, depth + 1)?;
        }

        // every UVBoundary curve
        for c in &self.boundaries_uv {
            db.write_type(c.type_code(), Some(c.dim()));
            write_curve_at(c, db, version, depth + 1)?;
        }

        // all done
        Ok(())
    }
}

/// `SmSurface::operator==(crOther)` on `this` (the base-class test).
fn surface_base_eq(this: &CurveBoundedSurface, other: &Surface) -> bool {
    // (the same object was handled by the caller; the same type)
    this.type_code() == other.type_code()
}

/// `*a == *b` for two surfaces (the virtual `operator==`).
fn surface_eq(k: &Kernel, a: &Surface, b: &Surface) -> Result<bool> {
    a.approx_eq(k, b)
}
