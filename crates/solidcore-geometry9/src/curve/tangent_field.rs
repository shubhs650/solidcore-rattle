// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The tangent field of a surface boundary: cross-boundary tangents interpolated
//! between a start and an end vector and projected onto the tangent plane of a
//! surface along a parameter-space curve (`SmTangentField`, a curve on a surface).
//!
//! Upstream: `source/SMLib/src/SmTangentField.cpp`, `source/SMLib/inc/SmTangentField.h`.
//!
//! | Rust                                        | Upstream                                     |
//! |---------------------------------------------|----------------------------------------------|
//! | [`TangentField`]                            | `SmTangentField`                             |
//! | [`TangentDirType`]                          | `SmTangentDirType`                           |
//! | [`TangentField::new`]                       | `SmTangentField::SmTangentField` (data constructor) |
//! | `Drop` (implicit)                           | `SmTangentField::~SmTangentField`            |
//! | [`TangentField::approx_eq`]                 | `SmTangentField::operator==`                 |
//! | [`TangentField::create`], [`CurveEnd`]      | `SmTangentField::Create`                     |
//! | [`TangentField::evaluate_point`]            | `SmTangentField::EvaluatePoint`              |
//! | [`TangentField::evaluate`]                  | `SmTangentField::Evaluate`                   |
//! | [`read_from_db`], [`TangentFieldRecord`]    | `SmTangentField::ReadFromDB`                 |
//! | [`is_kind_of`], [`TangentField::is_kind_of`] | `SmTangentField::IsKindOf`                  |
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`TangentFieldCurve`]                       | `SmTangentField` as a curve object (`CurveKind::TangentField`) |
//! | [`TangentFieldCurve::new`], [`TangentFieldCurve::create`] | the data constructor, `Create` |
//! | [`TangentFieldCurve::evaluate`], [`TangentFieldCurve::evaluate_point`] | `Evaluate`, `EvaluatePoint` |
//! | [`TangentFieldCurve::approx_eq`]            | `operator==`                                 |
//! | [`TangentFieldCurve::read_from_db`]         | `ReadFromDB` (through `SmCurve::ReadFromDB`) |
//! | `write_tangent_field` (`topology::geometry_write`) | `WriteToDB`                           |
//!
//! Deviations:
//! - **Base class.** `SmTangentField` derives from `SmCrvOnSurf` (unit
//!   `curve.crv_on_surf`, [`CrvOnSurf`]). The members it needs are kept here: the UV
//!   curve, the surface and the UV domain. Like the constructor (owner flag `0`, no
//!   context), the tangent field references both the UV curve and the surface without
//!   owning them, so they are borrowed (`&'a`). The surface type is a parameter `S`
//!   (a [`crate::surface::surface::p2::SurfaceEvaluate`] where the constructors need
//!   the natural UV domain). Three trivial members of the base are co-ported
//!   (`// CO-PORT(curve.crv_on_surf)`): `SetAll` for a given UV domain (it only stores
//!   the references; the context and owner bookkeeping is not modelled),
//!   `GetNaturalInterval` (the UV curve's interval), `IsKindOf`, and `operator==`
//!   (same UV curve, same surface, same UV domain).
//! - **Unported callees.** Comparing two different surfaces needs `SmSurface::operator==`
//!   (`surface.surface_p1`); evaluating inside the interval uses the surface's
//!   `EvaluateNormal` (`SurfaceEvaluate::evaluate_normal`). Reading the `SmCrvOnSurf`
//!   part of a database record ([`CrvOnSurf::read_from_db`]) reads its surface with
//!   `SmSurface::ReadFromDB`, whose non-B-spline types are unported.
//! - **Arguments.** Out-params become return values; the `SmContext` of `Create` and
//!   `ReadFromDB`, `ReadFromDB`'s type and the `NotUsed` arguments of `Evaluate`
//!   (`bFromLeft`, `bNonZeroTangents`) are dropped. `Create`'s base UV curve is typed
//!   `SmBSplineCurve` upstream; here it is any [`Curve`]. Equality compares two tangent
//!   fields (upstream's `SmCurve::operator==` type and dimension check is always true
//!   between them).
//! - **Curve kind.** [`TangentFieldCurve`] is the object `SmCurve::ReadFromDB` makes
//!   (`CurveKind::TangentField`): an owned [`CrvOnSurf`] base plus the members. The
//!   [`Curve`] dispatch uses the `SmTangentField` overrides (`Evaluate`,
//!   `EvaluatePoint`, `operator==`, `WriteToDB`, the type queries) and the base for
//!   everything else; the base-class methods that call a virtual on `this`
//!   (`CalculateContinuities`, `CalculateBoundingBox`, `DropPoint`, `ApproximateCurve`
//!   through `GetOrCreateBSApproxPointer`) are run on the derived object. `Copy` is not
//!   overridden upstream (`new SmCrvOnSurf(*this)`): the copy is a plain curve on
//!   surface. Code that matches `CurveKind::CrvOnSurf` directly (upstream
//!   `IsKindOf(SmCrvOnSurf_TYPE)` casts on B-rep curves) does not see a tangent field;
//!   upstream only makes tangent fields as temporaries of `CreateCornerBlend`.
//! - **Base read failure.** [`TangentFieldCurve::read_from_db`] returns the error of the
//!   `SmCrvOnSurf` read; upstream ignores it and returns an object whose UV curve and
//!   surface are null (every later query dereferences them).
//! - **`ReadFromDB`** (the free [`read_from_db`]) returns the tangent-field members it read ([`TangentFieldRecord`])
//!   instead of an object; the `SmCrvOnSurf` part is read and dropped. Upstream ignores the
//!   status of that base read; a read error of the members themselves is returned as
//!   upstream (`SER`). The empty constructor (`SmTangentField()`, for I/O) has no
//!   counterpart.
pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
pub(crate) use ::solidcore_geometry8::curve::tangent_field::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{
    self as curve_base, at, Curve, CurveEvaluate, CRV_ON_SURF_TYPE, TANGENT_FIELD_TYPE,
};
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, PI};
use crate::surface::surface::p2::{Surface, SurfaceEvaluate};
use crate::topology::database_io::{DatabaseReader, FileType};

/// A tangent field (`SmTangentField`): the curve on `surface` traced by `uv_curve`,
/// whose value at a parameter is the cosine-blended interpolation of the start and
/// end tangents projected onto the surface's tangent plane.
#[derive(Debug)]
pub struct TangentField<'a, S> {
    /// `m_pUVCurve`: the parameter-space curve (not owned).
    uv_curve: &'a Curve,
    /// `m_pSurface`: the base surface (not owned).
    surface: &'a S,
    /// `m_vUVDomain`: the domain of interest on the surface.
    uv_domain: Extent2d,
    /// `m_eType`.
    dir_type: TangentDirType,
    /// `m_vStartTangentField`: the cross tangent at the start point.
    start_tangent: Vec3,
    /// `m_vEndTangentField`: the cross tangent at the end point.
    end_tangent: Vec3,
}

impl<S> Clone for TangentField<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<S> Copy for TangentField<'_, S> {}

impl<'a, S> TangentField<'a, S> {
    /// The data constructor: the field of `start_tangent` .. `end_tangent` along
    /// `uv_curve` on `surface`, restricted to `uv_domain` (`None` = the surface's
    /// natural UV domain).
    ///
    /// # Errors
    ///
    /// Those of the surface's natural UV domain when `uv_domain` is `None` (a lazy
    /// analytic surface makes its NURB first, [`SolidError::Unported`]).
    pub fn new(
        k: &Kernel,
        uv_curve: &'a Curve,
        surface: &'a S,
        dir_type: TangentDirType,
        start_tangent: Vec3,
        end_tangent: Vec3,
        uv_domain: Option<Extent2d>,
    ) -> Result<Self>
    where
        S: SurfaceEvaluate,
    {
        // CO-PORT(curve.crv_on_surf): SmCrvOnSurf::SetAll (owner flag 0, no context)
        // set m_vUVDomain
        let uv_domain = match uv_domain {
            Some(d) => d,
            None => surface.natural_uv_domain_with_nurb(k)?,
        };
        Ok(Self {
            uv_curve,
            surface,
            uv_domain,
            dir_type,
            start_tangent,
            end_tangent,
        })
    }

    /// The convenience constructor: the start and end tangents are those of
    /// `start` and `end` (negated when `opposite`), whose points must lie within
    /// `approx_tol_3d` of the ends of `base_3d_curve` (only used for this check).
    /// The field runs along `base_uv_curve` on `surface`, interpolated.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when an end point does not match; those of the curve evaluations;
    /// None from the constructor (it takes the surface's natural UV domain).
    pub fn create(
        k: &Kernel,
        approx_tol_3d: f64,
        base_3d_curve: &Curve,
        base_uv_curve: &'a Curve,
        surface: &'a S,
        start: CurveEnd<'_>,
        end: CurveEnd<'_>,
    ) -> Result<Self>
    where
        S: SurfaceEvaluate,
    {
        let (start_tangent, end_tangent) =
            end_tangents(k, approx_tol_3d, base_3d_curve, start, end)?;

        // allocate SmTangentField
        Self::new(
            k,
            base_uv_curve,
            surface,
            TangentDirType::Interpolate, // for now, only value supported
            start_tangent,
            end_tangent,
            None,
        )
    }

    /// The parameter-space curve (`GetUVCurve`).
    #[must_use]
    pub const fn uv_curve(&self) -> &'a Curve {
        self.uv_curve
    }

    /// The base surface (`GetBaseSurface`).
    #[must_use]
    pub const fn surface(&self) -> &'a S {
        self.surface
    }

    /// The domain of interest on the surface (`GetUVDomain`).
    #[must_use]
    pub const fn uv_domain(&self) -> Extent2d {
        self.uv_domain
    }

    /// The interpolation type (`m_eType`).
    #[must_use]
    pub const fn dir_type(&self) -> TangentDirType {
        self.dir_type
    }

    /// The stored start tangent (`m_vStartTangentField`).
    #[must_use]
    pub const fn start_tangent(&self) -> Vec3 {
        self.start_tangent
    }

    /// The stored end tangent (`m_vEndTangentField`).
    #[must_use]
    pub const fn end_tangent(&self) -> Vec3 {
        self.end_tangent
    }

    /// `SmTangentField_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        TYPE
    }

    /// `"SmTangentField_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        TYPE_STRING
    }

    /// `"SmTangentField"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        CLASS_STRING
    }

    /// Whether the field is of type `t` or derives from it (`IsKindOf`).
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        is_kind_of(t)
    }

    /// The natural parameter interval: the UV curve's (`GetNaturalInterval`).
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        // CO-PORT(curve.crv_on_surf): SmCrvOnSurf::GetNaturalInterval
        self.uv_curve.natural_interval()
    }

    /// `operator==`: the same UV curve (object or value), the same surface object
    /// (or equal surfaces), the same UV domain, then the same type and end tangents
    /// (upstream's tolerant vector equality).
    ///
    /// # Errors
    ///
    /// Those of the curve and surface comparisons.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool>
    where
        S: SurfaceEvaluate,
    {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base
        // CO-PORT(curve.crv_on_surf): SmCrvOnSurf::operator==
        // (SmCurve::operator==: same type, both of dimension 3)
        let mut rtn = true;
        rtn &= core::ptr::eq(core::ptr::from_ref(self.uv_curve), core::ptr::from_ref(other.uv_curve))
            || self.uv_curve.approx_eq(k, other.uv_curve)?;
        rtn &= core::ptr::eq(core::ptr::from_ref(self.surface), core::ptr::from_ref(other.surface))
            || surface_eq(k, self.surface, other.surface)?;
        rtn &= self.uv_domain.are_same(&other.uv_domain);

        if rtn {
            // check equivalence of these objects
            rtn = self.dir_type == other.dir_type
                && self.start_tangent.approx_eq(other.start_tangent)
                && self.end_tangent.approx_eq(other.end_tangent);
        }

        // all done
        Ok(rtn)
    }

    /// The field value at `t` (`EvaluatePoint`): the stored start (end) tangent
    /// within `1e-8` of the start (end) of the interval; elsewhere the tangents
    /// blended by `T = 0.5 cos(pi s) + 0.5` (`s` the normalised parameter, so the
    /// blend has zero slope at both ends) as `T start + (1 - T) end`, projected onto
    /// the tangent plane of the surface at `uv_curve(t)`.
    ///
    /// # Errors
    ///
    /// Those of the UV curve's evaluation; [`SolidError::Unported`] inside the
    /// interval (`EvaluateNormal` of the surface).
    pub fn evaluate_point(&self, k: &Kernel, t: f64) -> Result<Point3>
    where
        S: SurfaceEvaluate,
    {
        field_point(
            k,
            self.uv_curve,
            self.surface,
            self.start_tangent,
            self.end_tangent,
            t,
        )
    }

    /// The field value at `t` and, for `num_derivs == 1`, its derivative by a forward
    /// difference of step `1e-8` (`Evaluate`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for `num_derivs > 1`; those of [`TangentField::evaluate_point`].
    pub fn evaluate(&self, k: &Kernel, t: f64, num_derivs: usize) -> Result<Vec<Vec3>>
    where
        S: SurfaceEvaluate,
    {
        field_evaluate(|t| self.evaluate_point(k, t), t, num_derivs)
    }
}

/// `Create`'s end tangents: those of `start` and `end` (negated when `opposite`), whose
/// points must lie within `approx_tol_3d` of the ends of `base_3d_curve`.
fn end_tangents(
    k: &Kernel,
    approx_tol_3d: f64,
    base_3d_curve: &Curve,
    start: CurveEnd<'_>,
    end: CurveEnd<'_>,
) -> Result<(Vec3, Vec3)> {
    // StartCurve position and tangent
    let pv = start.curve.evaluate(k, start.param, 1, true, true)?;
    let mut start_tangent = at(&pv, 1);
    if start.opposite {
        start_tangent = -start_tangent;
    }

    // Base3DCurve start position
    let ivl = base_3d_curve.natural_interval();
    let start_pnt = base_3d_curve.evaluate_point(k, ivl.evaluate(0.0))?;

    // check state: Start points must match
    let dist = at(&pv, 0).distance(start_pnt);
    if dist > approx_tol_3d {
        // Ends don't match
        return Err(SolidError::curve(
            OP_CREATE,
            CurveFailure::StartsApart {
                gap: dist,
                tolerance: approx_tol_3d,
            },
        ));
    }

    // EndCurve position and tangent
    let pv = end.curve.evaluate(k, end.param, 1, true, true)?;
    let mut end_tangent = at(&pv, 1);
    if end.opposite {
        end_tangent = -end_tangent;
    }

    // base3DCurve end position
    let end_pnt = base_3d_curve.evaluate_point(k, ivl.evaluate(1.0))?;

    // check state: End points must match
    let dist = at(&pv, 0).distance(end_pnt);
    if dist > approx_tol_3d {
        // Ends don't match
        return Err(SolidError::curve(
            OP_CREATE,
            CurveFailure::EndsApart {
                gap: dist,
                tolerance: approx_tol_3d,
            },
        ));
    }

    Ok((start_tangent, end_tangent))
}

/// Methods of [`TangentFieldCurve`] that need more than its own crate has.
pub trait TangentFieldCurveInGeometry9: Sized {
    fn create(
        k: &Kernel,
        approx_tol_3d: f64,
        base_3d_curve: &Curve,
        base_uv_curve: Curve,
        surface: Surface,
        start: CurveEnd<'_>,
        end: CurveEnd<'_>,
    ) -> Result<Self>;
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
    ) -> Result<Self>;
}

impl TangentFieldCurveInGeometry9 for TangentFieldCurve {
    /// The convenience constructor (`Create`), as [`TangentField::create`]: the end
    /// tangents of `start` and `end`, interpolated along `base_uv_curve` on `surface`
    /// over the surface's natural UV domain.
    ///
    /// # Errors
    ///
    /// As [`TangentField::create`]; those of [`CrvOnSurf::new`].
    fn create(
        k: &Kernel,
        approx_tol_3d: f64,
        base_3d_curve: &Curve,
        base_uv_curve: Curve,
        surface: Surface,
        start: CurveEnd<'_>,
        end: CurveEnd<'_>,
    ) -> Result<Self> {
        let (start_tangent, end_tangent) =
            end_tangents(k, approx_tol_3d, base_3d_curve, start, end)?;

        // allocate SmTangentField
        Self::new(
            k,
            base_uv_curve,
            surface,
            TangentDirType::Interpolate, // for now, only value supported
            start_tangent,
            end_tangent,
            None,
        )
    }

    /// `SmTangentField::ReadFromDB` into a new object: the tangent-field members, then
    /// the `SmCrvOnSurf` part ([`CrvOnSurf::read_from_db`]).
    ///
    /// # Errors
    ///
    /// Those of the member reads; those of the base read (upstream ignores that status
    /// and returns an object whose UV curve and surface are null, which every query
    /// then dereferences; see the module deviations).
    fn read_from_db(
        k: &Kernel,
        db: &mut DatabaseReader,
        dim: u64,
        version: u64,
    ) -> Result<Self> {
        let (rec, base) = read_parts(k, db, dim, version)?;
        Ok(Self {
            base: base?,
            dir_type: rec.dir_type,
            start_tangent: rec.start_tangent,
            end_tangent: rec.end_tangent,
        })
    }
}

/// `SmTangentField::ReadFromDB`: reads the tangent-field members (type, start and
/// end tangents) from `db`, then the `SmCrvOnSurf` part (image dimension `dim`,
/// database version `version`). ASCII values that fail to parse keep their previous
/// value (`0`, [`Vec3::UNDEF`]; upstream leaves them uninitialised).
///
/// # Errors
///
/// Those of the binary reads; [`SolidError::Unported`] for the `SmCrvOnSurf` part.
pub fn read_from_db(
    k: &Kernel,
    db: &mut DatabaseReader,
    dim: u64,
    version: u64,
) -> Result<TangentFieldRecord> {
    let (rec, base) = read_parts(k, db, dim, version)?;
    ignore_status(base)?;

    // all done
    Ok(rec)
}

/// The tangent-field members, then the result of the `SmCrvOnSurf` read.
fn read_parts(
    k: &Kernel,
    db: &mut DatabaseReader,
    dim: u64,
    version: u64,
) -> Result<(TangentFieldRecord, Result<CrvOnSurf>)> {
    let mut rec = TangentFieldRecord {
        dir_type: 0,
        start_tangent: Vec3::UNDEF,
        end_tangent: Vec3::UNDEF,
    };
    if db.file_type() == FileType::Ascii {
        if let Some(s) = db.in_stream_mut() {
            if let Some(v) = s.extract_ulong() {
                rec.dir_type = v;
            }
        }
        db.go_to_next_line();
        for v in [&mut rec.start_tangent, &mut rec.end_tangent] {
            if let Some(s) = db.in_stream_mut() {
                for coord in [&mut v.x, &mut v.y, &mut v.z] {
                    if let Some(x) = s.extract_double() {
                        *coord = x;
                    }
                }
            }
            db.go_to_next_line();
        }
    } else {
        rec.dir_type = db.read_ulong()?;

        rec.start_tangent.x = db.read_double()?;
        rec.start_tangent.y = db.read_double()?;
        rec.start_tangent.z = db.read_double()?;

        rec.end_tangent.x = db.read_double()?;
        rec.end_tangent.y = db.read_double()?;
        rec.end_tangent.z = db.read_double()?;
    }

    // read the base type (status ignored)
    Ok((rec, read_crv_on_surf(k, db, dim, version)))
}

// ---- unported callees -------------------------------------------------------------

/// `SmCrvOnSurf::ReadFromDB` into the tangent field.
fn read_crv_on_surf(
    k: &Kernel,
    db: &mut DatabaseReader,
    _dim: u64,
    version: u64,
) -> Result<CrvOnSurf> {
    CrvOnSurf::read_from_db(k, db, version)
}

/// `*m_pSurface == *rOther.m_pSurface`.
fn surface_eq<S: SurfaceEvaluate>(k: &Kernel, a: &S, b: &S) -> Result<bool> {
    a.surface_approx_eq(k, b)
}
