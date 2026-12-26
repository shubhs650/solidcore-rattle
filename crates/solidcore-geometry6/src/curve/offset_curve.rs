// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Implicit offset curves: a base curve moved a constant distance along the unit
//! binormal `C'(t) x N` of a fixed offset-plane normal `N` (`SmOffsetCurve`).
//!
//! Upstream: `source/SMLib/inc/SmOffsetCurve.h`, `source/SMLib/src/SmOffsetCurve.cpp`.
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`OffsetCurve`]                              | `SmOffsetCurve`                                  |
//! | [`OffsetCurve::new`]                         | `SmOffsetCurve(ULONG, const SmCurve&, const SmExtent1d&, const SmVector3d&, double, SmBoolean)` |
//! | [`OffsetCurve::empty`]                       | `SmOffsetCurve()` (the empty I/O constructor)    |
//! | [`OffsetCurve::copy`], `Clone`               | `SmOffsetCurve(const SmOffsetCurve&)`, `Copy`    |
//! | `Drop` (implicit)                            | `~SmOffsetCurve`                                 |
//! | [`OffsetCurve::approx_eq`]                   | `operator==`                                     |
//! | [`OffsetCurve::evaluate`]                    | `Evaluate`                                       |
//! | [`OffsetCurve::evaluate_point`]              | `EvaluatePoint`                                  |
//! | [`OffsetCurve::natural_interval`]            | `GetNaturalInterval`                             |
//! | [`OffsetCurve::knots`]                       | `GetKnots`                                       |
//! | [`OffsetCurve::number_natural_knots`]        | `GetNumberNaturalKnots`                          |
//! | [`OffsetCurve::calculate_continuities`]      | `CalculateContinuities`                          |
//! | [`OffsetCurve::set_context`]                 | `SetContext`                                     |
//! | [`OffsetCurve::reverse_parameterization`]    | `ReverseParameterization`                        |
//! | [`OffsetCurve::trim`]                        | `Trim`                                           |
//! | [`OffsetCurve::read_from_db`]                | `ReadFromDB`                                     |
//! | [`OffsetCurve::write_to_db`]                 | `WriteToDB`                                      |
//! | [`OffsetCurve::TYPE`], [`OffsetCurve::type_code`], [`OffsetCurve::type_string`], [`OffsetCurve::class_string`] | `GetType`, `GetTypeString`, `GetClassString` (`SM_COMMON`) |
//! | [`OffsetCurve::is_kind_of`]                  | `IsKindOf`                                       |
//!
//! Deviations:
//! - **Nesting.** `new` returns `InvalidInput` when the base curve would nest
//!   deeper than [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING)
//!   (32; upstream fixtures nest at most 3), which bounds the recursive dispatch,
//!   cloning and dropping of nested geometry (no limit upstream).
//! - **Base curve.** Upstream keeps a pointer to the base curve, owned (deleted with
//!   the offset, deep-copied by the copy constructor) or shared (`bOwnsCurve =
//!   FALSE`). The port always owns its base curve by value ([`Box<Curve>`]): a
//!   shared base becomes a clone, which evaluates identically. `operator==`'s pointer
//!   test (`m_pCurve == rOther.m_pCurve`) therefore becomes the base curves'
//!   `operator==`. The ownership flag is kept ([`OffsetCurve::owns_curve`]) for
//!   callers that mirror upstream; the base curve's owner link back to the offset
//!   curve (`SetOwner(this)`) is recorded as [`OffsetCurve::base_linked`] (the
//!   offset curve has no object key), which `AssertValid` reads.
//!   The copy constructor's failure path for a base curve without `Copy` (upstream
//!   then shares the pointer and deletes it twice) is a plain clone.
//! - **`Clone`.** `Clone` is the copy constructor: a borrowed base curve becomes an
//!   exact copy that keeps its raw knots and owner (upstream shares the pointer), an
//!   owned one is copied through [`Curve::clone`] and the ownership flag becomes
//!   `TRUE` (the empty curve's `UNSURE` included). Upstream's copy constructor is
//!   undefined for the empty curve (it dereferences the null base); the port keeps it
//!   a defined empty value instead.
//! - **Context and notifications.** `SmContext` arguments are dropped
//!   (`SetContext` is a no-op), as are the `SM_NO_PRE_EDIT`/`SM_NO_POST_EDIT`
//!   notifications of `Trim` and `ReverseParameterization`: the offset curve keeps
//!   no cache here. The base-class constructors (`SmCurve(ULONG)`, `SmCurve(const
//!   SmCurve&)`, unit `curve.curve_p5`) only set the dimension, kept in
//!   [`OffsetCurve::dim`].
//! - **Booleans.** `m_bIsReversed` is an `SmBoolean` (`int`): it is kept as the
//!   `i32` upstream stores (`0`/`1`, `UNSURE` = `2` in the empty constructor, or
//!   whatever `ReadFromDB` read), so `operator==` and the reversal toggle behave as
//!   upstream. An ASCII `ReadFromDB` whose boolean extraction is skipped (the stream
//!   already failed) leaves upstream's local uninitialised; the port uses `0`.
//! - **Out-params** become return values. `ReverseParameterization` ignores the
//!   status of `SetMinMax` as upstream; when it fails the new interval is the
//!   caller's untouched default ([`Extent1d::new`]). `Evaluate`'s recursive
//!   non-zero-tangent call ignores its status as upstream: a failure leaves the
//!   first derivative uninitialised ([`Vec3::UNDEF`]), except for
//!   [`SolidError::Unported`], which is always propagated.
//! - **`ReadFromDB`** always builds a new curve (upstream's "fill the curve passed
//!   in" branch has no counterpart; its type and dimension arguments are unused
//!   upstream and dropped). The base curve is read through
//!   [`Curve::read_from_db`].
//! - **Not ported here.** `SetOffsetDistance`, `AssertValid`
//!   (ported with the other B-rep checks in `topology::brep::validation`), `GetMemoryUsed`, `Dump`, `GetBaseCurve`, `GetRootCurve`,
//!   `GetOffsetDistance`, `GetOffsetNormal` and `GetMaxAnalyticDomain` are not part
//!   of this unit; plain getters are provided for the data.
//! - **Derivative order bound.** `Evaluate` returns [`SolidError::InvalidInput`] when
//!   `num_derivs` exceeds [`crate::curve::MAX_EVAL_DERIVS`] (upstream fills a
//!   caller-supplied array of any length; the port's output `Vec` must not be sized by
//!   an unbounded caller value).
pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;

use crate::curve::curve::p2::{is_kind_of as curve_is_kind_of, Curve, OFFSET_CURVE_TYPE};
use crate::error::curve::CurveFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_curve_at;

// `UNSURE` (`SmTypes.h`), the initial `SmBoolean` members of the empty constructor.
use crate::error::SM_UNSURE as UNSURE;

/// An implicit offset of a base curve (`SmOffsetCurve`):
///
/// ```text
/// O(t) = C(t) + D * B(t) / |B(t)|,   B(t) = C'(t) x N
/// ```
///
/// with `N` the unit offset-plane normal and `D` the offset distance (positive to
/// the right of the curve seen from above the offset plane). With the reversal flag
/// set, `t` is mirrored within the curve interval first.
#[derive(Debug)]
pub struct OffsetCurve {
    /// Image-space dimension (`SmCurve::m_lDim`).
    pub dim: u64,
    /// The base curve (`m_pCurve`); `None` only for [`OffsetCurve::empty`].
    pub base: Option<Box<Curve>>,
    /// Unit normal of the offset plane (`m_vOffsetPlaneNorm`).
    pub normal: Vec3,
    /// Offset distance (`m_dOffsetDistance`).
    pub distance: f64,
    /// Domain of the base curve used by the offset (`m_vCurveInterval`).
    pub interval: Extent1d,
    /// Parameterisation reversed (`m_bIsReversed`, an `SmBoolean`).
    pub reversed: i32,
    /// Whether upstream would own (delete) the base curve (`m_bOwnsCurve`).
    pub owns_curve: i32,
    /// Whether upstream's base curve names this object as its owner
    /// (`m_pCurve->GetOwner() == this`): the constructor links an owned base and
    /// `ReadFromDB` the base it reads; the copy constructor's copied (or shared) base
    /// is not linked to the copy.
    pub base_linked: bool,
}

impl Clone for OffsetCurve {
    /// The copy constructor (`SmOffsetCurve(const SmOffsetCurve&)`): a borrowed base
    /// (`m_bOwnsCurve == FALSE`) is shared upstream, so here it is an exact copy that
    /// keeps its raw knots and owner (`Curve::clone` would fix the knots up); an owned
    /// one is copied through the base's copy constructor ([`Curve::clone`]) and the
    /// flag becomes `TRUE`, as upstream sets it after the copy. The exact helper is
    /// infallible here: [`OffsetCurve::new`] bounds the geometry nesting and the
    /// database reader bounds its recursion, so the copied base cannot exceed
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING).
    ///
    /// The empty curve (no base, `UNSURE` ownership) stays a defined empty value: copying
    /// it upstream dereferences the null base (undefined), so it is not modelled. An
    /// owned base without a `Copy` (a Hermite curve) is left sharing the base upstream
    /// and deleted twice; the port clones it instead, as [`OffsetCurve::copy`] documents.
    fn clone(&self) -> Self {
        let base = match &self.base {
            Some(b) if self.owns_curve == 0 => Some(Box::new(b.clone_exact_bounded())),
            b => b.clone(),
        };
        Self {
            dim: self.dim,
            base,
            normal: self.normal,
            distance: self.distance,
            interval: self.interval,
            reversed: self.reversed,
            owns_curve: i32::from(self.owns_curve != 0),
            base_linked: false,
        }
    }
}

impl OffsetCurve {
    /// Exact evaluation copy after the caller validates the geometry depth.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            dim: self.dim,
            base: self
                .base
                .as_deref()
                .map(|c| Box::new(c.clone_exact_bounded())),
            normal: self.normal,
            distance: self.distance,
            interval: self.interval,
            reversed: self.reversed,
            owns_curve: self.owns_curve,
            base_linked: self.base_linked,
        }
    }

    /// An exact evaluation copy, retaining raw flags and the base curve's owner.
    /// `depth` is the base's depth in the shared `MAX_GEOMETRY_NESTING` (32) geometry traversal.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            dim: self.dim,
            base: self
                .base
                .as_deref()
                .map(|c| c.clone_for_evaluation_depth(depth).map(Box::new))
                .transpose()?,
            normal: self.normal,
            distance: self.distance,
            interval: self.interval,
            reversed: self.reversed,
            owns_curve: self.owns_curve,
            base_linked: self.base_linked,
        })
    }

    /// `SmOffsetCurve_TYPE` (`CURV_BASE_TYPE + 36`).
    pub const TYPE: i64 = OFFSET_CURVE_TYPE;

    /// The offset of `base` over `interval` at `distance` in the plane with normal
    /// `normal` (unitised; a zero vector becomes `(0, 0, 1)` as upstream), of image
    /// dimension `dim`. `owns_curve` is upstream's `bOwnsCurve` (default `FALSE`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `base` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    pub fn new(
        dim: u64,
        base: Curve,
        interval: Extent1d,
        normal: Vec3,
        distance: f64,
        owns_curve: bool,
    ) -> Result<Self> {
        check_geometry_nesting(NestedGeometry::Curve(&base), 1, OP_BASE)?;
        Ok(Self {
            dim,
            base: Some(Box::new(base)),
            // SE(m_vOffsetPlaneNorm.Unitize()): status ignored
            normal: normal.unitize_or_z(),
            distance,
            interval,
            reversed: 0,
            owns_curve: i32::from(owns_curve),
            // if ( m_bOwnsCurve == TRUE ) { m_pCurve->SetOwner(this) ; }
            base_linked: owns_curve,
        })
    }

    /// The empty curve built for reading (`SmOffsetCurve()`): dimension 3, no base
    /// curve, uninitialised normal, distance `SM_UNDEF_DOUBLE`, an "inside out"
    /// interval and `UNSURE` flags.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            dim: 3,
            base: None,
            normal: Vec3::UNDEF,
            distance: UNDEF_DOUBLE,
            interval: Extent1d::new(),
            reversed: UNSURE,
            owns_curve: UNSURE,
            base_linked: false,
        }
    }

    /// `Copy` (the copy constructor): an equal offset curve. An owned base curve
    /// (`TRUE` or `UNSURE`) is copied and owned by the copy; a borrowed one is shared
    /// upstream, so here it is an exact copy that keeps its owner (`Curve::clone`
    /// would fix its knots up).
    ///
    /// # Errors
    ///
    /// Those of `Curve::clone_for_evaluation` on a borrowed base curve (geometry
    /// nested too deeply).
    pub fn copy(&self) -> Result<Self> {
        let base = match &self.base {
            Some(b) if self.owns_curve == 0 => Some(Box::new(b.clone_for_evaluation()?)),
            b => b.clone(),
        };
        Ok(Self {
            dim: self.dim,
            base,
            normal: self.normal,
            distance: self.distance,
            interval: self.interval,
            reversed: self.reversed,
            owns_curve: i32::from(self.owns_curve != 0),
            base_linked: false,
        })
    }

    /// Image-space dimension (`GetDim`).
    #[must_use]
    pub const fn dim(&self) -> u64 {
        self.dim
    }

    /// The base curve (`GetBaseCurve`), `None` for an empty curve.
    #[must_use]
    pub fn base_curve(&self) -> Option<&Curve> {
        self.base.as_deref()
    }

    /// The unit offset-plane normal (`GetOffsetNormal`).
    #[must_use]
    pub const fn offset_normal(&self) -> Vec3 {
        self.normal
    }

    /// The offset distance (`GetOffsetDistance`).
    #[must_use]
    pub const fn offset_distance(&self) -> f64 {
        self.distance
    }

    /// Whether the parameterisation is reversed (`m_bIsReversed != FALSE`).
    #[must_use]
    pub const fn is_reversed(&self) -> bool {
        self.reversed != 0
    }

    /// The raw `SmBoolean` value of `m_bIsReversed`.
    #[must_use]
    pub const fn reversed_flag(&self) -> i32 {
        self.reversed
    }

    /// The raw `SmBoolean` value of `m_bOwnsCurve`.
    #[must_use]
    pub const fn owns_curve(&self) -> i32 {
        self.owns_curve
    }

    /// Whether upstream's base curve names this object as its owner (see the
    /// `base_linked` field).
    #[must_use]
    pub const fn base_linked(&self) -> bool {
        self.base_linked
    }

    /// The base curve, or `SM_ERR_NULL_POINTER` for an empty curve (upstream
    /// dereferences a null pointer).
    pub fn base(&self) -> Result<&Curve> {
        self.base
            .as_deref()
            .ok_or_else(|| SolidError::curve(OP_BASE, CurveFailure::OffsetWithoutBase))
    }

    /// `operator==`: same dimension, equal base curves, normals and intervals, offset
    /// distances within the scaled zero and the same reversal flag.
    ///
    /// # Errors
    ///
    /// Those of [`Curve::approx_eq`] on the base curves.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base (SmCurve::operator==: same type, same dimension)
        if self.dim != other.dim {
            return Ok(false);
        }

        // check equivalence of these objects
        let bases = match (&self.base, &other.base) {
            (None, None) => true,
            (Some(a), Some(b)) => a.approx_eq(k, b)?,
            _ => false,
        };
        Ok(bases
            && self.normal.approx_eq(other.normal)
            && is_zero(self.distance - other.distance)
            && self.interval.are_same(&other.interval)
            && self.reversed == other.reversed)
    }

    /// The natural interval (`GetNaturalInterval`): the curve interval.
    #[must_use]
    pub const fn natural_interval(&self) -> Extent1d {
        self.interval
    }

    /// The parameter on the base curve (mirrored within the interval when
    /// reversed).
    pub fn base_parameter(&self, t: f64) -> f64 {
        if self.reversed != 0 {
            self.interval.min() + self.interval.max() - t
        } else {
            t
        }
    }

    /// `SetContext`: contexts are not modelled, nothing to do.
    pub const fn set_context(&self) {}

    /// Reverses the parameterisation (`ReverseParameterization`) by toggling the
    /// reversal flag, and returns the image of `old_interval` (mirrored within the
    /// curve interval). The offset direction does not change.
    #[must_use]
    pub fn reverse_parameterization(&mut self, old_interval: &Extent1d) -> Extent1d {
        // Calculate the return argument.
        let inv = |v: f64| self.interval.inversion(v).parameter.unwrap_or(UNDEF_DOUBLE);
        let old_t_min = inv(old_interval.min());
        let old_t_max = inv(old_interval.max());

        let new_t_min = self.interval.evaluate(1.0 - old_t_max);
        let new_t_max = self.interval.evaluate(1.0 - old_t_min);

        // (status ignored upstream: the caller's interval stays as it was)
        let mut new_interval = Extent1d::new();
        let _ = new_interval.set_min_max(new_t_min, new_t_max);

        // Do the reversal.
        self.reversed = i32::from(self.reversed == 0);
        new_interval
    }

    /// Trims the curve to `trim_interval` (`Trim`): sets the curve interval (unless
    /// `interval_only`, upstream `bNotify == UNSURE`). The interval is not snapped.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the *current* curve interval is not inside the base curve's
    /// natural interval (within `EFF_ZERO`; upstream checks the old interval, not
    /// the new one).
    pub fn trim(&mut self, trim_interval: &Extent1d, interval_only: bool) -> Result<()> {
        // Check compatibility with base curve.
        let base_ivl = self.base()?.natural_interval();
        if !self.interval.is_contained_by(&base_ivl, EFF_ZERO) {
            return Err(SolidError::curve(
                OP_TRIM,
                CurveFailure::IntervalOutsideBase,
            ));
        }

        // Trim when asked
        if !interval_only {
            self.interval = *trim_interval;
        }
        Ok(())
    }

    /// `WriteToDB`, the record [`OffsetCurve::read_from_db`] reads: normal, distance,
    /// interval, reversal flag, then the base curve's type header and record, as a
    /// curve nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for the empty curve (upstream dereferences its null
    /// base); those of [`write_curve_at`] for the base.
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64, depth: usize) -> Result<()> {
        let base = self
            .base
            .as_deref()
            .ok_or_else(|| SolidError::curve(OP_WRITE, CurveFailure::OffsetWithoutBase))?;
        let n = self.normal;
        let (lo, hi) = (self.interval.min(), self.interval.max());
        let ascii = db.file_type() == FileType::Ascii;
        if ascii {
            db.out_reals(&[n.x, n.y, n.z]);
            db.out_str(" SmOffsetCurve Offset Plane Normal \n");
            db.out_f64(self.distance);
            db.out_str(" SmOffsetCurve Offset Distance \n");
            db.out_reals(&[lo, hi]);
            db.out_str(" SmOffsetCurve Offset Curve Interval \n");
            db.out_i64(self.reversed.into());
            db.out_str(" SmOffsetCurve IsReversed \n");
        } else {
            db.write_doubles(&[n.x, n.y, n.z, self.distance, lo, hi]);
            db.write_boolean(self.reversed);
        }

        // base curve
        if ascii {
            db.out_str(" OffsetCurve->BaseCurve \n");
        }
        db.write_type(base.type_code(), Some(base.dim()));
        write_curve_at(base, db, version, depth + 1)
    }

    /// `SmOffsetCurve_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmOffsetCurve_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmOffsetCurve_TYPE"
    }

    /// `"SmOffsetCurve"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmOffsetCurve"
    }

    /// True for `SmOffsetCurve_TYPE` and its base types (`IsKindOf`).
    #[must_use]
    pub fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || curve_is_kind_of(t)
    }
}
