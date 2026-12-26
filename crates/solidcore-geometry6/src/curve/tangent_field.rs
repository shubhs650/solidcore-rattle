// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::tangent_field` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2 as curve_base;
use crate::curve::curve::p2::at;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, PI};
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType};

/// Orientation of an end curve's tangent (`SmOrientType`, `SM_OT_SAME` /
/// `SM_OT_OPPOSITE`) and where it is taken, for [`TangentField::create`].
#[derive(Debug, Clone, Copy)]
pub struct CurveEnd<'c> {
    /// The 3D curve meeting the base curve at this end.
    pub curve: &'c Curve,
    /// Parameter of the mated point on `curve`.
    pub param: f64,
    /// `true` (`SM_OT_OPPOSITE`): the field value is minus the curve's tangent.
    pub opposite: bool,
}

// ---- the curve kind -----------------------------------------------------------------

/// A tangent field as a curve object ([`crate::curve::curve::CurveKind::TangentField`]):
/// an `SmCrvOnSurf` base owning (or sharing) its UV curve and surface, plus the
/// tangent-field members. Only the virtuals `SmTangentField` overrides
/// (`Evaluate`, `EvaluatePoint`, `operator==`, `WriteToDB`, the type queries) are its
/// own; every other curve query is the base's ([`Self::base`]).
#[derive(Debug, Clone)]
pub struct TangentFieldCurve {
    /// The `SmCrvOnSurf` part.
    pub base: CrvOnSurf,
    /// `m_eType`, as stored (upstream casts whatever a file holds).
    pub dir_type: u64,
    /// `m_vStartTangentField`.
    pub start_tangent: Vec3,
    /// `m_vEndTangentField`.
    pub end_tangent: Vec3,
}

impl TangentFieldCurve {
    /// Copy the field as the same object, preserving the base's shared state.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            base: self.base.clone_exact_shared(),
            dir_type: self.dir_type,
            start_tangent: self.start_tangent,
            end_tangent: self.end_tangent,
        }
    }

    /// `SmTangentField_TYPE`.
    pub const TYPE: i64 = TANGENT_FIELD_TYPE;

    /// The tangent field on `base` with the members `m` (upstream's `this` when a
    /// base-class method of `base` calls a virtual).
    pub const fn from_parts(base: CrvOnSurf, m: TangentFieldMembers) -> Self {
        Self {
            base,
            dir_type: m.dir_type,
            start_tangent: m.start_tangent,
            end_tangent: m.end_tangent,
        }
    }

    /// The tangent-field members (without the base).
    pub const fn members(&self) -> TangentFieldMembers {
        TangentFieldMembers {
            dir_type: self.dir_type,
            start_tangent: self.start_tangent,
            end_tangent: self.end_tangent,
        }
    }

    /// The `SmCrvOnSurf` part.
    #[must_use]
    pub const fn base(&self) -> &CrvOnSurf {
        &self.base
    }

    /// The `SmCrvOnSurf` part, consuming the field.
    pub fn into_base(self) -> CrvOnSurf {
        self.base
    }

    /// The `SmCrvOnSurf` part, mutably (the base-class edits).
    pub fn base_mut(&mut self) -> &mut CrvOnSurf {
        &mut self.base
    }

    /// An exact evaluation copy (the base's [`CrvOnSurf::clone_for_evaluation`]).
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            base: self.base.clone_for_evaluation(depth)?,
            dir_type: self.dir_type,
            start_tangent: self.start_tangent,
            end_tangent: self.end_tangent,
        })
    }

    /// The raw interpolation type (`m_eType`).
    #[must_use]
    pub const fn dir_type_code(&self) -> u64 {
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

    /// The natural parameter interval (the base's `GetNaturalInterval`).
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        self.base.natural_interval()
    }

    /// `operator==`: the bases are equal (`SmCrvOnSurf::operator==`), then the same
    /// type and end tangents (upstream's tolerant vector equality).
    ///
    /// # Errors
    ///
    /// Those of [`CrvOnSurf::approx_eq`].
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // first check the base
        let mut rtn = self.base.approx_eq(k, &other.base)?;

        if rtn {
            // check equivalence of these objects
            rtn = self.dir_type == other.dir_type
                && self.start_tangent.approx_eq(other.start_tangent)
                && self.end_tangent.approx_eq(other.end_tangent);
        }

        // all done
        Ok(rtn)
    }
}
