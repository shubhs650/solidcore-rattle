// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::projected_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;

use crate::curve::curve::p2::{self as curve_base, Curve, PROJECTED_CURVE_TYPE};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::ProjectionType;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// A curve projected onto a plane (`SmProjectedCurve`).
#[derive(Debug)]
pub struct ProjectedCurve {
    /// `m_cpCurve`: the curve being projected.
    pub curve: Box<Curve>,
    /// `m_sProjPoint`: a point on the view plane (parallel, perspective) or on the
    /// rotation axis (rotation).
    pub proj_point: Point3,
    /// `m_sProjVec`: the view plane normal (parallel, perspective) or the rotation
    /// axis vector (rotation).
    pub proj_vec: Vec3,
    /// `m_sAuxData`: unused (parallel), the eye point (perspective), or the X axis
    /// of the plane spanned with the rotation axis (rotation).
    pub aux_data: Vec3,
    /// `m_eProjType`.
    pub proj_type: ProjectionType,
    /// `m_bOwnsCurve`.
    pub owns_curve: OwnsCurve,
}

/// The copy constructor: an owned base curve is copied ([`Curve::clone`], whose
/// B-spline copy fixes its knots up), a borrowed one exactly (the bounded exact copy:
/// no knot fix-up, owner kept), which is what sharing the borrowed pointer upstream
/// amounts to. Every other member is copied verbatim, and the enclosing
/// [`Curve::clone`] still resets *its* owner and identity.
///
/// The exact branch recurses over the copied base without a depth argument; that is
/// sound because every path that stores a base curve keeps the graph within
/// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING):
/// [`ProjectedCurve::new`] and [`ProjectedCurve::set_canonical`] check it,
/// [`ProjectedCurve::read_from_db`] reads its base through [`Curve::read_from_db`]
/// (bounded by [the database reader's nesting
/// limit](crate::topology::database_io::MAX_READ_NESTING)), and propagates from
/// bounded instances.
impl Clone for ProjectedCurve {
    fn clone(&self) -> Self {
        let curve = if self.owns_curve == OwnsCurve::No {
            self.curve.clone_exact_bounded()
        } else {
            (*self.curve).clone()
        };
        Self {
            curve: Box::new(curve),
            proj_point: self.proj_point,
            proj_vec: self.proj_vec,
            aux_data: self.aux_data,
            proj_type: self.proj_type,
            owns_curve: self.owns_curve,
        }
    }
}

impl ProjectedCurve {
    /// Exact evaluation copy after the caller validates the geometry depth.
    pub(crate) fn clone_exact_bounded(&self) -> Self {
        Self {
            curve: Box::new(self.curve.clone_exact_bounded()),
            proj_point: self.proj_point,
            proj_vec: self.proj_vec,
            aux_data: self.aux_data,
            proj_type: self.proj_type,
            owns_curve: self.owns_curve,
        }
    }

    /// An exact evaluation copy; `depth` is the base curve's depth in the shared
    /// `MAX_GEOMETRY_NESTING` (32) curve/surface/volume traversal.
    pub(crate) fn clone_for_evaluation(&self, depth: usize) -> Result<Self> {
        Ok(Self {
            curve: Box::new(self.curve.clone_for_evaluation_depth(depth)?),
            proj_point: self.proj_point,
            proj_vec: self.proj_vec,
            aux_data: self.aux_data,
            proj_type: self.proj_type,
            owns_curve: self.owns_curve,
        })
    }

    /// `SmProjectedCurve_TYPE`.
    pub const TYPE: i64 = PROJECTED_CURVE_TYPE;

    /// A projection of `curve` (constructor). Data not given keeps the member
    /// initialiser ([`Vec3::UNDEF`]); when `proj_vec` is given the vectors go
    /// through [`Self::make_ortho_normal`], whose status is ignored as upstream.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `curve` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1.
    pub fn new(
        curve: Curve,
        proj_point: Option<Point3>,
        proj_vec: Option<Vec3>,
        aux_data: Option<Vec3>,
        proj_type: ProjectionType,
        owns_curve: OwnsCurve,
    ) -> Result<Self> {
        check_geometry_nesting(NestedGeometry::Curve(&curve), 1, OP)?;
        let mut c = Self {
            curve: Box::new(curve),
            proj_point: proj_point.unwrap_or(Vec3::UNDEF),
            proj_vec: proj_vec.unwrap_or(Vec3::UNDEF),
            aux_data: aux_data.unwrap_or(Vec3::UNDEF),
            proj_type,
            owns_curve,
        };
        if proj_vec.is_some() {
            let _ = c.make_ortho_normal();
        }
        Ok(c)
    }

    /// The curve being projected.
    #[must_use]
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The point on the view plane or rotation axis (`m_sProjPoint`).
    #[must_use]
    pub const fn proj_point(&self) -> Point3 {
        self.proj_point
    }

    /// The view plane normal or rotation axis (`m_sProjVec`).
    #[must_use]
    pub const fn proj_vec(&self) -> Vec3 {
        self.proj_vec
    }

    /// The eye point or rotation plane X axis (`m_sAuxData`).
    #[must_use]
    pub const fn aux_data(&self) -> Vec3 {
        self.aux_data
    }

    /// The projection type (`m_eProjType`).
    #[must_use]
    pub const fn proj_type(&self) -> ProjectionType {
        self.proj_type
    }

    /// The ownership flag (`m_bOwnsCurve`).
    #[must_use]
    pub const fn owns_curve(&self) -> OwnsCurve {
        self.owns_curve
    }

    // ---- type queries ---------------------------------------------------------------

    /// `SmProjectedCurve_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmProjectedCurve_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmProjectedCurve_TYPE"
    }

    /// `"SmProjectedCurve"` (`GetClassString`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        "SmProjectedCurve"
    }

    /// True for `SmProjectedCurve_TYPE` and the `SmCurve` base types (`IsKindOf`).
    #[must_use]
    pub fn is_kind_of(t: i64) -> bool {
        t == Self::TYPE || curve_base::is_kind_of(t)
    }

    /// Image-space dimension: always 3 (`SmCurve(3)`).
    #[must_use]
    pub const fn dim(&self) -> u64 {
        3
    }

    /// `IsAnalytic`: `FALSE`.
    #[must_use]
    pub const fn is_analytic(&self) -> bool {
        false
    }

    /// `IsBounded`: that of the base curve.
    #[must_use]
    pub fn is_bounded(&self) -> bool {
        self.curve.is_bounded()
    }

    /// `operator==`: same object, or equal base curves (under
    /// [`Curve::approx_eq`]) and equal projection data (under [`Vec3::approx_eq`]).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::approx_eq`] on the base curves.
    pub fn approx_eq(&self, k: &Kernel, other: &Self) -> Result<bool> {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return Ok(true);
        }

        // check equivalence of these objects
        Ok((core::ptr::eq(core::ptr::from_ref(self.curve.as_ref()), core::ptr::from_ref(other.curve.as_ref()))
            || self.curve.approx_eq(k, &other.curve)?)
            && self.proj_point.approx_eq(other.proj_point)
            && self.proj_vec.approx_eq(other.proj_vec)
            && self.aux_data.approx_eq(other.aux_data)
            && self.proj_type == other.proj_type)
    }

    // ---- set up ---------------------------------------------------------------------

    /// Sets every canonical field, then [`Self::make_ortho_normal`]
    /// (`SetCanonical`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when `curve` nests deeper than
    /// [`MAX_GEOMETRY_NESTING`](crate::surface::surface::p2::MAX_GEOMETRY_NESTING) - 1
    /// (all fields are left unchanged); `SM_ERR` from [`Self::make_ortho_normal`]
    /// (the fields are set anyway).
    pub fn set_canonical(
        &mut self,
        curve: Curve,
        proj_point: Point3,
        proj_vec: Vec3,
        aux_data: Vec3,
        proj_type: ProjectionType,
        owns_curve: OwnsCurve,
    ) -> Result<()> {
        check_geometry_nesting(NestedGeometry::Curve(&curve), 1, OP)?;
        *self.curve = curve;
        self.proj_point = proj_point;
        self.proj_vec = proj_vec;
        self.aux_data = aux_data;
        self.proj_type = proj_type;
        self.owns_curve = owns_curve;

        // unitize and orthoganlize ProjVec and AuxData
        self.make_ortho_normal()
    }

    /// Unitizes the projection vector and, for rotations, replaces the auxiliary
    /// vector by its unit component normal to the projection vector
    /// (`MakeOrthoNormal`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the projection vector (or, for rotations, the auxiliary
    /// vector) is uninitialised or zero; `SM_ERR_INVALID_INPUT` when the auxiliary
    /// vector is parallel to the projection vector (it becomes `(0, 0, 1)`).
    pub fn make_ortho_normal(&mut self) -> Result<()> {
        // when ProjVec is nonZero - unitize it
        let proj_init = self.proj_vec.is_initialized();
        let proj_zero = self.proj_vec.is_zero(EFF_ZERO);
        if proj_init && !proj_zero {
            self.proj_vec = self.proj_vec.unitize_or_z();
        } else {
            return Err(SolidError::curve(OP, CurveFailure::ProjectionVectorZero));
        }

        // for rotations - make the sAuxData vector orthonormal to the ProjVec
        if self.proj_type == ProjectionType::Rotation {
            // when xAuxData is nonZero - make orthonormal to ProjVec
            let aux_init = self.aux_data.is_initialized();
            let aux_zero = self.aux_data.is_zero(EFF_ZERO);
            if aux_init && !aux_zero {
                self.aux_data = self.proj_vec.normal_in_plane(self.aux_data);
                // SER(Unitize()): a zero vector becomes (0, 0, 1) and fails
                let zero = self.aux_data.length_squared() < EFF_ZERO_SQ;
                self.aux_data = self.aux_data.unitize_or_z();
                if zero {
                    return Err(SolidError::curve(
                        OP,
                        CurveFailure::AuxiliaryAlongProjection,
                    ));
                }
            } else {
                return Err(SolidError::curve(OP, CurveFailure::AuxiliaryVectorZero));
            }
        }
        Ok(())
    }

    // ---- queries passed to the base curve -------------------------------------------

    /// The natural interval of the base curve (`GetNaturalInterval`).
    #[must_use]
    pub fn natural_interval(&self) -> Extent1d {
        // pass the call along
        self.curve.natural_interval()
    }
}
