// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::curve_bounded_surface` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2 as surface_p2;
use crate::surface::surface::p2::GeometricProperties;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

pub const OP_NEW: &str = "surface::curve_bounded_surface::CurveBoundedSurface::new";
pub const OP_READ: &str = "surface::curve_bounded_surface::CurveBoundedSurface::read_from_db";
pub const OP_WRITE: &str = "surface::curve_bounded_surface::CurveBoundedSurface::write_to_db";

/// `SmCurveBoundedSurface_TYPE`.
pub const TYPE: i64 = surface_p2::CURVE_BOUNDED_SURFACE_TYPE;
/// `GetTypeString()` of `SmCurveBoundedSurface`.
pub const TYPE_STRING: &str = "SmCurveBoundedSurface_TYPE";
/// `GetClassString()` of `SmCurveBoundedSurface`.
pub const CLASS_STRING: &str = "SmCurveBoundedSurface";

/// `SmCurveBoundedSurface::IsKindOf`: `SmCurveBoundedSurface_TYPE` or a base type.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    TYPE == t || surface_p2::is_kind_of(t)
}

/// The outputs of [`CurveBoundedSurface::evaluate_normal_section`]
/// (`EvaluateNormalSection`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NormalSection {
    /// `rTangentPlaneDirection`: the unit direction projected into the tangent plane.
    pub tangent_plane_direction: Vec3,
    /// `rdCurvatureValue`: the curvature of the surface curve in that direction.
    pub curvature: f64,
    /// `rSurfaceNormalVector`: the unit surface normal.
    pub normal: Vec3,
}

/// An ASCII count or flag: `0` when the extraction fails (C++11 `operator>>`).
pub fn ascii_ulong(db: &mut DatabaseReader) -> u64 {
    let v = db
        .in_stream_mut()
        .and_then(InputStream::extract_ulong)
        .unwrap_or(0);
    db.go_to_next_line();
    v
}

/// A boundary count as a length, bounded by the bytes left (each curve takes at
/// least one).
pub fn boundary_count(db: &DatabaseReader, count: u64) -> Result<usize> {
    let n = usize::try_from(count)
        .map_err(|_| SolidError::invalid_input(OP_READ, "boundary count too large"))?;
    db.ensure_available(n, 1, OP_READ)?;
    Ok(n)
}

/// A curve type header (`ReadType(type, &dim)`).
pub fn read_curve_type(db: &mut DatabaseReader) -> Result<(i64, u64)> {
    let header = db.read_type(true)?;
    let ty = header
        .type_code
        .ok_or_else(|| SolidError::invalid_input(OP_READ, "curve type not read"))?;
    let dim = header
        .dim
        .ok_or_else(|| SolidError::invalid_input(OP_READ, "curve dimension not read"))?;
    Ok((ty, dim))
}
