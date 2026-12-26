// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::curve_bounded_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;
pub(crate) use ::solidcore_geometry6::surface::curve_bounded_surface::*;
pub(crate) use ::solidcore_geometry8::surface::curve_bounded_surface::*;
use crate::methods::*;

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

/// Methods of [`CurveBoundedSurface`] that need more than its own crate has.
pub trait CurveBoundedSurfaceInGeometry9: Sized {
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl CurveBoundedSurfaceInGeometry9 for CurveBoundedSurface {
    /// Reads a curve bounded surface written by [`Self::write_to_db`] (`ReadFromDB`):
    /// the boundary counts and implicit-outer flag, the basis surface (type header and
    /// record), then every 3D and every UV boundary curve (type and dimension header
    /// and record).
    ///
    /// Each UV boundary is dispatched on its own header type and the stream's
    /// `bImplicitOuter` flag is kept (`WR-43`). Upstream dispatches UV boundaries with
    /// the last 3D boundary's type (`0` when there are no 3D boundaries, failing with
    /// `SM_ERR`) and ignores the flag (`false`).
    ///
    /// # Errors
    ///
    /// Those of the stream reads, of [`Surface::read_from_db`] and of
    /// [`Curve::read_from_db`]; [`SolidError::InvalidInput`] for an unreadable type
    /// header (undefined upstream), nesting too deep or a boundary count larger than
    /// the input.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        db.enter_nested(OP_READ)?;
        let result = read_body(k, db, version);
        db.leave_nested();
        result
    }
}

/// The body of [`CurveBoundedSurface::read_from_db`].
fn read_body(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<CurveBoundedSurface> {
    // file type
    let ascii = db.file_type() == FileType::Ascii;

    // locals
    let (l3d_boundaries_size, luv_boundaries_size, implicit_outer) = if ascii {
        let a = ascii_ulong(db);
        let b = ascii_ulong(db);
        let implicit_outer = db
            .in_stream_mut()
            .and_then(InputStream::extract_int)
            .unwrap_or(0);
        db.go_to_next_line();
        (a, b, implicit_outer != 0)
    } else {
        let a = db.read_ulong()?;
        let b = db.read_ulong()?;
        let implicit_outer = db.read_boolean()?;
        (a, b, implicit_outer != 0)
    };

    // surface locals
    let mut s3d_curves = Vec::new();
    let mut suv_curves = Vec::new();

    // basis surface
    if ascii {
        db.go_to_next_line();
    }
    let basis_type = db
        .read_type(false)?
        .type_code
        .ok_or_else(|| SolidError::invalid_input(OP_READ, "basis surface type not read"))?;
    let basis_surface = Surface::read_from_db(k, basis_type, db, version)?;

    // for every 3d curve
    let n3d = boundary_count(db, l3d_boundaries_size)?;
    for _ in 0..n3d {
        let (l3d_type, l3d_dim) = read_curve_type(db)?;
        s3d_curves.push(Curve::read_from_db(k, l3d_type, db, l3d_dim, version)?);
    }

    // for every UV curve, with its own type (WR-43; upstream reuses the last 3D curve's)
    let nuv = boundary_count(db, luv_boundaries_size)?;
    for _ in 0..nuv {
        let (luv_type, luv_dim) = read_curve_type(db)?;
        suv_curves.push(Curve::read_from_db(k, luv_type, db, luv_dim, version)?);
    }

    // all done (WR-43: the implicit-outer flag read above is kept; upstream drops it)
    CurveBoundedSurface::new(basis_surface, s3d_curves, suv_curves, implicit_outer)
}
