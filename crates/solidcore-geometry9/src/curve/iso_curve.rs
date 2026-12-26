// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::iso_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;
pub(crate) use ::solidcore_geometry6::curve::iso_curve::*;
pub(crate) use ::solidcore_geometry8::curve::iso_curve::*;
use crate::methods::*;

use crate::curve::curve::p2::{self as curve_base, ISO_CURVE_TYPE};
use crate::curve::curve::Curve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::Surface;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

/// Methods of [`IsoCurve`] that need more than its own crate has.
pub trait IsoCurveInGeometry9: Sized {
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl IsoCurveInGeometry9 for IsoCurve {
    /// Reads an iso curve from `db` (`ReadFromDB`): direction, iso parameter and flag,
    /// then the surface (type header and data). `version` is passed to the surface
    /// reader.
    ///
    /// # Errors
    ///
    /// Those of the stream reads; [`SolidError::InvalidInput`] for an unreadable ASCII
    /// surface type; [`SolidError::Unported`] (`SmSurface::ReadFromDB`).
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // curve locals
        let mut surf_param: u64 = 0;
        let mut iso_parameter = 0.0;
        let mut from_left: i32 = 0;

        if db.file_type() == FileType::Ascii {
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_ulong) {
                surf_param = v;
            }
            db.go_to_next_line();
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_double) {
                iso_parameter = v;
            }
            db.go_to_next_line();
            if let Some(v) = db.in_stream_mut().and_then(InputStream::extract_int) {
                from_left = v;
            }
            db.go_to_next_line();
        } else {
            surf_param = db.read_ulong()?;
            iso_parameter = db.read_double()?;
            from_left = db.read_boolean()?;
        }

        // compounding surface
        if db.file_type() == FileType::Ascii {
            db.go_to_next_line();
        }
        let Some(surface_type) = db.read_type(false)?.type_code else {
            return Err(SolidError::InvalidInput {
                operation: OP_READ,
                reason: "surface type not read",
            });
        };
        let surface = surface_read_from_db(k, surface_type, db, version)?;

        // load obj
        Self::from_surface(
            k,
            surface,
            // a code outside the enum behaves as a non-`SM_SP_U` value everywhere here
            SurfParamType::from_code(surf_param).unwrap_or(SurfParamType::Unknown),
            iso_parameter,
            from_left != 0,
            false,
        )
    }
}

/// `SmSurface::ReadFromDB(type, db, .., version)`: the concrete surface of the record.
fn surface_read_from_db(
    k: &Kernel,
    surface_type: i64,
    db: &mut DatabaseReader,
    version: u64,
) -> Result<Surface> {
    Surface::read_from_db(k, surface_type, db, version)
}
