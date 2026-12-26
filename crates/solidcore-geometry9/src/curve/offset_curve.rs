// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::offset_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;
pub(crate) use ::solidcore_geometry6::curve::offset_curve::*;
pub(crate) use ::solidcore_geometry8::curve::offset_curve::*;
use crate::methods::*;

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

/// Methods of [`OffsetCurve`] that need more than its own crate has.
pub trait OffsetCurveInGeometry9: Sized {
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl OffsetCurveInGeometry9 for OffsetCurve {
    /// Reads an offset curve from `db` (`ReadFromDB`): normal, distance, interval,
    /// reversal flag, then the base curve's type header and data. `version` is the
    /// database version passed to the base curve's reader.
    ///
    /// # Errors
    ///
    /// A short binary read; those of [`DatabaseReader::read_type`] and
    /// [`Curve::read_from_db`] for the base curve.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        // init output object
        let mut c = Self::empty();

        // locals
        let mut normal = Vec3::UNDEF;
        let mut distance = 0.0;
        let mut ivl_min = 0.0;
        let mut ivl_max = 0.0;
        let mut reversed = 0;

        let ascii = db.file_type() == FileType::Ascii;
        if ascii {
            if let Some(s) = db.in_stream_mut() {
                for coord in [&mut normal.x, &mut normal.y, &mut normal.z] {
                    if let Some(x) = s.extract_double() {
                        *coord = x;
                    }
                }
            }
            db.go_to_next_line();
            if let Some(x) = db.in_stream_mut().and_then(InputStream::extract_double) {
                distance = x;
            }
            db.go_to_next_line();
            if let Some(s) = db.in_stream_mut() {
                for v in [&mut ivl_min, &mut ivl_max] {
                    if let Some(x) = s.extract_double() {
                        *v = x;
                    }
                }
            }
            db.go_to_next_line();
            if let Some(b) = db.in_stream_mut().and_then(InputStream::extract_int) {
                reversed = b;
            }
            db.go_to_next_line();
        } else {
            normal.x = db.read_double()?;
            normal.y = db.read_double()?;
            normal.z = db.read_double()?;
            distance = db.read_double()?;
            ivl_min = db.read_double()?;
            ivl_max = db.read_double()?;
            reversed = db.read_boolean()?;
        }

        // base curve
        if ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let base_type = header.type_code.unwrap_or(0);
        let base_dim = header.dim.unwrap_or(0);
        let base = Curve::read_from_db(k, base_type, db, base_dim, version)?;

        // load the obj
        c.base = Some(Box::new(base));
        c.normal = normal;
        c.distance = distance;
        // (status ignored upstream; fork 4803d6d passes it on: `SER`)
        c.interval.set_min_max(ivl_min, ivl_max)?;
        c.reversed = reversed;
        c.owns_curve = 1;
        c.base_linked = true;
        Ok(c)
    }
}
