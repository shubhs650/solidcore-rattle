// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::projected_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;
pub(crate) use ::solidcore_geometry6::curve::projected_curve::*;
pub(crate) use ::solidcore_geometry8::curve::projected_curve::*;
use crate::methods::*;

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

/// Methods of [`ProjectedCurve`] that need more than its own crate has.
pub trait ProjectedCurveInGeometry9: Sized {
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl ProjectedCurveInGeometry9 for ProjectedCurve {
    /// Reads a projected curve written in database format `version` (`ReadFromDB`):
    /// the projection data (versions above 34 include the auxiliary vector), then
    /// the base curve's type header and the base curve. The result owns its base
    /// curve; its vectors are not normalised.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a short binary stream or an ASCII value
    /// upstream would leave uninitialised; those of [`Curve::read_from_db`].
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let undefined = || SolidError::InvalidInput {
            operation: OP_READ,
            reason: "value not extracted from a failed ASCII stream",
        };
        let ascii = db.file_type() == FileType::Ascii;

        // locals
        let mut proj_point = Vec3::UNDEF;
        let mut proj_vec = Vec3::UNDEF;
        let mut aux_data = Vec3::UNDEF;
        // version 34 = pre-rotation extension database format
        // version 36 = post-rotation extension database format (added member m_sAuxData)
        let with_aux = version > 34;
        let proj_type = if ascii {
            let mut vecs: Vec<&mut Vec3> = vec![&mut proj_point, &mut proj_vec];
            if with_aux {
                vecs.push(&mut aux_data);
            }
            for v in vecs {
                if let Some(s) = db.in_stream_mut() {
                    for coord in [&mut v.x, &mut v.y, &mut v.z] {
                        if let Some(x) = s.extract_double() {
                            *coord = x;
                        }
                    }
                }
                db.go_to_next_line();
            }
            let pt = db.in_stream_mut().and_then(InputStream::extract_ulong);
            db.go_to_next_line();
            pt.ok_or_else(undefined)?
        } else {
            let mut vecs: Vec<&mut Vec3> = vec![&mut proj_point, &mut proj_vec];
            if with_aux {
                vecs.push(&mut aux_data);
            }
            for v in vecs {
                v.x = db.read_double()?;
                v.y = db.read_double()?;
                v.z = db.read_double()?;
            }
            db.read_ulong()?
        };

        // base curve
        if ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let curve_type = header.type_code.ok_or_else(undefined)?;
        let curve_dim = header.dim.ok_or_else(undefined)?;
        let curve = Curve::read_from_db(k, curve_type, db, curve_dim, version)?;

        // load the obj
        Ok(Self {
            curve: Box::new(curve),
            proj_point,
            proj_vec,
            aux_data,
            proj_type: ProjectionType::from_code(proj_type).unwrap_or(ProjectionType::Unknown),
            owns_curve: OwnsCurve::Yes,
        })
    }
}
