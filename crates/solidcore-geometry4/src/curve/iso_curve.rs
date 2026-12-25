// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::iso_curve` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::{self as curve_base, ISO_CURVE_TYPE};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

pub const OP_UV_ISO_LINE: &str = "curve::iso_curve::IsoCurve::create_uv_iso_line";
pub const OP_READ: &str = "curve::iso_curve::IsoCurve::read_from_db";
