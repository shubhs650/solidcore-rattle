// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::geometry_write` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;
pub(crate) use ::solidcore_geometry5::topology::geometry_write::*;
pub(crate) use ::solidcore_geometry6::topology::geometry_write::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::tangent_field::TangentFieldCurve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::ball_patch::BallPatch;
use crate::surface::cone::Cone;
use crate::surface::procedural_blend::ProceduralBlend;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;
use crate::topology::database_io::{DatabaseWriter, FileType};

/// `pCrv->WriteToDB(rDB, lDBVersionNumber)`: writes `c` (without its type header) in
/// its own format.
///
/// # Errors
///
/// [`SolidError::Unported`] for a kind without a ported writer; those of the kind's
/// writer.
pub fn write_curve(c: &Curve, db: &mut DatabaseWriter, version: u64) -> Result<()> {
    write_curve_at(c, db, version, 0)
}

/// `pSrf->WriteToDB(rDB, lDBVersionNumber)`: writes `s` (without its type header) in
/// its own format.
///
/// # Errors
///
/// [`SolidError::Unported`] for a kind without a ported writer; those of the kind's
/// writer.
pub fn write_surface(s: &Surface, db: &mut DatabaseWriter, version: u64) -> Result<()> {
    write_surface_at(s, db, version, 0)
}
