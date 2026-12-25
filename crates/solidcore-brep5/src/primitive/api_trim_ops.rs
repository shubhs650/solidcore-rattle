// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::api_trim_ops` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::tol::USE_DEFAULT;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepIdentity;
use crate::surface::surface::Surface;
use crate::topology::brep::p10::{ProjectAndTrimOptions, ProjectEnv, TrimType};
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p8::FaceBuildEnv;
use crate::topology::loopuse::notify_ref;
use crate::topology::topology_traverser::Marks;
use crate::topology::trimming_tools::TrimInput;
use crate::topology::{Brep, FaceId};

pub const OP_PROJECT_PARALLEL: &str = "primitive::api_trim_ops::trim_project_parallel";
pub const OP_PROJECT_AND_TRIM: &str = "primitive::api_trim_ops::project_and_trim";

/// The tolerance `SmApiTrimSurfaceWith3dCurves` and `SmApiCreatePlanarFaces` pass.
pub const API_TOL: f64 = 0.01;

/// `new(*SmApiGetOrCreateContext()) SmBrep()`.
pub fn new_api_brep(k: &mut Kernel) -> Result<Brep> {
    crate::topology::brep::p3::new_brep(k, USE_DEFAULT, USE_DEFAULT)
}

/// The object [`trim_project_parallel`] trims (upstream an `SmObject*` that is a surface
/// or a B-rep).
#[derive(Debug)]
pub enum TrimObject {
    /// A surface without owner: it becomes the one face of a new B-rep.
    Surface(Box<Surface>),
    /// A B-rep, trimmed in place.
    Brep(Box<Brep>),
}
