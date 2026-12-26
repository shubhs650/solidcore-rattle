// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face_surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::query::face_surface::*;
pub use ::solidcore_brep7::query::face_surface::*;

use crate::error::query::QueryFailure;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::nurbs::knots::Side;
use crate::query::brep::BrepFaceServices;
use crate::surface::extend::Continuity;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::side::BoxSide;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection};
use crate::topology::brep_cache::CacheObject;
use crate::topology::face;
use crate::{Brep, FaceId, Kernel, Point2, Point3, Result, SolidError, Vec3};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::error::query::QueryFailure;

    /// A face of the caller's body without a surface is the caller's input, named, with
    /// upstream's null-pointer status.
    #[test]
    fn a_face_without_a_surface_is_refused_by_name() {
        let k = Kernel::default();
        let mut b = Brep::new();
        let f = crate::query::face::p2::tests::square(&mut b);
        b.face_mut(f).unwrap().surface = None;
        let e = face_surface_feet(&k, &b, f, &[Point3::new(0.0, 0.0, 0.0)]).unwrap_err();
        assert_eq!(
            e.query_failure(),
            Some(&QueryFailure::FaceWithoutSurface),
            "{e}"
        );
        assert_eq!(e.sm_status(), Some(crate::error::SM_ERR_NULL_POINTER));
        assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
    }
}
