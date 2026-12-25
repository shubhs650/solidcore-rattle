// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::concave_nxn` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::fillet_corner::topology::concave_nxn::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{defect, need, new_corner_vertex, shape_not_built, NxNTopologyEnv};
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p2::find_concave_edgeuses;
use crate::blend::fillet_corner::p3::{FilletCorner, FilletCornerKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletCornerId, FilletEdgeType, FilletVertexType,
};
use crate::error::blend::CornerShape;
use crate::error::{EntityRef, Result, SolidError};
use crate::intersect::point_class::PointClassType;
use crate::topology::edgeuse::p1 as eu1;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::blend::fillet_geom::p1::FilletBrep;
    use crate::blend::fillet_solver::p1::FilletSolver;
    use crate::kernel::Kernel;
    use crate::topology::Brep;

    fn run(kind: FilletCornerKind, set_back: f64) -> Result<()> {
        let k = Kernel::default();
        let mut target = Brep::new();
        let mut pseudo = FilletBrep::new();
        let solver = FilletSolver::new(1e-5, 1e-3, 0.01);
        let mut corner = FilletCorner::new(kind, None, None, None, 1e-3, 0.1);
        corner.set_back_dist = set_back;
        corner.make_concave_nxn_corner_topology(NxNTopologyEnv {
            k: &k,
            target: &mut target,
            pseudo: &mut pseudo,
            corner: FilletCornerId(0),
            solvers: vec![&solver; 3],
        })
    }

    #[test]
    fn concave_nxn_topology_rejects_other_kinds_setbacks_and_missing_input() {
        for (kind, set_back) in [
            (FilletCornerKind::ConvexNByN, 0.0),
            (FilletCornerKind::ConcaveNByN, 1.0),
            (FilletCornerKind::ConcaveNByN, 0.0),
        ] {
            assert!(matches!(
                run(kind, set_back),
                Err(SolidError::InvalidInput { .. })
            ));
        }
    }
}
