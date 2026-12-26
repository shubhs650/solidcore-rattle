// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::intersect::topology_solver::*;
pub(crate) use ::solidcore_brep2::intersect::topology_solver::*;
pub(crate) use ::solidcore_brep3::intersect::topology_solver::*;

pub mod p1;
pub mod p2;

pub(crate) mod projected_bound {
    pub(crate) use ::solidcore_brep1::intersect::topology_solver::projected_bound::*;
    pub(crate) use ::solidcore_brep3::intersect::topology_solver::projected_bound::*;
}
