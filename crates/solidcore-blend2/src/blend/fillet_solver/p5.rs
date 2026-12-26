// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletCornerType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
#[cfg(feature = "test-support")]
use crate::curve::curve::p2::OwnerChange;
use crate::error::{ignored, EntityRef, Result, SolidError};
#[cfg(feature = "test-support")]
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::query::face::p2::{curve_on_classify, CurveOnClassifyObjects};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::topology::{edge, edgeuse::p1 as eu, edgeuse::p2, Brep, EdgeId, EdgeuseId};

#[path = "p5/recovery.rs"]
pub mod recovery;

#[path = "p5/rails_fit.rs"]
pub mod rails_fit;
#[cfg(feature = "test-support")]
pub use rails_fit::PassedCrossing;
pub use rails_fit::edge_bounds_material;
pub use rails_fit::edge_bounds_material_linked;
pub use rails_fit::inside_material;
pub(crate) use rails_fit::is_concave_edge;
pub use rails_fit::is_knife_edge;
pub use rails_fit::RailsFit;

/// Resolve handles used by `TestRollOver`, without assuming the two B-reps' arena
/// indices identify the same objects. Curves returned here must be resolvable by
/// the inherited classification geometry resolver.
pub trait RolloverObjects: CurveOnClassifyObjects<EntityRef> {
    /// Identity of a rail's 3D curve in the pseudo-B-rep.
    fn rail_curve(&self, rail: EdgeId) -> EntityRef;
    /// Identity of the original face's UV curve on the rail edgeuse's mate.
    fn rail_mate_uv_curve(&self, mate: EdgeuseId) -> Option<EntityRef>;
    /// The actual virtual `GetCornerType` result for the specified corner.
    ///
    /// # Errors
    /// A resolver must report an unresolved corner, rather than invent its type.
    fn corner_type(&self, corner: FilletCornerId) -> Result<FilletCornerType>;
}

pub use super::p1::RailOwnership as RolloverOwnership;

/// WR-301 (#485): the rail leaves its face only where it runs outside it. Neighbouring
/// intervals on the face or on its boundary (a rail touching a vertex of the boundary or
/// running along a piece of an edge, as a blend whose setback reaches exactly the rim of
/// a hole does) are joined into one, so the rollover sees only the intervals that leave
/// the face (tangency-labs/smlib `f6ed05a`).
pub fn join_intervals_on_face(fillets: &mut FilletBrep, rail: EdgeId) -> Result<()> {
    let cc = fillets
        .fillet_edge_mut(rail)?
        .curve_class
        .as_mut()
        .ok_or_else(|| SolidError::blend_null_defect(OP, JOIN_CLASSIFIED))?;
    for index in (1..cc.size()).rev() {
        let this = cc.at(index)?.mid;
        let prev = cc.at(index - 1)?.mid;
        if prev.point_class() == PointClassType::Unknown
            || this.point_class() == PointClassType::Unknown
        {
            continue;
        }
        if prev.point_class() != PointClassType::Face {
            cc.at_mut(index - 1)?.mid = this;
        }
        cc.connect_intervals(index, IntervalPosition::Start, false)?;
    }
    Ok(())
}

/// A rail lost the classification installed on it just before it was classified.
pub const LENT_CLASSIFICATION: &str = "the rail lost the curve classification installed on it just \
                                   before: `with_rail_classification` lends it in place and \
                                   puts it back";
/// The join found no classification on the rail (`SolidError::blend_null_defect`).
const JOIN_CLASSIFIED: &str = "the join of the rail's intervals on its face found no curve \
                               classification: `test_roll_over` installs it on the rail and \
                               classifies it just before";
/// The connection found no classification on the rail.
pub const CONNECT_CLASSIFIED: &str = "the connection of the rail's intervals found no curve \
                                  classification: it runs only on a rail `test_roll_over` has \
                                  just classified";
/// The refinement found no classification on the rail.
pub const REFINE_CLASSIFIED: &str = "the refinement found no curve classification on the rail: \
                                 `test_roll_over` installs it before it refines, and the \
                                 refinement puts back what it takes on every return";
/// The squeeze found no classification on the rail.
pub const SQUEEZE_CLASSIFIED: &str = "the squeeze of the rail's end intervals found no curve \
                                  classification: `test_roll_over` installs it before it \
                                  squeezes, and connecting intervals keeps it";
