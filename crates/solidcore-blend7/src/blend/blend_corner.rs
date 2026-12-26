// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::blend_corner::*;
pub(crate) use ::solidcore_blend2::blend::blend_corner::*;
pub(crate) use ::solidcore_blend3::blend::blend_corner::*;
pub(crate) use ::solidcore_blend4::blend::blend_corner::*;
pub(crate) use ::solidcore_blend5::blend::blend_corner::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) use crate::blend::blend_corner::event::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::blend_corner::patch::OP_EXACT;
pub(crate) use crate::blend::blend_corner::patch::{
    bernstein_product_21, foot_on_surface, foot_step, missing_defect, rational_span,
};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, test_g1_continuity,
};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::check_tangential_edgeuse_at_vertex;
use crate::blend::fillet_exact::{classify_exact_blend, BlendQuadric, BlendSpine, QuadricKind};
use crate::blend::fillet_geom::p1::{
    FilletBrep, FilletEdgeType, FilletGeomId, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverOps, FilletSurfaceGeneratorType};
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::global_solver::SolverOperation;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::BSplineCurveForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::p4::NoObject;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub(crate) mod ball {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::ball::*;
    pub(crate) use ::solidcore_blend2::blend::blend_corner::ball::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::ball::*;
}
pub(crate) mod chamfer {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::chamfer::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::chamfer::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::chamfer::*;
}
pub mod crossing_ends;
pub(crate) mod end {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::end::*;
    pub(crate) use ::solidcore_blend2::blend::blend_corner::end::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::end::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::end::*;
}
pub(crate) mod end_face_mitre {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::end_face_mitre::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::end_face_mitre::*;
}
pub(crate) use solidcore_kernel::blend::blend_corner::event;
pub(crate) mod mixed {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::mixed::*;
    pub(crate) use ::solidcore_blend2::blend::blend_corner::mixed::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::mixed::*;
}
pub mod mixed_saddle;
pub(crate) use solidcore_kernel::blend::blend_corner::on_face;
pub(crate) use solidcore_kernel::blend::blend_corner::patch;
pub(crate) use solidcore_kernel::blend::blend_corner::proved_trim;
pub(crate) mod rollover {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::rollover::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::rollover::*;
}
pub(crate) mod section_mitre {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::section_mitre::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::section_mitre::*;
}
pub(crate) mod separate_ends {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::separate_ends::*;
    pub(crate) use ::solidcore_blend5::blend::blend_corner::separate_ends::*;
}
pub(crate) mod setback {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::setback::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::setback::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::setback::*;
}
pub mod step_ends;
pub(crate) mod support_ball {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::support_ball::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::support_ball::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::support_ball::*;
}
pub(crate) mod swept {
    pub(crate) use ::solidcore_blend2::blend::blend_corner::swept::*;
    pub(crate) use ::solidcore_blend3::blend::blend_corner::swept::*;
}
pub(crate) mod tight_corner {
    pub(crate) use ::solidcore_blend1::blend::blend_corner::tight_corner::*;
    pub(crate) use ::solidcore_blend2::blend::blend_corner::tight_corner::*;
    pub(crate) use ::solidcore_blend4::blend::blend_corner::tight_corner::*;
    pub(crate) use crate::blend::blend_corner::tight_spec::TightCornerSpec;
}
pub(crate) use solidcore_kernel::blend::blend_corner::tight_spec;
