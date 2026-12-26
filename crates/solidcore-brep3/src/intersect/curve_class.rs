// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::*;
pub(crate) use ::solidcore_brep2::intersect::curve_class::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
    pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p1::*;
    pub(crate) use ::solidcore_brep1::intersect::curve_class::p1::*;
    pub(crate) use ::solidcore_brep2::intersect::curve_class::p1::*;
}
pub mod p2;
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p3::*;
    pub(crate) use ::solidcore_geometry7::intersect::curve_class::p3::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p3::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p3::*;
    pub(crate) use ::solidcore_brep1::intersect::curve_class::p3::*;
}
pub mod p4;
pub(crate) mod p5 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p5::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p5::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p5::*;
    pub(crate) use ::solidcore_brep1::intersect::curve_class::p5::*;
    pub(crate) use ::solidcore_brep2::intersect::curve_class::p5::*;
}
pub(crate) mod p6 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_brep2::intersect::curve_class::p6::*;
}
pub mod p7;
pub(crate) mod p8 {
    pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p8::*;
}
pub(crate) mod p9 {
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p9::*;
    pub(crate) use ::solidcore_brep1::intersect::curve_class::p9::*;
}
pub mod refused_vertex_run;

pub(crate) use p1::{
    apply_point_solution, compute_face_point_class, cull_or_refine_cci_in_3d, get_cci_geometry_in,
    get_cci_surface_gaps, get_connected_touches, get_curve_curve_angle, get_winding_count,
    interval_obj_zone_tol_3d, make_consistent_classifications, object_dimension,
    set_xsect_curve_through_point, set_xsect_edge_through_point_in, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, ApplyPointSolution, ApplyPointSolutionInput,
    CciGeometryRefs, CciSurfaceGaps, CrvDirOnFaceType, CurveClassification, CurveInterval,
    IntervalPosition, TouchData, XSectThroughPoint, CURVE_CLASSIFICATION_TYPE_STRING,
    MAX_INTERVALS,
};
pub use p2::refine_cci_to_surfaces;
pub(crate) use p2::RefineCci;
pub(crate) use p2::ResetOptions;
pub(crate) use p3::{
    change_edge_point_class_to_near_vertex, curve_is_degenerate, fix_problems_by_squeezing,
    EdgeToleranceRaise, FoundInterval, NO_INTERVAL,
};
pub(crate) use p4::squeeze_out_smallest_interval;
pub(crate) use p4::ClassificationInit;
pub use p4::LoopCrossings;
pub(crate) use p7::set_do_filleting_geometry;
pub(crate) use p7::CoincidentMaybe;
pub(crate) use p7::PartialCoincidence;
pub(crate) use p7::VertexObjects;
pub(crate) use p7::UNDEF_LOOP_INDEX;
