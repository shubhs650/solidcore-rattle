// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry5::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::*;

pub mod p1;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p2::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p2::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p2::*;
}
pub mod p3;
pub(crate) mod p4 {
    pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p4::*;
    pub(crate) use ::solidcore_geometry7::intersect::curve_class::p4::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p4::*;
}
pub mod p5;
pub(crate) mod p6 {
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p6::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p6::*;
}
pub mod p7;
pub(crate) mod p8 {
    pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::p8::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::p8::*;
}
pub mod p9;

pub use p1::apply_point_solution;
pub(crate) use p1::compute_face_point_class;
pub use p1::cull_or_refine_cci_in_3d;
pub(crate) use p1::get_cci_geometry_in;
pub(crate) use p1::get_cci_surface_gaps;
pub use p1::get_connected_touches;
pub(crate) use p1::get_curve_curve_angle;
pub use p1::get_winding_count;
pub use p1::interval_obj_zone_tol_3d;
pub use p1::make_consistent_classifications;
pub use p1::object_dimension;
pub use p1::set_xsect_curve_through_point;
pub use p1::set_xsect_edge_through_point_in;
pub(crate) use p1::src_zone_tol_3d_of;
pub(crate) use p1::xsect_tol_2d_or_3d_for_classify_pair;
pub use p1::ApplyPointSolution;
pub use p1::ApplyPointSolutionInput;
pub(crate) use p1::CciGeometryRefs;
pub(crate) use p1::CciSurfaceGaps;
pub(crate) use p1::CrvDirOnFaceType;
pub(crate) use p1::CurveClassification;
pub(crate) use p1::CurveInterval;
pub(crate) use p1::IntervalPosition;
pub(crate) use p1::TouchData;
pub use p1::XSectThroughPoint;
pub use p1::CURVE_CLASSIFICATION_TYPE_STRING;
pub(crate) use p1::MAX_INTERVALS;
pub(crate) use p2::RefineCci;
pub(crate) use p2::ResetOptions;
pub use p3::change_edge_point_class_to_near_vertex;
pub(crate) use p3::curve_is_degenerate;
pub use p3::fix_problems_by_squeezing;
pub use p3::EdgeToleranceRaise;
pub(crate) use p3::FoundInterval;
pub(crate) use p3::NO_INTERVAL;
pub(crate) use p4::ClassificationInit;
pub(crate) use p7::set_do_filleting_geometry;
pub(crate) use p7::CoincidentMaybe;
pub use p7::PartialCoincidence;
pub use p7::VertexObjects;
pub(crate) use p7::UNDEF_LOOP_INDEX;
