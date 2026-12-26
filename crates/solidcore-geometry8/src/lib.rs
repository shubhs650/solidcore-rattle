// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 8 of 10, mostly `surface` and `curve`.
//!
//! A part of `solidcore-kernel`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub(crate) use ::solidcore_base::*;
pub(crate) use ::solidcore_geom::*;
pub(crate) use ::solidcore_geometry1::*;
pub(crate) use ::solidcore_geometry2::*;
pub(crate) use ::solidcore_geometry3::*;
pub(crate) use ::solidcore_geometry4::*;
pub(crate) use ::solidcore_geometry5::*;
pub(crate) use ::solidcore_geometry6::*;
pub(crate) use ::solidcore_geometry7::*;

pub(crate) mod error {
    pub(crate) use ::solidcore_base::error::*;
    pub(crate) mod blend {
        pub(crate) use ::solidcore_base::error::blend::*;
        pub(crate) use no_room::FitKind;
    }
}
pub(crate) mod kernel {
    pub(crate) use ::solidcore_base::kernel::*;
    pub(crate) use ::solidcore_geometry4::kernel::*;
    pub(crate) use ::solidcore_geometry6::kernel::*;
}
pub(crate) mod math {
    pub(crate) use ::solidcore_base::math::*;
    pub(crate) use ::solidcore_geom::math::*;
}
pub mod topology;
pub(crate) mod beside {
    pub(crate) use ::solidcore_base::beside::*;
    pub(crate) use ::solidcore_geometry6::beside::*;
}
pub mod blend;
pub mod curve;
pub(crate) mod eval {
    pub(crate) use ::solidcore_base::eval::*;
    pub(crate) use ::solidcore_geom::eval::*;
    pub(crate) use ::solidcore_geometry1::eval::*;
    pub(crate) use ::solidcore_geometry2::eval::*;
    pub(crate) use ::solidcore_geometry3::eval::*;
    pub(crate) use ::solidcore_geometry4::eval::*;
    pub(crate) use ::solidcore_geometry5::eval::*;
    pub(crate) use ::solidcore_geometry7::eval::*;
    pub(crate) mod agreement {
        pub(crate) use ::solidcore_geometry5::eval::agreement::*;
        pub(crate) use ::solidcore_geometry7::eval::agreement::*;
    }
    pub(crate) mod constraint {
        pub(crate) use ::solidcore_base::eval::constraint::*;
        pub(crate) use ::solidcore_geometry2::eval::constraint::*;
    }
    pub(crate) mod form {
        pub(crate) use ::solidcore_base::eval::form::*;
        pub(crate) use ::solidcore_geometry3::eval::form::*;
    }
    pub(crate) mod form_guide_curves {
        pub(crate) use ::solidcore_geometry1::eval::form_guide_curves::*;
        pub(crate) use ::solidcore_geometry2::eval::form_guide_curves::*;
        pub(crate) use ::solidcore_geometry3::eval::form_guide_curves::*;
    }
    pub(crate) mod forms_view_queries {
        pub(crate) use ::solidcore_base::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry1::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::*;
        pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::*;
        pub(crate) mod native_face {
            pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::native_face::*;
            pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::native_face::*;
            pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::native_face::*;
        }
    }
    pub(crate) mod geometry {
        pub(crate) use ::solidcore_geom::eval::geometry::*;
        pub(crate) use ::solidcore_geometry1::eval::geometry::*;
    }
    pub(crate) mod label {
        pub(crate) use ::solidcore_geometry3::eval::label::*;
        pub(crate) use ::solidcore_geometry4::eval::label::*;
    }
    pub(crate) mod normal_section {
        pub(crate) use ::solidcore_geometry2::eval::normal_section::*;
        pub(crate) use ::solidcore_geometry4::eval::normal_section::*;
    }
    pub(crate) mod pcurve {
        pub(crate) use ::solidcore_base::eval::pcurve::*;
        pub(crate) use ::solidcore_geom::eval::pcurve::*;
        pub(crate) use ::solidcore_geometry3::eval::pcurve::*;
        pub(crate) use ::solidcore_geometry7::eval::pcurve::*;
    }
    pub(crate) mod query {
        pub(crate) use ::solidcore_geometry3::eval::query::*;
        pub(crate) use ::solidcore_geometry4::eval::query::*;
    }
    pub(crate) mod ray_spline {
        pub(crate) use ::solidcore_base::eval::ray_spline::*;
        pub(crate) use ::solidcore_geometry1::eval::ray_spline::*;
    }
    pub(crate) mod ray_tensor {
        pub(crate) use ::solidcore_base::eval::ray_tensor::*;
        pub(crate) use ::solidcore_geom::eval::ray_tensor::*;
        pub(crate) use ::solidcore_geometry1::eval::ray_tensor::*;
    }
    pub(crate) mod spline {
        pub(crate) use ::solidcore_base::eval::spline::*;
        pub(crate) use ::solidcore_geometry1::eval::spline::*;
    }
    pub(crate) mod vec {
        pub(crate) use ::solidcore_geom::eval::vec::*;
        pub(crate) use ::solidcore_geometry1::eval::vec::*;
    }
    pub(crate) use spline::MAX_EVAL_KNOTS;
    pub(crate) use spline::MAX_EVAL_POINTS;
    pub(crate) use spline::MAX_SPLINE_DEGREE;
}
pub mod geom;
pub mod heal;
pub mod intersect;
pub(crate) mod mass {
    pub(crate) use ::solidcore_geometry2::mass::*;
    pub(crate) use ::solidcore_geometry3::mass::*;
    pub(crate) use ::solidcore_geometry6::mass::*;
    pub(crate) mod integrator {
        pub(crate) use ::solidcore_geometry2::mass::integrator::*;
        pub(crate) use ::solidcore_geometry6::mass::integrator::*;
    }
    pub(crate) mod loop_area {
        pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_area::*;
    }
    pub(crate) mod loop_moments {
        pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;
    }
}
pub mod nurbs;
pub mod offset;
pub(crate) mod primitive {
    pub(crate) use ::solidcore_base::primitive::*;
    pub(crate) use ::solidcore_geometry5::primitive::*;
    pub(crate) mod api_curves {
        pub(crate) use ::solidcore_base::primitive::api_curves::*;
        pub(crate) use ::solidcore_geometry5::primitive::api_curves::*;
    }
}
pub(crate) mod prism {
    pub(crate) use ::solidcore_base::prism::*;
    pub(crate) use ::solidcore_geometry2::prism::*;
    pub(crate) use ::solidcore_geometry3::prism::*;
    pub(crate) use ::solidcore_geometry4::prism::*;
    pub(crate) use ::solidcore_geometry5::prism::*;
    pub(crate) use ::solidcore_geometry6::prism::*;
    pub(crate) use ::solidcore_geometry7::prism::*;
    pub(crate) mod profile {
        pub(crate) use ::solidcore_base::prism::profile::*;
        pub(crate) use ::solidcore_geometry2::prism::profile::*;
        pub(crate) use ::solidcore_geometry3::prism::profile::*;
        pub(crate) use ::solidcore_geometry4::prism::profile::*;
        pub(crate) use ::solidcore_geometry5::prism::profile::*;
        pub(crate) use ::solidcore_geometry6::prism::profile::*;
        pub(crate) use ::solidcore_geometry7::prism::profile::*;
        pub(crate) mod line_family {
            pub(crate) use ::solidcore_geometry2::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry3::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry4::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry5::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry7::prism::profile::line_family::*;
            pub(crate) mod clip {
                pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;
            }
        }
    }
    pub(crate) mod read {
        pub(crate) use ::solidcore_geometry4::prism::read::*;
        pub(crate) use ::solidcore_geometry5::prism::read::*;
        pub(crate) use ::solidcore_geometry6::prism::read::*;
    }
}
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub mod query;
pub mod surface;
pub(crate) mod sweep {
    pub(crate) use ::solidcore_geometry4::sweep::*;
    pub(crate) use ::solidcore_geometry5::sweep::*;
    pub(crate) use ::solidcore_geometry6::sweep::*;
    pub(crate) use ::solidcore_geometry7::sweep::*;
    pub(crate) mod section_blend {
        pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry7::sweep::section_blend::*;
    }
}

pub(crate) use beside::{count_apart, work_out_beside, works_alone, Beside};
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub(crate) use kernel::Caches;
pub(crate) use kernel::CancelToken;
pub(crate) use kernel::Kernel;
pub(crate) use kernel::KernelOptions;
pub(crate) use kernel::Rng;
pub(crate) use kernel::Tolerances;
pub(crate) use math::Point2;
pub(crate) use math::Point3;
pub(crate) use math::Transform;
pub(crate) use math::Vec2;
pub(crate) use math::Vec3;
pub(crate) use topology::Brep;
pub(crate) use topology::BrepId;
pub(crate) use topology::EdgeId;
pub(crate) use topology::FaceId;
pub(crate) use topology::LoopId;
pub(crate) use topology::ShellId;
pub(crate) use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub(crate) use ::solidcore_base::methods::*;
    pub(crate) use ::solidcore_geom::methods::*;
    pub(crate) use ::solidcore_geometry1::methods::*;
    pub(crate) use ::solidcore_geometry2::methods::*;
    pub(crate) use ::solidcore_geometry3::methods::*;
    pub(crate) use ::solidcore_geometry4::methods::*;
    pub(crate) use ::solidcore_geometry5::methods::*;
    pub(crate) use ::solidcore_geometry6::methods::*;
    pub(crate) use ::solidcore_geometry7::methods::*;
    pub use crate::blend::fillet_section::shared_profile::SharedProfileInGeometry8;
    pub use crate::curve::composite_curve::p1::CompositeCurveInGeometry8;
    pub use crate::curve::crv_in_volume::CrvInVolumeInGeometry8;
    pub use crate::curve::curve::p2::CurveEvaluate;
    pub use crate::curve::crv_on_surf::CrvOnSurfInGeometry8;
    pub use crate::curve::curve::bspline_part::CurveInGeometry8;
    pub use crate::curve::curve::p1::CurveInGeometry8Part2;
    pub use crate::curve::curve::p1::CurveInGeometry8Part3;
    pub use crate::curve::curve::p1::CurveInGeometry8Part4;
    pub use crate::curve::curve::p1::CurveInGeometry8Part5;
    pub use crate::curve::curve::p2::CurveInGeometry8Part6;
    pub use crate::curve::curve::p3::CurveInGeometry8Part7;
    pub use crate::curve::curve::p3::CurveInGeometry8Part8;
    pub use crate::curve::curve::p4::CurveInGeometry8Part9;
    pub use crate::curve::curve::p5::CurveInGeometry8Part10;
    pub use crate::curve::curve::p5::CurveInGeometry8Part11;
    pub use crate::curve::curve::p5::CurveInGeometry8Part12;
    pub use crate::curve::curve::p6::CurveInGeometry8Part13;
    pub use crate::curve::curve::p6::CurveInGeometry8Part14;
    pub use crate::curve::curve::p7::CurveInGeometry8Part15;
    pub use crate::curve::curve::p8::CurveInGeometry8Part16;
    pub use crate::curve::curve::p9::CurveInGeometry8Part17;
    pub use crate::curve::curve::projected_pair::QueryInGeometry8;
    pub use crate::curve::curve::turning::CurveInGeometry8Part18;
    pub use crate::curve::curve_cache::BezierAux1dInGeometry8;
    pub use crate::curve::curve_cache::CurveCacheInGeometry8;
    pub use crate::curve::ellipse::p1::PolarConversionInGeometry8;
    pub use crate::curve::ellipse::p1::EllipseInGeometry8;
    pub use crate::curve::ellipse::p2::PolarConversionInGeometry8Part2;
    pub use crate::curve::ellipse::p2::EllipseInGeometry8Part2;
    pub use crate::curve::iso_curve::IsoCurveInGeometry8;
    pub use crate::curve::line::LineInGeometry8;
    pub use crate::curve::offset_curve::OffsetCurveInGeometry8;
    pub use crate::curve::projected_curve::ProjectedCurveInGeometry8;
    pub use crate::curve::proximity::CurveInGeometry8Part19;
    pub use crate::curve::tangent_field::TangentFieldCurveInGeometry8;
    pub use crate::geom::global_solver::GlobalSolverInGeometry8;
    pub use crate::heal::gap::VertexEdgeGapInGeometry8;
    pub use crate::heal::gap::VertexFaceTrimCurveGapInGeometry8;
    pub use crate::heal::gap::VertexFaceGapInGeometry8;
    pub use crate::heal::gap::EdgeEdgeGapInGeometry8;
    pub use crate::heal::gap::EdgeFaceTrimCurveGapInGeometry8;
    pub use crate::heal::gap::EdgeFaceGapInGeometry8;
    pub use crate::heal::gap::GapInGeometry8;
    pub use crate::heal::gap::GapFunctionInGeometry8;
    pub use crate::intersect::curve_class::p1::CurveClassificationInGeometry8;
    pub use crate::intersect::curve_class::p2::CurveClassificationInGeometry8Part2;
    pub use crate::intersect::curve_class::p3::CurveClassificationInGeometry8Part3;
    pub use crate::intersect::curve_class::p4::CurveClassificationInGeometry8Part4;
    pub use crate::intersect::curve_class::p5::CurveClassificationInGeometry8Part5;
    pub use crate::intersect::curve_class::p6::CurveClassificationInGeometry8Part6;
    pub use crate::intersect::curve_class::p7::CurveClassificationInGeometry8Part7;
    pub use crate::intersect::curve_class::p7::SeamProofsInGeometry8;
    pub use crate::intersect::curve_class::p8::CurveClassificationInGeometry8Part8;
    pub use crate::intersect::point_class::PointClassificationInGeometry8;
    pub use crate::intersect::surface_drop_lib::boundary_moves::MoveBoundInGeometry8;
    pub use crate::intersect::surface_drop_lib::clamped_sliver::SpanInGeometry8;
    pub use crate::intersect::surface_drop_lib::clamped_sliver::SurfaceNetInGeometry8;
    pub use crate::intersect::surface_drop_lib::knot_lines::KnotLinesInGeometry8;
    pub use crate::intersect::surface_drop_lib::p1::DropPtInGeometry8;
    pub use crate::intersect::surface_drop_lib::p1::SurfaceInGeometry8;
    pub use crate::intersect::surface_drop_lib::p2::DropPtInGeometry8Part2;
    pub use crate::intersect::surface_drop_lib::p3::SeamWrapInGeometry8;
    pub use crate::intersect::surface_drop_lib::p3::SurfaceInGeometry8Part2;
    pub use crate::intersect::surface_tracer::SurfaceTracerInGeometry8;
    pub use crate::nurbs::b_spline_curve::p1::BSplineCurveInGeometry8;
    pub use crate::nurbs::b_spline_curve::p2::BSplineCurveInGeometry8Part2;
    pub use crate::nurbs::b_spline_curve::p3::BSplineCurveInGeometry8Part3;
    pub use crate::nurbs::b_spline_surface::p1::BSplineSurfaceInGeometry8;
    pub use crate::nurbs::b_spline_surface::p2::BSplineSurfaceInGeometry8Part2;
    pub use crate::offset::draft::definition::DraftDefinitionInGeometry8;
    pub use crate::query::curve_surface_gap::NetSurfaceInGeometry8;
    pub use crate::query::curve_surface_gap::TrimPairInGeometry8;
    pub use crate::query::r#loop::WindingHullInGeometry8;
    pub use crate::surface::b_spline_volume_n_lib::BSplineVolumeInGeometry8;
    pub use crate::surface::ball_patch::BallPatchInGeometry8;
    pub use crate::surface::cone::p1::ConeInGeometry8;
    pub use crate::surface::cone::p2::ConeInGeometry8Part2;
    pub use crate::surface::curve_bounded_surface::CurveBoundedSurfaceInGeometry8;
    pub use crate::surface::distance_bound::BezierPatchesInGeometry8;
    pub use crate::surface::extend::SurfaceInGeometry8Part3;
    pub use crate::surface::implicit::AnalyticSupportInGeometry8;
    pub use crate::surface::offset_definition::OffsetDefinitionInGeometry8;
    pub use crate::surface::offset_surface::OffsetSurfaceInGeometry8;
    pub use crate::surface::plane::p1::PlaneInGeometry8;
    pub use crate::surface::plane::p2::PlaneInGeometry8Part2;
    pub use crate::surface::procedural_blend::ProceduralBlendInGeometry8;
    pub use crate::surface::procedural_blend::KeptDefinitionInGeometry8;
    pub use crate::surface::procedural_blend::BlendDefinitionInGeometry8;
    pub use crate::surface::procedural_blend::corner::CornerDefinitionInGeometry8;
    pub use crate::surface::procedural_blend::exact::ExactRoundInGeometry8;
    pub use crate::surface::sphere::SphereInGeometry8;
    pub use crate::surface::srf_in_volume::SrfInVolumeInGeometry8;
    pub use crate::surface::step_window::EdgeCurveInGeometry8;
    pub use crate::surface::surf_of_extrusion::p1::SurfOfExtrusionInGeometry8;
    pub use crate::surface::surf_of_revolution::p1::SurfOfRevolutionInGeometry8;
    pub use crate::surface::surf_of_revolution::p3::SurfOfRevolutionInGeometry8Part2;
    pub use crate::surface::surface::certified_line::LineNetInGeometry8;
    pub use crate::surface::surface::p1::StepSurfaceInGeometry8;
    pub use crate::surface::surface::p1::SurfaceInGeometry8Part4;
    pub use crate::surface::surface::p2::SurfaceInGeometry8Part5;
    pub use crate::surface::surface::p2::SurfaceEvaluate;
    pub use crate::surface::surface::p3::SurfaceInGeometry8Part6;
    pub use crate::surface::surface::p4::SurfaceInGeometry8Part7;
    pub use crate::surface::surface::p5::SurfaceInGeometry8Part8;
    pub use crate::surface::surface::p5::SurfaceInGeometry8Part9;
    pub use crate::surface::surface::p5::SurfaceInGeometry8Part10;
    pub use crate::surface::surface::p5::SurfaceInGeometry8Part11;
    pub use crate::surface::surface::p6::SurfaceInGeometry8Part12;
    pub use crate::surface::surface::p7::SurfaceInGeometry8Part13;
    pub use crate::surface::surface::p8::SurfaceInGeometry8Part14;
    pub use crate::surface::surface::p8::SurfaceInGeometry8Part15;
    pub use crate::surface::surface::p9::SurfaceInGeometry8Part16;
    pub use crate::surface::surface_cache::p1::PoleMemoInGeometry8;
    pub use crate::surface::surface_cache::p1::EdgeCurvesInGeometry8;
    pub use crate::surface::surface_cache::p1::CacheReaderInGeometry8;
    pub use crate::surface::surface_cache::p1::SurfaceCacheInGeometry8;
    pub use crate::surface::surface_cache::p2::SurfaceCacheInGeometry8Part2;
    pub use crate::surface::surface_cache::p3::SurfaceCacheInGeometry8Part3;
    pub use crate::surface::surface_point_solve::p1::SurfacePointSolverInGeometry8;
    pub use crate::surface::surface_point_solve::p1::SurfPtGlobalSolverInGeometry8;
    pub use crate::surface::surface_point_solve::p2::SurfPtGlobalSolverInGeometry8Part2;
    pub use crate::surface::surface_point_solve::p2::SurfPtGlobalSolverInGeometry8Part3;
    pub use crate::surface::surface_point_solve::p3::SurfaceInGeometry8Part17;
    pub use crate::surface::torus::TorusInGeometry8;
    pub use crate::surface::trim_srf_cache::TrimSrfCacheInGeometry8;
    pub use crate::surface::volume::p1::VolumeInGeometry8;
    pub use crate::surface::volume::p2::VolumeInGeometry8Part2;
    pub use crate::topology::loopuse::QueryTopologyInGeometry8;
}
