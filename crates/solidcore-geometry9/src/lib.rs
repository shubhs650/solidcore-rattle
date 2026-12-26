// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curves, surfaces and volumes, their evaluation, projection and intersection. Part 9 of 10, mostly `surface` and `curve`.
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
pub(crate) use ::solidcore_geometry8::*;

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
pub(crate) mod topology {
    pub(crate) use ::solidcore_base::topology::*;
    pub(crate) use ::solidcore_geom::topology::*;
    pub(crate) use ::solidcore_geometry1::topology::*;
    pub(crate) use ::solidcore_geometry3::topology::*;
    pub(crate) use ::solidcore_geometry4::topology::*;
    pub(crate) use ::solidcore_geometry5::topology::*;
    pub(crate) use ::solidcore_geometry6::topology::*;
    pub(crate) use ::solidcore_geometry7::topology::*;
    pub(crate) use ::solidcore_geometry8::topology::*;
    pub(crate) mod brep {
        pub(crate) use ::solidcore_base::topology::brep::*;
        pub(crate) use ::solidcore_geom::topology::brep::*;
        pub(crate) use ::solidcore_geometry1::topology::brep::*;
        pub(crate) use ::solidcore_geometry4::topology::brep::*;
        pub(crate) use ::solidcore_geometry6::topology::brep::*;
        pub(crate) mod dome {
            pub(crate) use ::solidcore_base::topology::brep::dome::*;
            pub(crate) use crate::error::dome::DomeRefusal;
            pub(crate) use crate::error::dome::DomeShape;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::topology::brep::p1::*;
            pub(crate) use ::solidcore_geometry6::topology::brep::p1::*;
        }
        pub(crate) mod validation {
            pub(crate) use ::solidcore_geom::topology::brep::validation::*;
            pub(crate) use ::solidcore_geometry1::topology::brep::validation::*;
        }
    }
    pub(crate) mod edge {
        pub(crate) use ::solidcore_base::topology::edge::*;
        pub(crate) use ::solidcore_geometry3::topology::edge::*;
        pub(crate) use ::solidcore_geometry4::topology::edge::*;
        pub(crate) use ::solidcore_geometry6::topology::edge::*;
    }
    pub(crate) mod edgeuse {
        pub(crate) use ::solidcore_geometry4::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry6::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry7::topology::edgeuse::*;
        pub(crate) use ::solidcore_geometry8::topology::edgeuse::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p1::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p1::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p2::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p2::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry6::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry7::topology::edgeuse::p3::*;
            pub(crate) use ::solidcore_geometry8::topology::edgeuse::p3::*;
        }
    }
    pub(crate) mod face {
        pub(crate) use ::solidcore_base::topology::face::*;
        pub(crate) use ::solidcore_geometry1::topology::face::*;
        pub(crate) use ::solidcore_geometry3::topology::face::*;
        pub(crate) use ::solidcore_geometry4::topology::face::*;
        pub(crate) use ::solidcore_geometry6::topology::face::*;
        pub(crate) use ::solidcore_geometry7::topology::face::*;
        pub(crate) use ::solidcore_geometry8::topology::face::*;
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_base::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
            pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
            pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
        }
        pub(crate) mod p4 {
            pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
            pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
        }
    }
    pub(crate) mod geometry_write {
        pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;
        pub(crate) use ::solidcore_geometry5::topology::geometry_write::*;
        pub(crate) use ::solidcore_geometry6::topology::geometry_write::*;
    }
    pub(crate) mod loopuse {
        pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry6::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry7::topology::loopuse::*;
        pub(crate) use ::solidcore_geometry8::topology::loopuse::*;
    }
    pub(crate) mod shell {
        pub(crate) use ::solidcore_base::topology::shell::*;
        pub(crate) use ::solidcore_geometry4::topology::shell::*;
        pub(crate) use ::solidcore_geometry6::topology::shell::*;
    }
    pub(crate) mod vertex {
        pub(crate) use ::solidcore_geometry3::topology::vertex::*;
        pub(crate) use ::solidcore_geometry4::topology::vertex::*;
        pub(crate) use ::solidcore_geometry6::topology::vertex::*;
        pub(crate) use ::solidcore_geometry8::topology::vertex::*;
    }
    pub(crate) mod vertexuse {
        pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;
        pub(crate) use ::solidcore_geometry6::topology::vertexuse::*;
        pub(crate) use ::solidcore_geometry8::topology::vertexuse::*;
    }
}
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
pub(crate) mod heal {
    pub(crate) use ::solidcore_base::heal::*;
    pub(crate) use ::solidcore_geometry1::heal::*;
    pub(crate) use ::solidcore_geometry4::heal::*;
    pub(crate) use ::solidcore_geometry6::heal::*;
    pub(crate) use ::solidcore_geometry7::heal::*;
    pub(crate) use ::solidcore_geometry8::heal::*;
    pub(crate) mod gap {
        pub(crate) use ::solidcore_geometry1::heal::gap::*;
        pub(crate) use ::solidcore_geometry4::heal::gap::*;
        pub(crate) use ::solidcore_geometry6::heal::gap::*;
        pub(crate) use ::solidcore_geometry7::heal::gap::*;
        pub(crate) use ::solidcore_geometry8::heal::gap::*;
    }
}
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
pub mod prism;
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
    pub(crate) use ::solidcore_geometry8::methods::*;
    pub use crate::blend::fillet_exact::class::BlendQuadricInGeometry9;
    pub use crate::blend::fillet_law::radii::FilletLawInGeometry9;
    pub use crate::blend::fillet_section::certificate::FeetAheadInGeometry9;
    pub use crate::curve::arc::EllipseInGeometry9;
    pub use crate::curve::arc_length_enclosure::CurveInGeometry9;
    pub use crate::curve::composite_curve::p1::CompositeCurveInGeometry9;
    pub use crate::curve::composite_curve::p2::CompositeCurveSegmentInGeometry9;
    pub use crate::curve::composite_curve::p2::CompositeCurveInGeometry9Part2;
    pub use crate::curve::crv_in_volume::CrvInVolumeInGeometry9;
    pub use crate::curve::crv_on_surf::CrvOnSurfInGeometry9;
    pub use crate::curve::curve::p1::CurveInGeometry9Part2;
    pub use crate::curve::curve::p2::CurveInGeometry9Part3;
    pub use crate::curve::curve::p3::CurveInGeometry9Part4;
    pub use crate::curve::curve::p5::CurveInGeometry9Part5;
    pub use crate::curve::curve::p5::CurveInGeometry9Part6;
    pub use crate::curve::curve::p5::CurveInGeometry9Part7;
    pub use crate::curve::curve::p6::CurveInGeometry9Part8;
    pub use crate::curve::curve::p8::CurveInGeometry9Part9;
    pub use crate::curve::curve::p9::CurveInGeometry9Part10;
    pub use crate::curve::curve::turning::CurveInGeometry9Part11;
    pub use crate::curve::ellipse::p1::PolarConversionInGeometry9;
    pub use crate::curve::ellipse::p1::EllipseInGeometry9Part2;
    pub use crate::curve::ellipse::p2::PolarConversionInGeometry9Part2;
    pub use crate::curve::ellipse::p2::EllipseInGeometry9Part3;
    pub use crate::curve::geodesic_offset::ShootInGeometry9;
    pub use crate::curve::geodesic_offset::ShootInGeometry9Part2;
    pub use crate::curve::hyperbola::HyperbolaInGeometry9;
    pub use crate::curve::iso_curve::IsoCurveInGeometry9;
    pub use crate::curve::length_bound::CurveInGeometry9Part12;
    pub use crate::curve::length_bound::CurveInGeometry9Part13;
    pub use crate::curve::line::LineInGeometry9;
    pub use crate::curve::offset_curve::OffsetCurveInGeometry9;
    pub use crate::curve::parabola::ParabolaInGeometry9;
    pub use crate::curve::projected_curve::ProjectedCurveInGeometry9;
    pub use crate::curve::proximity::CurveInGeometry9Part14;
    pub use crate::curve::tangent_field::TangentFieldCurveInGeometry9;
    pub use crate::intersect::curve_class::p2::CurveClassificationInGeometry9;
    pub use crate::intersect::curve_class::p3::CurveClassificationInGeometry9Part2;
    pub use crate::intersect::curve_class::p6::CurveClassificationInGeometry9Part3;
    pub use crate::intersect::curve_class::p7::CurveClassificationInGeometry9Part4;
    pub use crate::intersect::curve_class::p8::CurveClassificationInGeometry9Part5;
    pub use crate::intersect::surface_drop_curve::SurfaceDropCurveInGeometry9;
    pub use crate::intersect::surface_drop_lib::knot_lines::KnotLineInGeometry9;
    pub use crate::intersect::surface_intersector::p3::TsectPntInGeometry9;
    pub use crate::intersect::surface_silhouette::SurfaceSilhouetteInGeometry9;
    pub use crate::nurbs::b_spline_curve::p2::BSplineCurveInGeometry9;
    pub use crate::nurbs::b_spline_curve::p3::BSplineCurveInGeometry9Part2;
    pub use crate::nurbs::b_spline_curve_n_lib::BSplineCurveInGeometry9Part3;
    pub use crate::nurbs::b_spline_surface::p1::BSplineSurfaceInGeometry9;
    pub use crate::nurbs::b_spline_surface::p2::BSplineSurfaceInGeometry9Part2;
    pub use crate::nurbs::b_spline_surface_n_lib::p2::BSplineSurfaceInGeometry9Part3;
    pub use crate::offset::draft::definition::ConeInGeometry9;
    pub use crate::offset::draft::definition::DraftDefinitionInGeometry9;
    pub use crate::prism::profile::line_family::clip::ClippedLineInGeometry9;
    pub use crate::surface::b_spline_volume_n_lib::BSplineVolumeInGeometry9;
    pub use crate::surface::ball_patch::BallPatchInGeometry9;
    pub use crate::surface::bend_volume::BendVolumeInGeometry9;
    pub use crate::surface::cone::p1::ConeInGeometry9Part2;
    pub use crate::surface::cone::p2::ConeInGeometry9Part3;
    pub use crate::surface::cone::ray::ConeInGeometry9Part4;
    pub use crate::surface::curve_bounded_surface::CurveBoundedSurfaceInGeometry9;
    pub use crate::surface::extend::SurfaceInGeometry9;
    pub use crate::surface::extend::SurfaceInGeometry9Part2;
    pub use crate::surface::implicit::AnalyticSupportInGeometry9;
    pub use crate::surface::implicit::AnalyticSupportInGeometry9Part2;
    pub use crate::surface::offset_definition::OffsetDefinitionInGeometry9;
    pub use crate::surface::offset_surface::OffsetSurfaceInGeometry9;
    pub use crate::surface::plane::p1::PlaneInGeometry9;
    pub use crate::surface::plane::p2::PlaneInGeometry9Part2;
    pub use crate::surface::procedural_blend::ProceduralBlendInGeometry9;
    pub use crate::surface::procedural_blend::corner::BallDefinitionInGeometry9;
    pub use crate::surface::procedural_blend::corner::SweptDefinitionInGeometry9;
    pub use crate::surface::procedural_blend::corner::EndDefinitionInGeometry9;
    pub use crate::surface::procedural_blend::corner::SetbackFillInGeometry9;
    pub use crate::surface::procedural_blend::corner::MixedDefinitionInGeometry9;
    pub use crate::surface::procedural_blend::corner::CornerDefinitionInGeometry9;
    pub use crate::surface::procedural_blend::exact::ExactRoundInGeometry9;
    pub use crate::surface::recognise::SamplesInGeometry9;
    pub use crate::surface::side::SurfaceInGeometry9Part3;
    pub use crate::surface::sphere::SphereInGeometry9;
    pub use crate::surface::srf_in_volume::SrfInVolumeInGeometry9;
    pub use crate::surface::step_window::MapInGeometry9;
    pub use crate::surface::step_window::EdgeCurveInGeometry9;
    pub use crate::surface::surf_of_extrusion::p1::SurfOfExtrusionInGeometry9;
    pub use crate::surface::surf_of_extrusion::p2::SurfOfExtrusionInGeometry9Part2;
    pub use crate::surface::surf_of_revolution::p1::SurfOfRevolutionInGeometry9;
    pub use crate::surface::surf_of_revolution::p2::SurfOfRevolutionInGeometry9Part2;
    pub use crate::surface::surf_of_revolution::p3::Revolved;
    pub use crate::surface::surf_of_revolution::p3::SurfOfRevolutionInGeometry9Part3;
    pub use crate::surface::surface::approximate::SurfaceInGeometry9Part4;
    pub use crate::surface::surface::exact_pieces::SurfaceIntersectionInGeometry9;
    pub use crate::surface::surface::exact_pieces::LiftSurfaceInGeometry9;
    pub use crate::surface::surface::p1::StepSurfaceInGeometry9;
    pub use crate::surface::surface::p1::SurfaceInGeometry9Part5;
    pub use crate::surface::surface::p11::SurfaceInGeometry9Part6;
    pub use crate::surface::surface::p11::SurfaceInGeometry9Part7;
    pub use crate::surface::surface::p11::SurfaceInGeometry9Part8;
    pub use crate::surface::surface::p2::SurfaceInGeometry9Part9;
    pub use crate::surface::surface::p2::JoinStartsInGeometry9;
    pub use crate::surface::surface::p2::DerivSurfDefinitionInGeometry9;
    pub use crate::surface::surface::p3::SurfaceInGeometry9Part10;
    pub use crate::surface::surface::p4::SurfaceInGeometry9Part11;
    pub use crate::surface::surface::p5::SurfaceInGeometry9Part12;
    pub use crate::surface::surface::p6::SurfaceInGeometry9Part13;
    pub use crate::surface::surface::p6::DerivSurfDefinitionInGeometry9Part2;
    pub use crate::surface::surface::p7::SurfaceInGeometry9Part14;
    pub use crate::surface::surface::p8::SurfaceInGeometry9Part15;
    pub use crate::surface::surface::p8::SurfaceInGeometry9Part16;
    pub use crate::surface::surface::p8::SurfaceInGeometry9Part17;
    pub use crate::surface::surface::p8::SurfaceInGeometry9Part18;
    pub use crate::surface::surface::p8::SurfaceInGeometry9Part19;
    pub use crate::surface::surface::p9::SurfaceInGeometry9Part20;
    pub use crate::surface::surface_cache::p1::PatchBoundaryBoundingPlanesInGeometry9;
    pub use crate::surface::surface_cache::p1::SurfaceCacheInGeometry9;
    pub use crate::surface::surface_cache::p2::PatchBoundaryBoundingPlanesInGeometry9Part2;
    pub use crate::surface::surface_cache::p3::SurfaceCacheInGeometry9Part2;
    pub use crate::surface::surface_point_solve::p1::SurfPtSolveStepperInGeometry9;
    pub use crate::surface::surface_point_solve::p2::SurfPtGlobalSolverInGeometry9;
    pub use crate::surface::surface_point_solve::p3::SurfaceInGeometry9Part21;
    pub use crate::surface::torus::TorusInGeometry9;
    pub use crate::surface::trim_srf_cache::TrimSrfCacheInGeometry9;
    pub use crate::surface::twist_volume::TwistVolumeInGeometry9;
    pub use crate::surface::unbend_volume::UnbendVolumeInGeometry9;
    pub use crate::surface::volume::p1::VolumeInGeometry9;
    pub use crate::surface::volume::p2::VolumeInGeometry9Part2;
}
