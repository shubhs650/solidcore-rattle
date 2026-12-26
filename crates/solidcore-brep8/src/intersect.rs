// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::*;
pub(crate) use ::solidcore_geometry3::intersect::*;
pub(crate) use ::solidcore_geometry4::intersect::*;
pub(crate) use ::solidcore_geometry5::intersect::*;
pub(crate) use ::solidcore_geometry6::intersect::*;
pub(crate) use ::solidcore_geometry7::intersect::*;
pub(crate) use ::solidcore_geometry8::intersect::*;
pub(crate) use ::solidcore_geometry9::intersect::*;
pub(crate) use ::solidcore_geometry10::intersect::*;
pub(crate) use ::solidcore_intersect::intersect::*;
pub(crate) use ::solidcore_brep1::intersect::*;
pub(crate) use ::solidcore_brep2::intersect::*;
pub(crate) use ::solidcore_brep3::intersect::*;
pub(crate) use ::solidcore_brep4::intersect::*;
pub(crate) use ::solidcore_brep6::intersect::*;
pub(crate) use ::solidcore_brep7::intersect::*;

pub(crate) mod api_intersectors {
    pub(crate) use ::solidcore_geometry5::intersect::api_intersectors::*;
    pub(crate) use ::solidcore_geometry10::intersect::api_intersectors::*;
    pub(crate) use ::solidcore_brep4::intersect::api_intersectors::*;
    pub(crate) use ::solidcore_brep7::intersect::api_intersectors::*;
}
pub(crate) mod curve_class {
    pub(crate) use ::solidcore_geometry3::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry4::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry5::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry6::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry7::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry8::intersect::curve_class::*;
    pub(crate) use ::solidcore_geometry9::intersect::curve_class::*;
    pub(crate) use ::solidcore_brep1::intersect::curve_class::*;
    pub(crate) use ::solidcore_brep2::intersect::curve_class::*;
    pub(crate) use ::solidcore_brep3::intersect::curve_class::*;
    pub(crate) use ::solidcore_brep6::intersect::curve_class::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_geometry7::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_brep1::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_brep2::intersect::curve_class::p1::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p2::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p2::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p2::*;
        pub(crate) use ::solidcore_geometry9::intersect::curve_class::p2::*;
        pub(crate) use ::solidcore_brep3::intersect::curve_class::p2::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_geometry7::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_geometry9::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_brep1::intersect::curve_class::p3::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_geometry5::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_geometry7::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_brep2::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_brep3::intersect::curve_class::p4::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p4::*;
    }
    pub(crate) mod p5 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p5::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p5::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p5::*;
        pub(crate) use ::solidcore_brep1::intersect::curve_class::p5::*;
        pub(crate) use ::solidcore_brep2::intersect::curve_class::p5::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p5::*;
    }
    pub(crate) mod p6 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p6::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p6::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p6::*;
        pub(crate) use ::solidcore_geometry9::intersect::curve_class::p6::*;
        pub(crate) use ::solidcore_brep2::intersect::curve_class::p6::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p6::*;
    }
    pub(crate) mod p7 {
        pub(crate) use ::solidcore_geometry4::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_geometry5::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_geometry6::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_geometry7::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_geometry8::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_geometry9::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_brep1::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_brep3::intersect::curve_class::p7::*;
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p7::*;
    }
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
        pub(crate) use ::solidcore_brep6::intersect::curve_class::p9::*;
    }
}
pub(crate) mod point_class {
    pub(crate) use ::solidcore_base::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry3::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry4::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry5::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry6::intersect::point_class::*;
    pub(crate) use ::solidcore_geometry8::intersect::point_class::*;
    pub(crate) use ::solidcore_brep2::intersect::point_class::*;
    pub(crate) use ::solidcore_brep3::intersect::point_class::*;
    pub(crate) use ::solidcore_brep6::intersect::point_class::*;
}
pub(crate) mod surface_drop_curve {
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_curve::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_curve::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_drop_curve::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_curve::*;
    pub(crate) use ::solidcore_geometry9::intersect::surface_drop_curve::*;
    pub(crate) use ::solidcore_intersect::intersect::surface_drop_curve::*;
}
pub(crate) mod surface_drop_lib {
    pub(crate) use ::solidcore_base::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_geometry9::intersect::surface_drop_lib::*;
    pub(crate) use ::solidcore_intersect::intersect::surface_drop_lib::*;
    pub(crate) mod boundary_moves {
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::boundary_moves::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::boundary_moves::*;
    }
    pub(crate) mod clamped_sliver {
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::clamped_sliver::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::clamped_sliver::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::clamped_sliver::*;
    }
    pub(crate) mod cylinder_section {
        pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::cylinder_section::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::cylinder_section::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::cylinder_section::*;
    }
    pub(crate) mod knot_lines {
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::knot_lines::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::knot_lines::*;
        pub(crate) use ::solidcore_geometry9::intersect::surface_drop_lib::knot_lines::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_drop_lib::knot_lines::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p1::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p1::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_drop_lib::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p2::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p2::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_drop_lib::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_geometry7::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p3::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_drop_lib::p3::*;
    }
}
pub(crate) mod surface_intersector {
    pub(crate) use ::solidcore_base::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_geometry9::intersect::surface_intersector::*;
    pub(crate) use ::solidcore_intersect::intersect::surface_intersector::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::intersect::surface_intersector::p1::*;
        pub(crate) use ::solidcore_geometry6::intersect::surface_intersector::p1::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_intersector::p1::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry9::intersect::surface_intersector::p3::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_intersector::p3::*;
    }
    pub(crate) mod sphere_span {
        pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
        pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
        pub(crate) use ::solidcore_geometry7::intersect::surface_intersector::sphere_span::*;
        pub(crate) use ::solidcore_intersect::intersect::surface_intersector::sphere_span::*;
    }
}
pub(crate) mod surface_silhouette {
    pub(crate) use ::solidcore_geometry4::intersect::surface_silhouette::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_silhouette::*;
    pub(crate) use ::solidcore_geometry9::intersect::surface_silhouette::*;
    pub(crate) use ::solidcore_intersect::intersect::surface_silhouette::*;
}
pub(crate) mod surface_tracer {
    pub(crate) use ::solidcore_geometry4::intersect::surface_tracer::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_tracer::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_tracer::*;
    pub(crate) use ::solidcore_intersect::intersect::surface_tracer::*;
}
pub(crate) mod topology_solver {
    pub(crate) use ::solidcore_brep1::intersect::topology_solver::*;
    pub(crate) use ::solidcore_brep2::intersect::topology_solver::*;
    pub(crate) use ::solidcore_brep3::intersect::topology_solver::*;
    pub(crate) use ::solidcore_brep6::intersect::topology_solver::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_brep2::intersect::topology_solver::p1::*;
        pub(crate) use ::solidcore_brep3::intersect::topology_solver::p1::*;
        pub(crate) use ::solidcore_brep6::intersect::topology_solver::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_brep1::intersect::topology_solver::p2::*;
        pub(crate) use ::solidcore_brep2::intersect::topology_solver::p2::*;
        pub(crate) use ::solidcore_brep3::intersect::topology_solver::p2::*;
        pub(crate) use ::solidcore_brep6::intersect::topology_solver::p2::*;
    }
    pub(crate) mod projected_bound {
        pub(crate) use ::solidcore_brep1::intersect::topology_solver::projected_bound::*;
        pub(crate) use ::solidcore_brep3::intersect::topology_solver::projected_bound::*;
    }
}
pub(crate) mod trace_refit {
    pub(crate) use ::solidcore_geometry4::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry5::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry6::intersect::trace_refit::*;
    pub(crate) use ::solidcore_geometry8::intersect::trace_refit::*;
}
pub mod views;
