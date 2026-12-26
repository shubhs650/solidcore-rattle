// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 8 of 8, mostly `primitive` and `query`.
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
pub(crate) use ::solidcore_geometry9::*;
pub(crate) use ::solidcore_geometry10::*;
pub(crate) use ::solidcore_intersect::*;
pub(crate) use ::solidcore_brep1::*;
pub(crate) use ::solidcore_brep2::*;
pub(crate) use ::solidcore_brep3::*;
pub(crate) use ::solidcore_brep4::*;
pub(crate) use ::solidcore_brep5::*;
pub(crate) use ::solidcore_brep6::*;
pub(crate) use ::solidcore_brep7::*;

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
pub mod boolean;
pub(crate) mod curve {
    pub(crate) use ::solidcore_base::curve::*;
    pub(crate) use ::solidcore_geom::curve::*;
    pub(crate) use ::solidcore_geometry1::curve::*;
    pub(crate) use ::solidcore_geometry2::curve::*;
    pub(crate) use ::solidcore_geometry3::curve::*;
    pub(crate) use ::solidcore_geometry4::curve::*;
    pub(crate) use ::solidcore_geometry5::curve::*;
    pub(crate) use ::solidcore_geometry6::curve::*;
    pub(crate) use ::solidcore_geometry7::curve::*;
    pub(crate) use ::solidcore_geometry8::curve::*;
    pub(crate) use ::solidcore_geometry9::curve::*;
    pub(crate) use ::solidcore_geometry10::curve::*;
    pub(crate) mod arc {
        pub(crate) use ::solidcore_geometry4::curve::arc::*;
        pub(crate) use ::solidcore_geometry9::curve::arc::*;
        pub(crate) use ::solidcore_geometry10::curve::arc::*;
    }
    pub(crate) mod arc_length_enclosure {
        pub(crate) use ::solidcore_geometry5::curve::arc_length_enclosure::*;
        pub(crate) use ::solidcore_geometry9::curve::arc_length_enclosure::*;
    }
    pub(crate) mod blend {
        pub(crate) use ::solidcore_geometry5::curve::blend::*;
        pub(crate) use ::solidcore_geometry7::curve::blend::*;
        pub(crate) use ::solidcore_geometry10::curve::blend::*;
    }
    pub(crate) mod composite_curve {
        pub(crate) use ::solidcore_geometry4::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::composite_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::composite_curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::composite_curve::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::composite_curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::composite_curve::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::composite_curve::p2::*;
        }
    }
    pub(crate) mod contact {
        pub(crate) use ::solidcore_geometry4::curve::contact::*;
        pub(crate) use ::solidcore_geometry6::curve::contact::*;
    }
    pub(crate) mod crv_in_volume {
        pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry5::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry6::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry8::curve::crv_in_volume::*;
        pub(crate) use ::solidcore_geometry9::curve::crv_in_volume::*;
    }
    pub(crate) mod crv_on_surf {
        pub(crate) use ::solidcore_geometry4::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry6::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry8::curve::crv_on_surf::*;
        pub(crate) use ::solidcore_geometry9::curve::crv_on_surf::*;
    }
    pub(crate) mod curve {
        pub(crate) use ::solidcore_geom::curve::curve::*;
        pub(crate) use ::solidcore_geometry1::curve::curve::*;
        pub(crate) use ::solidcore_geometry2::curve::curve::*;
        pub(crate) use ::solidcore_geometry3::curve::curve::*;
        pub(crate) use ::solidcore_geometry4::curve::curve::*;
        pub(crate) use ::solidcore_geometry5::curve::curve::*;
        pub(crate) use ::solidcore_geometry6::curve::curve::*;
        pub(crate) use ::solidcore_geometry7::curve::curve::*;
        pub(crate) use ::solidcore_geometry8::curve::curve::*;
        pub(crate) use ::solidcore_geometry9::curve::curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry2::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry3::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry4::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p3::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p3::*;
        }
        pub(crate) mod p4 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p4::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p4::*;
        }
        pub(crate) mod p5 {
            pub(crate) use ::solidcore_geom::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry3::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry4::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p5::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p5::*;
        }
        pub(crate) mod p6 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p6::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p6::*;
        }
        pub(crate) mod p7 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p7::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p7::*;
        }
        pub(crate) mod p8 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p8::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p8::*;
        }
        pub(crate) mod p9 {
            pub(crate) use ::solidcore_geometry4::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::p9::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::p9::*;
        }
        pub(crate) mod projected_pair {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair::*;
        }
        pub(crate) mod projected_pair_all {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_all::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_all::*;
        }
        pub(crate) mod projected_pair_ellipse {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_ellipse::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_ellipse::*;
        }
        pub(crate) mod projected_pair_monotone {
            pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry7::curve::curve::projected_pair_monotone::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::projected_pair_monotone::*;
        }
        pub(crate) mod turning {
            pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry6::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry8::curve::curve::turning::*;
            pub(crate) use ::solidcore_geometry9::curve::curve::turning::*;
        }
    }
    pub(crate) mod curve_cache {
        pub(crate) use ::solidcore_geom::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry6::curve::curve_cache::*;
        pub(crate) use ::solidcore_geometry8::curve::curve_cache::*;
    }
    pub(crate) mod ellipse {
        pub(crate) use ::solidcore_geometry4::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry6::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry8::curve::ellipse::*;
        pub(crate) use ::solidcore_geometry9::curve::ellipse::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry6::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry8::curve::ellipse::p1::*;
            pub(crate) use ::solidcore_geometry9::curve::ellipse::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry6::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry8::curve::ellipse::p2::*;
            pub(crate) use ::solidcore_geometry9::curve::ellipse::p2::*;
        }
    }
    pub(crate) mod fit_projection {
        pub(crate) use ::solidcore_base::curve::fit_projection::*;
        pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;
        pub(crate) use ::solidcore_geometry10::curve::fit_projection::*;
    }
    pub(crate) mod from_parameters {
        pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry6::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry7::curve::from_parameters::*;
        pub(crate) use ::solidcore_geometry10::curve::from_parameters::*;
    }
    pub(crate) mod geodesic_offset {
        pub(crate) use ::solidcore_geometry5::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry7::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry9::curve::geodesic_offset::*;
        pub(crate) use ::solidcore_geometry10::curve::geodesic_offset::*;
    }
    pub(crate) mod hermite_curve {
        pub(crate) use ::solidcore_geometry1::curve::hermite_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::hermite_curve::*;
    }
    pub(crate) mod hyperbola {
        pub(crate) use ::solidcore_geometry3::curve::hyperbola::*;
        pub(crate) use ::solidcore_geometry6::curve::hyperbola::*;
        pub(crate) use ::solidcore_geometry9::curve::hyperbola::*;
    }
    pub(crate) mod iso_curve {
        pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::iso_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::iso_curve::*;
    }
    pub(crate) mod length_bound {
        pub(crate) use ::solidcore_geometry2::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry4::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry7::curve::length_bound::*;
        pub(crate) use ::solidcore_geometry9::curve::length_bound::*;
    }
    pub(crate) mod line {
        pub(crate) use ::solidcore_geometry3::curve::line::*;
        pub(crate) use ::solidcore_geometry6::curve::line::*;
        pub(crate) use ::solidcore_geometry8::curve::line::*;
        pub(crate) use ::solidcore_geometry9::curve::line::*;
    }
    pub(crate) mod native_affine {
        pub(crate) use ::solidcore_geometry4::curve::native_affine::*;
        pub(crate) use ::solidcore_geometry6::curve::native_affine::*;
    }
    pub(crate) mod offset_curve {
        pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::offset_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::offset_curve::*;
    }
    pub(crate) mod parabola {
        pub(crate) use ::solidcore_geometry3::curve::parabola::*;
        pub(crate) use ::solidcore_geometry9::curve::parabola::*;
    }
    pub(crate) mod path {
        pub(crate) use ::solidcore_geometry5::curve::path::*;
        pub(crate) use ::solidcore_geometry7::curve::path::*;
        pub(crate) use ::solidcore_geometry9::curve::path::*;
        pub(crate) use ::solidcore_geometry10::curve::path::*;
    }
    pub(crate) mod projected_curve {
        pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry6::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry8::curve::projected_curve::*;
        pub(crate) use ::solidcore_geometry9::curve::projected_curve::*;
    }
    pub(crate) mod proximity {
        pub(crate) use ::solidcore_geometry4::curve::proximity::*;
        pub(crate) use ::solidcore_geometry5::curve::proximity::*;
        pub(crate) use ::solidcore_geometry6::curve::proximity::*;
        pub(crate) use ::solidcore_geometry7::curve::proximity::*;
        pub(crate) use ::solidcore_geometry8::curve::proximity::*;
        pub(crate) use ::solidcore_geometry9::curve::proximity::*;
    }
    pub(crate) mod step_edge {
        pub(crate) use ::solidcore_geometry5::curve::step_edge::*;
        pub(crate) use ::solidcore_geometry7::curve::step_edge::*;
        pub(crate) use ::solidcore_geometry10::curve::step_edge::*;
    }
    pub(crate) mod tangent_field {
        pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry8::curve::tangent_field::*;
        pub(crate) use ::solidcore_geometry9::curve::tangent_field::*;
    }
}
pub(crate) mod eval {
    pub(crate) use ::solidcore_base::eval::*;
    pub(crate) use ::solidcore_geom::eval::*;
    pub(crate) use ::solidcore_geometry1::eval::*;
    pub(crate) use ::solidcore_geometry2::eval::*;
    pub(crate) use ::solidcore_geometry3::eval::*;
    pub(crate) use ::solidcore_geometry4::eval::*;
    pub(crate) use ::solidcore_geometry5::eval::*;
    pub(crate) use ::solidcore_geometry7::eval::*;
    pub(crate) use ::solidcore_geometry10::eval::*;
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
    pub(crate) mod outline {
        pub(crate) use ::solidcore_geometry2::eval::outline::*;
        pub(crate) use ::solidcore_geometry10::eval::outline::*;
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
pub(crate) mod geom {
    pub(crate) use ::solidcore_base::geom::*;
    pub(crate) use ::solidcore_geom::geom::*;
    pub(crate) use ::solidcore_geometry1::geom::*;
    pub(crate) use ::solidcore_geometry2::geom::*;
    pub(crate) use ::solidcore_geometry3::geom::*;
    pub(crate) use ::solidcore_geometry4::geom::*;
    pub(crate) use ::solidcore_geometry5::geom::*;
    pub(crate) use ::solidcore_geometry6::geom::*;
    pub(crate) use ::solidcore_geometry7::geom::*;
    pub(crate) use ::solidcore_geometry8::geom::*;
    pub(crate) use ::solidcore_geometry9::geom::*;
    pub(crate) use ::solidcore_geometry10::geom::*;
    pub(crate) use ::solidcore_brep1::geom::*;
    pub(crate) use ::solidcore_brep2::geom::*;
    pub(crate) use ::solidcore_brep5::geom::*;
    pub(crate) use ::solidcore_brep6::geom::*;
    pub(crate) mod a_object {
        pub(crate) use ::solidcore_geom::geom::a_object::*;
        pub(crate) use ::solidcore_geometry4::geom::a_object::*;
        pub(crate) use ::solidcore_geometry6::geom::a_object::*;
        pub(crate) use ::solidcore_brep1::geom::a_object::*;
    }
    pub(crate) mod attribute {
        pub(crate) use ::solidcore_geom::geom::attribute::*;
        pub(crate) use ::solidcore_geometry6::geom::attribute::*;
    }
    pub(crate) mod certificates {
        pub(crate) use ::solidcore_geom::geom::certificates::*;
        pub(crate) use ::solidcore_geometry6::geom::certificates::*;
    }
    pub(crate) mod certified {
        pub(crate) use ::solidcore_base::geom::certified::*;
        pub(crate) use ::solidcore_geom::geom::certified::*;
    }
    pub(crate) mod check_memo {
        pub(crate) use ::solidcore_geom::geom::check_memo::*;
        pub(crate) use ::solidcore_geometry6::geom::check_memo::*;
        pub(crate) use ::solidcore_geometry7::geom::check_memo::*;
    }
    pub(crate) mod content {
        pub(crate) use ::solidcore_geom::geom::content::*;
        pub(crate) use ::solidcore_geometry1::geom::content::*;
    }
    pub(crate) mod context {
        pub(crate) use ::solidcore_base::geom::context::*;
        pub(crate) use ::solidcore_geom::geom::context::*;
        pub(crate) use ::solidcore_geometry6::geom::context::*;
        pub(crate) use ::solidcore_geometry7::geom::context::*;
    }
    pub(crate) mod datum {
        pub(crate) use ::solidcore_base::geom::datum::*;
        pub(crate) use ::solidcore_geom::geom::datum::*;
        pub(crate) use ::solidcore_geometry4::geom::datum::*;
        pub(crate) use ::solidcore_geometry5::geom::datum::*;
        pub(crate) use ::solidcore_geometry7::geom::datum::*;
        pub(crate) use ::solidcore_geometry10::geom::datum::*;
        pub(crate) mod curve {
            pub(crate) use ::solidcore_geom::geom::datum::curve::*;
            pub(crate) use ::solidcore_geometry5::geom::datum::curve::*;
            pub(crate) use ::solidcore_geometry10::geom::datum::curve::*;
        }
        pub(crate) mod surface {
            pub(crate) use ::solidcore_geom::geom::datum::surface::*;
            pub(crate) use ::solidcore_geometry4::geom::datum::surface::*;
        }
    }
    pub(crate) mod form_fill {
        pub(crate) use ::solidcore_base::geom::form_fill::*;
        pub(crate) use ::solidcore_geom::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry3::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry5::geom::form_fill::*;
        pub(crate) use ::solidcore_geometry10::geom::form_fill::*;
        pub(crate) mod basis {
            pub(crate) use ::solidcore_base::geom::form_fill::basis::*;
            pub(crate) use ::solidcore_geom::geom::form_fill::basis::*;
        }
        pub(crate) mod linkage {
            pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;
            pub(crate) use ::solidcore_geom::geom::form_fill::linkage::*;
            pub(crate) use ::solidcore_geometry5::geom::form_fill::linkage::*;
        }
        pub(crate) mod quad_cap {
            pub(crate) use ::solidcore_geom::geom::form_fill::quad_cap::*;
            pub(crate) use ::solidcore_geometry10::geom::form_fill::quad_cap::*;
        }
        pub(crate) mod regularity {
            pub(crate) use ::solidcore_geom::geom::form_fill::regularity::*;
            pub(crate) use ::solidcore_geometry3::geom::form_fill::regularity::*;
        }
    }
    pub(crate) mod geom_utility {
        pub(crate) use ::solidcore_base::geom::geom_utility::*;
        pub(crate) use ::solidcore_geom::geom::geom_utility::*;
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_base::geom::geom_utility::p2::*;
            pub(crate) use ::solidcore_geom::geom::geom_utility::p2::*;
        }
    }
    pub(crate) mod global_solver {
        pub(crate) use ::solidcore_geom::geom::global_solver::*;
        pub(crate) use ::solidcore_geometry6::geom::global_solver::*;
        pub(crate) use ::solidcore_geometry8::geom::global_solver::*;
    }
    pub(crate) mod grid {
        pub(crate) use ::solidcore_geom::geom::grid::*;
        pub(crate) use ::solidcore_geometry10::geom::grid::*;
    }
    pub(crate) mod hash_table {
        pub(crate) use ::solidcore_geom::geom::hash_table::*;
        pub(crate) use ::solidcore_geometry7::geom::hash_table::*;
    }
    pub(crate) mod krawczyk {
        pub(crate) use ::solidcore_geom::geom::krawczyk::*;
        pub(crate) use ::solidcore_geometry1::geom::krawczyk::*;
        pub(crate) use ::solidcore_geometry2::geom::krawczyk::*;
    }
    pub(crate) mod object {
        pub(crate) use ::solidcore_geom::geom::object::*;
        pub(crate) use ::solidcore_geometry4::geom::object::*;
        pub(crate) use ::solidcore_geometry6::geom::object::*;
        pub(crate) use ::solidcore_geometry10::geom::object::*;
        pub(crate) use ::solidcore_brep5::geom::object::*;
    }
    pub(crate) mod ordered_solve {
        pub(crate) use ::solidcore_base::geom::ordered_solve::*;
        pub(crate) use ::solidcore_geom::geom::ordered_solve::*;
    }
    pub(crate) mod spline_interpolation {
        pub(crate) use ::solidcore_base::geom::spline_interpolation::*;
        pub(crate) use ::solidcore_geom::geom::spline_interpolation::*;
    }
    pub(crate) mod spline_space {
        pub(crate) use ::solidcore_base::geom::spline_space::*;
        pub(crate) use ::solidcore_geom::geom::spline_space::*;
    }
    pub(crate) mod tol {
        pub(crate) use ::solidcore_base::geom::tol::*;
        pub(crate) use ::solidcore_geom::geom::tol::*;
        pub(crate) use ::solidcore_geometry6::geom::tol::*;
        pub(crate) use ::solidcore_geometry8::geom::tol::*;
        pub(crate) use ::solidcore_geometry9::geom::tol::*;
        pub(crate) use ::solidcore_geometry10::geom::tol::*;
        pub(crate) use ::solidcore_brep2::geom::tol::*;
    }
    pub(crate) mod tools {
        pub(crate) use ::solidcore_brep2::geom::tools::*;
        pub(crate) use ::solidcore_brep6::geom::tools::*;
    }
    pub(crate) mod transform {
        pub(crate) use ::solidcore_geom::geom::transform::*;
        pub(crate) use ::solidcore_geometry4::geom::transform::*;
        pub(crate) use ::solidcore_geometry5::geom::transform::*;
    }
}
pub(crate) mod heal {
    pub(crate) use ::solidcore_base::heal::*;
    pub(crate) use ::solidcore_geometry1::heal::*;
    pub(crate) use ::solidcore_geometry4::heal::*;
    pub(crate) use ::solidcore_geometry6::heal::*;
    pub(crate) use ::solidcore_geometry7::heal::*;
    pub(crate) use ::solidcore_geometry8::heal::*;
    pub(crate) use ::solidcore_brep1::heal::*;
    pub(crate) use ::solidcore_brep2::heal::*;
    pub(crate) use ::solidcore_brep3::heal::*;
    pub(crate) use ::solidcore_brep4::heal::*;
    pub(crate) use ::solidcore_brep5::heal::*;
    pub(crate) use ::solidcore_brep6::heal::*;
    pub(crate) use ::solidcore_brep7::heal::*;
    pub(crate) mod bad_gaps {
        pub(crate) use ::solidcore_brep5::heal::bad_gaps::*;
        pub(crate) use ::solidcore_brep7::heal::bad_gaps::*;
    }
    pub(crate) mod coincident_edges {
        pub(crate) use ::solidcore_brep5::heal::coincident_edges::*;
        pub(crate) use ::solidcore_brep7::heal::coincident_edges::*;
    }
    pub(crate) mod face_props {
        pub(crate) use ::solidcore_base::heal::face_props::*;
        pub(crate) use ::solidcore_brep1::heal::face_props::*;
        pub(crate) use ::solidcore_brep3::heal::face_props::*;
        pub(crate) use ::solidcore_brep6::heal::face_props::*;
    }
    pub(crate) mod gap {
        pub(crate) use ::solidcore_geometry1::heal::gap::*;
        pub(crate) use ::solidcore_geometry4::heal::gap::*;
        pub(crate) use ::solidcore_geometry6::heal::gap::*;
        pub(crate) use ::solidcore_geometry7::heal::gap::*;
        pub(crate) use ::solidcore_geometry8::heal::gap::*;
        pub(crate) use ::solidcore_brep1::heal::gap::*;
    }
    pub(crate) mod heal_data {
        pub(crate) use ::solidcore_brep4::heal::heal_data::*;
        pub(crate) use ::solidcore_brep5::heal::heal_data::*;
        pub(crate) use ::solidcore_brep6::heal::heal_data::*;
        pub(crate) use ::solidcore_brep7::heal::heal_data::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_brep5::heal::heal_data::p1::*;
            pub(crate) use ::solidcore_brep6::heal::heal_data::p1::*;
            pub(crate) use ::solidcore_brep7::heal::heal_data::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_brep4::heal::heal_data::p2::*;
            pub(crate) use ::solidcore_brep5::heal::heal_data::p2::*;
            pub(crate) use ::solidcore_brep6::heal::heal_data::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_brep5::heal::heal_data::p3::*;
            pub(crate) use ::solidcore_brep6::heal::heal_data::p3::*;
        }
    }
    pub(crate) mod partial_coincidence {
        pub(crate) use ::solidcore_brep5::heal::partial_coincidence::*;
        pub(crate) use ::solidcore_brep7::heal::partial_coincidence::*;
    }
    pub(crate) mod periodic_seams {
        pub(crate) use ::solidcore_brep4::heal::periodic_seams::*;
        pub(crate) use ::solidcore_brep7::heal::periodic_seams::*;
    }
    pub(crate) mod stitch {
        pub(crate) use ::solidcore_brep1::heal::stitch::*;
        pub(crate) use ::solidcore_brep2::heal::stitch::*;
        pub(crate) use ::solidcore_brep3::heal::stitch::*;
        pub(crate) use ::solidcore_brep4::heal::stitch::*;
        pub(crate) use ::solidcore_brep5::heal::stitch::*;
        pub(crate) use ::solidcore_brep6::heal::stitch::*;
        pub(crate) use ::solidcore_brep7::heal::stitch::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;
            pub(crate) use ::solidcore_brep3::heal::stitch::p1::*;
            pub(crate) use ::solidcore_brep4::heal::stitch::p1::*;
            pub(crate) use ::solidcore_brep5::heal::stitch::p1::*;
            pub(crate) use ::solidcore_brep6::heal::stitch::p1::*;
            pub(crate) use ::solidcore_brep7::heal::stitch::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_brep4::heal::stitch::p2::*;
            pub(crate) use ::solidcore_brep5::heal::stitch::p2::*;
            pub(crate) use ::solidcore_brep6::heal::stitch::p2::*;
        }
    }
    pub(crate) mod tolerance_defects {
        pub(crate) use ::solidcore_brep3::heal::tolerance_defects::*;
        pub(crate) use ::solidcore_brep6::heal::tolerance_defects::*;
        pub(crate) use ::solidcore_brep7::heal::tolerance_defects::*;
    }
}
pub mod intersect;
pub(crate) mod mass {
    pub(crate) use ::solidcore_geometry2::mass::*;
    pub(crate) use ::solidcore_geometry3::mass::*;
    pub(crate) use ::solidcore_geometry6::mass::*;
    pub(crate) use ::solidcore_brep1::mass::*;
    pub(crate) use ::solidcore_brep2::mass::*;
    pub(crate) use ::solidcore_brep3::mass::*;
    pub(crate) use ::solidcore_brep4::mass::*;
    pub(crate) use ::solidcore_brep7::mass::*;
    pub(crate) mod enclosure {
        pub(crate) use ::solidcore_geometry3::mass::enclosure::*;
        pub(crate) use ::solidcore_brep3::mass::enclosure::*;
    }
    pub(crate) mod integrator {
        pub(crate) use ::solidcore_geometry2::mass::integrator::*;
        pub(crate) use ::solidcore_geometry6::mass::integrator::*;
        pub(crate) use ::solidcore_brep1::mass::integrator::*;
        pub(crate) use ::solidcore_brep2::mass::integrator::*;
        pub(crate) use ::solidcore_brep3::mass::integrator::*;
        pub(crate) use ::solidcore_brep4::mass::integrator::*;
        pub(crate) use ::solidcore_brep7::mass::integrator::*;
        pub(crate) mod properties {
            pub(crate) use ::solidcore_brep1::mass::integrator::properties::*;
            pub(crate) use ::solidcore_brep3::mass::integrator::properties::*;
            pub(crate) use ::solidcore_brep4::mass::integrator::properties::*;
            pub(crate) use ::solidcore_brep7::mass::integrator::properties::*;
        }
    }
    pub(crate) mod loop_area {
        pub(crate) use ::solidcore_geometry2::mass::loop_area::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_area::*;
        pub(crate) use ::solidcore_brep1::mass::loop_area::*;
    }
    pub(crate) mod loop_moments {
        pub(crate) use ::solidcore_geometry3::mass::loop_moments::*;
        pub(crate) use ::solidcore_geometry6::mass::loop_moments::*;
        pub(crate) use ::solidcore_brep2::mass::loop_moments::*;
    }
}
pub(crate) mod nurbs {
    pub(crate) use ::solidcore_base::nurbs::*;
    pub(crate) use ::solidcore_geom::nurbs::*;
    pub(crate) use ::solidcore_geometry1::nurbs::*;
    pub(crate) use ::solidcore_geometry2::nurbs::*;
    pub(crate) use ::solidcore_geometry3::nurbs::*;
    pub(crate) use ::solidcore_geometry4::nurbs::*;
    pub(crate) use ::solidcore_geometry5::nurbs::*;
    pub(crate) use ::solidcore_geometry6::nurbs::*;
    pub(crate) use ::solidcore_geometry7::nurbs::*;
    pub(crate) use ::solidcore_geometry8::nurbs::*;
    pub(crate) use ::solidcore_geometry9::nurbs::*;
    pub(crate) use ::solidcore_geometry10::nurbs::*;
    pub(crate) use ::solidcore_brep2::nurbs::*;
    pub(crate) mod b_spline_curve {
        pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p1::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p1::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry2::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::p3::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve::p3::*;
        }
        pub(crate) mod trim_image {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::trim_image::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::trim_image::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_curve::trim_image::*;
        }
    }
    pub(crate) mod b_spline_curve_n_lib {
        pub(crate) use ::solidcore_geom::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve_n_lib::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_curve_n_lib::*;
    }
    pub(crate) mod b_spline_surface {
        pub(crate) use ::solidcore_base::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_base::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p1::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry8::nurbs::b_spline_surface::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface::p2::*;
        }
    }
    pub(crate) mod b_spline_surface_n_lib {
        pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::*;
        pub(crate) use ::solidcore_brep2::nurbs::b_spline_surface_n_lib::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p1::*;
            pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry9::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_geometry10::nurbs::b_spline_surface_n_lib::p2::*;
            pub(crate) use ::solidcore_brep2::nurbs::b_spline_surface_n_lib::p2::*;
        }
    }
    pub(crate) mod certificate {
        pub(crate) use ::solidcore_geometry4::nurbs::certificate::*;
        pub(crate) use ::solidcore_geometry7::nurbs::certificate::*;
        pub(crate) use ::solidcore_geometry10::nurbs::certificate::*;
    }
    pub(crate) mod crv_fit {
        pub(crate) use ::solidcore_geometry1::nurbs::crv_fit::*;
        pub(crate) use ::solidcore_geometry2::nurbs::crv_fit::*;
        pub(crate) use ::solidcore_geometry3::nurbs::crv_fit::*;
    }
    pub(crate) mod curve_enclosure {
        pub(crate) use ::solidcore_geom::nurbs::curve_enclosure::*;
        pub(crate) use ::solidcore_geometry2::nurbs::curve_enclosure::*;
        pub(crate) use ::solidcore_geometry3::nurbs::curve_enclosure::*;
    }
    pub(crate) mod gordon {
        pub(crate) use ::solidcore_geometry3::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry4::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry6::nurbs::gordon::*;
        pub(crate) use ::solidcore_geometry10::nurbs::gordon::*;
    }
    pub(crate) mod math {
        pub(crate) use ::solidcore_base::nurbs::math::*;
        pub(crate) use ::solidcore_geometry1::nurbs::math::*;
    }
    pub(crate) mod network {
        pub(crate) use ::solidcore_geometry3::nurbs::network::*;
        pub(crate) use ::solidcore_geometry5::nurbs::network::*;
        pub(crate) use ::solidcore_geometry7::nurbs::network::*;
        pub(crate) use ::solidcore_geometry10::nurbs::network::*;
        pub(crate) mod sources {
            pub(crate) use ::solidcore_geometry5::nurbs::network::sources::*;
            pub(crate) use ::solidcore_geometry7::nurbs::network::sources::*;
            pub(crate) use ::solidcore_geometry10::nurbs::network::sources::*;
        }
    }
    pub(crate) mod srf_adv {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_adv::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_adv::*;
    }
    pub(crate) mod srf_deviation {
        pub(crate) use ::solidcore_geometry2::nurbs::srf_deviation::*;
        pub(crate) use ::solidcore_geometry7::nurbs::srf_deviation::*;
    }
    pub(crate) mod srf_offset {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_offset::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_offset::*;
    }
    pub(crate) mod srf_rebuild {
        pub(crate) use ::solidcore_geometry2::nurbs::srf_rebuild::*;
        pub(crate) use ::solidcore_geometry6::nurbs::srf_rebuild::*;
    }
    pub(crate) mod srf_tool {
        pub(crate) use ::solidcore_geometry1::nurbs::srf_tool::*;
        pub(crate) use ::solidcore_geometry2::nurbs::srf_tool::*;
    }
}
pub(crate) mod offset {
    pub(crate) use ::solidcore_geometry1::offset::*;
    pub(crate) use ::solidcore_geometry2::offset::*;
    pub(crate) use ::solidcore_geometry3::offset::*;
    pub(crate) use ::solidcore_geometry4::offset::*;
    pub(crate) use ::solidcore_geometry5::offset::*;
    pub(crate) use ::solidcore_geometry6::offset::*;
    pub(crate) use ::solidcore_geometry7::offset::*;
    pub(crate) use ::solidcore_geometry8::offset::*;
    pub(crate) use ::solidcore_geometry9::offset::*;
    pub(crate) use ::solidcore_geometry10::offset::*;
    pub(crate) mod construction {
        pub(crate) use ::solidcore_geometry1::offset::construction::*;
        pub(crate) use ::solidcore_geometry2::offset::construction::*;
        pub(crate) use ::solidcore_geometry3::offset::construction::*;
        pub(crate) use ::solidcore_geometry5::offset::construction::*;
        pub(crate) use ::solidcore_geometry6::offset::construction::*;
        pub(crate) use ::solidcore_geometry7::offset::construction::*;
        pub(crate) mod sheets {
            pub(crate) use ::solidcore_geometry2::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry3::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry5::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry6::offset::construction::sheets::*;
            pub(crate) use ::solidcore_geometry7::offset::construction::sheets::*;
            pub(crate) mod revolution {
                pub(crate) use ::solidcore_geometry2::offset::construction::sheets::revolution::*;
                pub(crate) use ::solidcore_geometry5::offset::construction::sheets::revolution::*;
                pub(crate) use ::solidcore_geometry7::offset::construction::sheets::revolution::*;
            }
        }
    }
    pub(crate) mod draft {
        pub(crate) use ::solidcore_geometry4::offset::draft::*;
        pub(crate) use ::solidcore_geometry6::offset::draft::*;
        pub(crate) use ::solidcore_geometry8::offset::draft::*;
        pub(crate) use ::solidcore_geometry9::offset::draft::*;
        pub(crate) use ::solidcore_geometry10::offset::draft::*;
        pub(crate) mod definition {
            pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry8::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry9::offset::draft::definition::*;
            pub(crate) use ::solidcore_geometry10::offset::draft::definition::*;
        }
    }
}
pub mod primitive;
pub mod prism;
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub mod query;
pub(crate) mod surface {
    pub(crate) use ::solidcore_base::surface::*;
    pub(crate) use ::solidcore_geom::surface::*;
    pub(crate) use ::solidcore_geometry1::surface::*;
    pub(crate) use ::solidcore_geometry2::surface::*;
    pub(crate) use ::solidcore_geometry3::surface::*;
    pub(crate) use ::solidcore_geometry4::surface::*;
    pub(crate) use ::solidcore_geometry5::surface::*;
    pub(crate) use ::solidcore_geometry6::surface::*;
    pub(crate) use ::solidcore_geometry7::surface::*;
    pub(crate) use ::solidcore_geometry8::surface::*;
    pub(crate) use ::solidcore_geometry9::surface::*;
    pub(crate) use ::solidcore_geometry10::surface::*;
    pub(crate) use ::solidcore_intersect::surface::*;
    pub(crate) use ::solidcore_brep1::surface::*;
    pub(crate) use ::solidcore_brep2::surface::*;
    pub(crate) use ::solidcore_brep3::surface::*;
    pub(crate) use ::solidcore_brep4::surface::*;
    pub(crate) use ::solidcore_brep5::surface::*;
    pub(crate) use ::solidcore_brep6::surface::*;
    pub(crate) use ::solidcore_brep7::surface::*;
    pub(crate) mod b_spline_volume {
        pub(crate) use ::solidcore_geometry4::surface::b_spline_volume::*;
        pub(crate) use ::solidcore_geometry5::surface::b_spline_volume::*;
        pub(crate) use ::solidcore_geometry6::surface::b_spline_volume::*;
    }
    pub(crate) mod b_spline_volume_n_lib {
        pub(crate) use ::solidcore_geometry4::surface::b_spline_volume_n_lib::*;
        pub(crate) use ::solidcore_geometry8::surface::b_spline_volume_n_lib::*;
        pub(crate) use ::solidcore_geometry9::surface::b_spline_volume_n_lib::*;
    }
    pub(crate) mod ball_patch {
        pub(crate) use ::solidcore_geometry4::surface::ball_patch::*;
        pub(crate) use ::solidcore_geometry5::surface::ball_patch::*;
        pub(crate) use ::solidcore_geometry8::surface::ball_patch::*;
        pub(crate) use ::solidcore_geometry9::surface::ball_patch::*;
    }
    pub(crate) mod bend_volume {
        pub(crate) use ::solidcore_geom::surface::bend_volume::*;
        pub(crate) use ::solidcore_geometry4::surface::bend_volume::*;
        pub(crate) use ::solidcore_geometry5::surface::bend_volume::*;
        pub(crate) use ::solidcore_geometry9::surface::bend_volume::*;
    }
    pub(crate) mod bspline_coincide {
        pub(crate) use ::solidcore_geometry1::surface::bspline_coincide::*;
        pub(crate) use ::solidcore_geometry2::surface::bspline_coincide::*;
        pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::*;
        pub(crate) use ::solidcore_geometry6::surface::bspline_coincide::*;
        pub(crate) mod extrusion {
            pub(crate) use ::solidcore_geometry4::surface::bspline_coincide::extrusion::*;
            pub(crate) use ::solidcore_geometry6::surface::bspline_coincide::extrusion::*;
        }
    }
    pub(crate) mod cone {
        pub(crate) use ::solidcore_geometry4::surface::cone::*;
        pub(crate) use ::solidcore_geometry5::surface::cone::*;
        pub(crate) use ::solidcore_geometry6::surface::cone::*;
        pub(crate) use ::solidcore_geometry7::surface::cone::*;
        pub(crate) use ::solidcore_geometry8::surface::cone::*;
        pub(crate) use ::solidcore_geometry9::surface::cone::*;
        pub(crate) use ::solidcore_geometry10::surface::cone::*;
        pub(crate) mod continued {
            pub(crate) use ::solidcore_geometry5::surface::cone::continued::*;
            pub(crate) use ::solidcore_geometry10::surface::cone::continued::*;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::cone::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::cone::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::cone::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::cone::p2::*;
            pub(crate) use ::solidcore_geometry7::surface::cone::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::cone::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::cone::p2::*;
            pub(crate) use ::solidcore_geometry10::surface::cone::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::surface::cone::p3::*;
            pub(crate) use ::solidcore_geometry5::surface::cone::p3::*;
            pub(crate) use ::solidcore_geometry6::surface::cone::p3::*;
            pub(crate) use ::solidcore_geometry7::surface::cone::p3::*;
            pub(crate) use ::solidcore_geometry9::surface::cone::p3::*;
            pub(crate) use ::solidcore_geometry10::surface::cone::p3::*;
        }
        pub(crate) mod ray {
            pub(crate) use ::solidcore_geometry5::surface::cone::ray::*;
            pub(crate) use ::solidcore_geometry9::surface::cone::ray::*;
        }
    }
    pub(crate) mod continued {
        pub(crate) use ::solidcore_geometry5::surface::continued::*;
        pub(crate) use ::solidcore_geometry10::surface::continued::*;
    }
    pub(crate) mod curve_bounded_surface {
        pub(crate) use ::solidcore_geometry4::surface::curve_bounded_surface::*;
        pub(crate) use ::solidcore_geometry6::surface::curve_bounded_surface::*;
        pub(crate) use ::solidcore_geometry8::surface::curve_bounded_surface::*;
        pub(crate) use ::solidcore_geometry9::surface::curve_bounded_surface::*;
    }
    pub(crate) mod distance_bound {
        pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
        pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
        pub(crate) use ::solidcore_geometry8::surface::distance_bound::*;
        pub(crate) use ::solidcore_geometry9::surface::distance_bound::*;
    }
    pub(crate) mod extend {
        pub(crate) use ::solidcore_base::surface::extend::*;
        pub(crate) use ::solidcore_geometry3::surface::extend::*;
        pub(crate) use ::solidcore_geometry4::surface::extend::*;
        pub(crate) use ::solidcore_geometry5::surface::extend::*;
        pub(crate) use ::solidcore_geometry6::surface::extend::*;
        pub(crate) use ::solidcore_geometry7::surface::extend::*;
        pub(crate) use ::solidcore_geometry8::surface::extend::*;
        pub(crate) use ::solidcore_geometry9::surface::extend::*;
        pub(crate) use ::solidcore_geometry10::surface::extend::*;
        pub(crate) mod analytic {
            pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;
            pub(crate) use ::solidcore_geometry7::surface::extend::analytic::*;
            pub(crate) use ::solidcore_geometry10::surface::extend::analytic::*;
        }
        pub(crate) mod ball {
            pub(crate) use ::solidcore_geometry5::surface::extend::ball::*;
            pub(crate) use ::solidcore_geometry10::surface::extend::ball::*;
        }
        pub(crate) mod blend {
            pub(crate) use ::solidcore_geometry5::surface::extend::blend::*;
            pub(crate) use ::solidcore_geometry7::surface::extend::blend::*;
            pub(crate) use ::solidcore_geometry10::surface::extend::blend::*;
        }
        pub(crate) mod measure {
            pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
            pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
        }
        pub(crate) mod sides {
            pub(crate) use ::solidcore_geometry5::surface::extend::sides::*;
            pub(crate) use ::solidcore_geometry7::surface::extend::sides::*;
            pub(crate) use ::solidcore_geometry10::surface::extend::sides::*;
        }
    }
    pub(crate) mod face_pair {
        pub(crate) use ::solidcore_geometry3::surface::face_pair::*;
        pub(crate) use ::solidcore_geometry4::surface::face_pair::*;
        pub(crate) use ::solidcore_geometry6::surface::face_pair::*;
    }
    pub(crate) mod face_pair_cylinder {
        pub(crate) use ::solidcore_geometry3::surface::face_pair_cylinder::*;
        pub(crate) use ::solidcore_geometry7::surface::face_pair_cylinder::*;
    }
    pub(crate) mod face_surface {
        pub(crate) use ::solidcore_geometry5::surface::face_surface::*;
        pub(crate) use ::solidcore_geometry7::surface::face_surface::*;
        pub(crate) use ::solidcore_geometry10::surface::face_surface::*;
    }
    pub(crate) mod from_parameters {
        pub(crate) use ::solidcore_geometry5::surface::from_parameters::*;
        pub(crate) use ::solidcore_geometry7::surface::from_parameters::*;
        pub(crate) use ::solidcore_geometry10::surface::from_parameters::*;
    }
    pub(crate) mod implicit {
        pub(crate) use ::solidcore_geometry2::surface::implicit::*;
        pub(crate) use ::solidcore_geometry3::surface::implicit::*;
        pub(crate) use ::solidcore_geometry6::surface::implicit::*;
        pub(crate) use ::solidcore_geometry8::surface::implicit::*;
        pub(crate) use ::solidcore_geometry9::surface::implicit::*;
        pub(crate) use ::solidcore_geometry10::surface::implicit::*;
    }
    pub(crate) mod mid_joint {
        pub(crate) use ::solidcore_geometry5::surface::mid_joint::*;
        pub(crate) use ::solidcore_geometry7::surface::mid_joint::*;
    }
    pub(crate) mod normal_cone {
        pub(crate) use ::solidcore_geometry5::surface::normal_cone::*;
        pub(crate) use ::solidcore_geometry7::surface::normal_cone::*;
        pub(crate) use ::solidcore_geometry10::surface::normal_cone::*;
    }
    pub(crate) mod offset_definition {
        pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;
        pub(crate) use ::solidcore_geometry6::surface::offset_definition::*;
        pub(crate) use ::solidcore_geometry8::surface::offset_definition::*;
        pub(crate) use ::solidcore_geometry9::surface::offset_definition::*;
    }
    pub(crate) mod offset_surface {
        pub(crate) use ::solidcore_geometry4::surface::offset_surface::*;
        pub(crate) use ::solidcore_geometry6::surface::offset_surface::*;
        pub(crate) use ::solidcore_geometry8::surface::offset_surface::*;
        pub(crate) use ::solidcore_geometry9::surface::offset_surface::*;
        pub(crate) use ::solidcore_geometry10::surface::offset_surface::*;
        pub(crate) use ::solidcore_brep5::surface::offset_surface::*;
    }
    pub(crate) mod offset_wall {
        pub(crate) use ::solidcore_geometry5::surface::offset_wall::*;
        pub(crate) use ::solidcore_geometry7::surface::offset_wall::*;
        pub(crate) use ::solidcore_geometry10::surface::offset_wall::*;
    }
    pub(crate) mod plane {
        pub(crate) use ::solidcore_geometry4::surface::plane::*;
        pub(crate) use ::solidcore_geometry5::surface::plane::*;
        pub(crate) use ::solidcore_geometry6::surface::plane::*;
        pub(crate) use ::solidcore_geometry7::surface::plane::*;
        pub(crate) use ::solidcore_geometry8::surface::plane::*;
        pub(crate) use ::solidcore_geometry9::surface::plane::*;
        pub(crate) use ::solidcore_geometry10::surface::plane::*;
        pub(crate) use ::solidcore_intersect::surface::plane::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
            pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::plane::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::plane::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::plane::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::surface::plane::p2::*;
            pub(crate) use ::solidcore_geometry5::surface::plane::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::plane::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::plane::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::plane::p2::*;
            pub(crate) use ::solidcore_intersect::surface::plane::p2::*;
        }
        pub(crate) mod spline_section {
            pub(crate) use ::solidcore_geometry5::surface::plane::spline_section::*;
            pub(crate) use ::solidcore_geometry7::surface::plane::spline_section::*;
            pub(crate) use ::solidcore_geometry10::surface::plane::spline_section::*;
        }
    }
    pub(crate) mod procedural_blend {
        pub(crate) use ::solidcore_base::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry8::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry9::surface::procedural_blend::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_blend::*;
        pub(crate) use ::solidcore_brep1::surface::procedural_blend::*;
        pub(crate) use ::solidcore_brep4::surface::procedural_blend::*;
        pub(crate) use ::solidcore_brep6::surface::procedural_blend::*;
        pub(crate) use ::solidcore_brep7::surface::procedural_blend::*;
        pub(crate) mod bead {
            pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
            pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
        }
        pub(crate) mod convert {
            pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
            pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
            pub(crate) use ::solidcore_geometry10::surface::procedural_blend::convert::*;
            pub(crate) use ::solidcore_brep6::surface::procedural_blend::convert::*;
        }
        pub(crate) mod corner {
            pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
            pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
            pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
            pub(crate) use ::solidcore_geometry9::surface::procedural_blend::corner::*;
            pub(crate) use ::solidcore_geometry10::surface::procedural_blend::corner::*;
            pub(crate) use ::solidcore_brep1::surface::procedural_blend::corner::*;
        }
        pub(crate) mod exact {
            pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;
            pub(crate) use ::solidcore_geometry6::surface::procedural_blend::exact::*;
            pub(crate) use ::solidcore_geometry8::surface::procedural_blend::exact::*;
            pub(crate) use ::solidcore_geometry9::surface::procedural_blend::exact::*;
        }
        pub(crate) mod offset {
            pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;
            pub(crate) use ::solidcore_geometry7::surface::procedural_blend::offset::*;
            pub(crate) use ::solidcore_geometry10::surface::procedural_blend::offset::*;
            pub(crate) use ::solidcore_brep7::surface::procedural_blend::offset::*;
        }
    }
    pub(crate) mod procedural_sweep {
        pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::*;
        pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::*;
        pub(crate) mod cylinder_section {
            pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;
            pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::cylinder_section::*;
            pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::cylinder_section::*;
        }
        pub(crate) mod meridian_separator {
            pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::meridian_separator::*;
            pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::meridian_separator::*;
        }
        pub(crate) mod record {
            pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::record::*;
            pub(crate) use ::solidcore_geometry10::surface::procedural_sweep::record::*;
        }
        pub(crate) mod refined_net {
            pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
            pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;
            pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::refined_net::*;
        }
        pub(crate) mod section_order {
            pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
            pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;
            pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::section_order::*;
        }
    }
    pub(crate) mod reach {
        pub(crate) use ::solidcore_geometry5::surface::reach::*;
        pub(crate) use ::solidcore_geometry7::surface::reach::*;
        pub(crate) use ::solidcore_geometry10::surface::reach::*;
    }
    pub(crate) mod recognise {
        pub(crate) use ::solidcore_geometry5::surface::recognise::*;
        pub(crate) use ::solidcore_geometry7::surface::recognise::*;
        pub(crate) use ::solidcore_geometry9::surface::recognise::*;
        pub(crate) use ::solidcore_geometry10::surface::recognise::*;
    }
    pub(crate) mod relief_field {
        pub(crate) use ::solidcore_geometry4::surface::relief_field::*;
        pub(crate) use ::solidcore_geometry7::surface::relief_field::*;
    }
    pub(crate) mod side {
        pub(crate) use ::solidcore_geometry3::surface::side::*;
        pub(crate) use ::solidcore_geometry4::surface::side::*;
        pub(crate) use ::solidcore_geometry6::surface::side::*;
        pub(crate) use ::solidcore_geometry9::surface::side::*;
    }
    pub(crate) mod sphere {
        pub(crate) use ::solidcore_geometry4::surface::sphere::*;
        pub(crate) use ::solidcore_geometry6::surface::sphere::*;
        pub(crate) use ::solidcore_geometry8::surface::sphere::*;
        pub(crate) use ::solidcore_geometry9::surface::sphere::*;
        pub(crate) use ::solidcore_intersect::surface::sphere::*;
    }
    pub(crate) mod spline_seam {
        pub(crate) use ::solidcore_geometry4::surface::spline_seam::*;
        pub(crate) use ::solidcore_geometry10::surface::spline_seam::*;
    }
    pub(crate) mod srf_in_volume {
        pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
        pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
        pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
        pub(crate) use ::solidcore_geometry8::surface::srf_in_volume::*;
        pub(crate) use ::solidcore_geometry9::surface::srf_in_volume::*;
        pub(crate) use ::solidcore_geometry10::surface::srf_in_volume::*;
    }
    pub(crate) mod step_window {
        pub(crate) use ::solidcore_geometry5::surface::step_window::*;
        pub(crate) use ::solidcore_geometry7::surface::step_window::*;
        pub(crate) use ::solidcore_geometry8::surface::step_window::*;
        pub(crate) use ::solidcore_geometry9::surface::step_window::*;
        pub(crate) use ::solidcore_geometry10::surface::step_window::*;
    }
    pub(crate) mod surf_of_extrusion {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::*;
        pub(crate) use ::solidcore_intersect::surface::surf_of_extrusion::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::surf_of_extrusion::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::surf_of_extrusion::p2::*;
            pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::p2::*;
            pub(crate) use ::solidcore_intersect::surface::surf_of_extrusion::p2::*;
        }
        pub(crate) mod plane_patch {
            pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::plane_patch::*;
            pub(crate) use ::solidcore_geometry7::surface::surf_of_extrusion::plane_patch::*;
            pub(crate) use ::solidcore_geometry10::surface::surf_of_extrusion::plane_patch::*;
        }
    }
    pub(crate) mod surf_of_revolution {
        pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_geometry10::surface::surf_of_revolution::*;
        pub(crate) use ::solidcore_intersect::surface::surf_of_revolution::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry5::surface::surf_of_revolution::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p2::*;
            pub(crate) use ::solidcore_geometry10::surface::surf_of_revolution::p2::*;
            pub(crate) use ::solidcore_intersect::surface::surf_of_revolution::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
            pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;
            pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::p3::*;
            pub(crate) use ::solidcore_geometry8::surface::surf_of_revolution::p3::*;
            pub(crate) use ::solidcore_geometry9::surface::surf_of_revolution::p3::*;
        }
    }
    pub(crate) mod surface {
        pub(crate) use ::solidcore_base::surface::surface::*;
        pub(crate) use ::solidcore_geom::surface::surface::*;
        pub(crate) use ::solidcore_geometry2::surface::surface::*;
        pub(crate) use ::solidcore_geometry3::surface::surface::*;
        pub(crate) use ::solidcore_geometry4::surface::surface::*;
        pub(crate) use ::solidcore_geometry5::surface::surface::*;
        pub(crate) use ::solidcore_geometry6::surface::surface::*;
        pub(crate) use ::solidcore_geometry7::surface::surface::*;
        pub(crate) use ::solidcore_geometry8::surface::surface::*;
        pub(crate) use ::solidcore_geometry9::surface::surface::*;
        pub(crate) use ::solidcore_geometry10::surface::surface::*;
        pub(crate) use ::solidcore_intersect::surface::surface::*;
        pub(crate) use ::solidcore_brep2::surface::surface::*;
        pub(crate) use ::solidcore_brep3::surface::surface::*;
        pub(crate) use ::solidcore_brep4::surface::surface::*;
        pub(crate) use ::solidcore_brep7::surface::surface::*;
        pub(crate) mod approximate {
            pub(crate) use ::solidcore_geometry3::surface::surface::approximate::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::approximate::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::approximate::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::approximate::*;
        }
        pub(crate) mod assert_valid {
            pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::assert_valid::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::assert_valid::*;
            pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::*;
            pub(crate) use ::solidcore_brep2::surface::surface::assert_valid::*;
            pub(crate) mod wrapped {
                pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::wrapped::*;
                pub(crate) use ::solidcore_intersect::surface::surface::assert_valid::wrapped::*;
                pub(crate) use ::solidcore_brep2::surface::surface::assert_valid::wrapped::*;
            }
        }
        pub(crate) mod certified_line {
            pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
            pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::certified_line::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::certified_line::*;
        }
        pub(crate) mod exact_pieces {
            pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::exact_pieces::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::exact_pieces::*;
        }
        pub(crate) mod fold_certificate {
            pub(crate) use ::solidcore_geometry4::surface::surface::fold_certificate::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::fold_certificate::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::fold_certificate::*;
            pub(crate) mod analytic {
                pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::analytic::*;
                pub(crate) use ::solidcore_geometry7::surface::surface::fold_certificate::analytic::*;
            }
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geom::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry4::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p1::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::p1::*;
            pub(crate) use ::solidcore_brep7::surface::surface::p1::*;
        }
        pub(crate) mod p10 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p10::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p10::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p10::*;
        }
        pub(crate) mod p11 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p11::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p11::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p11::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_base::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry3::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry4::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p2::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::p2::*;
            pub(crate) use ::solidcore_intersect::surface::surface::p2::*;
            pub(crate) use ::solidcore_brep3::surface::surface::p2::*;
            pub(crate) use ::solidcore_brep4::surface::surface::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::p3::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p3::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p3::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::p3::*;
        }
        pub(crate) mod p4 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p4::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p4::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p4::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p4::*;
        }
        pub(crate) mod p5 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p5::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::p5::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p5::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p5::*;
            pub(crate) use ::solidcore_geometry10::surface::surface::p5::*;
        }
        pub(crate) mod p6 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p6::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::p6::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p6::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::p6::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p6::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p6::*;
        }
        pub(crate) mod p7 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p7::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p7::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p7::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p7::*;
            pub(crate) use ::solidcore_intersect::surface::surface::p7::*;
        }
        pub(crate) mod p8 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p8::*;
            pub(crate) use ::solidcore_geometry5::surface::surface::p8::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p8::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p8::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p8::*;
        }
        pub(crate) mod p9 {
            pub(crate) use ::solidcore_geometry4::surface::surface::p9::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::p9::*;
            pub(crate) use ::solidcore_geometry7::surface::surface::p9::*;
            pub(crate) use ::solidcore_geometry8::surface::surface::p9::*;
            pub(crate) use ::solidcore_geometry9::surface::surface::p9::*;
        }
        pub(crate) mod trim_row_gap {
            pub(crate) use ::solidcore_geometry4::surface::surface::trim_row_gap::*;
            pub(crate) use ::solidcore_geometry6::surface::surface::trim_row_gap::*;
        }
    }
    pub(crate) mod surface_cache {
        pub(crate) use ::solidcore_geometry4::surface::surface_cache::*;
        pub(crate) use ::solidcore_geometry5::surface::surface_cache::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_cache::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_cache::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_cache::*;
        pub(crate) use ::solidcore_geometry10::surface::surface_cache::*;
        pub(crate) mod face_context {
            pub(crate) use ::solidcore_geometry6::surface::surface_cache::face_context::*;
            pub(crate) use ::solidcore_geometry10::surface::surface_cache::face_context::*;
        }
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
            pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::surface_cache::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_cache::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_cache::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::surface::surface_cache::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::surface_cache::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_cache::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_cache::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::surface::surface_cache::p3::*;
            pub(crate) use ::solidcore_geometry6::surface::surface_cache::p3::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_cache::p3::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_cache::p3::*;
        }
    }
    pub(crate) mod surface_point_solve {
        pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::*;
        pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::*;
        pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::*;
        pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::*;
        pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::*;
        pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geometry2::surface::surface_point_solve::p1::*;
            pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p1::*;
            pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p2::*;
            pub(crate) use ::solidcore_geometry6::surface::surface_point_solve::p2::*;
            pub(crate) use ::solidcore_geometry7::surface::surface_point_solve::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p2::*;
        }
        pub(crate) mod p3 {
            pub(crate) use ::solidcore_geometry4::surface::surface_point_solve::p3::*;
            pub(crate) use ::solidcore_geometry8::surface::surface_point_solve::p3::*;
            pub(crate) use ::solidcore_geometry9::surface::surface_point_solve::p3::*;
        }
    }
    pub(crate) mod torus {
        pub(crate) use ::solidcore_geometry4::surface::torus::*;
        pub(crate) use ::solidcore_geometry6::surface::torus::*;
        pub(crate) use ::solidcore_geometry8::surface::torus::*;
        pub(crate) use ::solidcore_geometry9::surface::torus::*;
    }
    pub(crate) mod trim_srf_cache {
        pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;
        pub(crate) use ::solidcore_geometry6::surface::trim_srf_cache::*;
        pub(crate) use ::solidcore_geometry8::surface::trim_srf_cache::*;
        pub(crate) use ::solidcore_geometry9::surface::trim_srf_cache::*;
    }
    pub(crate) mod twist_volume {
        pub(crate) use ::solidcore_geom::surface::twist_volume::*;
        pub(crate) use ::solidcore_geometry4::surface::twist_volume::*;
        pub(crate) use ::solidcore_geometry5::surface::twist_volume::*;
        pub(crate) use ::solidcore_geometry9::surface::twist_volume::*;
    }
    pub(crate) mod unbend_volume {
        pub(crate) use ::solidcore_geom::surface::unbend_volume::*;
        pub(crate) use ::solidcore_geometry4::surface::unbend_volume::*;
        pub(crate) use ::solidcore_geometry5::surface::unbend_volume::*;
        pub(crate) use ::solidcore_geometry9::surface::unbend_volume::*;
    }
    pub(crate) mod volume {
        pub(crate) use ::solidcore_geom::surface::volume::*;
        pub(crate) use ::solidcore_geometry4::surface::volume::*;
        pub(crate) use ::solidcore_geometry5::surface::volume::*;
        pub(crate) use ::solidcore_geometry6::surface::volume::*;
        pub(crate) use ::solidcore_geometry8::surface::volume::*;
        pub(crate) use ::solidcore_geometry9::surface::volume::*;
        pub(crate) mod p1 {
            pub(crate) use ::solidcore_geom::surface::volume::p1::*;
            pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
            pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
            pub(crate) use ::solidcore_geometry6::surface::volume::p1::*;
            pub(crate) use ::solidcore_geometry8::surface::volume::p1::*;
            pub(crate) use ::solidcore_geometry9::surface::volume::p1::*;
        }
        pub(crate) mod p2 {
            pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
            pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
            pub(crate) use ::solidcore_geometry8::surface::volume::p2::*;
            pub(crate) use ::solidcore_geometry9::surface::volume::p2::*;
        }
    }
}
pub(crate) mod sweep {
    pub(crate) use ::solidcore_geometry4::sweep::*;
    pub(crate) use ::solidcore_geometry5::sweep::*;
    pub(crate) use ::solidcore_geometry6::sweep::*;
    pub(crate) use ::solidcore_geometry7::sweep::*;
    pub(crate) use ::solidcore_geometry10::sweep::*;
    pub(crate) use ::solidcore_brep2::sweep::*;
    pub(crate) use ::solidcore_brep3::sweep::*;
    pub(crate) use ::solidcore_brep4::sweep::*;
    pub(crate) use ::solidcore_brep5::sweep::*;
    pub(crate) use ::solidcore_brep7::sweep::*;
    pub(crate) mod rotational_sweep_geometry {
        pub(crate) use ::solidcore_brep3::sweep::rotational_sweep_geometry::*;
        pub(crate) use ::solidcore_brep4::sweep::rotational_sweep_geometry::*;
    }
    pub(crate) mod section_blend {
        pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry6::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry7::sweep::section_blend::*;
        pub(crate) use ::solidcore_geometry10::sweep::section_blend::*;
    }
    pub(crate) mod topology_sweep {
        pub(crate) use ::solidcore_brep4::sweep::topology_sweep::*;
        pub(crate) use ::solidcore_brep5::sweep::topology_sweep::*;
        pub(crate) use ::solidcore_brep7::sweep::topology_sweep::*;
        pub(crate) mod access {
            pub(crate) use ::solidcore_brep4::sweep::topology_sweep::access::*;
            pub(crate) use ::solidcore_brep7::sweep::topology_sweep::access::*;
        }
        pub(crate) mod engine {
            pub(crate) use ::solidcore_brep5::sweep::topology_sweep::engine::*;
            pub(crate) use ::solidcore_brep7::sweep::topology_sweep::engine::*;
        }
        pub(crate) mod store {
            pub(crate) use ::solidcore_brep5::sweep::topology_sweep::store::*;
            pub(crate) use ::solidcore_brep7::sweep::topology_sweep::store::*;
            pub(crate) mod classification {
                pub(crate) use ::solidcore_brep5::sweep::topology_sweep::store::classification::*;
                pub(crate) use ::solidcore_brep7::sweep::topology_sweep::store::classification::*;
            }
            pub(crate) mod merge {
                pub(crate) use ::solidcore_brep5::sweep::topology_sweep::store::merge::*;
                pub(crate) use ::solidcore_brep7::sweep::topology_sweep::store::merge::*;
            }
        }
    }
}

pub(crate) use beside::{count_apart, work_out_beside, works_alone, Beside};
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub(crate) use heal::face_props::Tri;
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
    pub(crate) use ::solidcore_geometry9::methods::*;
    pub(crate) use ::solidcore_geometry10::methods::*;
    pub(crate) use ::solidcore_intersect::methods::*;
    pub(crate) use ::solidcore_brep1::methods::*;
    pub(crate) use ::solidcore_brep2::methods::*;
    pub(crate) use ::solidcore_brep3::methods::*;
    pub(crate) use ::solidcore_brep4::methods::*;
    pub(crate) use ::solidcore_brep5::methods::*;
    pub(crate) use ::solidcore_brep6::methods::*;
    pub(crate) use ::solidcore_brep7::methods::*;
}
