// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 3 of 8, mostly `topology` and `mass`.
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
    pub(crate) mod transform {
        pub(crate) use ::solidcore_geom::geom::transform::*;
        pub(crate) use ::solidcore_geometry4::geom::transform::*;
        pub(crate) use ::solidcore_geometry5::geom::transform::*;
    }
}
pub mod heal;
pub mod intersect;
pub mod mass;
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
pub(crate) mod prism {
    pub(crate) use ::solidcore_base::prism::*;
    pub(crate) use ::solidcore_geometry2::prism::*;
    pub(crate) use ::solidcore_geometry3::prism::*;
    pub(crate) use ::solidcore_geometry4::prism::*;
    pub(crate) use ::solidcore_geometry5::prism::*;
    pub(crate) use ::solidcore_geometry6::prism::*;
    pub(crate) use ::solidcore_geometry7::prism::*;
    pub(crate) use ::solidcore_geometry9::prism::*;
    pub(crate) use ::solidcore_geometry10::prism::*;
    pub(crate) use ::solidcore_brep2::prism::*;
    pub(crate) mod profile {
        pub(crate) use ::solidcore_base::prism::profile::*;
        pub(crate) use ::solidcore_geometry2::prism::profile::*;
        pub(crate) use ::solidcore_geometry3::prism::profile::*;
        pub(crate) use ::solidcore_geometry4::prism::profile::*;
        pub(crate) use ::solidcore_geometry5::prism::profile::*;
        pub(crate) use ::solidcore_geometry6::prism::profile::*;
        pub(crate) use ::solidcore_geometry7::prism::profile::*;
        pub(crate) use ::solidcore_geometry9::prism::profile::*;
        pub(crate) use ::solidcore_geometry10::prism::profile::*;
        pub(crate) mod line_family {
            pub(crate) use ::solidcore_geometry2::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry3::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry4::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry5::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry7::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry9::prism::profile::line_family::*;
            pub(crate) use ::solidcore_geometry10::prism::profile::line_family::*;
            pub(crate) mod clip {
                pub(crate) use ::solidcore_geometry5::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry7::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry9::prism::profile::line_family::clip::*;
                pub(crate) use ::solidcore_geometry10::prism::profile::line_family::clip::*;
            }
        }
    }
    pub(crate) mod read {
        pub(crate) use ::solidcore_geometry4::prism::read::*;
        pub(crate) use ::solidcore_geometry5::prism::read::*;
        pub(crate) use ::solidcore_geometry6::prism::read::*;
        pub(crate) use ::solidcore_geometry10::prism::read::*;
    }
}
pub(crate) mod profile {
    pub(crate) use ::solidcore_base::profile::*;
    pub(crate) use crate::profile_count;
    pub(crate) use crate::profile_scope;
}
pub mod query;
pub mod surface;
pub mod sweep;

pub(crate) use beside::{count_apart, work_out_beside, works_alone, Beside};
pub(crate) use error::EntityRef;
pub(crate) use error::Result;
pub(crate) use error::SolidError;
pub use heal::face_props::Tri;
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
    pub use crate::intersect::curve_class::p2::CurveClassificationInBrep3;
    pub use crate::intersect::curve_class::p4::CurveClassificationInBrep3Part2;
    pub use crate::intersect::point_class::PointClassificationInBrep3;
    pub use crate::query::face::p2::FaceVertexIndexInBrep3;
    pub use crate::surface::surface::p2::SurfaceInBrep3;
    pub use crate::topology::brep::p3::BrepInBrep3;
    pub use crate::topology::shell::RegionInBrep3;
}
