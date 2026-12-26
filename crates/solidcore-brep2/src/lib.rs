// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bodies: topology, queries, healing, mass properties, primitives, sweeps and booleans. Part 2 of 8, mostly `topology` and `query`.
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
pub mod geom;
pub mod heal;
pub mod intersect;
pub mod mass;
pub mod nurbs;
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
pub mod surface;
pub mod sweep;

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
    pub(crate) use ::solidcore_geometry9::methods::*;
    pub(crate) use ::solidcore_geometry10::methods::*;
    pub(crate) use ::solidcore_intersect::methods::*;
    pub(crate) use ::solidcore_brep1::methods::*;
    pub use crate::intersect::curve_class::p1::CurveClassificationInBrep2;
    pub use crate::intersect::curve_class::p5::CurveClassificationInBrep2Part2;
    pub use crate::intersect::curve_class::p6::CurveClassificationInBrep2Part3;
    pub use crate::intersect::point_class::PointClassificationInBrep2;
    pub use crate::mass::integrator::OdeIntegratorInBrep2;
    pub use crate::nurbs::b_spline_surface_n_lib::p2::BSplineSurfaceInBrep2;
    pub use crate::query::curve_surface_gap::screw_cylinder_section::SurfaceInBrep2;
    pub use crate::surface::surface::assert_valid::SurfaceInBrep2Part2;
}
