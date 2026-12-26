// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs` has in this crate, besides all that the crates below have under this name.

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
pub mod b_spline_surface_n_lib;
pub mod certificate;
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
pub mod gordon;
pub(crate) mod math {
    pub(crate) use ::solidcore_base::nurbs::math::*;
    pub(crate) use ::solidcore_geometry1::nurbs::math::*;
}
pub mod network;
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
