// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface` has in this crate, besides all that the crates below have under this name.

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
pub mod p1;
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

pub(crate) use p1::StepSurface;
pub(crate) use p2::{Surface, SurfaceIntersection, SurfaceKind, TrimCacheSlot, TsectCurveType};
pub(crate) use p6::SurfaceContinuities;
