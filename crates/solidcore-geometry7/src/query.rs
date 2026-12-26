// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::*;
pub(crate) use ::solidcore_geometry1::query::*;
pub(crate) use ::solidcore_geometry3::query::*;
pub(crate) use ::solidcore_geometry4::query::*;
pub(crate) use ::solidcore_geometry5::query::*;
pub(crate) use ::solidcore_geometry6::query::*;

pub(crate) mod brep {
    pub(crate) use ::solidcore_geom::query::brep::*;
    pub(crate) use ::solidcore_geometry4::query::brep::*;
    pub(crate) use ::solidcore_geometry6::query::brep::*;
    pub(crate) mod ray {
        pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
        pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
    }
}
pub mod curve_surface_gap;
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
}
pub(crate) mod edge {
    pub(crate) use ::solidcore_geometry4::query::edge::*;
    pub(crate) use ::solidcore_geometry6::query::edge::*;
}
pub(crate) mod face {
    pub(crate) use ::solidcore_geometry3::query::face::*;
    pub(crate) use ::solidcore_geometry4::query::face::*;
    pub(crate) use ::solidcore_geometry6::query::face::*;
    pub(crate) mod bounds_memo {
        pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
        pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::query::face::p1::*;
        pub(crate) use ::solidcore_geometry6::query::face::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry3::query::face::p2::*;
        pub(crate) use ::solidcore_geometry4::query::face::p2::*;
        pub(crate) use ::solidcore_geometry6::query::face::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::query::face::p3::*;
        pub(crate) use ::solidcore_geometry6::query::face::p3::*;
    }
}
pub(crate) mod r#loop {
    pub(crate) use ::solidcore_geometry4::query::r#loop::*;
    pub(crate) use ::solidcore_geometry5::query::r#loop::*;
    pub(crate) use ::solidcore_geometry6::query::r#loop::*;
}
