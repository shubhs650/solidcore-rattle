// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::query::*;
pub(crate) use ::solidcore_geometry1::query::*;
pub(crate) use ::solidcore_geometry3::query::*;
pub(crate) use ::solidcore_geometry4::query::*;
pub(crate) use ::solidcore_geometry5::query::*;
pub(crate) use ::solidcore_geometry6::query::*;
pub(crate) use ::solidcore_geometry7::query::*;
pub(crate) use ::solidcore_geometry8::query::*;
pub(crate) use ::solidcore_geometry9::query::*;
pub(crate) use ::solidcore_brep1::query::*;
pub(crate) use ::solidcore_brep2::query::*;
pub(crate) use ::solidcore_brep3::query::*;
pub(crate) use ::solidcore_brep4::query::*;

pub mod api_queries;
pub mod brep;
pub mod contact;
pub(crate) mod curve_surface_gap {
    pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_geometry6::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_brep1::query::curve_surface_gap::*;
    pub(crate) use ::solidcore_brep2::query::curve_surface_gap::*;
    pub(crate) mod cone_residual {
        pub(crate) use ::solidcore_geometry5::query::curve_surface_gap::cone_residual::*;
        pub(crate) use ::solidcore_geometry7::query::curve_surface_gap::cone_residual::*;
    }
    pub(crate) mod polynomial_pieces {
        pub(crate) use ::solidcore_geometry4::query::curve_surface_gap::polynomial_pieces::*;
        pub(crate) use ::solidcore_geometry8::query::curve_surface_gap::polynomial_pieces::*;
    }
}
pub(crate) mod distance_bound {
    pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry8::query::distance_bound::*;
    pub(crate) use ::solidcore_geometry9::query::distance_bound::*;
    pub(crate) use ::solidcore_brep2::query::distance_bound::*;
}
pub(crate) mod edge {
    pub(crate) use ::solidcore_geometry4::query::edge::*;
    pub(crate) use ::solidcore_geometry6::query::edge::*;
    pub(crate) use ::solidcore_geometry8::query::edge::*;
    pub(crate) use ::solidcore_brep1::query::edge::*;
    pub(crate) use ::solidcore_brep2::query::edge::*;
}
pub mod edge_contacts;
pub mod face;
pub(crate) mod r#loop {
    pub(crate) use ::solidcore_geometry4::query::r#loop::*;
    pub(crate) use ::solidcore_geometry5::query::r#loop::*;
    pub(crate) use ::solidcore_geometry6::query::r#loop::*;
    pub(crate) use ::solidcore_geometry8::query::r#loop::*;
    pub(crate) use ::solidcore_brep1::query::r#loop::*;
}
pub mod offset_wall;
pub mod planar_disjoint;
pub(crate) mod poly {
    pub(crate) use ::solidcore_geometry1::query::poly::*;
    pub(crate) use ::solidcore_brep1::query::poly::*;
}
pub mod pull_side;
pub(crate) mod self_intersection {
    pub(crate) use ::solidcore_brep3::query::self_intersection::*;
    pub(crate) use ::solidcore_brep4::query::self_intersection::*;
}
pub(crate) mod tangent_edge {
    pub(crate) use ::solidcore_geometry1::query::tangent_edge::*;
    pub(crate) use ::solidcore_brep1::query::tangent_edge::*;
}
pub mod tool_reach;

pub(crate) use face_surface::face_surface_feet;
pub(crate) use face_surface::face_surface_intersect;
pub(crate) use face_surface::FaceLineHit;
pub(crate) use face_surface::SurfaceFoot;
