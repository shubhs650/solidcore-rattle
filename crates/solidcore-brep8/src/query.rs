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
pub(crate) use ::solidcore_brep5::query::*;
pub(crate) use ::solidcore_brep6::query::*;
pub(crate) use ::solidcore_brep7::query::*;

pub(crate) mod api_queries {
    pub(crate) use ::solidcore_geometry3::query::api_queries::*;
    pub(crate) use ::solidcore_geometry8::query::api_queries::*;
    pub(crate) use ::solidcore_brep1::query::api_queries::*;
    pub(crate) use ::solidcore_brep3::query::api_queries::*;
    pub(crate) use ::solidcore_brep4::query::api_queries::*;
    pub(crate) use ::solidcore_brep5::query::api_queries::*;
    pub(crate) use ::solidcore_brep6::query::api_queries::*;
}
pub(crate) mod brep {
    pub(crate) use ::solidcore_geom::query::brep::*;
    pub(crate) use ::solidcore_geometry4::query::brep::*;
    pub(crate) use ::solidcore_geometry6::query::brep::*;
    pub(crate) use ::solidcore_brep1::query::brep::*;
    pub(crate) use ::solidcore_brep2::query::brep::*;
    pub(crate) use ::solidcore_brep3::query::brep::*;
    pub(crate) use ::solidcore_brep5::query::brep::*;
    pub(crate) use ::solidcore_brep6::query::brep::*;
    pub(crate) mod ray {
        pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
        pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
        pub(crate) use ::solidcore_brep1::query::brep::ray::*;
        pub(crate) use ::solidcore_brep2::query::brep::ray::*;
        pub(crate) use ::solidcore_brep6::query::brep::ray::*;
        pub(crate) mod live {
            pub(crate) use ::solidcore_brep2::query::brep::ray::live::*;
            pub(crate) use ::solidcore_brep6::query::brep::ray::live::*;
        }
    }
}
pub(crate) mod contact {
    pub(crate) use ::solidcore_brep2::query::contact::*;
    pub(crate) use ::solidcore_brep5::query::contact::*;
    pub(crate) use ::solidcore_brep7::query::contact::*;
}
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
pub(crate) mod edge_contacts {
    pub(crate) use ::solidcore_brep5::query::edge_contacts::*;
    pub(crate) use ::solidcore_brep7::query::edge_contacts::*;
}
pub(crate) mod face {
    pub(crate) use ::solidcore_geometry3::query::face::*;
    pub(crate) use ::solidcore_geometry4::query::face::*;
    pub(crate) use ::solidcore_geometry6::query::face::*;
    pub(crate) use ::solidcore_geometry8::query::face::*;
    pub(crate) use ::solidcore_brep1::query::face::*;
    pub(crate) use ::solidcore_brep2::query::face::*;
    pub(crate) use ::solidcore_brep3::query::face::*;
    pub(crate) use ::solidcore_brep5::query::face::*;
    pub(crate) use ::solidcore_brep6::query::face::*;
    pub(crate) mod bounds_memo {
        pub(crate) use ::solidcore_geometry4::query::face::bounds_memo::*;
        pub(crate) use ::solidcore_geometry6::query::face::bounds_memo::*;
        pub(crate) use ::solidcore_brep1::query::face::bounds_memo::*;
    }
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::query::face::p1::*;
        pub(crate) use ::solidcore_geometry6::query::face::p1::*;
        pub(crate) use ::solidcore_geometry8::query::face::p1::*;
        pub(crate) use ::solidcore_brep2::query::face::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry3::query::face::p2::*;
        pub(crate) use ::solidcore_geometry4::query::face::p2::*;
        pub(crate) use ::solidcore_geometry6::query::face::p2::*;
        pub(crate) use ::solidcore_geometry8::query::face::p2::*;
        pub(crate) use ::solidcore_brep1::query::face::p2::*;
        pub(crate) use ::solidcore_brep3::query::face::p2::*;
        pub(crate) use ::solidcore_brep5::query::face::p2::*;
        pub(crate) use ::solidcore_brep6::query::face::p2::*;
    }
    pub(crate) mod p3 {
        pub(crate) use ::solidcore_geometry4::query::face::p3::*;
        pub(crate) use ::solidcore_geometry6::query::face::p3::*;
        pub(crate) use ::solidcore_geometry8::query::face::p3::*;
        pub(crate) use ::solidcore_brep2::query::face::p3::*;
        pub(crate) use ::solidcore_brep6::query::face::p3::*;
    }
    pub(crate) mod p4 {
        pub(crate) use ::solidcore_brep1::query::face::p4::*;
        pub(crate) use ::solidcore_brep3::query::face::p4::*;
        pub(crate) use ::solidcore_brep6::query::face::p4::*;
    }
}
pub(crate) mod face_surface {
    pub(crate) use ::solidcore_brep4::query::face_surface::*;
    pub(crate) use ::solidcore_brep7::query::face_surface::*;
}
pub mod line_meeting;
pub(crate) mod r#loop {
    pub(crate) use ::solidcore_geometry4::query::r#loop::*;
    pub(crate) use ::solidcore_geometry5::query::r#loop::*;
    pub(crate) use ::solidcore_geometry6::query::r#loop::*;
    pub(crate) use ::solidcore_geometry8::query::r#loop::*;
    pub(crate) use ::solidcore_brep1::query::r#loop::*;
}
pub mod moved_face;
pub(crate) mod planar_disjoint {
    pub(crate) use ::solidcore_brep5::query::planar_disjoint::*;
    pub(crate) use ::solidcore_brep7::query::planar_disjoint::*;
}
pub(crate) mod poly {
    pub(crate) use ::solidcore_geometry1::query::poly::*;
    pub(crate) use ::solidcore_brep1::query::poly::*;
}
pub(crate) mod pull_side {
    pub(crate) use ::solidcore_brep5::query::pull_side::*;
    pub(crate) use ::solidcore_brep7::query::pull_side::*;
}
pub(crate) mod self_intersection {
    pub(crate) use ::solidcore_brep3::query::self_intersection::*;
    pub(crate) use ::solidcore_brep4::query::self_intersection::*;
    pub(crate) use ::solidcore_brep6::query::self_intersection::*;
}
pub(crate) mod tangent_edge {
    pub(crate) use ::solidcore_geometry1::query::tangent_edge::*;
    pub(crate) use ::solidcore_brep1::query::tangent_edge::*;
}
pub mod tool_reach;

pub(crate) use face_surface::{
    face_line_hits, face_surface_feet, face_surface_intersect, FaceLineHit, SurfaceFoot,
};
pub use line_meeting::{
    distance_across_surface, line_unit_direction, nearer_line_meeting, nearest_line_hit,
    point_along_line,
};
