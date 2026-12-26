// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::*;
pub(crate) use ::solidcore_geom::geom::*;
pub(crate) use ::solidcore_geometry1::geom::*;
pub(crate) use ::solidcore_geometry2::geom::*;
pub(crate) use ::solidcore_geometry3::geom::*;

pub mod a_object;
pub(crate) mod certified {
    pub(crate) use ::solidcore_base::geom::certified::*;
    pub(crate) use ::solidcore_geom::geom::certified::*;
}
pub(crate) mod content {
    pub(crate) use ::solidcore_geom::geom::content::*;
    pub(crate) use ::solidcore_geometry1::geom::content::*;
}
pub(crate) mod context {
    pub(crate) use ::solidcore_base::geom::context::*;
    pub(crate) use ::solidcore_geom::geom::context::*;
}
pub mod datum;
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub(crate) use cad_geom::endpoint_incidence;
pub(crate) mod form_fill {
    pub(crate) use ::solidcore_base::geom::form_fill::*;
    pub(crate) use ::solidcore_geom::geom::form_fill::*;
    pub(crate) use ::solidcore_geometry3::geom::form_fill::*;
    pub(crate) mod basis {
        pub(crate) use ::solidcore_base::geom::form_fill::basis::*;
        pub(crate) use ::solidcore_geom::geom::form_fill::basis::*;
    }
    pub(crate) mod linkage {
        pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;
        pub(crate) use ::solidcore_geom::geom::form_fill::linkage::*;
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
pub(crate) mod krawczyk {
    pub(crate) use ::solidcore_geom::geom::krawczyk::*;
    pub(crate) use ::solidcore_geometry1::geom::krawczyk::*;
    pub(crate) use ::solidcore_geometry2::geom::krawczyk::*;
}
pub mod object;
pub(crate) mod ordered_solve {
    pub(crate) use ::solidcore_base::geom::ordered_solve::*;
    pub(crate) use ::solidcore_geom::geom::ordered_solve::*;
}
/// Outward-rounded gap bounds between rational rims: `solidcore-nurbs`, shared with the applications.
pub(crate) use solidcore_nurbs::rim_coincidence;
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
}
pub mod transform;
