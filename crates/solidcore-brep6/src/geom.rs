// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom` has in this crate, besides all that the crates below have under this name.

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
/// Planar endpoint incidence through a tolerance grid: cad-geom's, on its plain points.
pub(crate) use cad_geom::endpoint_incidence;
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
    pub(crate) use ::solidcore_geometry6::geom::tol::*;
    pub(crate) use ::solidcore_geometry8::geom::tol::*;
    pub(crate) use ::solidcore_geometry9::geom::tol::*;
    pub(crate) use ::solidcore_geometry10::geom::tol::*;
    pub(crate) use ::solidcore_brep2::geom::tol::*;
}
pub mod tools;
pub(crate) mod transform {
    pub(crate) use ::solidcore_geom::geom::transform::*;
    pub(crate) use ::solidcore_geometry4::geom::transform::*;
    pub(crate) use ::solidcore_geometry5::geom::transform::*;
}
