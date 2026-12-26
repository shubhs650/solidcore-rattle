// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::curve::*;
pub(crate) use ::solidcore_geom::curve::*;
pub(crate) use ::solidcore_geometry1::curve::*;
pub(crate) use ::solidcore_geometry2::curve::*;
pub(crate) use ::solidcore_geometry3::curve::*;
pub(crate) use ::solidcore_geometry4::curve::*;
pub(crate) use ::solidcore_geometry5::curve::*;
pub(crate) use ::solidcore_geometry6::curve::*;

pub mod blend;
pub(crate) mod composite_curve {
    pub(crate) use ::solidcore_geometry4::curve::composite_curve::*;
    pub(crate) use ::solidcore_geometry6::curve::composite_curve::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::curve::composite_curve::p1::*;
        pub(crate) use ::solidcore_geometry6::curve::composite_curve::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::curve::composite_curve::p2::*;
        pub(crate) use ::solidcore_geometry6::curve::composite_curve::p2::*;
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
}
pub(crate) mod crv_on_surf {
    pub(crate) use ::solidcore_geometry4::curve::crv_on_surf::*;
    pub(crate) use ::solidcore_geometry6::curve::crv_on_surf::*;
}
#[allow(clippy::module_inception)]
pub mod curve;
pub(crate) mod curve_cache {
    pub(crate) use ::solidcore_geom::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry6::curve::curve_cache::*;
}
pub(crate) mod ellipse {
    pub(crate) use ::solidcore_geometry4::curve::ellipse::*;
    pub(crate) use ::solidcore_geometry6::curve::ellipse::*;
    pub(crate) mod p1 {
        pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;
        pub(crate) use ::solidcore_geometry6::curve::ellipse::p1::*;
    }
    pub(crate) mod p2 {
        pub(crate) use ::solidcore_geometry4::curve::ellipse::p2::*;
        pub(crate) use ::solidcore_geometry6::curve::ellipse::p2::*;
    }
}
pub(crate) mod fit_projection {
    pub(crate) use ::solidcore_base::curve::fit_projection::*;
    pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;
}
pub mod from_parameters;
pub mod geodesic_offset;
pub(crate) mod hyperbola {
    pub(crate) use ::solidcore_geometry3::curve::hyperbola::*;
    pub(crate) use ::solidcore_geometry6::curve::hyperbola::*;
}
pub(crate) mod iso_curve {
    pub(crate) use ::solidcore_geometry4::curve::iso_curve::*;
    pub(crate) use ::solidcore_geometry6::curve::iso_curve::*;
}
pub mod length_bound;
pub(crate) mod line {
    pub(crate) use ::solidcore_geometry3::curve::line::*;
    pub(crate) use ::solidcore_geometry6::curve::line::*;
}
pub(crate) mod native_affine {
    pub(crate) use ::solidcore_geometry4::curve::native_affine::*;
    pub(crate) use ::solidcore_geometry6::curve::native_affine::*;
}
pub(crate) mod offset_curve {
    pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;
    pub(crate) use ::solidcore_geometry6::curve::offset_curve::*;
}
pub mod path;
pub(crate) mod projected_curve {
    pub(crate) use ::solidcore_geometry4::curve::projected_curve::*;
    pub(crate) use ::solidcore_geometry6::curve::projected_curve::*;
}
pub mod proximity;
pub mod step_edge;
pub(crate) mod tangent_field {
    pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
    pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
}

use crate::error::{Result, SolidError};
