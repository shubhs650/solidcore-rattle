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
pub(crate) use ::solidcore_geometry7::curve::*;
pub(crate) use ::solidcore_geometry8::curve::*;
pub(crate) use ::solidcore_geometry9::curve::*;

pub mod arc;
pub(crate) mod arc_length_enclosure {
    pub(crate) use ::solidcore_geometry5::curve::arc_length_enclosure::*;
    pub(crate) use ::solidcore_geometry9::curve::arc_length_enclosure::*;
}
pub mod arc_of;
pub mod blend;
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
pub mod conic_projection;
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
pub mod fit_projection;
pub mod from_parameters;
pub mod geodesic_offset;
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
pub mod path;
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
pub mod spline_projection;
pub mod step_edge;
pub(crate) mod tangent_field {
    pub(crate) use ::solidcore_geometry4::curve::tangent_field::*;
    pub(crate) use ::solidcore_geometry6::curve::tangent_field::*;
    pub(crate) use ::solidcore_geometry8::curve::tangent_field::*;
    pub(crate) use ::solidcore_geometry9::curve::tangent_field::*;
}

use crate::error::{Result, SolidError};
