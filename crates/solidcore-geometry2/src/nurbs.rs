// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::*;
pub(crate) use ::solidcore_geom::nurbs::*;
pub(crate) use ::solidcore_geometry1::nurbs::*;

pub mod b_spline_curve;
pub mod bezier_chain;
pub mod circle_deviation;
pub mod crv_approx;
pub mod crv_fit;
pub mod crv_reduce;
pub mod curve_enclosure;
pub mod iges;
pub(crate) mod math {
    pub(crate) use ::solidcore_base::nurbs::math::*;
    pub(crate) use ::solidcore_geometry1::nurbs::math::*;
}
pub mod net_check;
pub mod offset_field;
pub mod planar_offset;
pub mod spiral;
pub mod srf_adv;
pub mod srf_deviation;
pub mod srf_match;
pub mod srf_offset;
pub mod srf_rebuild;
pub mod srf_seam;
pub mod srf_tool;
