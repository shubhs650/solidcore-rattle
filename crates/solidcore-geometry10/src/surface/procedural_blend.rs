// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry9::surface::procedural_blend::*;
use crate::methods::*;

pub(crate) mod bead {
    pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
}
pub mod convert;
pub mod corner;
pub(crate) mod exact {
    pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry8::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry9::surface::procedural_blend::exact::*;
}
pub mod offset;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// Methods of [`ProceduralBlend`] that need more than its own crate has.
pub trait ProceduralBlendInGeometry10: Sized {
    fn recertify(&self, k: &Kernel) -> Result<f64>;
    fn prove(&self, k: &Kernel) -> Result<Proof>;
    fn prove_in_place(&mut self, k: &Kernel) -> Result<Proof>;
    fn precision_floor(&self, k: &Kernel) -> Result<f64>;
}

impl ProceduralBlendInGeometry10 for ProceduralBlend {
    /// Re-certifies the net against the definition (#2388): proves the net within the
    /// definition's bound of S again, as a blend rebuilt from a record must be before it
    /// is an operand ([`crate::blend::fillet_section::recertify`]). Returns the distance
    /// proved, at most the bound.
    ///
    /// With "Certify geometry" off ([`Kernel::uncertified`]) the bound is taken as it is
    /// stated, and so is the bound of a net built with it off
    /// ([`ProceduralBlend::is_uncertified`]), which is never refused: it is proved only when
    /// something asks for the proof ([`ProceduralBlend::prove`];
    /// docs/definitions-and-certificates.md §4.7).
    ///
    /// # Errors
    ///
    /// Those of [`crate::blend::fillet_section::recertify::recertify`]: a certified net not
    /// proved within the bound, or not a net of its definition's stations, is refused.
    fn recertify(&self, k: &Kernel) -> Result<f64> {
        if k.uncertified() || self.def.uncertified {
            return Ok(self.def.bound);
        }
        crate::blend::fillet_section::recertify::recertify(k, self)
    }

    /// Proves a net built with "Certify geometry" off, on a certifying kernel: within its
    /// stated bound ([`Proof::Proved`]); failing that within [`UNCERTIFIED_CEILING`] times it,
    /// the bound then the one proved ([`Proof::Rebounded`], as a net edited after it was built
    /// is bounded again, #17015); or neither ([`Proof::NotProved`]). A certified net is proved
    /// as [`ProceduralBlend::recertify`] proves it, and a net the proof refuses is
    /// [`Proof::NotProved`] too. Nothing is refused: the caller decides.
    ///
    /// # Errors
    ///
    /// A cancel and an empty fuel tank; every other failure of the proof is
    /// [`Proof::NotProved`].
    fn prove(&self, k: &Kernel) -> Result<Proof> {
        let passes = |e: &SolidError| e.is_cancelled() || e.is_out_of_fuel();
        // (the proof runs certified whatever the caller's setting: it is what is asked for)
        let view;
        let k = if k.uncertified() {
            view = Kernel {
                certify_geometry: true,
                ..k.metadata_view(&k.context)
            };
            &view
        } else {
            k
        };
        match crate::blend::fillet_section::recertify::recertify(k, self) {
            Ok(b) => return Ok(Proof::Proved(b)),
            Err(e) if passes(&e) => return Err(e),
            Err(_) => {}
        }
        let ceiling = UNCERTIFIED_CEILING * self.def.bound;
        match crate::blend::fillet_section::recertify::rebound(k, self, ceiling) {
            Ok(Some(b)) => Ok(Proof::Rebounded(b)),
            Err(e) if passes(&e) => Err(e),
            Ok(None) | Err(_) => Ok(Proof::NotProved),
        }
    }

    /// [`ProceduralBlend::prove`], and the blend certified by what it proved: its bound the
    /// one proved and its mark cleared. A net not proved keeps its bound and its mark.
    ///
    /// # Errors
    ///
    /// Those of [`ProceduralBlend::prove`].
    fn prove_in_place(&mut self, k: &Kernel) -> Result<Proof> {
        let proof = self.prove(k)?;
        match proof {
            Proof::Proved(_) => self.def.uncertified = false,
            Proof::Rebounded(b) => {
                self.def.bound = b;
                self.def.uncertified = false;
            }
            Proof::NotProved => {}
        }
        Ok(proof)
    }

    /// The floor of the bound (#2388): a forward error bound, at part scale at rounding
    /// level, of how S and the net are computed
    /// ([`crate::blend::fillet_section::recertify::precision_floor`]).
    ///
    /// # Errors
    ///
    /// Those of the supports' and the net's NURBS data.
    fn precision_floor(&self, k: &Kernel) -> Result<f64> {
        crate::blend::fillet_section::recertify::precision_floor(
            k,
            self.supports(),
            self.def.order,
            &self.net,
        )
    }
}
