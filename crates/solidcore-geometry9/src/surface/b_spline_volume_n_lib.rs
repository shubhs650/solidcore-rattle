// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::b_spline_volume_n_lib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::b_spline_volume_n_lib::*;
pub(crate) use ::solidcore_geometry8::surface::b_spline_volume_n_lib::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::ANG_TOL_DEG;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::surface::b_spline_volume::{BSplineVolume, VolumeParam, VolumeParams};
use crate::surface::volume::p1::{DirectionDiscontinuities, Discontinuities3d};

/// Methods of [`BSplineVolume`] that need more than its own crate has.
pub trait BSplineVolumeInGeometry9: Sized {
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, curve: &Curve) -> Result<bool>;
}

impl BSplineVolumeInGeometry9 for BSplineVolume {
    /// Whether the parameter-space `curve` stays inside the natural parameter domain
    /// (`IsCurveInParamDomainSimple`): decided by the curve's bounding and pseudo
    /// boxes when they are inside or disjoint from the domain (within `SM_EFF_ZERO`),
    /// then by its tight box, else by the curve against the domain's six planes.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the curve's boxes and plane classification (their
    /// other failures are ignored as upstream).
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, curve: &Curve) -> Result<bool> {
        // locals
        let param_domain = self.natural_param_domain();
        // note: PseudoBox and BBox are equivalent because BBox is orthogonal and axis aligned
        let param_pseudo_box = PseudoBox::from_extent3d(&param_domain);
        let curve_interval = curve.natural_interval();

        // low work - check BBoxes for gross inside/outside classifications
        let req = BoundingBoxRequest {
            normal: true,
            pseudo: true,
            polar: false,
        };
        let boxes = ignored(curve.calculate_bounding_box(k, &curve_interval, req, true))?;
        let (normal, pseudo) = boxes.map_or((None, None), |b| (b.normal, b.pseudo));
        let mut curve_bbox = normal.unwrap_or_else(Extent3d::new);
        let curve_pseudo_box = pseudo.unwrap_or_else(PseudoBox::new);

        if curve_bbox.is_contained_by(&param_domain, EFF_ZERO) {
            return Ok(true);
        }
        if curve_bbox.are_disjoint(&param_domain, EFF_ZERO) {
            return Ok(false);
        }
        if curve_pseudo_box.is_contained_by(&param_pseudo_box, EFF_ZERO) {
            return Ok(true);
        }
        if curve_pseudo_box.are_disjoint(&param_pseudo_box, None) {
            return Ok(false);
        }

        // now check the tight bounding box - a little more expensive (status ignored)
        match curve.kind() {
            CurveKind::Line(l) => {
                if let Some(b) = l.calculate_tight_bounding_box(&curve_interval) {
                    curve_bbox = b;
                }
            }
            _ => {
                if let Some(b) = ignored(curve.calculate_tight_bounding_box(k, &curve_interval))? {
                    curve_bbox = b;
                }
            }
        }
        if curve_bbox.is_contained_by(&param_domain, EFF_ZERO) {
            return Ok(true);
        }
        if curve_bbox.are_disjoint(&param_domain, EFF_ZERO) {
            return Ok(false);
        }

        // arrive here when more expensive check is needed: the curve against the
        // ParamBBox bounding planes
        let (plane_points, plane_normals) = param_domain.planes();
        curve.is_on_positive_side_of_planes(k, &plane_points, &plane_normals)
    }
}
