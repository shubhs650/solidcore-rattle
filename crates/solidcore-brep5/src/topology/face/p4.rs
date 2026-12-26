// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
pub(crate) use ::solidcore_brep1::topology::face::p4::*;
pub(crate) use ::solidcore_brep3::topology::face::p4::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{self, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, HealerOpType, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CrvDirOnFaceType, CurveClassification, CurveInterval};
use crate::intersect::curve_class::p5::MergedTopology;
use crate::intersect::curve_class::p5::PartialMergeError;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::profile::profile_scope;
use crate::query::face::p2::face_cache_tree;
use crate::query::face::p2::face_surface_cache;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::BrepCacheFace;
use crate::query::face::p2::CurveOnClassifyCache;
use crate::query::face::p2::FaceSurfaceCache;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::p5::{within_a_pole, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::surface::surface::p8::{FaceSolveCache, HeldSolveCache};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1::SeamProblem;
use crate::topology::face::p2::review_start_and_stop_on_seam_crv_classifies;
use crate::topology::face::p2::UvLineHandle;
use crate::topology::loopuse::{self, AttributeFilter};
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId};

/// Access to a face's exact trim intervals and surface derivatives within one kernel call.
pub struct TrimmedFace<'a> {
    pub kernel: &'a Kernel,
    pub brep: &'a mut Brep,
    pub face: FaceId,
    pub bounds: Extent2d,
    pub natural: Extent2d,
    pub rectangular: bool,
    pub reverse: bool,
}

impl<'a> TrimmedFace<'a> {
    /// Open the face in the supplied use's sense. Making missing UV trims is the only
    /// preparation needed before measuring. A face needs a finite two-dimensional domain.
    ///
    /// # Errors
    /// Invalid face, face use, or domain, or failure to prepare the trim curves.
    pub fn new(
        kernel: &'a Kernel,
        brep: &'a mut Brep,
        face: FaceId,
        outward: crate::topology::FaceuseId,
    ) -> Result<Self> {
        let use_ = brep.faceuse(outward)?;
        if use_.face != Some(face) || use_.orientation == OrientType::Unknown {
            return Err(null("the face use does not give an oriented face"));
        }
        let reverse = use_.orientation == OrientType::Opposite;
        let natural = super::p2::surface(brep, face)?
            .ok_or_else(|| null("the face has no surface"))?
            .natural_uv_domain_with_nurb(kernel)?;
        let rectangular = super::p2::rectangular_trim(brep, face)? == 1;
        let bounds = if rectangular {
            super::p2::uv_domain(brep, face)?
        } else {
            super::p1::calculate_uv_domain_from_uv_trim_curves(
                kernel, brep, face, false, false, false,
            )?
            .domain
        };
        let lo = bounds.min();
        let hi = bounds.max();
        let widths = [hi.x - lo.x, hi.y - lo.y];
        if !widths.into_iter().all(|w| w.is_finite() && w > 0.0) {
            return Err(null("the face does not have a finite parameter box"));
        }
        Ok(Self {
            kernel,
            brep,
            face,
            bounds,
            natural,
            rectangular,
            reverse,
        })
    }

    /// Parameter ranges in u, v order.
    pub fn uv_bounds(&self) -> [[f64; 2]; 2] {
        let lo = self.bounds.min();
        let hi = self.bounds.max();
        [[lo.x, hi.x], [lo.y, hi.y]]
    }

    /// Evaluate the surface definition at one parameter. The caller can use the iso-u spans
    /// or trim curves to choose parameters on the face.
    ///
    /// # Errors
    /// Non-finite input, a degenerate normal, or failure to evaluate the surface.
    pub fn sample(&self, uv: [f64; 2]) -> Result<FaceSurfaceSample> {
        if !uv.into_iter().all(f64::is_finite) {
            return Err(null("non-finite face parameter"));
        }
        let [u, v] = uv;
        let uv = Point2::new(u, v);
        if !self.natural.contains_point(uv, 0.0) {
            return Err(null("the parameter is outside the surface domain"));
        }
        let surface = super::p2::surface(self.brep, self.face)?
            .ok_or_else(|| null("the face has no surface"))?;
        let _exact = crate::surface::procedural_blend::NetScope::exact(self.kernel);
        let mut derivatives = [Vec3::UNDEF; 4];
        // The area element needs the derivatives themselves, including zero at a pole.
        let flags = EvaluateFlags {
            u_side: Side::Left,
            v_side: Side::Left,
            only_upper_half: true,
            non_zero_tangents: false,
        };
        let uv = self.natural.clamp_point(uv);
        surface.evaluate_into(self.kernel, uv, 1, 1, flags, &mut derivatives)?;
        let [point, dv, du, _] = derivatives;
        let area = du.cross(dv);
        if ![area.x, area.y, area.z].into_iter().all(f64::is_finite) {
            return Err(null("the area derivatives are not finite"));
        }
        let (jacobian, normal) = match area.length_and_unit() {
            Some((area, normal)) => (area, normal),
            None => (
                0.0,
                crate::query::brep::evaluate_surface_normal(self.kernel, Some(surface), uv)?,
            ),
        };
        let normal = if self.reverse { -normal } else { normal };
        if ![
            point.x, point.y, point.z, normal.x, normal.y, normal.z, jacobian,
        ]
        .into_iter()
        .all(f64::is_finite)
        {
            return Err(null("the face sample is not finite"));
        }
        Ok(FaceSurfaceSample {
            point,
            normal,
            jacobian,
        })
    }

    /// UV samples of the face's oriented trims, including every curve endpoint.
    ///
    /// # Errors
    /// Invalid sample count or failure to prepare or evaluate a trim curve.
    pub fn boundary_samples(&mut self, samples_per_curve: u16) -> Result<Vec<[f64; 2]>> {
        if !(2..=257).contains(&samples_per_curve) {
            return Err(null("use 2 to 257 samples per trim curve"));
        }
        let boundary = super::p1::create_oriented_trim_boundary(
            self.kernel,
            self.brep,
            self.face,
            true,
            true,
            None,
            &|entity| crate::topology::brep::p3::topology_ref(0, entity),
        )?;
        let mut points = Vec::new();
        for curve in boundary.curves {
            self.kernel.check_cancelled(OP)?;
            let range = curve.natural_interval();
            for i in 0..samples_per_curve {
                let fraction = f64::from(i) / f64::from(samples_per_curve - 1);
                let t = range.min() + fraction * (range.max() - range.min());
                let p = curve.evaluate_point(self.kernel, t)?;
                points.push([p.x, p.y]);
            }
        }
        Ok(points)
    }
}

// ---- vertex sector ---------------------------------------------------------------------

/// `SmClassifyProblem` (`SmCurveClass.h`), co-ported by `query.face_p1`.
pub(crate) use crate::query::face::p1::ClassifyProblem;
