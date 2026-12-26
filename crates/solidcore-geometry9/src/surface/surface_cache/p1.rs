// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry8::surface::surface_cache::p1::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::object;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::{zone_tol_3d, SmallTopoType};
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::surface::p1::SurfaceBoxes;
use crate::surface::surface::p5::SS_NONE;
use crate::surface::surface::{Surface, SurfaceKind};

/// `EvaluateNormal(uv, u_from_left, v_from_left, normal)` (virtual).
fn evaluate_normal(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    u_left: bool,
    v_left: bool,
) -> Result<Vec3> {
    use crate::nurbs::knots::Side;
    let side = |left: bool| if left { Side::Left } else { Side::Right };
    surface.evaluate_normal(k, uv, side(u_left), side(v_left))
}

/// Methods of [`PatchBoundaryBoundingPlanes`] that need more than its own crate has.
pub trait PatchBoundaryBoundingPlanesInGeometry9: Sized {
    fn create_boundary_curve_for_index(
        &self,
        k: &Kernel,
        surface: &Surface,
        index: usize,
    ) -> Result<Curve>;
    fn compute_bounding_planes(&mut self, k: &Kernel, surface: &Surface) -> Result<()>;
}

impl PatchBoundaryBoundingPlanesInGeometry9 for PatchBoundaryBoundingPlanes {
    /// The 3D iso-parametric curve of boundary `index` of `surface`
    /// (`CreateBoundaryCurveForIndex`).
    ///
    /// # Errors
    ///
    /// Those of `SmBSplineSurface::CreateIsoParametricCurve`.
    fn create_boundary_curve_for_index(
        &self,
        k: &Kernel,
        surface: &Surface,
        index: usize,
    ) -> Result<Curve> {
        let (spt, param) = self.iso_of(index);
        // SM_CAST_PTR(SmBSplineSurface, ..) and NER: the B-spline kinds
        bspline_of(surface).ok_or_else(|| {
            SolidError::surface(OP_BOUNDARY, SurfaceFailure::SurfaceNotBSplineKind)
        })?;
        // make the curve through the virtual (the SmPlane and SmSurfOfRevolution
        // overrides; 3D Tol SM_BIG_DOUBLE: not used by any of them)
        create_iso_parametric_curve(k, surface, spt, param, 0.0, None)
    }

    /// Computes the bounding plane of every boundary of `surface`
    /// (`ComputeBoundingPlanes`).
    ///
    /// # Errors
    ///
    /// Those of the iso curve extraction, curve evaluation, `IsOnPlane` and
    /// `GetCanonical`; `SM_ERR_INVALID_INPUT` for a zero boundary tangent at a
    /// collinear boundary; [`SolidError::Unported`] from `SmSurface::EvaluateNormal`
    /// (collinear boundary samples).
    fn compute_bounding_planes(&mut self, k: &Kernel, surface: &Surface) -> Result<()> {
        let tolerance = 0.0001;

        // local
        let checked = bspline_of(surface)
            .ok_or_else(|| SolidError::surface(OP_PLANES, SurfaceFailure::SurfaceNotBSplineKind))?;
        // (the control point count and the canonical form read the NURB, made through
        // the virtual GetOrCreateGwNurbPointer when missing: a plane's, a cone's,
        // sphere's, torus's or surface of revolution's or extrusion's)
        let bs = match surface.kind_with_nurb(k)? {
            SurfaceKind::Plane(p) => p.base_for_query(),
            SurfaceKind::SurfOfExtrusion(_) => match surface.extrusion_base_with_nurb(k) {
                Ok(base) => base,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                // the kind check above already gave the extrusion's B-spline
                Err(_) => std::borrow::Cow::Borrowed(checked),
            },
            made => std::borrow::Cow::Borrowed(bspline_of_kind(made).ok_or_else(|| {
                Failure::new(
                    OP_PLANES,
                    SurfaceFailure::Defect {
                        why: "the surface passed the B-spline kind check above and making \
                                  its NURB keeps its kind, so a made kind without a B-spline \
                                  is the kernel's",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error()
            })?),
        };

        // for every boundary
        for ii in 0..4 {
            // create a 3D Bspline isoParameter boundary curve
            let bsp = self.create_boundary_curve_for_index(k, surface, ii)?;

            // init planar and degenerate flags to FALSE
            self.set_flags(ii, false, false);

            // test 3D boundary curve for degeneracy
            if bsp.is_degenerate(k, EFF_ZERO, None)? {
                self.set_flags(ii, false, true);
                continue;
            }

            // eval 3D boundary curve beg, mid, and end pts
            let domain = bsp.natural_interval();
            let p1 = bsp.evaluate_point(k, domain.evaluate(0.0))?;
            let p12 = bsp.evaluate_point(k, domain.evaluate(0.25))?;
            let p2 = bsp.evaluate_point(k, domain.evaluate(0.5))?;
            let p23 = bsp.evaluate_point(k, domain.evaluate(0.75))?;
            let p3 = bsp.evaluate_point(k, domain.evaluate(1.0))?;

            // compute plane from those 3 points
            let plane = compute_plane_from_3_points(p1, p2, p3, tolerance)?;
            let mut plane_base = plane.base.unwrap_or(Vec3::UNDEF);
            let mut plane_normal = plane.normal.unwrap_or(Vec3::UNDEF);

            // In case of collinearity, a plane may still be created as:
            //   Plane_normal = Cross_product(surface_normal,bndry_tangent)
            if plane.collinear {
                plane_base = (p1 + p2 + p3) / 3.0;

                let from_left = !(ii == 0 || ii == 3);
                let corner = if ii == 0 || ii == 3 {
                    self.uv_domain.min()
                } else {
                    self.uv_domain.max()
                };

                let surf_normal = evaluate_normal(k, surface, corner, from_left, from_left)?;

                let rel_curve_loc = if ii == 0 || ii == 3 { 0.0 } else { 1.0 };
                let evals = bsp.evaluate(k, domain.evaluate(rel_curve_loc), 1, from_left, false)?;
                let curve_direction = evals
                    .get(1)
                    .copied()
                    .ok_or_else(|| invalid(OP_PLANES, "missing curve derivative"))?
                    .unitize()?;

                plane_normal = curve_direction.cross(surf_normal);
            }

            // low work - degenerate boundary curve
            if !plane.plane_exists && !plane.collinear {
                continue;
            }

            // test: Is boundary curve control polygon on computed plane
            let on_plane = bsp.is_on_plane(k, plane_base, plane_normal, tolerance, None)?;

            // low work - this curve not planar - go to next boundary curve
            if !on_plane.on_plane {
                continue;
            }

            // test: does surface lie completely on one side of the bounding plane
            let (is_separating, invert_normal) =
                check_bounding_plane_separating_halfspace(&bs, plane_base, plane_normal)?;

            // low work - surface xsects bounding plane
            if !is_separating {
                continue;
            }

            // set bounding plane normal to point away from surface
            if invert_normal {
                plane_normal = -plane_normal;
            }

            // remember this boundary curve's state
            self.set_flags(ii, true, false);
            if let Some(b) = self.base_point.get_mut(ii) {
                *b = plane_base;
            }
            if let Some(n) = self.normal_vector.get_mut(ii) {
                *n = plane_normal;
            }
            if let Some(t) = self.plane_tolerance.get_mut(ii) {
                *t = on_plane.max_dist.unwrap_or(0.0);
            }
            if let Some(s) = self.sample_point.get_mut(ii) {
                *s = [p1, p12, p2, p23, p3];
            }
        }

        self.planes_computed = true;
        Ok(())
    }
}

/// Methods of [`SurfaceCache`] that need more than its own crate has.
pub trait SurfaceCacheInGeometry9<O: Copy + PartialEq>: Sized {
    fn mark_face_containment(&mut self, k: &Kernel) -> Result<()>;
}

impl<O: Copy + PartialEq> SurfaceCacheInGeometry9<O> for SurfaceCache<O> {
    /// Classifies every unclassified leaf inside or outside the face
    /// (`MarkFaceContainment`): each connected region of unknown leaves takes the
    /// class (and face) of a classified neighbour, else that of `PointClassify` at
    /// the middle of its first node; classes and marks are propagated to the
    /// parents.
    ///
    /// # Errors
    ///
    /// `SM_ERR` from the base class `PointClassify` (a region without classified
    /// neighbour); `InvalidInput` for malformed trees; [`SolidError::Unported`] from
    /// `GetTree` (a tree build needs `SmSurface::CalculateContinuities`) and
    /// `SmTol::GetZoneTol3d` of a face.
    fn mark_face_containment(&mut self, k: &Kernel) -> Result<()> {
        self.lazy_polar.clear();
        self.mark_face_containment_with(k, &mut BaseClassifier)
    }
}
