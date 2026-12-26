// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry5::surface::surface_cache::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surface_cache::p1::*;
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

/// `SmSurface::CreateIsoParametricCurve(ctx, param, iso, tol, curve, domain)`, the
/// virtual: the B-spline, plane (an `SmLine`) and surface of revolution (an
/// `SmCircle` in the sweep direction) overrides, the base class body for the other
/// kinds. The curve is held as a [`Curve`] so the derived classes' overrides
/// (evaluation, length, degeneracy) stay in effect. The caller's 3D approximation
/// tolerance is forwarded, with `0.0` selecting the automatic tolerance.
pub fn create_iso_parametric_curve(
    k: &Kernel,
    surface: &Surface,
    param: SurfParamType,
    iso: f64,
    approx_tol_3d: f64,
    domain: Option<Extent2d>,
) -> Result<Curve> {
    let r = surface.create_iso_parametric_curve(
        k,
        param,
        iso,
        approx_tol_3d,
        domain.as_ref(),
        false,
    )?;
    match surface.kind() {
        // the SmSurface body (surface.surface_p5) makes a B-spline
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_)
            if !matches!(r.curve.kind(), CurveKind::BSpline(_)) =>
        {
            Err(SolidError::surface(
                "surface::surface_cache::p1::create_iso_parametric_curve",
                SurfaceFailure::Defect {
                    why: "the B-spline body of CreateIsoParametricCurve, which these kinds run, \
                          makes a B-spline iso curve, so a curve of another kind is the kernel's",
                },
            ))
        }
        _ => Ok(r.curve),
    }
}

/// `SmSurface::CalculateBoundingBox(domain, ...)`: the B-spline override; other kinds
/// run the base class body.
pub fn calculate_bounding_box(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    req: &BoundingBoxRequest<'_>,
) -> Result<BoundingBoxes> {
    match surface.kind_with_nurb(k)? {
        SurfaceKind::BSpline(b) => b.calculate_bounding_box(k, domain, req),
        // SmProceduralBlend::CalculateBoundingBox (the virtual one the cache calls on its
        // surface): the net's boxes grown by the bound
        SurfaceKind::ProceduralBlend(pb) => pb.calculate_bounding_box(k, domain, req, surface),
        // (the fork's SmBallPatch inherits SmBSplineSurface's, run for the patch)
        SurfaceKind::BallPatch(bp) => {
            bp.net()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        // inherited from SmBSplineSurface, run for the derived surface (its IsKindOf
        // and virtual EvaluateNormal)
        SurfaceKind::Cone(s) => {
            s.rev()
                .base()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        SurfaceKind::Sphere(s) => {
            s.base()
                .base()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        SurfaceKind::Torus(s) => {
            s.base()
                .base()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        SurfaceKind::SurfOfRevolution(s) => {
            s.base()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        SurfaceKind::SurfOfExtrusion(s) => {
            s.base()
                .calculate_bounding_box_of(k, domain, req, Some(surface))
        }
        SurfaceKind::Plane(p) => crate::surface::surface::p1::plane_bounding_box(k, p, domain, req),
        SurfaceKind::CurveBounded(_) | SurfaceKind::Step(_) | SurfaceKind::SrfInVolume(_) => {
            // SmSurface::CalculateBoundingBox (surface::surface::p1). Its polar box asks the
            // surface's own cache for it, whose build asks this function again: upstream
            // recurses without bound (UB-84), so the request is refused.
            if req.polar {
                return Err(SolidError::invalid_input(
                    "surface::surface_cache::p1::calculate_bounding_box",
                    crate::surface::surface::p1::POLAR_RECURSION,
                ));
            }
            // The other boxes come from the base body (Surface::base_calculate_bounding_box,
            // surface::surface::p1): the top node of the surface's own cache, the cache
            // this callback is building. Not reached: the callers are the polar box of a
            // node (refused above) and the tolerance test of an SM_AD_AUX_DATA node,
            // which upstream casts to an SmBSplineSurface unchecked and the port refuses
            // for these kinds before calling here (`bspline_of`). Routing it would build
            // a second cache of the surface from inside the first build, which recurses.
            // The error names the owner of the base body.
            Err(SolidError::unported(
                "SmSurface::CalculateBoundingBox",
                "surface.surface_p1",
            ))
        }
        // SmOffsetSurface::CalculateBoundingBox forwarding the basis guesses to its base's
        // CalculateBoundingBox (this dispatcher, all three boxes)
        SurfaceKind::OffsetSurface(o) => {
            let base_req = BoundingBoxRequest {
                normal: true,
                pseudo: true,
                polar: true,
                ..*req
            };
            let boxes = o.calculate_bounding_box_with(
                k,
                surface,
                domain,
                [req.normal, req.pseudo, req.polar],
                req.expand_by_zone_tol,
                |base| {
                    let b = calculate_bounding_box(k, base, domain, &base_req)?;
                    Ok(SurfaceBoxes {
                        normal_box: b.normal,
                        pseudo_box: b.pseudo,
                        polar_box: b.polar,
                    })
                },
            )?;
            Ok(BoundingBoxes {
                normal: boxes.normal_box,
                pseudo: boxes.pseudo_box,
                polar: boxes.polar_box,
            })
        }
    }
}

/// Methods of [`PoleMemo`] that need more than its own crate has.
pub trait PoleMemoInGeometry8: Sized {
    fn poles(&mut self, k: &Kernel, surface: &Surface) -> Option<(u64, &[Point3])>;
}

impl PoleMemoInGeometry8 for PoleMemo {
    /// The memoised sides and pole points of `surface`, computed on first use exactly
    /// as [`Surface::is_singularity_with_poles`] computes them without pole points
    /// (`GetSingularities(&poles)`, whose ignored failure leaves `SM_SS_NONE` and
    /// undefined poles); `None` when that call is unported.
    fn poles(&mut self, k: &Kernel, surface: &Surface) -> Option<(u64, &[Point3])> {
        if *self == Self::Empty {
            *self = match ignored(surface.get_singularities(k, true, false)) {
                Ok(Some(r)) => Self::Poles(
                    u64::from(r.singular),
                    r.pole_points
                        .map_or_else(|| vec![Vec3::UNDEF; 4], |p| p.to_vec()),
                ),
                Ok(None) => Self::Poles(SS_NONE, vec![Vec3::UNDEF; 4]),
                Err(_) => Self::Unported,
            };
        }
        match self {
            Self::Poles(sides, poles) => Some((*sides, poles.as_slice())),
            Self::Empty | Self::Unported => None,
        }
    }
}

/// `SmSurface::IsSingularity(uv, eSingDir)`: the `SmPlane` override (a plane has no
/// singularity); the other ported kinds run the base class body, with the pole data
/// from `memo` when given (see `PoleMemo`).
fn is_singularity(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    memo: Option<&mut PoleMemo>,
) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_singularity().0),
        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => {
            if let Some((sides, poles)) = memo.and_then(|m| m.poles(k, surface)) {
                return Ok(surface
                    .is_singularity_with_poles(k, uv, sides, Some(poles), EFF_ZERO, false)?
                    .singular);
            }
            Ok(surface.is_singularity(k, uv, EFF_ZERO, false)?.singular)
        }
    }
}

// ---- Bezier approximation and helpers ---------------------------------------------

/// `sm_ComputeBezierApproximation`: fills the preallocated bicubic `bezier` (4x4
/// net, 8 knots per direction) with the Hermite (corner point and derivative)
/// approximation of `surface` over `uv_domain`; derivatives at singular corners are
/// sampled just inside the domain.
///
/// # Errors
///
/// Those of `Evaluate`; `InvalidInput` when `bezier` is smaller than bicubic;
/// [`SolidError::Unported`] from `SmSurface::IsSingularity`.
pub fn compute_bezier_approximation(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    bezier: &mut NurbSurface,
) -> Result<()> {
    compute_bezier_approximation_memo(k, surface, uv_domain, bezier, None)
}

/// [`compute_bezier_approximation`] with the singularity test's pole data memoised in
/// `memo` (computed for `surface` and `k`; see `PoleMemo`).
pub fn compute_bezier_approximation_memo(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    bezier: &mut NurbSurface,
    mut memo: Option<&mut PoleMemo>,
) -> Result<()> {
    const OP: &str = "surface::surface_cache::p1::compute_bezier_approximation";

    // Load knot vectors with domain bounds
    let mut idx = bezier.indices();
    idx.r = 7;
    idx.s = 7;
    bezier
        .set_size_indices(idx)
        .map_err(|_| invalid(OP, "Bezier storage too small"))?;
    for i in 0..4 {
        set_knot(bezier.u_knots_mut(), i, uv_domain.min().x);
        set_knot(bezier.v_knots_mut(), i, uv_domain.min().y);
        set_knot(bezier.u_knots_mut(), i + 4, uv_domain.max().x);
        set_knot(bezier.v_knots_mut(), i + 4, uv_domain.max().y);
    }

    let size = uv_domain.size();

    // Now load control polygon at corners using hermite information.
    let corners = [
        HermiteCorner::new(
            uv_domain.min(),
            1.0,
            1.0,
            1.0,
            [(0, 0), (1, 0), (0, 1), (1, 1)],
        ),
        HermiteCorner::new(
            uv_domain.max(),
            -1.0,
            -1.0,
            1.0,
            [(3, 3), (2, 3), (3, 2), (2, 2)],
        ),
        HermiteCorner::new(
            uv_domain.evaluate(1.0, 0.0),
            -1.0,
            1.0,
            -1.0,
            [(3, 0), (2, 0), (3, 1), (2, 1)],
        ),
        HermiteCorner::new(
            uv_domain.evaluate(0.0, 1.0),
            1.0,
            -1.0,
            -1.0,
            [(0, 3), (1, 3), (0, 2), (1, 2)],
        ),
    ];
    let flags = EvaluateFlags {
        only_upper_half: false,
        ..EvaluateFlags::default()
    };
    for corner in corners {
        let HermiteCorner {
            uv,
            su,
            sv,
            twist,
            net: [c00, c10, c01, c11],
        } = corner;
        let mat = surface.evaluate(k, uv, 1, 1, flags)?;
        let d = |m: &Vec<Vec<Vec3>>, i: usize, j: usize| -> Result<Vec3> {
            m.get(i)
                .and_then(|r| r.get(j))
                .copied()
                .ok_or_else(|| invalid(OP, "missing derivative"))
        };
        let p00 = d(&mat, 0, 0)?;
        let (du, dv, duv);
        if is_singularity(k, surface, uv, memo.as_deref_mut())? {
            let uvu = Point2::new(uv.x + su * (size.x * EFF_ZERO_SQRT), uv.y);
            let uvv = Point2::new(uv.x, uv.y + sv * (size.y * EFF_ZERO_SQRT));
            let mu = surface.evaluate(k, uvu, 1, 1, flags)?;
            du = d(&mu, 1, 0)? * size.x;
            let duv1 = d(&mu, 1, 1)? * size.x * size.y;
            let mv = surface.evaluate(k, uvv, 1, 1, flags)?;
            dv = d(&mv, 0, 1)? * size.y;
            duv = (duv1 + d(&mv, 1, 1)? * size.x * size.y) / 2.0;
        } else {
            du = d(&mat, 1, 0)? * size.x;
            dv = d(&mat, 0, 1)? * size.y;
            duv = d(&mat, 1, 1)? * size.x * size.y;
        }
        let p10 = if su > 0.0 {
            p00 + du / 3.0
        } else {
            p00 - du / 3.0
        };
        let p01 = if sv > 0.0 {
            p00 + dv / 3.0
        } else {
            p00 - dv / 3.0
        };
        let p11 = if twist > 0.0 {
            p10 + p01 - p00 + duv / 9.0
        } else {
            p10 + p01 - p00 - duv / 9.0
        };
        for (p, (i, j)) in [(p00, c00), (p10, c10), (p01, c01), (p11, c11)] {
            let cp = bezier
                .cpt_mut(i, j)
                .map_err(|_| invalid(OP, "Bezier net too small"))?;
            cp.x = p.x;
            cp.y = p.y;
            cp.z = p.z;
        }
    }

    for j in 0..4 {
        for k in 0..4 {
            bezier
                .cpt_mut(j, k)
                .map_err(|_| invalid(OP, "Bezier net too small"))?
                .w = NOW;
        }
    }
    Ok(())
}

/// Methods of [`EdgeCurves`] that need more than its own crate has.
pub trait EdgeCurvesInGeometry8: Sized {
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        cache_domain: &Extent2d,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves>;
}

impl EdgeCurvesInGeometry8 for EdgeCurves {
    /// [`SurfaceCache::iso_boundary_curves`] of a cache of `surface` over `cache_domain`
    /// that keeps these curves.
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        surface: &Surface,
        cache_domain: &Extent2d,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves> {
        // See if crUVDomain matches the domain of the cache
        let diff_min = uv_domain.min() - cache_domain.min();
        let diff_max = uv_domain.max() - cache_domain.max();
        let same_domain = !(diff_min.length_squared() > EFF_ZERO_SQ
            || diff_max.length_squared() > EFF_ZERO_SQ
            || approx_tol_3d < self.tolerance);

        // If the domains match and there are cached boundary curves use them
        if same_domain {
            if let Some(c) = &self.curves {
                return Ok(IsoBoundaryCurves {
                    cached: true,
                    curves: c.clone(),
                });
            }
        }

        // remember the ApproxTol3d used to Create these IsoParamCurves
        self.tolerance = approx_tol_3d;

        // build isoParameter curves
        let d = Some(*uv_domain);
        let c0 = create_iso_parametric_curve(
            k,
            surface,
            SurfParamType::U,
            uv_domain.min().x,
            approx_tol_3d,
            d,
        )?;
        let c1 = create_iso_parametric_curve(
            k,
            surface,
            SurfParamType::V,
            uv_domain.min().y,
            approx_tol_3d,
            d,
        )?;
        let c2 = create_iso_parametric_curve(
            k,
            surface,
            SurfParamType::U,
            uv_domain.max().x,
            approx_tol_3d,
            d,
        )?;
        let c3 = create_iso_parametric_curve(
            k,
            surface,
            SurfParamType::V,
            uv_domain.max().y,
            approx_tol_3d,
            d,
        )?;
        let curves = [c0, c1, c2, c3];

        // when domain is same as cache domain - cache curves
        if same_domain {
            self.curves = Some(curves.clone());
        }
        Ok(IsoBoundaryCurves {
            cached: same_domain,
            curves,
        })
    }
}

/// Methods of [`CacheReader`] that need more than its own crate has.
pub trait CacheReaderInGeometry8<'c, O: Copy + PartialEq>: Sized {
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves>;
}

impl<'c, O: Copy + PartialEq> CacheReaderInGeometry8<'c, O> for CacheReader<'c, O> {
    /// [`SurfaceCache::iso_boundary_curves`], the curves kept by the reader.
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::iso_boundary_curves`].
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves> {
        let surface = self.surface.as_ref().unwrap_or(&self.cache.surface);
        self.edges
            .iso_boundary_curves(k, surface, &self.cache.uv_domain, uv_domain, approx_tol_3d)
    }
}

/// Methods of [`SurfaceCache`] that need more than its own crate has.
pub trait SurfaceCacheInGeometry8<O: Copy + PartialEq>: Sized {
    fn build_tree_for_derived_cache(&mut self, k: &Kernel) -> Result<()>;
    fn polar_box(&mut self, k: &Kernel, node: NodeId) -> Result<PolarBox>;
    fn build_polar_box(&mut self, k: &Kernel, node: NodeId) -> Result<()>;
    fn polar_box_unstored(&self, k: &Kernel, node: NodeId) -> Result<PolarBox>;
    fn build_polar_box_unstored(
        &self,
        k: &Kernel,
        node: NodeId,
        kept: Option<&mut std::collections::BTreeMap<NodeId, PolarBox>>,
    ) -> Result<PolarBox>;
    fn compute_polar_box(
        &self,
        k: &Kernel,
        node: NodeId,
        guess: Option<&PolarBox>,
    ) -> Result<Option<PolarBox>>;
    fn surface_continuity(&self, uv_domain: &Extent2d) -> Result<ContinuityType>;
    fn mark_face_containment_with(
        &mut self,
        k: &Kernel,
        classifier: &mut dyn FaceContainmentClassifier<O>,
    ) -> Result<()>;
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves>;
    fn size_tolerances_from_surface(
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
    ) -> Result<SizeTolerances>;
    fn corners(
        &self,
        k: &Kernel,
        bezier: Option<&NurbSurface>,
        patch_domain: &Extent2d,
    ) -> Result<Corners>;
}

impl<O: Copy + PartialEq> SurfaceCacheInGeometry8<O> for SurfaceCache<O> {
    /// [`SurfaceCache::build_tree`] for a derived cache (`BuildTree(&sBezierBlock)`), the
    /// tree taken from the surface's [`BaseTreeMemo`] when it keeps the one this build
    /// would make.
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::build_tree`].
    fn build_tree_for_derived_cache(&mut self, k: &Kernel) -> Result<()> {
        let key = self.base_tree_key(k);
        let kept = key
            .as_ref()
            .and_then(|(key, _)| self.surface.base_tree_memo().get(key));
        if let (Some((_, handle)), Some(BaseTreeKept::Parts(parts))) = (&key, &kept) {
            // the build polls; a kept tree answers a cancelled kernel no more than it does
            k.check_cancelled(OP_BASE_TREE)?;
            return self.restore_base_tree(parts, *handle);
        }
        k.work_counters.add_derived_cache_tree_build();
        self.build_tree(k, true)?;
        if let Some((key, handle)) = key {
            // (the first build under a key is noted, the second kept)
            let parts = if kept.is_some() {
                self.base_tree_parts(handle)?
            } else {
                None
            };
            self.surface
                .base_tree_memo()
                .put(&key, parts.map_or(BaseTreeKept::Noted, BaseTreeKept::Parts));
        }
        Ok(())
    }

    /// The polar box of `node`, built first when uninitialised
    /// (`SmBezierAux2d::GetPolarBox`; the build status is ignored).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a node without surface data; [`SolidError::Unported`] from
    /// the build.
    fn polar_box(&mut self, k: &Kernel, node: NodeId) -> Result<PolarBox> {
        self.lazy_polar.clear();
        if self.aux(node)?.polar_box.state() == PolarBoxState::Uninitialized {
            match self.build_polar_box(k, node) {
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) | Ok(()) => {}
            }
        }
        Ok(self.aux(node)?.polar_box)
    }

    /// Builds the polar boxes from the root, or from the nearest ancestor that has
    /// one, down to `node` (`SmBezierAux2d::BuildPolarBox`), each with its parent's
    /// box as basis guess (unless that one is unbounded).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for nodes without surface data or surface, cyclic parent
    /// links; [`SolidError::Unported`] from `CalculateBoundingBox`.
    fn build_polar_box(&mut self, k: &Kernel, node: NodeId) -> Result<()> {
        self.lazy_polar.clear();
        // collect chain of nodes up the tree, terminating in either the root
        // or something which has a polar box already
        let mut chain = vec![node];
        let mut found_polar = false;
        let mut cur = node;
        let limit = self.tree_ref(OP_POLAR)?.nodes().len();
        loop {
            if chain.len() > limit + 1 {
                return Err(invalid(OP_POLAR, "tree node links are cyclic"));
            }
            let parent = self.tree_ref(OP_POLAR)?.node(cur)?.parent;
            let Some(p) = parent else {
                break; // found the root
            };
            chain.push(p);
            if self.aux(p)?.polar_box.state() != PolarBoxState::Uninitialized {
                found_polar = true;
                break;
            }
            cur = p;
        }

        // now we work backwards through the list
        let last = chain
            .pop()
            .ok_or_else(|| invalid(OP_POLAR, "empty node chain"))?;
        let mut last_polar = if found_polar {
            self.aux(last)?.polar_box
        } else {
            // the root (can't have a box, else we would have stopped when we saw it)
            let b = self.compute_polar_box(k, last, None)?;
            if let Some(b) = b {
                self.aux_mut(last)?.polar_box = b;
            }
            self.aux(last)?.polar_box
        };

        // build boxes toward the start of the array (our starting node)
        while let Some(n) = chain.pop() {
            // this addresses a bunch of assert messages by not using a bad initial guess
            let guess = (last_polar.state() != PolarBoxState::Unbounded).then_some(last_polar);
            if let Some(b) = self.compute_polar_box(k, n, guess.as_ref())? {
                self.aux_mut(n)?.polar_box = b;
            }
            last_polar = self.aux(n)?.polar_box;
        }
        Ok(())
    }

    /// The polar box [`Self::polar_box`] returns for `node`, for callers that only
    /// borrow the cache: a missing box is built as [`Self::build_polar_box`] builds it
    /// (from the nearest ancestor with a box, or the root, down to `node`, each with
    /// its parent's box as guess) without storing the chain; the values are the
    /// same.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a node without surface data; [`SolidError::Unported`] from
    /// the build (its other failures leave the stored box, as [`Self::polar_box`]).
    fn polar_box_unstored(&self, k: &Kernel, node: NodeId) -> Result<PolarBox> {
        if self.aux(node)?.polar_box.state() == PolarBoxState::Uninitialized {
            // (not upstream, T-3586: a box built before for this node under these kernel
            // inputs, kept until the cache changes, [`LazyPolarBoxes`]; the memo off: built
            // each time)
            let inputs = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)
                .map(|key| (key, k.blend_net_tolerance.get().to_bits(), k.uncertified()));
            let Some(inputs) = inputs else {
                match self.build_polar_box_unstored(k, node, None) {
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => {}
                    Ok(b) => return Ok(b),
                }
                return Ok(self.aux(node)?.polar_box);
            };
            let mut lazy = self
                .lazy_polar
                .0
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let at = if let Some(at) = lazy.iter().position(|(i, _)| *i == inputs) {
                at
            } else {
                if lazy.len() >= LAZY_POLAR_INPUTS {
                    // (the oldest inputs' boxes go first; rebuilt from an iterator, which
                    // cannot panic, where `Vec::remove` can)
                    *lazy = core::mem::take(&mut *lazy).into_iter().skip(1).collect();
                }
                lazy.push((inputs, std::collections::BTreeMap::new()));
                lazy.len() - 1
            };
            let Some((_, kept)) = lazy.get_mut(at) else {
                return Err(invalid(
                    OP_POLAR,
                    "a kept polar box list was just found or added",
                ));
            };
            if let Some(b) = kept.get(&node) {
                return Ok(*b);
            }
            match self.build_polar_box_unstored(k, node, Some(kept)) {
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => {}
                Ok(b) => return Ok(b),
            }
        }
        Ok(self.aux(node)?.polar_box)
    }

    /// The box [`Self::build_polar_box`] would store at `node`. With `kept`, the boxes built
    /// before under the same kernel inputs ([`LazyPolarBoxes`]): the walk up stops at the
    /// nearest ancestor it holds, as at one with a stored box (that box is the one built from
    /// there again), and each box built is kept.
    fn build_polar_box_unstored(
        &self,
        k: &Kernel,
        node: NodeId,
        mut kept: Option<&mut std::collections::BTreeMap<NodeId, PolarBox>>,
    ) -> Result<PolarBox> {
        // collect chain of nodes up the tree, as build_polar_box
        let mut chain = vec![node];
        let mut found_polar: Option<PolarBox> = None;
        let mut cur = node;
        let limit = self.tree_ref(OP_POLAR)?.nodes().len();
        loop {
            if chain.len() > limit + 1 {
                return Err(invalid(OP_POLAR, "tree node links are cyclic"));
            }
            let parent = self.tree_ref(OP_POLAR)?.node(cur)?.parent;
            let Some(p) = parent else {
                break; // found the root
            };
            chain.push(p);
            let stored = self.aux(p)?.polar_box;
            if stored.state() != PolarBoxState::Uninitialized {
                found_polar = Some(stored);
                break;
            }
            if let Some(b) = kept.as_deref().and_then(|m| m.get(&p)) {
                found_polar = Some(*b);
                break;
            }
            cur = p;
        }

        let last = chain
            .pop()
            .ok_or_else(|| invalid(OP_POLAR, "empty node chain"))?;
        let mut last_polar = if let Some(b) = found_polar {
            b
        } else {
            // the root (can't have a box, else we would have stopped when we saw it)
            let b = match self.compute_polar_box(k, last, None)? {
                Some(b) => b,
                None => self.aux(last)?.polar_box,
            };
            if let Some(m) = kept.as_deref_mut() {
                m.insert(last, b);
            }
            b
        };

        // build boxes toward the start of the array (our starting node)
        while let Some(n) = chain.pop() {
            let guess = (last_polar.state() != PolarBoxState::Unbounded).then_some(last_polar);
            last_polar = match self.compute_polar_box(k, n, guess.as_ref())? {
                Some(b) => b,
                None => self.aux(n)?.polar_box,
            };
            if let Some(m) = kept.as_deref_mut() {
                m.insert(n, last_polar);
            }
        }
        Ok(last_polar)
    }

    /// `mBA_pSurface->CalculateBoundingBox(m_sUVDomain, NULL, NULL, &m_sPolarBox,
    /// NULL, guess)`; `None` when the (ignored) status is a failure.
    fn compute_polar_box(
        &self,
        k: &Kernel,
        node: NodeId,
        guess: Option<&PolarBox>,
    ) -> Result<Option<PolarBox>> {
        let fields = self
            .surface_fields(node, OP_POLAR)?
            .ok_or_else(|| invalid(OP_POLAR, "node has no surface data"))?;
        let surface = self.node_surface(fields.surface)?;
        let domain = self.aux(node)?.uv_domain;
        let req = BoundingBoxRequest {
            normal: false,
            pseudo: false,
            polar: true,
            pseudo_guess: None,
            polar_guess: guess,
            expand_by_zone_tol: true,
            expand_tolerance: None,
        };
        // (not upstream: the box built before for this surface value, domain and guess,
        // [`PolarMemo`]; the memo off: built each time)
        let memo = polar_memo_kind(surface)
            .then(|| crate::curve::curve::p5::CurveMemoKey::of_kernel(k))
            .flatten()
            .map(|key| {
                let inputs: LazyPolarInputs =
                    (key, k.blend_net_tolerance.get().to_bits(), k.uncertified());
                let at: PolarMemoKey = (
                    [
                        domain.min().x.to_bits(),
                        domain.min().y.to_bits(),
                        domain.max().x.to_bits(),
                        domain.max().y.to_bits(),
                    ],
                    guess.map(PolarBox::bits),
                );
                (inputs, at)
            });
        if let Some(hit) = memo
            .as_ref()
            .and_then(|(inputs, at)| surface.polar_memo().get(inputs, at))
        {
            return Ok(Some(hit));
        }
        POLAR_BOXES_BUILT.with(|n| n.set(n.get().saturating_add(1)));
        let boxes = ignored(calculate_bounding_box(k, surface, &domain, &req))?;
        let polar = boxes.and_then(|b| b.polar);
        // (a failure, whose status upstream ignores, is built again each time)
        if let (Some((inputs, at)), Some(b)) = (memo, polar) {
            surface.polar_memo().put(inputs, at, b);
        }
        Ok(polar)
    }

    /// The lowest continuity at an internal knot of the surface inside `uv_domain`
    /// (`GetSurfaceContinuity`); `SM_CT_CINFINITY` without internal knots. Every internal
    /// knot is checked in both directions; upstream's V loop skips the last one (WR-42).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when a continuity array is longer than the knot list (upstream
    /// reads past it); [`SolidError::Unported`] from `GetKnots`.
    fn surface_continuity(&self, uv_domain: &Extent2d) -> Result<ContinuityType> {
        // init return
        let mut ret = ContinuityType::CInfinity;

        let u_domain = uv_domain.u_interval();
        let v_domain = uv_domain.v_interval();

        // fetch U knots and cached continuity array
        let mut knots: Vec<f64> = Vec::new();
        if let Some((k, _)) = ignored(self.surface.knots(SurfParamType::U, None))? {
            knots = k;
        }
        let u_conts = &self.u_continuities;

        // remember lowest internal U continuity value
        if !u_conts.is_empty() {
            let mut iu = 1;
            while iu + 1 < u_conts.len() {
                let c = *u_conts.get(iu).ok_or_else(|| invalid(OP_CONT, "index"))?;
                let knot = *knots
                    .get(iu)
                    .ok_or_else(|| invalid(OP_CONT, "continuity array longer than the knots"))?;
                if (c as i32) <= (ret as i32) && u_domain.contains_value(knot, 0.0) {
                    ret = c;
                }
                iu += 1;
            }
        }

        // fetch V knots and cached continuity array
        if let Some((k, _)) = ignored(self.surface.knots(SurfParamType::V, None))? {
            knots = k;
        }
        let v_conts = &self.v_continuities;

        // remember lowest internal V continuity value
        if !v_conts.is_empty() {
            let mut iv = 1;
            while iv + 1 < v_conts.len() {
                let c = *v_conts.get(iv).ok_or_else(|| invalid(OP_CONT, "index"))?;
                let knot = *knots
                    .get(iv)
                    .ok_or_else(|| invalid(OP_CONT, "continuity array longer than the knots"))?;
                if (c as i32) <= (ret as i32) && v_domain.contains_value(knot, 0.0) {
                    ret = c;
                }
                iv += 1;
            }
        }

        Ok(ret)
    }

    /// [`SurfaceCache::mark_face_containment`] of a derived cache: `classifier`
    /// answers the virtual `PointClassify` and the zone tolerance of a node's face.
    ///
    /// # Errors
    ///
    /// Those of `classifier`; `InvalidInput` for malformed trees; those of `GetTree`.
    fn mark_face_containment_with(
        &mut self,
        k: &Kernel,
        classifier: &mut dyn FaceContainmentClassifier<O>,
    ) -> Result<()> {
        self.lazy_polar.clear();
        self.get_tree(k)?;
        let top = self
            .tree_ref(OP_MARK)?
            .top_node()
            .ok_or_else(|| invalid(OP_MARK, "tree has no top node"))?;
        let mut stack = vec![top];

        // find a 1st unMarked leafNode with classification == SM_NC_UNKNOWN
        let mut curr = self.find_unmarked_leaf_node(NodeClass::Unknown, &mut stack)?;

        // while unMarked Nodes remain with classification SM_NC_UNKNOWN
        while let Some(curr_node) = curr {
            k.check_cancelled(OP_MARK)?;
            let curr_fields = self
                .surface_fields(curr_node, OP_MARK)?
                .ok_or_else(|| invalid(OP_MARK, "node has no surface data"))?;
            let mut found_class = NodeClass::Unknown;
            let mut found_face: Option<O> = None;

            // get all nodes in connected region of SM_NC_UNKNOWN nodes
            let region = self.connected_region(curr_node)?;

            // get classification from the classified neighbor leaf node if possible
            if let Some(nb) = region.classified_neighbor {
                if let Some(a) = self.surface_fields(nb, OP_MARK)? {
                    found_class = a.node_class;
                    found_face = a.face;
                }
            }

            // when no classified neighbor was found - cast a ray
            if found_class == NodeClass::Unknown {
                let src_zone_tol_3d = match curr_fields.face {
                    Some(face) => classifier.zone_tol_3d(k, face)?,
                    None => zone_tol_3d(k, SmallTopoType::NormalSize),
                };

                let test_pt = self.aux(curr_node)?.uv_domain.evaluate(0.5, 0.5);
                let (classification, object_in_or_on) =
                    classifier.point_classify(k, test_pt, src_zone_tol_3d)?;

                // remember the Node is in or out of the Face (SM_PC_FACE)
                if classification == POINT_CLASS_FACE {
                    found_class = NodeClass::Inside;
                    found_face = object_in_or_on;
                } else {
                    found_class = NodeClass::Outside;
                }
            }

            // propagate this node's classification to all its connected nodes
            let tree = self
                .tree
                .as_mut()
                .ok_or_else(|| invalid(OP_MARK, "cache has no tree"))?;
            for &n in &region.nodes {
                match &mut tree.node_mut(n)?.data {
                    NodeData::Surface(a) => {
                        a.node_class = found_class;
                        a.face = found_face;
                    }
                    _ => return Err(invalid(OP_MARK, "node has no surface data")),
                }
                // propagate information up tree
                tree.propagate_to_parents(n)?;
            }

            // search for the next unmarked and unclassified node
            stack.clear();
            stack.push(top);
            curr = self.find_unmarked_leaf_node(NodeClass::Unknown, &mut stack)?;
        }
        Ok(())
    }

    /// The four iso-parametric boundary curves of `uv_domain` within `approx_tol_3d`
    /// of the surface (`GetIsoBoundaryCurves`): the cached ones when `uv_domain` is
    /// the cache domain and they were made with a tolerance no larger; else new
    /// ones, cached when `uv_domain` is the cache domain.
    ///
    /// # Errors
    ///
    /// Those of `CreateIsoParametricCurve`.
    fn iso_boundary_curves(
        &mut self,
        k: &Kernel,
        uv_domain: &Extent2d,
        approx_tol_3d: f64,
    ) -> Result<IsoBoundaryCurves> {
        self.lazy_polar.clear();
        let mut held = self.take_edge_curves();
        let found =
            held.iso_boundary_curves(k, &self.surface, &self.uv_domain, uv_domain, approx_tol_3d);
        self.set_edge_curves(held);
        found
    }

    /// Side lengths and aspect ratios of `surface` over `domain` from the lengths of
    /// its iso curves at the low, middle and high parameters
    /// (`ComputeSizeTolerances`, surface version).
    ///
    /// # Errors
    ///
    /// Those of `CreateIsoParametricCurve`; [`SolidError::Unported`] from the curve
    /// evaluation.
    fn size_tolerances_from_surface(
        k: &Kernel,
        surface: &Surface,
        domain: &Extent2d,
    ) -> Result<SizeTolerances> {
        let u_domain = domain.u_interval();
        let v_domain = domain.v_interval();

        // UVPoints
        let uv_bot = domain.evaluate(0.0, 0.0);
        let uv_mid = domain.evaluate(0.5, 0.5);
        let uv_top = domain.evaluate(1.0, 1.0);

        // IsoParamCurves
        let d = Some(*domain);
        let bot_u = create_iso_parametric_curve(k, surface, SurfParamType::U, uv_bot.x, 0.0, d)?;
        let bot_v = create_iso_parametric_curve(k, surface, SurfParamType::V, uv_bot.y, 0.0, d)?;
        let mid_u = create_iso_parametric_curve(k, surface, SurfParamType::U, uv_mid.x, 0.0, d)?;
        let mid_v = create_iso_parametric_curve(k, surface, SurfParamType::V, uv_mid.y, 0.0, d)?;
        let top_u = create_iso_parametric_curve(k, surface, SurfParamType::U, uv_top.x, 0.0, d)?;
        let top_v = create_iso_parametric_curve(k, surface, SurfParamType::V, uv_top.y, 0.0, d)?;

        // 3D Udir and Vdir IsoParamCurve lengths
        let len = |c: &Curve, ivl: &Extent1d| -> Result<f64> {
            Ok(c.approximate_length(k, ivl, 8, false)?.0)
        };
        let bot_v_size = len(&bot_u, &v_domain)?;
        let bot_u_size = len(&bot_v, &u_domain)?;
        let mid_v_size = len(&mid_u, &v_domain)?;
        let mid_u_size = len(&mid_v, &u_domain)?;
        let top_v_size = len(&top_u, &v_domain)?;
        let top_u_size = len(&top_v, &u_domain)?;

        // Max / Min IsoParamCurve lengths
        let max_u = max3(bot_u_size, mid_u_size, top_u_size);
        let max_v = max3(bot_v_size, mid_v_size, top_v_size);
        let min_u = min3(bot_u_size, mid_u_size, top_u_size);
        let min_v = min3(bot_v_size, mid_v_size, top_v_size);

        // Scaled Zero
        let scaled_zero = EFF_ZERO * (1.0 + max_u + max_v);

        Ok(size_output(max_u, max_v, min_u, min_v, scaled_zero))
    }

    /// The corner points of a patch (`GetCorners`): of the Bezier `bezier` when given
    /// (its net corners and knot domain), else evaluated on the cached surface at the
    /// corners of `patch_domain`.
    ///
    /// # Errors
    ///
    /// Those of `EvaluatePoint`; `InvalidInput` for an empty Bezier net.
    fn corners(
        &self,
        k: &Kernel,
        bezier: Option<&NurbSurface>,
        patch_domain: &Extent2d,
    ) -> Result<Corners> {
        // the cache is built on blends' nets (the fork's 729f893; `SmBlendNetScope`)
        let _net = crate::surface::procedural_blend::NetScope::new(k);
        if let Some(sur) = bezier {
            let (n, m) = (sur.n(), sur.m());
            let u = sur.u_knots();
            let v = sur.v_knots();
            let mut domain = Extent2d::new();
            let ok = match (u.first(), v.first(), u.last(), v.last()) {
                (Some(&u0), Some(&v0), Some(&u1), Some(&v1)) => {
                    domain.set_min_max_coords(u0, v0, u1, v1).is_ok()
                }
                _ => false,
            };
            Ok(Corners {
                u0v0: to_euclid(sur.cpt(0, 0)?),
                u1v0: to_euclid(sur.cpt(n, 0)?),
                u1v1: to_euclid(sur.cpt(n, m)?),
                u0v1: to_euclid(sur.cpt(0, m)?),
                domain: ok.then_some(domain),
            })
        } else {
            // no gw_SURFACE available
            let u0v0 = self
                .surface
                .evaluate_point(k, patch_domain.evaluate(0.0, 0.0))?;
            let u1v0 = self
                .surface
                .evaluate_point(k, patch_domain.evaluate(1.0, 0.0))?;
            let u0v1 = self
                .surface
                .evaluate_point(k, patch_domain.evaluate(0.0, 1.0))?;
            let u1v1 = self
                .surface
                .evaluate_point(k, patch_domain.evaluate(1.0, 1.0))?;
            Ok(Corners {
                u0v0,
                u1v0,
                u1v1,
                u0v1,
                domain: Some(*patch_domain),
            })
        }
    }
}
