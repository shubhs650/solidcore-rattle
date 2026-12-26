// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
use crate::methods::*;

use std::sync::Arc;

use crate::blend::blend_corner::mixed::algebra::{self, Crv, Side, V4};
use crate::blend::blend_corner::tight_spec::TightCornerSpec;
use crate::blend::blend_setback::valid_spring_lifts;
use crate::blend::blend_setback::Face;
use crate::blend::blend_setback::Fill;
use crate::blend::blend_setback::FillStats;
use crate::blend::blend_setback::Round;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::ball_patch::{BallPatch, ON_SPHERE_REL_TOL};
use crate::surface::implicit::{lies_on, AnalyticSupport};
use crate::surface::surface::{Surface, SurfaceKind};

/// A support kept as its surface, any definition of its own dropped (definitions never
/// nest here).
fn bare(k: &Kernel, s: &Surface) -> Result<Box<Surface>> {
    let mut c = s.copy(k)?;
    c.set_exact_round(None);
    Ok(Box::new(c))
}

/// The NURBS form of `s` ([`crate::blend::fillet_section::station::as_b_spline`]).
pub fn form_of(k: &Kernel, s: &Surface) -> Result<BSplineSurface> {
    crate::blend::fillet_section::station::as_b_spline(k, s)?
        .map(std::borrow::Cow::into_owned)
        .ok_or_else(|| refuse("a surface has no NURBS form to check"))
}

/// Methods of [`BallDefinition`] that need more than its own crate has.
pub trait BallDefinitionInGeometry9: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl BallDefinitionInGeometry9 for BallDefinition {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let (c, r) = (self.centre, self.radius);
        // the net's own sphere (what its offset scales about) is the definition's
        if let SurfaceKind::BallPatch(bp) = net.kind() {
            if bp.centre() != c || bp.radius().to_bits() != r.to_bits() {
                return Err(refuse("a ball's patch is not on its definition's sphere"));
            }
        }
        if !BallPatch::is_on_sphere(&form_of(k, net)?, c, r, ON_SPHERE_REL_TOL)? {
            return Err(refuse("a ball's patch is not on its definition's sphere"));
        }
        for curve in &self.boundary {
            if !BallPatch::is_curve_on_sphere(curve, c, r, ON_SPHERE_REL_TOL)? {
                return Err(refuse("a ball's loop is not on its sphere"));
            }
        }
        Ok(0.0)
    }
}

/// Methods of [`SweptDefinition`] that need more than its own crate has.
pub trait SweptDefinitionInGeometry9: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl SweptDefinitionInGeometry9 for SweptDefinition {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        // the label: the net is a torus, its NURBS form on it
        let Some(AnalyticSupport::Torus {
            placement,
            major_radius,
            minor_radius,
        }) = AnalyticSupport::of(net)
        else {
            return Err(refuse("a swept turn's net is a torus"));
        };
        let on_torus = AnalyticSupport::Torus {
            placement,
            major_radius,
            minor_radius,
        }
        .implicit();
        if !lies_on(&form_of(k, net)?, &on_torus)? {
            return Err(refuse("a swept turn's net is off its torus"));
        }
        // the torus is the definition's: the end section revolved about the side edge
        let Some((centre, major)) = self.torus() else {
            return Err(refuse(
                "a swept turn's balls are not one end section about the side edge",
            ));
        };
        let (tol, r) = (self.tol, self.radius);
        let sin = tol / r;
        let net_axis = placement.x_axis().cross(placement.y_axis());
        // (the construction makes a horn torus of two radii within the tolerance exactly one)
        if placement.origin().distance(centre) > tol
            || !parallel(net_axis, self.axis, sin)
            || (major_radius - major).abs() > tol
            || (minor_radius - r).abs() > tol
        {
            return Err(refuse(
                "a swept turn's net is not the torus of its end section about its side edge",
            ));
        }
        // on its supports: the common face a plane square to the side edge, the balls on
        // it (the tube tangent to it)
        let planar = self.common.is_planar(k, tol)?;
        if !planar.is_planar || !parallel(planar.normal, self.axis, sin) {
            return Err(refuse(
                "a swept turn's common face is not a plane square to its side edge",
            ));
        }
        for c in self.centres {
            if ((c - planar.point).dot(planar.normal).abs() - r).abs() > tol {
                return Err(refuse("a swept turn's balls do not touch its common face"));
            }
        }
        Ok(0.0)
    }
}

/// Methods of [`EndDefinition`] that need more than its own crate has.
pub trait EndDefinitionInGeometry9: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl EndDefinitionInGeometry9 for EndDefinition {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let (form, support) = (form_of(k, net)?, form_of(k, &self.support)?);
        // the net is its support: both forms on one analytic surface, or one form
        let analytic = AnalyticSupport::of(net).or_else(|| AnalyticSupport::of(&self.support));
        let on = match analytic {
            Some(a) => {
                let a = a.implicit();
                lies_on(&form, &a)? && lies_on(&support, &a)?
            }
            // (the same NURBS form, in any orientation of its parameters)
            None => net_distance(&support, &form) == Some(0.0),
        };
        if !on {
            return Err(refuse("an end's patch is off its support face"));
        }
        Ok(0.0)
    }
}

/// Methods of [`SetbackFill`] that need more than its own crate has.
pub trait SetbackFillInGeometry9: Sized {
    fn create(
        k: &Kernel,
        faces: &[Face],
        rounds: &[Round<'_>],
        order: usize,
        tol: f64,
        convex: bool,
        containment: f64,
        certified: bool,
    ) -> Result<Self>;
}

impl SetbackFillInGeometry9 for SetbackFill {
    /// A fill's definition on copies of its rounds' surfaces.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an order other than 1 or 2, a tolerance not finite and positive,
    /// faces and rounds of different counts or fewer than three; those of copying.
    fn create(
        k: &Kernel,
        faces: &[Face],
        rounds: &[Round<'_>],
        order: usize,
        tol: f64,
        convex: bool,
        containment: f64,
        certified: bool,
    ) -> Result<Self> {
        if !(order == 1 || order == 2)
            || !(tol.is_finite() && tol > 0.0)
            || faces.len() != rounds.len()
            || faces.len() < 3
            || !containment.is_finite()
        {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a setback's fill is of order 1 or 2, with a positive tolerance, a round per face, three or more",
            ));
        }
        let rounds = rounds
            .iter()
            .map(|r| {
                Ok(SetbackRound {
                    surface: bare(k, r.surface)?,
                    along: r.along,
                    end: r.end,
                    corner_above: r.corner_above,
                })
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            faces: faces.to_vec(),
            rounds,
            order,
            tol,
            convex,
            containment,
            certified,
            spring_lifts: Vec::new(),
        })
    }
}

/// Methods of [`MixedDefinition`] that need more than its own crate has.
pub trait MixedDefinitionInGeometry9: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl MixedDefinitionInGeometry9 for MixedDefinition {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let tol = self.tol;
        // the rule
        let d = match net_distance(&self.patch()?, &form_of(k, net)?) {
            Some(d) if d <= tol => d,
            _ => return Err(refuse("a mixed face's net is not its rule's patch")),
        };
        // the trimline ends on its blend
        let blend = self
            .blends
            .get(self.blend)
            .ok_or_else(|| refuse("a mixed face's trimline is on one of its blends"))?;
        let trim = self.side(self.trim_side)?;
        for t in [0.0, 1.0] {
            let uv = algebra::eval(&self.trim_uv, t)?;
            let on =
                blend.evaluate_point(k, crate::math::Point2::new(uv[0] / uv[3], uv[1] / uv[3]))?;
            if on.distance(algebra::project(algebra::eval(&trim.c, t)?)) > tol {
                return Err(refuse("a mixed face's trimline is off its blend"));
            }
        }
        // the conic lies in T
        let planar = self.common.is_planar(k, tol)?;
        if !planar.is_planar {
            return Err(refuse("a mixed corner's T is a plane"));
        }
        for seg in &self.side(self.conic_side)?.c.seg {
            for q in seg {
                let p = algebra::project(*q);
                if (p - planar.point).dot(planar.normal).abs() > tol {
                    return Err(refuse("a mixed face's inflection is off T"));
                }
            }
        }
        Ok(d)
    }
}

/// Methods of [`CornerDefinition`] that need more than its own crate has.
pub trait CornerDefinitionInGeometry9: Sized {
    #[allow(clippy::too_many_arguments)]
    fn mixed(
        k: &Kernel,
        blends: [&Surface; 2],
        common: &Surface,
        sides: [Side; 4],
        given4: (bool, bool),
        given5: (usize, usize, Crv),
        conic_side: usize,
        tol: f64,
    ) -> Result<Self>;
    fn swept(
        k: &Kernel,
        common: &Surface,
        axis_point: Point3,
        axis: Vec3,
        centres: [Point3; 2],
        radius: f64,
        tol: f64,
    ) -> Result<Self>;
    fn end(k: &Kernel, support: &Surface, boundary: Vec<BSplineCurve>) -> Result<Self>;
    fn tight_corner(
        k: &Kernel,
        base: &Surface,
        cylinder: &Surface,
        walls: [&Surface; 2],
        spec: TightCornerSpec,
        tol: f64,
    ) -> Result<Self>;
}

impl CornerDefinitionInGeometry9 for CornerDefinition {
    /// A Mixed face's definition on copies of its blends and T.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a side index past four, a blend past two, or a tolerance not
    /// finite and positive; those of copying.
    #[allow(clippy::too_many_arguments)]
    fn mixed(
        k: &Kernel,
        blends: [&Surface; 2],
        common: &Surface,
        sides: [Side; 4],
        (bilinear, transposed): (bool, bool),
        (blend, trim_side, trim_uv): (usize, usize, Crv),
        conic_side: usize,
        tol: f64,
    ) -> Result<Self> {
        if blend > 1 || trim_side > 3 || conic_side > 3 || !(tol.is_finite() && tol > 0.0) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a mixed face has four sides on two blends and a positive tolerance",
            ));
        }
        let [b1, b2] = blends;
        Ok(Self::Mixed(MixedDefinition {
            blends: [bare(k, b1)?, bare(k, b2)?],
            common: bare(k, common)?,
            sides: Box::new(sides),
            bilinear,
            transposed,
            blend,
            trim_side,
            trim_uv,
            conic_side,
            tol,
        }))
    }

    /// A Swept turn's definition on a copy of its common face.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a radius or tolerance not finite and positive, or an axis that is
    /// not a direction; those of copying the face.
    fn swept(
        k: &Kernel,
        common: &Surface,
        axis_point: Point3,
        axis: Vec3,
        centres: [Point3; 2],
        radius: f64,
        tol: f64,
    ) -> Result<Self> {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        if !(positive(radius) && positive(tol)) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a swept turn's radius and tolerance are finite and positive",
            ));
        }
        let axis = axis.unitize()?;
        Ok(Self::Swept(SweptDefinition {
            common: bare(k, common)?,
            axis_point,
            axis,
            centres,
            radius,
            tol,
        }))
    }

    /// An End's definition on a copy of its support face's surface, bounded by `boundary`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an empty boundary; those of copying the surface.
    fn end(k: &Kernel, support: &Surface, boundary: Vec<BSplineCurve>) -> Result<Self> {
        if boundary.is_empty() {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "an end's patch is bounded",
            ));
        }
        Ok(Self::End(EndDefinition {
            support: bare(k, support)?,
            boundary,
        }))
    }

    /// A tight-corner bridge patch's definition on copies of its four support faces (`base`,
    /// `cylinder`, `walls`) (#17346 / solidcore#2546).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an invalid spec or a tolerance not finite and positive; those of copying
    /// the support surfaces.
    fn tight_corner(
        k: &Kernel,
        base: &Surface,
        cylinder: &Surface,
        walls: [&Surface; 2],
        spec: TightCornerSpec,
        tol: f64,
    ) -> Result<Self> {
        if !(tol.is_finite() && tol > 0.0) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a tight corner's tolerance must be finite and positive",
            ));
        }
        let spec = spec.from_stored()?;
        let [w0, w1] = walls;
        Ok(Self::TightCorner(TightCornerDefinition {
            base: bare(k, base)?,
            cylinder: bare(k, cylinder)?,
            walls: [bare(k, w0)?, bare(k, w1)?],
            spec,
            tol,
        }))
    }
}
