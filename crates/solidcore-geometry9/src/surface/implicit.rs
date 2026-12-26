// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::implicit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::implicit::*;
pub(crate) use ::solidcore_geometry3::surface::implicit::*;
pub(crate) use ::solidcore_geometry6::surface::implicit::*;
pub(crate) use ::solidcore_geometry8::surface::implicit::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::kernel::{CancelToken, Kernel};
use crate::math::det;
use crate::math::{Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// Whether a net is its definition (#2485), the counterpart for a blend of an exact class
/// of the fork's `SmBallPatch::IsOnSphere` and of [`AnalyticSupport::build`]'s check: the
/// supports classified again give the class the definition names, and the net's NURBS form
/// lies on that class's surface ([`lies_on`], each coefficient within the rounding of
/// computing it, no tolerance of its own). Open to more classes: a class adds its label and
/// its implicit surface.
///
/// # Errors
///
/// `InvalidInput` naming the mismatch: the supports of another class (or of none), no
/// surface of the class from them, a net without a NURBS form, or a net off the surface;
/// those of making the net's NURBS form and of [`lies_on`].
pub fn check_exact_net(k: &Kernel, net: &Surface, check: &ExactNetCheck) -> Result<()> {
    if check.reclassified != Some(check.class) {
        return Err(SolidError::invalid_input(
            OP_EXACT,
            "the supports classified again are not of the class the definition names",
        ));
    }
    let Some(surface) = &check.surface else {
        return Err(SolidError::invalid_input(
            OP_EXACT,
            "the supports give the class no surface",
        ));
    };
    let Some(form) = crate::blend::fillet_section::station::as_b_spline(k, net)? else {
        return Err(SolidError::invalid_input(
            OP_EXACT,
            "the net has no NURBS form to check",
        ));
    };
    let on = match surface {
        ClassSurface::Implicit(a) => lies_on(&form, a)?,
        ClassSurface::Canal {
            spine,
            map,
            offsets,
            sizes,
            radius,
        } => {
            if !spine_on_offsets(spine, offsets, **sizes)? {
                return Err(SolidError::invalid_input(
                    OP_EXACT,
                    "the spine is off the faces' offsets",
                ));
            }
            lies_on_canal(&form, spine, map, *radius)?
        }
    };
    if !on {
        return Err(SolidError::invalid_input(
            OP_EXACT,
            "the net is off the surface of its class",
        ));
    }
    Ok(())
}

/// Methods of [`AnalyticSupport`] that need more than its own crate has.
pub trait AnalyticSupportInGeometry9: Sized {
    fn check(k: &Kernel, s: &Surface) -> Result<Self>;
    fn proved_on(k: &Kernel, s: &Surface, form: &BSplineSurface) -> Result<bool>;
    fn build(&self, k: &Kernel, form: BSplineSurface) -> Result<Surface>;
    fn place_on(&self, k: &Kernel, form: &BSplineSurface) -> Result<Surface>;
    fn proved_about_axis(&self, k: &Kernel, form: &BSplineSurface) -> Result<Option<Surface>>;
    fn build_unless_found_stands(
        &self,
        k: &Kernel,
        form: &BSplineSurface,
        found: Option<&Surface>,
    ) -> Result<Option<Surface>>;
    fn parametrisation_margin(&self, k: &Kernel, form: &BSplineSurface) -> Result<Option<f64>>;
    fn on_form(&self, k: &Kernel, form: &BSplineSurface, reading: Reading) -> Result<Surface>;
}

impl AnalyticSupportInGeometry9 for AnalyticSupport {
    /// An exact class at bound 0 (owner rule 13564): `s`'s analytic kind (its label) with
    /// its NURBS form proved on that kind's implicit surface by [`lies_on`], to the rounding
    /// of checking it. Returns the kind, so a caller can compare it with another surface's
    /// (two kinds equal past the plane's domain are one implicit surface).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a surface of no analytic kind, without a NURBS form, or whose
    /// form is off its kind; those of making the form and of [`lies_on`].
    fn check(k: &Kernel, s: &Surface) -> Result<Self> {
        let a = Self::of(s).ok_or_else(|| {
            SolidError::invalid_input(OP_CHECK, "the surface has no analytic kind")
        })?;
        let form = crate::blend::fillet_section::station::as_b_spline(k, s)?
            .ok_or_else(|| SolidError::invalid_input(OP_CHECK, "the surface has no NURBS form"))?;
        if !lies_on(&form, &a.implicit())? {
            return Err(SolidError::invalid_input(
                OP_CHECK,
                "the surface's NURBS form is off its analytic kind",
            ));
        }
        Ok(a)
    }

    /// Whether `form` proves the analytic surface `s` as it stands: `form` lies on `s`'s
    /// implicit surface ([`lies_on`]) and `s` evaluates as `form` at the form's own parameters
    /// ([`evaluates_as`]). The two halves of [`Self::build`]'s proof, of a surface already made.
    /// False for a surface of no analytic kind.
    ///
    /// # Errors
    ///
    /// Those of [`lies_on`] and [`evaluates_as`].
    fn proved_on(k: &Kernel, s: &Surface, form: &BSplineSurface) -> Result<bool> {
        let Some(a) = Self::of(s) else {
            return Ok(false);
        };
        Ok(lies_on(form, &a.implicit())? && evaluates_as(k, s, form)?)
    }

    /// The analytic surface on the NURB `form`: refused unless `form` lies on it
    /// ([`lies_on`]) and its placement's axes are orthonormal. A plane keeps its placement
    /// as given; a cylinder, cone or sphere is parametrised as the kernel recognises it in
    /// `form` ([`recognise`]: the sweep angles, generator range, swap and inside-out are the
    /// form's) and must be of this support's kind; a torus is parametrised as `form` is
    /// about this support's own axis ([`Torus::of_support`], which fits nothing, so a tube
    /// that shows a short arc is carried as any other). Each carries this support's own
    /// placement, radii and semi-angle on that parametrisation, so that
    /// [`AnalyticSupport::of`] reads the support back unchanged. It must evaluate as `form`
    /// at the form's own parameters ([`evaluates_as`]), which together with [`lies_on`] is
    /// what proves the support and the form agree: [`lies_on`] proves the point set, and
    /// the evaluation proves the parametrisation, including the frame the placement imposes
    /// about the axis and, for a sphere, the whole orientation, none of which the implicit
    /// equation constrains (#2588). The surface takes `form` as its NURB. A short arc fails
    /// the evaluation: a centre rebuilt from it is good only to about the radius over the
    /// square of the sweep. [`Self::place_on`] carries a cone or cylinder whose own axis the
    /// form lies on.
    ///
    /// # Errors
    ///
    /// `InvalidInput` where `form` is off the analytic surface or is not its
    /// parametrisation; those of the recognisers, the evaluations and [`lies_on`].
    fn build(&self, k: &Kernel, form: BSplineSurface) -> Result<Surface> {
        if !self.placement_is_square() {
            return Err(SolidError::invalid_input(
                OP_BUILD,
                "a support's placement is not orthonormal",
            ));
        }
        let implicit_ok = lies_on(&form, &self.implicit())?;
        if let Self::Plane {
            placement,
            uv_scale,
            domain,
        } = *self
        {
            if !implicit_ok {
                return Err(SolidError::invalid_input(
                    OP_BUILD,
                    "a support's analytic kind disagrees with its NURBS form",
                ));
            }
            return Ok(Surface::from(Plane::from_stored(
                placement, uv_scale, domain, form,
            )));
        }
        // a surface of revolution: the one the kernel recognises in the form (a torus: the one
        // the form is about the support's axis), which must be this one, take the form as its
        // NURB and evaluate as the form at the form's own parameters
        let surface = self.on_form(k, &form, Reading::Recognised);
        match &surface {
            Ok(surface) if implicit_ok && evaluates_as(k, surface, &form)? => {
                return Ok(surface.clone());
            }
            Ok(surface) if implicit_ok => {
                if let Some(reknotted) = proved_with_form_knots(k, surface.clone(), &form)? {
                    return Ok(reknotted);
                }
            }
            Err(e) if e.is_unported_or_cancelled() => return surface,
            _ => {}
        }
        // a cylinder, cone or sphere the recognised parametrisation does not prove, read again off
        // the form about the support's own axis (#3383, #3381)
        if implicit_ok {
            if let Some(about) = self.proved_about_axis(k, &form)? {
                return Ok(about);
            }
        }
        surface?;
        if !implicit_ok {
            return Err(SolidError::invalid_input(
                OP_BUILD,
                "a support's analytic kind disagrees with its NURBS form",
            ));
        }
        Err(not_form())
    }

    /// This cone, cylinder or plane on `form`: a cone or cylinder keeps the form's sweep and
    /// generator and this support's axis, radius and semi-angle, proved to evaluate as `form`
    /// ([`evaluates_as`]); a plane keeps this support's placement and parameter scales when the
    /// form's control points lie on that plane and match its affine parametrisation. A short
    /// sweep or a wide planar patch keeps the exact analytic numbers it was built with.
    ///
    /// # Errors
    ///
    /// `InvalidInput` where the placement is not orthonormal, `form` is off this support,
    /// its parametrisation disagrees with `form`, or the kernel recognises no cone in `form`;
    /// those of the recogniser, [`lies_on`] and [`evaluates_as`].
    fn place_on(&self, k: &Kernel, form: &BSplineSurface) -> Result<Surface> {
        if !matches!(
            self,
            Self::Plane { .. } | Self::Cylinder { .. } | Self::Cone { .. }
        ) {
            return Err(not_form());
        }
        if !self.placement_is_square() {
            return Err(SolidError::invalid_input(
                OP_BUILD,
                "a support's placement is not orthonormal",
            ));
        }
        if !lies_on(form, &self.implicit())? {
            return Err(SolidError::invalid_input(
                OP_BUILD,
                "a support's analytic kind disagrees with its NURBS form",
            ));
        }
        if let Self::Plane {
            placement,
            uv_scale,
            domain,
        } = *self
        {
            if !(uv_scale.x.is_finite()
                && uv_scale.y.is_finite()
                && uv_scale.x != 0.0
                && uv_scale.y != 0.0)
            {
                return Err(not_form());
            }
            let (net, p, q) = euclidean_net(form)?;
            if !plane_matches_form(form, &net, p, q, &placement, uv_scale)? {
                return Err(not_form());
            }
            return Ok(Surface::from(Plane::from_stored(
                placement,
                uv_scale,
                domain,
                form.copy(),
            )));
        }
        // Check that the recognised parametrisation actually evaluates as `form`; if recognition
        // chose a different x-axis or sweep convention than `self`'s placement (or failed on a
        // short arc), rebuild the conventions and polar converter directly about `self`'s own
        // axis (as `build` does).
        let surface = self.on_form(k, form, Reading::Recognised);
        match &surface {
            Ok(surface) if evaluates_as(k, surface, form)? => return Ok(surface.clone()),
            Ok(surface) => {
                if let Some(reknotted) = proved_with_form_knots(k, surface.clone(), form)? {
                    return Ok(reknotted);
                }
            }
            Err(e) if e.is_unported_or_cancelled() => return surface,
            _ => {}
        }
        if let Some(about) = self.proved_about_axis(k, form)? {
            return Ok(about);
        }
        surface?;
        Err(not_form())
    }

    /// A cylinder, cone or sphere read off `form` about this support's own axis
    /// ([`Reading::AboutAxis`]), returning `Ok(None)` when this support is not one of these,
    /// or the reading does not prove [`evaluates_as`].
    fn proved_about_axis(&self, k: &Kernel, form: &BSplineSurface) -> Result<Option<Surface>> {
        if !self.reads_about_axis() {
            return Ok(None);
        }
        match self.on_form(k, form, Reading::AboutAxis) {
            Ok(about) if evaluates_as(k, &about, form)? => Ok(Some(about)),
            Ok(about) => proved_with_form_knots(k, about, form),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(None),
        }
    }

    /// This support, a label's own numbers, on the face's NURBS form `form`, for a reader that
    /// works a surface back out of the form (as SMLib's flat arrays are read) and has `found` that
    /// one, where such a reader needs the label: `found` is missing, or the form does not prove it
    /// ([`Self::proved_on`]: the form lies on it and it evaluates as the form).
    ///
    /// A surface worked back out of its form is good only to the form's rounding over the square
    /// of the arc it shows. A 1.2 degree arc of a tube of radius 13.7 comes back 3e-10 to 5e-10
    /// off the form it was found in, which a body's own check then refuses, and under about 0.3
    /// degrees none is found; a patch of 1.1 by 1.6 degrees of a sphere of radius 35.6 came back
    /// up to 8e-11 off (#31382). The label's numbers are the ones the surface was made with. They
    /// are taken as the record's reader takes a label ([`crate::surface::face_surface`], owner
    /// 22254): where the kernel proves the form on them ([`Self::build`]).
    ///
    /// A sphere's or torus's form can start at another meridian than the label's frame (a face cut
    /// to a part of the sweep keeps the whole surface's frame): where the label does not prove as
    /// it stands, it is tried with its frame turned about its own axis onto the form's first
    /// meridian, where the surface found has its frame too.
    ///
    /// A form can lie on the label and still miss its parametrisation by a little more than
    /// rounding: one cut out of a surface carried far past its source has the source's rounding,
    /// grown, in its weights (a patch of 0.35 degrees, 1.5e-12 off at its middle, where the
    /// sphere found was 2.4e-10 off). Where it proves neither, the label's surface is taken if the
    /// form lies on it and it evaluates nearer the form than `found`.
    ///
    /// `None` where the form proves `found` (the reader keeps `found`, to the last bit) and
    /// where the label gives the reader no surface by the above.
    ///
    /// # Errors
    ///
    /// Those of [`Self::proved_on`]. From the proof of the label only an unported path or a
    /// cancellation ([`SolidError::is_unported_or_cancelled`]): a label its form does not prove
    /// is no surface, as it is none for the record's reader.
    fn build_unless_found_stands(
        &self,
        k: &Kernel,
        form: &BSplineSurface,
        found: Option<&Surface>,
    ) -> Result<Option<Surface>> {
        if let Some(found) = found {
            if Self::proved_on(k, found, form)? {
                return Ok(None);
            }
        }
        match self.build(k, form.copy()) {
            Ok(own) => return Ok(Some(own)),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {}
        }
        let turned = match self.turned_onto(k, form) {
            Ok(Some(turned)) => turned,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(None) | Err(_) => return Ok(None),
        };
        match turned.build(k, form.copy()) {
            Ok(own) => return Ok(Some(own)),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {}
        }
        // the form proves neither, but lies on the label: the nearer of the two
        let Some(found) = found else {
            return Ok(None);
        };
        if !lies_on(form, &turned.implicit())? {
            return Ok(None);
        }
        let own = match turned.on_form(k, form, Reading::AboutAxis) {
            Ok(own) => own,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        };
        match (
            evaluation_margin(k, &own, form)?,
            evaluation_margin(k, found, form)?,
        ) {
            (Some(label), Some(fitted)) if label < fitted => Ok(Some(own)),
            _ => Ok(None),
        }
    }

    /// The largest ratio, over the form's Greville points, of this support's analytic
    /// surface's distance from `form` to the rounding [`evaluates_as`] derives there (#3185):
    /// at most 1 where [`Self::build`]'s parametrisation test passes. The surface is the one
    /// `build` makes (`form`'s parametrisation, carrying this support's numbers; for a cylinder
    /// or cone the smaller margin of the recognised parametrisation and the one read about the
    /// support's axis, as `build` takes either);
    /// `lies_on` and the placement's axes are not checked here. `None` for a plane, or a
    /// surface the bound does not cover.
    ///
    /// # Errors
    ///
    /// `InvalidInput` where the kernel recognises no surface of this kind in `form`, or
    /// `form` gives a torus no reading about this support's axis; those of the recognisers,
    /// the conversions and the evaluations.
    fn parametrisation_margin(&self, k: &Kernel, form: &BSplineSurface) -> Result<Option<f64>> {
        if matches!(self, Self::Plane { .. }) {
            return Ok(None);
        }
        let recognised = self
            .on_form(k, form, Reading::Recognised)
            .and_then(|surface| evaluation_margin(k, &surface, form));
        if !self.reads_about_axis() || matches!(recognised, Ok(Some(m)) if m <= 1.0) {
            return recognised;
        }
        let about = match self.on_form(k, form, Reading::AboutAxis) {
            Ok(surface) => evaluation_margin(k, &surface, form),
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return recognised,
        };
        match (recognised, about) {
            (Ok(Some(r)), Ok(Some(a))) => Ok(Some(r.min(a))),
            (Err(_) | Ok(None), Ok(Some(a))) => Ok(Some(a)),
            (recognised, _) => recognised,
        }
    }

    /// The surface of revolution of this support's kind on `form`'s parametrisation, carrying
    /// this support's own numbers and `form` as its NURB ([`Self::build`] after its checks of
    /// the point set, before the parametrisation's). A cylinder, cone or sphere takes the
    /// parametrisation the kernel recognises in `form`; a torus's is read off `form` about
    /// this support's own axis ([`Torus::of_support`]). With [`Reading::AboutAxis`] a sphere is
    /// read about its own centre the same way ([`Sphere::of_support`]), and a cylinder or cone is read off `form` about the support's own axis too ([`cone_conventions_on`],
    /// [`sweep_about`]), with the sweep converter on the support's own circle
    /// ([`own_converter`]).
    fn on_form(&self, k: &Kernel, form: &BSplineSurface, reading: Reading) -> Result<Surface> {
        let form = form.copy();
        // a torus's support says where its axis and its tube are, so its conventions are read
        // off the form about that axis and nothing is fitted. Recognition fits a circle to
        // each meridian, which a tube that shows a short arc does not fix: it finds no torus
        // there, and would leave a support that is right to the last bit nothing to stand on.
        if let Self::Torus {
            placement,
            major_radius,
            minor_radius,
        } = *self
        {
            return Torus::of_support(k, placement, major_radius, minor_radius, &form)?
                .map(Surface::from)
                .ok_or_else(not_form);
        }
        // a sphere's support says where its centre is: read about it, nothing is fitted either
        // (a patch that shows a degree or two does not fix its circles, #31382)
        if let (Reading::AboutAxis, Self::Sphere { placement, radius }) = (reading, *self) {
            return Sphere::of_support(k, placement, radius, &form)?
                .map(Surface::from)
                .ok_or_else(not_form);
        }
        let about = match (reading, *self) {
            (
                Reading::AboutAxis,
                Self::Cylinder { placement, .. } | Self::Cone { placement, .. },
            ) => Some(placement),
            _ => None,
        };
        let mut surface = match about {
            Some(placement) => cone_conventions_on(k, &placement, &form)?.ok_or_else(not_form)?,
            None => recognise(k, self.kind(), &form)?.ok_or_else(not_form)?,
        };
        // Recover the generator's height interval from its actual endpoints. The
        // recogniser supplies the swap and inside-out conventions, but its fitted
        // height datum and span can retain amplified circle-centre rounding.
        let axial_anchors = match (self, surface.kind()) {
            (Self::Cylinder { .. } | Self::Cone { .. }, SurfaceKind::Cone(c)) => {
                let d = form.natural_uv_domain();
                let end = if c.rev.swap_uv {
                    Vec2::new(d.u_max(), d.v_min())
                } else {
                    Vec2::new(d.u_min(), d.v_max())
                };
                let anchor = |uv| -> Result<(Vec3, f64)> {
                    Ok((
                        form.evaluate_point(uv)?,
                        surface.convert_uv_from_nurbs_to_step(k, uv)?.y,
                    ))
                };
                Some([anchor(d.min())?, anchor(end)?])
            }
            _ => None,
        };
        // the recognised surface gives its conventions only (its frame turn, sweep, generator
        // direction and swap), as in `derive`: the kind and the numbers are this support's. The
        // numbers recognition recomputed are not compared with the support's, because it
        // recomputes them from the control points and so reproduces a support's own numbers
        // only to rounding (#2554), and far from the world origin it reads a cylinder as a cone
        // of an angle of rounding -- `lies_on` above and `evaluates_as` below are what prove
        // the two agree. A cylinder or cone takes a recognised cone's, a sphere a sphere's (a
        // torus returned above).
        // this support's own numbers on the recognised parametrisation, which the generator
        // and the sweep converter carry, so that `of` reads the support back unchanged
        // the generator's speed is the semi-angle's, 1/cos (1 for a cylinder; the cone's
        // own check, "Bad Cone GenCurve LineScale"; `Cone::transform_using` keeps it so,
        // #3386). `on_axis_from` takes it from the ratio of the form's heights to the
        // recognised ones, which on a short band far from the origin rounds past 2*EFF_ZERO
        // (#29944, solidcraft#32347); the line keeps its point at the middle of the heights,
        // and `evaluates_as` proves the result.
        let set_gen_line_scale = |c: &mut Cone, speed: f64| {
            if let Some(crate::curve::curve::CurveKind::Line(line)) = c
                .rev
                .gen_curve
                .as_mut()
                .map(crate::curve::curve::Curve::kind_mut)
            {
                let tol = crate::math::EFF_ZERO * (1.0 + line.line_scale());
                if !crate::geom::tol::are_same_to_tol(line.line_scale(), speed, tol) {
                    line.set_line_scale_about_middle(speed);
                }
            }
        };
        match (surface.kind_mut(), *self) {
            (SurfaceKind::Cone(c), Self::Cylinder { placement, radius }) => {
                on_axis_from(
                    k,
                    &mut c.rev,
                    placement,
                    about.is_some().then_some(&form),
                    axial_anchors.ok_or_else(not_form)?,
                )?;
                c.base_radius = radius;
                c.semi_angle_deg = 0.0;
                c.cylinder = true;
                set_gen_line_scale(c, 1.0);
                if about.is_some() {
                    own_converter(k, c, &form)?;
                } else {
                    c.rev.base = form.copy();
                    exact_form_converter(c, &form, false)?;
                }
            }
            (
                SurfaceKind::Cone(c),
                Self::Cone {
                    placement,
                    base_radius,
                    semi_angle_deg,
                },
            ) => {
                on_axis_from(
                    k,
                    &mut c.rev,
                    placement,
                    about.is_some().then_some(&form),
                    axial_anchors.ok_or_else(not_form)?,
                )?;
                c.base_radius = base_radius;
                c.semi_angle_deg = semi_angle_deg;
                set_gen_line_scale(c, 1.0 / det::cos(semi_angle_deg * PI / 180.0));
                if about.is_some() {
                    own_converter(k, c, &form)?;
                } else {
                    c.rev.base = form.copy();
                    exact_form_converter(c, &form, false)?;
                }
            }
            (SurfaceKind::Sphere(sp), Self::Sphere { placement, radius }) => {
                sp.base.position = placement;
                sp.radius = radius;
                sp.base.base = form.copy();
            }
            _ => return Err(not_form()),
        }
        Ok(surface)
    }
}

/// Carry the recognised generator's conventions onto the support's own axis. Its
/// endpoint heights are projected from the form, avoiding a fitted circle centre's
/// axial rounding in either the height datum or span. The original converted heights
/// determine their order for inside-out surfaces. The generator line is reparameterised
/// with the same affine map, keeping its NURBS points and matching the surface interval.
/// With `about_axis` (the form) the sweep's angles are read off the form's end meridians
/// about the same axis ([`sweep_about`]) instead of kept from the recognised circle, and the
/// generator is turned back by the whole quarters of the frame's grid the sweep starts at: it
/// lies at the angle 0 of its frame ([`Cone::new_bounded`]), and [`Cone::make_nurb`] turns it
/// from there to the sweep's start, so a generator left at the first meridian while the sweep
/// starts at that meridian's angle in the support's frame was turned twice (solidcore#3512: a
/// label whose face starts at 180 degrees of its frame got a converter that read the form 180
/// degrees off). A label's own form starts on its frame's quarter grid ([`crate::eval::form`]);
/// a form that does not (the label turned about its axis against it, #2588) keeps the rest of
/// the turn, and `evaluates_as` refuses it, as it refuses a placement off the axis.
fn on_axis_from(
    k: &Kernel,
    rev: &mut crate::surface::surf_of_revolution::SurfOfRevolution,
    placement: Axis2Placement,
    about_axis: Option<&BSplineSurface>,
    anchors: [(Vec3, f64); 2],
) -> Result<()> {
    use crate::curve::curve::CurveKind;
    use crate::geom::extent1d::Extent1d;
    let [(p0, h0), (p1, h1)] = anchors;
    let project = |p: Vec3| (p - placement.origin()).dot(placement.z_axis());
    let (lo, hi) = if h0 < h1 {
        (project(p0), project(p1))
    } else {
        (project(p1), project(p0))
    };
    let d = rev.anal_uv_domain;
    let old_length = d.v_max() - d.v_min();
    let new_length = hi - lo;
    if old_length <= 0.0 || new_length <= 0.0 {
        return Err(not_form());
    }
    let scale = new_length / old_length;
    if !scale.is_finite() || scale <= 0.0 {
        return Err(not_form());
    }
    let offset = lo - scale * d.v_min();
    if !offset.is_finite() {
        return Err(not_form());
    }
    let (u0, u1) = match about_axis {
        Some(form) => sweep_about(&placement, rev.swap_uv, form)?.ok_or_else(not_form)?,
        None => (d.u_min(), d.u_max()),
    };
    // A sweep measured about the stored axis can cross +360 degrees. Use
    // the equivalent interval one turn earlier, preserving its span and
    // meridians. Keep u0 for the generator's quarter-turn correction below.
    let (sweep_lo, sweep_hi) = if about_axis.is_some() && u1 > 360.0 {
        (u0 - 360.0, u1 - 360.0)
    } else {
        (u0, u1)
    };
    rev.anal_uv_domain = Extent2d::from_bounds(sweep_lo, lo, sweep_hi, hi);
    rev.position = placement;
    // the generator stood on the first meridian: `cone_conventions_on` reads its cone with x
    // there and the sweep from `d.u_min()` = 0. That meridian stands at `u0` in the support's
    // frame; the label's own form starts on the frame's quarter grid, so the generator goes
    // back by the whole quarters of `u0` (none for a sweep starting within half a quarter of
    // the x axis), and stands at the support's angle 0 exactly where the form is the label's
    if about_axis.is_some() {
        let quarters = ((u0 - d.u_min()) / 90.0).round();
        rev.gen_curve = Some(rev.create_generator_from_angle(k, -90.0 * quarters)?);
    }
    match rev
        .gen_curve
        .as_mut()
        .map(crate::curve::curve::Curve::kind_mut)
    {
        Some(CurveKind::Line(line)) => {
            let line_scale = line.line_scale() / scale;
            if !line_scale.is_finite() || line_scale == 0.0 {
                return Err(not_form());
            }
            line.set_line_scale(line_scale);
            line.shift_step_parameter(offset);
            line.set_analytic_domain(Extent1d::from_min_max(lo, hi));
            Ok(())
        }
        _ => Err(SolidError::invalid_input(
            OP_BUILD,
            "a recognised cylinder or cone has no generator line",
        )),
    }
}

/// Not upstream (#3383): install `form` as the NURB of the cone `c`, which already carries a
/// support's numbers on its axis ([`on_axis_from`]), with the sweep converter of the
/// support's own circle. The converter's circle and its NURB are those `c`'s numbers make
/// ([`Cone::make_nurb`]), mapped onto the form's domain ([`Cone::reparameterize`], as the
/// recogniser maps its cone), so it is centred on the support's axis and keeps the circle's
/// own parametrisation; the generator is left as `on_axis_from` set it. Recognition's converter was its fitted circle, off the axis on a
/// short arc; a converter on the form's own rows would take any parametrisation of the
/// sweep as the circle's (a form reparametrised by a Moebius map would prove).
///
/// # Errors
///
/// Those of making and reparameterising the NURB.
fn own_converter(k: &Kernel, c: &mut Cone, form: &BSplineSurface) -> Result<()> {
    // on a copy: reparameterising remaps the generator, which `on_axis_from` has already
    // put on the form's heights
    let mut own = c.clone();
    own.make_nurb(k)?;
    own.reparameterize(k, &form.natural_uv_domain())?;
    c.rev.polar = own.rev.polar;
    c.rev.polar_curve = own.rev.polar_curve;
    c.rev.base = form.copy();
    exact_form_converter(c, form, false)?;
    Ok(())
}

/// Not upstream (#25712, solidcraft#32347 follow-up): `surface`, a reading of a cylinder or
/// cone off `form` whose canonical polar knots do not prove the form ([`evaluates_as`]), with
/// the form's own sweep knots instead, when those prove it. `exact_form_converter` keeps
/// knots that are the canonical ones to `are_same`; a form whose knots lie between that and
/// what [`evaluates_as`] allows (a B-spline cylinder written to 12 digits) is proved here by
/// its own knots, as every reading took them before. `None` for another kind of surface, or
/// when the form's knots do not prove it either.
///
/// # Errors
///
/// Those of [`exact_form_converter`] and [`evaluates_as`].
fn proved_with_form_knots(
    k: &Kernel,
    mut surface: Surface,
    form: &BSplineSurface,
) -> Result<Option<Surface>> {
    let SurfaceKind::Cone(c) = surface.kind_mut() else {
        return Ok(None);
    };
    match exact_form_converter(c, form, true) {
        Ok(true) if evaluates_as(k, &surface, form)? => Ok(Some(surface)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        _ => Ok(None),
    }
}

/// Not upstream (#3381, #3383): the cone with the conventions `form` has about `placement`'s
/// axis, for [`AnalyticSupport::on_form`] to carry a cylinder or cone support's numbers on
/// where the parametrisation the recogniser ([`Cone::is_nurb_surface_cone`]) gives does not
/// prove them, or it finds none. The
/// recogniser fits a circle through three points of each end row and refuses where the fits
/// disagree past its tolerances; on a short arc the fitted centres are off by the points'
/// rounding over the square of the arc, and on a plane off the coordinate axes that is
/// enough for it to find no cone in the wall of an extruded arc. The support's axis needs no
/// fit. The conventions are the recogniser's, read off the control net:
///
/// - **Swap:** the sweep runs along v where the form is of degree 1 in u.
/// - **Inside out:** the end rows (iso curves at the ends of the linear direction) are
///   circles about the axis; the NURBS's linear direction runs from the first to the last
///   along the axis or against it, and its sweep turns about the axis one way or the other
///   (read at the first two control points of the end row farther from the axis, which a
///   rational quadratic arc's span of under 180 degrees keeps on its own side; a cone's apex
///   row, on the axis, shows no turn). The cone is inside out where the two
///   disagree, and its STEP z is then against the linear direction, so that the sweep always
///   turns counter-clockwise about it.
/// - **Frame and sweep:** x is the first meridian's direction from the axis (each meridian's
///   control points share its angle about the axis; it is read at the farthest), y is z
///   cross x, and the sweep runs from 0 to the last meridian's angle about z (360 where the
///   two meridians meet). The origin is the first end circle's centre in the STEP sense (the
///   last row's for an inside-out cone), the radii and the height the end rows' distances
///   from and along the axis.
///
/// Nothing is proved here: the caller proves the support's numbers on the result
/// ([`AnalyticSupport::build`]). `None` where the form is not rational of degree 1 by 2, both
/// end rows lie on the axis, or the rows do not stand apart along the axis.
///
/// # Errors
///
/// Those of the form's control net; from reparameterising the cone onto the form's domain
/// only an unported path or a cancellation (any other failure is `None`).
fn cone_conventions_on(
    k: &Kernel,
    placement: &Axis2Placement,
    form: &BSplineSurface,
) -> Result<Option<Surface>> {
    use crate::math::EFF_ZERO_SQRT;
    let (deg_u, deg_v) = (
        form.degree(crate::nurbs::b_spline_surface::SurfParamType::U),
        form.degree(crate::nurbs::b_spline_surface::SurfParamType::V),
    );
    if deg_u + deg_v != 3 || deg_u.min(deg_v) != 1 || !form.is_rational() {
        return Ok(None);
    }
    let swap_uv = deg_u == 1;
    let (net, _, _) = euclidean_net(form)?;
    // the net as rows along the sweep, from the first end of the linear direction to its last
    let rows: Vec<Vec<Vec3>> = if swap_uv {
        net
    } else {
        let width = net.first().map_or(0, Vec::len);
        (0..width)
            .map(|j| {
                net.iter()
                    .filter_map(|column| column.get(j).copied())
                    .collect()
            })
            .collect()
    };
    let (Some(first), Some(last)) = (rows.first(), rows.last()) else {
        return Ok(None);
    };
    let (o, z) = (placement.origin(), placement.z_axis());
    let height_of = |p: Vec3| (p - o).dot(z);
    let radial = |p: Vec3| {
        let s = p - o;
        s - z * s.dot(z)
    };
    let (Some(&f0), Some(&f1), Some(&l0), Some(&l1)) =
        (first.first(), first.get(1), last.first(), last.get(1))
    else {
        return Ok(None);
    };
    let (h_first, h_last) = (height_of(f0), height_of(l0));
    let height = (h_last - h_first).abs();
    if height.is_nan() || height < EFF_ZERO_SQRT {
        return Ok(None);
    }
    let along = if h_last > h_first { 1.0 } else { -1.0 };
    // on the end row farther from the axis: a cone's apex row lies on it (a drill point)
    let turn = if radial(f0).length() >= radial(l0).length() {
        radial(f0).cross(radial(f1)).dot(z)
    } else {
        radial(l0).cross(radial(l1)).dot(z)
    };
    if turn == 0.0 || !turn.is_finite() {
        return Ok(None);
    }
    let turns = if turn > 0.0 { 1.0 } else { -1.0 };
    let inside_out = along * turns < 0.0;
    // the STEP z: the way the sweep turns counter-clockwise
    let step_z = z * turns;
    // a meridian's direction from the axis, at its control point farthest from it
    let meridian = |end: bool| -> Option<Vec3> {
        rows.iter()
            .filter_map(|row| if end { row.last() } else { row.first() })
            .map(|&p| radial(p))
            .max_by(|a, b| a.length().total_cmp(&b.length()))
            .and_then(|r| r.unitize().ok())
    };
    let (Some(x), Some(end)) = (meridian(false), meridian(true)) else {
        return Ok(None);
    };
    let y = step_z.cross(x);
    let mut sweep = det::atan2(end.dot(y), end.dot(x)) * 180.0 / PI;
    if sweep.abs() < EFF_ZERO_SQRT {
        sweep = 360.0;
    } else if sweep < 0.0 {
        sweep += 360.0;
    }
    let centre = |h: f64| o + z * h;
    let (r_first, r_last) = (radial(f0).length(), radial(l0).length());
    let (origin, bot, top) = if inside_out {
        (centre(h_last), r_last, r_first)
    } else {
        (centre(h_first), r_first, r_last)
    };
    let mut cone = Cone::new_bounded(
        origin, x, y, bot, top, 0.0, sweep, height, swap_uv, inside_out, false,
    );
    match cone.reparameterize(k, &form.natural_uv_domain()) {
        Ok(()) => Ok(Some(Surface::from(cone))),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The cylinder, cone, sphere or torus of kind `kind` the kernel recognises in `form`
/// (`Cone::IsNurbSurfaceCone`, `SmSphere::IsNurbSurfaceSphere`,
/// `SmTorus::IsNurbSurfaceTorus`, as `CopyAndAddAnalytics` and the blends' quadrics read
/// them): on the form's frame, sweep and generator ranges and swap. A cone of no angle is
/// a cylinder for the cylinder kind. `None` for none (the recognisers' statuses that find
/// none included).
///
/// # Errors
///
/// [`SolidError::Unported`] and cancellation from the recognisers.
fn recognise(k: &Kernel, kind: SupportKind, form: &BSplineSurface) -> Result<Option<Surface>> {
    let none_on_status = |r: Result<Option<Surface>>| match r {
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(None),
        Ok(s) => Ok(s),
    };
    match kind {
        SupportKind::Plane => Ok(None),
        SupportKind::Cylinder | SupportKind::Cone => {
            none_on_status(Cone::is_nurb_surface_cone(k, form, 1.0).map(|c| {
                c.map(|mut c| {
                    if kind == SupportKind::Cylinder && c.semi_angle_deg == 0.0 {
                        c.cylinder = true;
                    }
                    Surface::from(c)
                })
            }))
        }
        SupportKind::Sphere => none_on_status(
            Sphere::is_nurb_surface_sphere(k, form, 1.0).map(|s| s.map(Surface::from)),
        ),
        SupportKind::Torus => {
            none_on_status(Torus::is_nurb_surface_torus(k, form, 1.0).map(|t| t.map(Surface::from)))
        }
    }
}

/// Whether `surface` evaluates as `form` at the form's Greville parameters (each control
/// point's): at each, the analytic surface's point and the form's agree within the bound
/// [`Rounding::at`] derives for that point, term by term below. The analytic side is the
/// **STEP** evaluation of the converted parameters ([`Surface::convert_uv_from_nurbs_to_step`]
/// and [`Surface::evaluate_step_point`]), which a cone, sphere, torus and surface of
/// revolution compute from their placement, radii, semi-angle and generator.
/// [`Surface::evaluate_point`] would not do: a sphere, a torus and a surface of revolution
/// take it from their NURBS base, and that base is the `form` the caller has just installed,
/// so it would compare the form with itself and read nothing of what the caller imposed
/// (#2588).
///
/// What the bound forgives and what it tests (#3185): it forgives the rounding of both
/// evaluations and of the two parameter conversions, nothing else. It does not forgive the
/// label's frame turned about the axis against the converter's, its axis, origin or radii,
/// a form whose parameter is not the analytic surface's (a reparametrised arc), nor the
/// form's distance from the analytic surface: those are what the comparison proves.
///
/// `u` is the unit roundoff, `gamma_n = n u / (1 - n u)`. Stated assumption: the libm
/// `sin`, `cos`, `tan` and `atan2` are within one ulp (relative `2 u`).
///
/// 1. **The form** (`Surface::eval`, Cox-de Boor then two blends): each basis value is a
///    nonnegative combination over `p` levels of at most 6 operations (two knot differences,
///    a sum, a division, a product and a sum), so relative `gamma_6p`; the blends sum
///    `q + 1` then `p + 1` products. With positive weights the homogeneous point's error is
///    at most `gamma_(7 (p + q) + 4) W size` and the weight's `gamma_(7 (p + q) + 4) W`, so
///    the Euclidean point's, after the division, `E_form = (2 gamma_(7 (p + q) + 4) + u)
///    size` (`gamma_(7 (p + q) + 4) size` when polynomial), `size` the net's largest point.
/// 2. **The STEP point**, `O + m (cos u X + sin u Y) + h Z`, `m` and `h` the generator's
///    radial and axial parts (the torus `R + r cos v`, `r sin v`; the sphere `r cos v`,
///    `r sin v`; the cone `r0 + v tan a`, `v`). An angle `x` in degrees goes to radians in
///    two operations of the rounded `PI`: `gamma_3 |x|`; with one ulp of the cosine and sine,
///    each is off by `dc(x) = 2 u + gamma_3 |x|`. Per coordinate (unit axes) the error is at
///    most `gamma_3 (|O| + M + H) + M (gamma_2 + 2 dc(u)) + dm + dh`, `M`, `H` the sizes of
///    `m`, `h` and `dm`, `dh` their errors: the torus `gamma_3 (R + r) + 2 r dc(v)`, the
///    sphere `gamma_1 r + 2 r dc(v)`, the cone `gamma_2 (|r0| + |v t|) + |v| dt` (`dt =
///    (1 + t^2) gamma_3 |a| + 2 u |t|` for the tangent of the half angle `a`); a general
///    surface of revolution rotates its generator's point `G` (a B-spline: item 1's bound of
///    its own net, `E_gen`) about the axis, `gamma_8 (|O| + 3 D) + 2 D dc(u) + E_gen`, `D`
///    the net's reach from `O`. `E_step` is `sqrt 3` times the coordinate bound.
/// 3. **The generator's parameter**: a circle (torus, sphere) inverts its NURBS point by
///    `atan2` about its centre `c`: at its radius `r` the error is that point's (`E_form`)
///    plus `gamma_4 (size + |c|)` and `gamma_4 r |v|` of the angle's own rounding; a line
///    (cone) maps it affinely in 6 operations, `gamma_6 2 (|v0| + |v1|)` along the axis and
///    its slope, times `1 + |t|`; a B-spline generator's parameter is its NURBS's (none).
/// 4. **The sweep's parameter**: the polar converter evaluates its circle's NURBS at the
///    parameter (item 1's bound of that NURBS's own net, `E_polar`) and inverts the point by
///    `atan2` about the circle's centre `c` in its frame: at the circle's radius `rc` the
///    angle is off by `(E_polar + gamma_4 (rc + 2 |c|)) / rc`, plus `gamma_4 |s|` of the
///    angle's own rounding and the degrees' period (`gamma_1 2 pi`), times the STEP point's
///    distance from that axis (the lever). The converter's ends are its domain's, which
///    recognition takes from the form's own end meridians (#3199), so they are the inverted
///    ends to the same rounding.
///
/// A surface of another kind, or a general surface of revolution whose generator is not a
/// B-spline, has no bound here and is not proved.
///
/// # Errors
///
/// Those of the parameter conversion and the evaluations and of the form's knots.
pub fn evaluates_as(k: &Kernel, surface: &Surface, form: &BSplineSurface) -> Result<bool> {
    Ok(evaluation_margin(k, surface, form)?.is_some_and(|m| m <= 1.0))
}

/// [`evaluates_as`]'s largest ratio of distance to bound over the Greville points (infinite
/// for a distance that is not a number); `None` for a surface the bound does not cover.
fn evaluation_margin(k: &Kernel, surface: &Surface, form: &BSplineSurface) -> Result<Option<f64>> {
    let (net, p, q) = euclidean_net(form)?;
    let size = net.iter().flatten().fold(0.0_f64, |a, x| a.max(x.length()));
    let Some(r) = Rounding::of(surface, form.is_rational(), p, q, size, &net)? else {
        return Ok(None);
    };
    let mut worst = 0.0_f64;
    for u in greville(form, true)? {
        for v in greville(form, false)? {
            let uv = Vec2::new(u, v);
            let step_uv = surface.convert_uv_from_nurbs_to_step(k, uv)?;
            let s = surface.evaluate_step_point(k, step_uv)?;
            let f = form.evaluate_point(uv)?;
            let ratio = (s - f).length() / r.at(step_uv, s, f);
            worst = if ratio.is_nan() {
                f64::INFINITY
            } else {
                worst.max(ratio)
            };
        }
    }
    Ok(Some(worst))
}

/// Methods of [`AnalyticSupport`] that need more than its own crate has.
pub trait AnalyticSupportInGeometry9Part2: Sized {
    fn derive(k: &Kernel, kind: SupportKind, form: &BSplineSurface) -> Result<Self>;
    fn derive_revolution(k: &Kernel, form: &BSplineSurface) -> Result<Surface>;
    fn revolution_from_rows(
        k: &Kernel,
        form: &BSplineSurface,
        sweep_along_u: bool,
    ) -> Result<Option<Surface>>;
}

impl AnalyticSupportInGeometry9Part2 for AnalyticSupport {
    /// The analytic surface of kind `kind` a NURBS form is, derived from the form: a
    /// plane from its corners (its scales and domain from the knots); a cylinder, cone,
    /// sphere or torus as the kernel recognises it in the form ([`recognise`]: the
    /// recognisers `CopyAndAddAnalytics` runs), on the form's own frame, sweep, generator
    /// range and swap, so that it is the form's parametrisation, not only its point set.
    /// Cylinders, cones and tori take their numbers from the form's control circles;
    /// recognition supplies their conventions. A rational NURBS represents these surfaces
    /// exactly. [`AnalyticSupport::build`] checks the form against the derived surface.
    ///
    /// # Errors
    ///
    /// `InvalidInput` where the form is not of that kind (a degenerate corner, no surface
    /// of the kind recognised in it); those of the control net and the recognisers.
    fn derive(k: &Kernel, kind: SupportKind, form: &BSplineSurface) -> Result<Self> {
        let not_kind =
            || SolidError::invalid_input(OP_DERIVE, "a support's NURBS form is not of its kind");
        let (net, p, q) = euclidean_net(form)?;
        let (nu, nv) = (net.len(), net.first().map_or(0, Vec::len));
        let corner = |i: usize, j: usize| net.get(i).and_then(|r| r.get(j)).copied();
        if kind == SupportKind::Plane {
            let (Some(p00), Some(pu), Some(pv), Some(puv)) = (
                corner(0, 0),
                corner(nu.saturating_sub(1), 0),
                corner(0, nv.saturating_sub(1)),
                corner(nu.saturating_sub(1), nv.saturating_sub(1)),
            ) else {
                return Err(not_kind());
            };
            let d = form.natural_uv_domain();
            let (du, dv) = (d.max().x - d.min().x, d.max().y - d.min().y);
            let eu = ((pu - p00) + (puv - pv)) * 0.5;
            let ev = ((pv - p00) + (puv - pu)) * 0.5;
            let x = eu * (1.0 / eu.length());
            let ey = ev - x * ev.dot(x);
            let y = ey * (1.0 / ey.length());
            let (su, sv) = (eu.length() / du, ev.dot(y) / dv);
            let p_mid = (p00 + pu + pv + puv) * 0.25;
            let u_mid = 0.5 * (d.min().x + d.max().x);
            let v_mid = 0.5 * (d.min().y + d.max().y);
            let origin = p_mid - x * (u_mid * su) - y * (v_mid * sv);
            let ok = [x, y, origin]
                .iter()
                .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite())
                && su.is_finite()
                && sv.is_finite();
            if !ok {
                return Err(not_kind());
            }
            let placement = Axis2Placement::from_stored(origin, x, y);
            let uv_scale = Vec2::new(su, sv);
            if !plane_matches_form(form, &net, p, q, &placement, uv_scale)? {
                return Err(not_kind());
            }
            return Ok(Self::Plane {
                placement,
                uv_scale,
                domain: d,
            });
        }
        // a surface of revolution: the analytic surface the kernel recognises in the form
        // (on the form's own frame, sweep and generator ranges and swap), of the label's
        // kind; `build` checks it evaluates as the form
        let recognised = recognise(k, kind, form)?
            .as_ref()
            .and_then(Self::of)
            .ok_or_else(not_kind)?;
        match (kind, recognised) {
            // a cylinder's or cone's numbers read off the form's control structure, on the
            // recogniser's conventions; a cylinder the recogniser reads as a cone of an angle
            // of rounding (1e-10 degrees far from the origin) is the cylinder its rows are
            (SupportKind::Cylinder, Self::Cylinder { .. } | Self::Cone { .. }) => {
                Self::revolved_from_rows(recognised, true, &net, form).ok_or_else(not_kind)
            }
            (SupportKind::Cone, Self::Cone { .. }) => {
                Self::revolved_from_rows(recognised, false, &net, form).ok_or_else(not_kind)
            }
            (SupportKind::Torus, Self::Torus { placement, .. }) => {
                // Use a Bezier patch: after knot insertion the first three controls of
                // the whole net need not be an arc's endpoints and tangent intersection.
                let patches = decompose_to_bez(form.gw_nurb().ok_or_else(not_kind)?)?;
                let patch = patches
                    .first()
                    .and_then(|row| row.first())
                    .ok_or_else(not_kind)?;
                let net: Vec<Vec<Vec3>> = patch
                    .rows()
                    .map(|row| {
                        row.iter()
                            .map(|c| {
                                let w = if c.w == NOW { 1.0 } else { c.w };
                                Vec3::new(c.x, c.y, c.z) * (1.0 / w)
                            })
                            .collect()
                    })
                    .collect();
                Self::torus_from_net(placement, &net).ok_or_else(not_kind)
            }
            (kind, other) if other.kind() == kind => Ok(other),
            _ => Err(not_kind()),
        }
    }

    /// Not a support's kind (#2485): the surface of revolution a NURBS form is, its numbers
    /// and conventions read directly off the form's Bezier control structure
    /// ([`Self::revolution_from_rows`]): each degree-2 direction of a rational form is tried
    /// (`u`, then `v`), taking `form` as its NURB before rebuilding the polar converter so
    /// non-canonical sweep knots keep their parametrisation, and certified to evaluate as the
    /// form at the form's own Greville parameters ([`evaluates_as`]), as
    /// [`AnalyticSupport::build`] requires of a support.
    ///
    /// # Errors
    ///
    /// `InvalidInput` where the form is no surface of revolution, has no circular control
    /// row, or is not the derived one's parametrisation; those of the derivation and the
    /// evaluations.
    fn derive_revolution(k: &Kernel, form: &BSplineSurface) -> Result<Surface> {
        use crate::nurbs::b_spline_surface::SurfParamType;
        let not_kind = || {
            SolidError::invalid_input(
                OP_DERIVE,
                "an exact net's NURBS form is not a surface of revolution's parametrisation",
            )
        };
        if !form.is_rational() {
            return Err(not_kind());
        }
        let candidates = [
            (form.degree(SurfParamType::U) == 2).then_some(true),
            (form.degree(SurfParamType::V) == 2).then_some(false),
        ];
        for sweep_along_u in candidates.into_iter().flatten() {
            let candidate = match Self::revolution_from_rows(k, form, sweep_along_u) {
                Ok(Some(surface)) => surface,
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Ok(None) | Err(_) => continue,
            };
            match evaluates_as(k, &candidate, form) {
                Ok(true) => return Ok(candidate),
                Err(
                    e @ (SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }),
                ) => return Err(e),
                Ok(false) | Err(_) => {}
            }
        }
        Err(not_kind())
    }

    /// The surface of revolution `form` is with its sweep running along `u` (`sweep_along_u`)
    /// or `v`, its numbers and conventions read off the form's Bezier control structure rather
    /// than a 3-point `is_arc` fit, as a cylinder's, cone's and torus's are
    /// ([`Self::revolved_from_rows`], [`Self::torus_from_net`], `Torus::of_support`).
    ///
    /// Every control row across the sweep is a circular arc, a generator control point turned
    /// about the axis. Across all sweep spans and generator spans of the form's Bezier
    /// patches, the row with the largest control triangle gives the axis and centre
    /// ([`bezier_arc_circle`]: wide spans project the tangent-leg centre onto the chord's
    /// perpendicular bisector; shallow spans use the chord and middle weight). The x axis
    /// points to the start of the sweep circle on which the surface's polar converter measures
    /// the NURB's angles (`RebuildPolarConverter`: the sweep iso at the generator's start, or
    /// at 0.45 of its range where that one lies on the axis), and the sweep ends at the angle
    /// of that circle's end (disambiguated past half a turn from the sum of its half-span
    /// turns). The generator is the iso curve at the start of the sweep. `form` is installed
    /// as `rev.base` before rebuilding the polar converter so trimmed or non-uniform sweep
    /// knots keep their exact parametrisation. `None` where no row has a triangle, both sweep
    /// isos lie on the axis, or the generator is degenerate.
    ///
    /// # Errors
    ///
    /// Those of the form's control net and Bezier decomposition, its sweep and generator iso
    /// curves and their evaluations,
    /// [`SurfOfRevolution::new`](crate::surface::surf_of_revolution::SurfOfRevolution::new),
    /// and rebuilding the polar converter.
    fn revolution_from_rows(
        k: &Kernel,
        form: &BSplineSurface,
        sweep_along_u: bool,
    ) -> Result<Option<Surface>> {
        use crate::curve::curve::Curve;
        use crate::math::EFF_ZERO;
        use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
        use crate::surface::surf_of_revolution::SurfOfRevolution;
        type WeightedPatch = Vec<Vec<(Vec3, f64)>>;
        let Some(nurb) = form.gw_nurb() else {
            return Ok(None);
        };
        let point_weight = |c: &crate::nurbs::math::CPoint| {
            let w = if c.w == NOW { 1.0 } else { c.w };
            (Vec3::new(c.x, c.y, c.z) * (1.0 / w), w)
        };
        let patches: Vec<Vec<WeightedPatch>> = decompose_to_bez(nurb)?
            .iter()
            .map(|row| {
                row.iter()
                    .map(|patch| {
                        patch
                            .rows()
                            .map(|r| r.iter().map(point_weight).collect())
                            .collect()
                    })
                    .collect()
            })
            .collect();
        let sweep_spans = if sweep_along_u {
            patches.len()
        } else {
            patches.first().map_or(0, Vec::len)
        };
        let generator_spans = if sweep_along_u {
            patches.first().map_or(0, Vec::len)
        } else {
            patches.len()
        };
        let patch = |s: usize, g: usize| -> Option<&Vec<Vec<(Vec3, f64)>>> {
            if sweep_along_u {
                patches.get(s)?.get(g)
            } else {
                patches.get(g)?.get(s)
            }
        };
        // a patch's control point `j` along the sweep of its generator row `r`
        let at = |net: &Vec<Vec<(Vec3, f64)>>, r: usize, j: usize| -> Option<(Vec3, f64)> {
            if sweep_along_u {
                net.get(j)?.get(r).copied()
            } else {
                net.get(r)?.get(j).copied()
            }
        };
        let mut best: Option<(f64, Vec3, Vec3)> = None;
        for s in 0..sweep_spans {
            for g in 0..generator_spans {
                let Some(net) = patch(s, g) else {
                    return Ok(None);
                };
                let rows = if sweep_along_u {
                    net.first().map_or(0, Vec::len)
                } else {
                    net.len()
                };
                for r in 0..rows {
                    let (Some(c0), Some(c1), Some(c2)) =
                        (at(net, r, 0), at(net, r, 1), at(net, r, 2))
                    else {
                        return Ok(None);
                    };
                    let Some((centre, axis, area)) = bezier_arc_circle(c0, c1, c2) else {
                        continue;
                    };
                    if best.as_ref().is_none_or(|b| area > b.0) {
                        best = Some((area, centre, axis));
                    }
                }
            }
        }
        let Some((_, centre, axis)) = best else {
            return Ok(None);
        };
        // the sweep circle the polar converter measures the NURB's angles on
        // (`RebuildPolarConverter`): the sweep iso at the generator's start, or at 0.45 of
        // its range where that one lies on the axis
        let uv = form.natural_uv_domain();
        let sweep_iso = |fraction: f64| -> Result<BSplineCurve> {
            let at = uv.evaluate(fraction, fraction);
            let (param, value) = if sweep_along_u {
                (SurfParamType::V, at.y)
            } else {
                (SurfParamType::U, at.x)
            };
            Ok(form
                .create_iso_parametric_curve(k, param, value, IsoCurveOptions::default())?
                .curve)
        };
        let mut circle = sweep_iso(0.0)?;
        if circle.is_degenerate(k, EFF_ZERO, None)? {
            circle = sweep_iso(0.45)?;
            if circle.is_degenerate(k, EFF_ZERO, None)? {
                return Ok(None);
            }
        }
        let ends = circle.natural_interval();
        let (start, stop) = (
            circle.evaluate_point(ends.min())?,
            circle.evaluate_point(ends.max())?,
        );
        let radial = |p: Vec3| {
            let d = p - centre;
            d - axis * d.dot(axis)
        };
        let Ok(x) = radial(start).unitize() else {
            return Ok(None);
        };
        let y = axis.cross(x);
        // Sum each span's two half-turns (each below 180 degrees) so the endpoint angle
        // below selects the right multiple of 360 degrees for sweeps past half a turn.
        let (knots, _) = circle.knots(None)?;
        let mut approx_sweep = 0.0_f64;
        for pair in knots.windows(2) {
            let &[t0, t1] = pair else {
                continue;
            };
            if t1.partial_cmp(&t0) != Some(core::cmp::Ordering::Greater) {
                continue;
            }
            let Ok(a) = radial(circle.evaluate_point(t0)?).unitize() else {
                return Ok(None);
            };
            let Ok(b) = radial(circle.evaluate_point(0.5 * (t0 + t1))?).unitize() else {
                return Ok(None);
            };
            let Ok(c) = radial(circle.evaluate_point(t1)?).unitize() else {
                return Ok(None);
            };
            let turn = |u: Vec3, v: Vec3| {
                det::atan2(v.dot(axis.cross(u)), v.dot(u))
                    .to_degrees()
                    .max(0.0)
            };
            approx_sweep += turn(a, b) + turn(b, c);
        }
        let end = radial(stop);
        let mut sweep = det::atan2(end.dot(y), end.dot(x)).to_degrees();
        sweep += 360.0 * ((approx_sweep - sweep) / 360.0).round();
        if (approx_sweep - 360.0).abs() < 1e-6 && sweep > 360.0 && sweep <= 360.0 + 1e-9 {
            sweep = 360.0;
        }
        let finite = [centre, x, y]
            .iter()
            .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite());
        if !finite || !sweep.is_finite() || sweep <= 0.0 {
            return Ok(None);
        }
        let (gen_dir, gen_param) = if sweep_along_u {
            (SurfParamType::U, uv.min().x)
        } else {
            (SurfParamType::V, uv.min().y)
        };
        let generator = form
            .create_iso_parametric_curve(k, gen_dir, gen_param, IsoCurveOptions::default())?
            .curve;
        if generator.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(None);
        }
        let gen_ivl = generator.natural_interval();
        let mut rev = SurfOfRevolution::new(
            k,
            Curve::from(generator),
            centre,
            x,
            y,
            Extent2d::from_bounds(0.0, gen_ivl.min(), sweep, gen_ivl.max()),
            !sweep_along_u,
        )?;
        // Install `form` before rebuilding the polar converter so trimmed or non-uniform
        // sweep knots keep `form`'s own parametrisation (as `Torus::on_support` does).
        rev.base = form.copy();
        crate::error::ignore_status(
            rev.rebuild_polar_converter(k, &SurfOfRevolution::own_sweep_iso),
        )?;
        Ok(Some(Surface::from(rev)))
    }
}
