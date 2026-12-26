// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A round whose net is its definition (#2485): a round of an exact class (the cylinder on
//! a straight spine, the section turned about a common axis, a piece of the ball, the
//! rational surface on a conic spine) keeps its exact surface as its net, and beside it
//! the definition it was built from: the two supports the ball rolls on, the ball's
//! radius, the section (the ball's circle, order 1) and its leader. The net is S, so the
//! stored bound is 0, and it is re-certified by an identity, not a distance: the supports
//! classified again give the same class, and the net's NURBS form lies on that class's
//! surface, derived from the supports alone, to the rounding of checking it
//! ([`crate::surface::implicit::check_exact_net`]): an analytic surface, or for a rational
//! spine the canal surface about the round's centre line, which lies on both supports'
//! offsets.
//!
//! The round stays its kind ([`crate::surface::surface::SurfaceKind`]: a cone, surface of
//! revolution, sphere, ball patch, or the rational classes' B-spline), so every match on
//! that kind still sees it; its definition rides on the surface
//! ([`crate::surface::surface::Surface::procedural_blend`] is the one way to it, for every
//! blend face). The definition is a set's, not a parametrisation's: the net
//! reparametrised, reversed, swapped, trimmed or split is still on S, so those edits carry
//! it; a motion moves it with the net ([`ExactRound::transform`]). A rational class's
//! proof pairs the net's spans with its centre line's through a map ([`LeaderMap`]) that
//! the net's reversals, reparametrisations and swaps carry; a piece or a trim keeps it.
//!
//! A chamfer between planes (#2486) is the same: the chord between the feet of a line spine
//! is the plane through them ([`ExactClass::Chord`]), kept as a `Plane` with the chamfer's
//! sizes beside it, its section the chord (order 0). A chamfer round a circle (#17875) is
//! the chord too: the line between the feet turned about the faces' common axis, a cone
//! (to its apex, where a face's offset collapses onto the axis), a cylinder or an annulus,
//! certified as its own surface a stated distance from the class's
//! ([`ExactRound::recertify`]). The order-0 section may bulge: an arc
//! between the feet at a sagitta (#15129, a weld bead), the circular cylinder through the
//! feet's lines, kept with the sagitta beside the sizes; the chord is the arc of sagitta 0.
//!
//! Not upstream. Deviations: none (no upstream counterpart). No recursion: the supports
//! are kept as surfaces without definitions of their own (a support that is an exact
//! round, as a corner ball's rounds are, keeps its definition on its own face), so they
//! are walked one level.
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::exact::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::exact::*;
use crate::methods::*;

use crate::blend::fillet_exact::class::{
    arc_section_implicit, circle_chord_implicit, class_surface, classify_supports, BlendSpine,
    ClassInputs, QuadricKind,
};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::knots::Side;
use crate::surface::implicit::{
    check_exact_net, lies_on, AnalyticSupport, ClassSurface, ExactNetCheck, Implicit, LeaderMap,
};
use crate::surface::procedural_blend::bead::BeadDefinition;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;
use crate::surface::surface::Surface;

/// The class offsets follow the support normals. A chamfer's signed offsets instead
/// follow the normals pointing towards the opposite foot. Recover that side from the
/// two offset planes, independent of the requested sizes and of either plane's UV sense.
fn chord_sizes_match(
    k: &Kernel,
    supports: [&Surface; 2],
    chamfer: ChamferDefinition,
    inputs: &ClassInputs,
) -> Result<bool> {
    let [h0, h1] = inputs.offsets;
    let [a, b] = supports;
    let [uv0, uv1] = inputs.uv;
    let n0 = a
        .evaluate_normal(k, uv0, Side::Left, Side::Left)?
        .unitize()?;
    let n1 = b
        .evaluate_normal(k, uv1, Side::Left, Side::Left)?
        .unitize()?;
    // Foot i is centre - h_i * n_i. Subtract the feet in this local frame so a
    // translation of the part does not change the side decision.
    let chord = n0 * h0 - n1 * h1;
    let directed = [
        if chord.dot(n0) >= 0.0 { h0 } else { -h0 },
        if chord.dot(n1) <= 0.0 { h1 } else { -h1 },
    ];
    Ok(chamfer.matches_offsets(chamfer.offsets()?, directed))
}

/// Methods of [`ExactRound`] that need more than its own crate has.
pub trait ExactRoundInGeometry9: Sized {
    fn create(
        k: &Kernel,
        class: ExactClass,
        supports: [&Surface; 2],
        radius: f64,
        leader: Option<&BSplineCurve>,
        inputs: ClassInputs,
    ) -> Result<Self>;
    fn chord(
        k: &Kernel,
        supports: [&Surface; 2],
        chamfer: ChamferDefinition,
        leader: Option<&BSplineCurve>,
        inputs: ClassInputs,
    ) -> Result<Self>;
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
    fn supports_distance(&self, k: &Kernel, net: &Surface) -> Result<f64>;
    fn circle_chord_distance(
        &self,
        k: &Kernel,
        net: &Surface,
        blend: &crate::blend::fillet_exact::class::ExactBlend,
    ) -> Result<f64>;
}

impl ExactRoundInGeometry9 for ExactRound {
    /// A definition of class `class` on copies of `supports`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a radius not finite and positive; those of copying a support.
    fn create(
        k: &Kernel,
        class: ExactClass,
        supports: [&Surface; 2],
        radius: f64,
        leader: Option<&BSplineCurve>,
        inputs: ClassInputs,
    ) -> Result<Self> {
        if !(radius.is_finite() && radius > 0.0) {
            return Err(SolidError::invalid_input(
                "surface::procedural_blend::exact::ExactRound::create",
                "the ball's radius is finite and positive",
            ));
        }
        // a support that is itself an exact round (a corner ball's rounds) is kept as its
        // surface: its definition is its own face's, so definitions never nest here
        let support = |s: &Surface| -> Result<Box<Surface>> {
            let mut c = s.copy(k)?;
            c.set_exact_round(None);
            Ok(Box::new(c))
        };
        let [a, b] = supports;
        Ok(Self {
            class,
            supports: [support(a)?, support(b)?],
            radius,
            order: 1,
            chamfer: None,
            sagitta: 0.0,
            leader: leader.cloned(),
            inputs,
            map: LeaderMap::default(),
        })
    }

    /// A chamfer, the chord (between planes, #2486; round a circle, #17875), of the sizes
    /// `chamfer`, on copies of `supports`, its offsets the inputs' (their sizes `chamfer`
    /// gives).
    ///
    /// # Errors
    ///
    /// `InvalidInput` where the sizes do not give the inputs' offsets; those of copying a
    /// support.
    fn chord(
        k: &Kernel,
        supports: [&Surface; 2],
        chamfer: ChamferDefinition,
        leader: Option<&BSplineCurve>,
        inputs: ClassInputs,
    ) -> Result<Self> {
        if !chord_sizes_match(k, supports, chamfer, &inputs)? {
            return Err(SolidError::invalid_input(
                "surface::procedural_blend::exact::ExactRound::chord",
                "the chamfer's sizes do not give its offsets",
            ));
        }
        let support = |s: &Surface| -> Result<Box<Surface>> {
            let mut c = s.copy(k)?;
            c.set_exact_round(None);
            Ok(Box::new(c))
        };
        let [a, b] = supports;
        Ok(Self {
            class: ExactClass::Chord,
            supports: [support(a)?, support(b)?],
            radius: 0.0,
            order: 0,
            chamfer: Some(chamfer),
            sagitta: 0.0,
            leader: leader.cloned(),
            inputs,
            map: LeaderMap::default(),
        })
    }

    /// Re-certifies `net` against this definition: the supports classified again are of
    /// this class, and the net lies on the class's surface derived from them
    /// ([`check_exact_net`]). A round of the circle class is certified on its own torus
    /// instead ([`ExactRound::supports_distance`]). Returns the distance proved, 0.
    ///
    /// # Errors
    ///
    /// `InvalidInput` naming what fails: supports of another class, a class with no
    /// surface from them, a net off it; those of reading the supports' quadrics and the
    /// net's NURBS form.
    ///
    /// It proves whatever the kernel's "Certify geometry" setting: a round keeps this definition
    /// only where it is proved, and the proof is an identity on the net's control points, so it
    /// costs little. Taken unproved with the setting off, a net off its surface was kept with a
    /// bound of 0 and no mark, and the first reader that certifies refused the body (T-4533).
    /// Reading a record with the setting off takes the stated bound without this
    /// ([`super::convert::definition_surface`], §4.7).
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        if self.class == ExactClass::Circle {
            self.supports_distance(k, net)?;
            return Ok(0.0);
        }
        let [a, b] = &self.supports;
        let blend = classify_supports(k, [a, b], &self.inputs)?;
        // (#17875) the chord of the circle class: a line turned about the faces' axis
        if self.class == ExactClass::Chord && blend.spine == BlendSpine::Circle {
            self.circle_chord_distance(k, net, &blend)?;
            return Ok(0.0);
        }
        // the chord (#2486): a line spine between planes, of sizes that give its offsets
        let (reclassified, surface) = if self.class == ExactClass::Chord {
            let planes = blend.faces.iter().all(|f| f.kind == QuadricKind::Plane);
            let sized = match self.chamfer {
                Some(c) if planes => chord_sizes_match(k, [a, b], c, &self.inputs)?,
                _ => false,
            };
            let chord = blend.spine == BlendSpine::Line && planes && sized;
            (
                chord.then_some(ExactClass::Chord.name()),
                arc_section_implicit(&blend, self.sagitta).map(ClassSurface::Implicit),
            )
        } else {
            (
                ExactClass::of_spine(blend.spine).map(ExactClass::name),
                class_surface(&blend, self.leader.as_ref(), &self.map),
            )
        };
        check_exact_net(
            k,
            net,
            &ExactNetCheck {
                class: self.class.name(),
                reclassified,
                surface,
            },
        )?;
        Ok(0.0)
    }

    /// A round of the circle class: the torus `net` is ([`own_torus`]: its revolution's
    /// axis and generating circle, or its torus label), proved to hold its form to rounding
    /// ([`lies_on`]),
    /// and how far that torus is from the class's torus derived from the supports
    /// ([`class_surface`]): returned, refused past the tolerance the class was read within.
    ///
    /// The class is read within the body's tolerance. Supports only that close to it (a plane
    /// 1e-13 off square to a cylinder's axis, read from a record) have no torus touching both
    /// exactly, so the round the solver builds, tangent to the supports as they are, is on a
    /// torus of its own. Its definition is that torus, at bound 0, a stated distance from the
    /// supports' class.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for supports of another class or with no torus, a net of no torus, a
    /// net off its torus, or a torus further from the class's than the tolerance; those of
    /// reading the supports' quadrics, the net's NURBS form and [`lies_on`].
    fn supports_distance(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let refused = |why| SolidError::invalid_input(OP_CIRCLE, why);
        let [a, b] = &self.supports;
        let blend = classify_supports(k, [a, b], &self.inputs)?;
        if ExactClass::of_spine(blend.spine) != Some(ExactClass::Circle) {
            return Err(refused(
                "the supports classified again are not of the class the definition names",
            ));
        }
        let Some(ClassSurface::Implicit(Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        })) = class_surface(&blend, self.leader.as_ref(), &self.map)
        else {
            return Err(refused("the supports give the class no torus"));
        };
        let form = crate::blend::fillet_section::station::as_b_spline(k, net)?
            .ok_or_else(|| refused("the net has no NURBS form to check"))?;
        let own = own_torus(net)?.ok_or_else(|| refused("the net is no torus"))?;
        if !lies_on(&form, &own)? {
            return Err(refused("the net is off its own torus"));
        }
        let Implicit::Torus {
            centre: c,
            axis: d,
            major: big_r,
            minor: r,
        } = own
        else {
            return Err(refused("the net's own surface is no torus"));
        };
        // every point of the net's torus moves to the class's torus by at most: the turn of
        // its axis (an angle, over the torus's reach from its centre), the move of its
        // centre, and the change of its radii
        let turn = det::atan2(d.cross(axis).length(), d.dot(axis).abs());
        let distance =
            turn * (big_r + r) + (c - centre).length() + (big_r - major).abs() + (r - minor).abs();
        let within = matches!(
            distance.partial_cmp(&self.inputs.tol),
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
        );
        if !within {
            return Err(refused(
                "the net's torus is further from the class's than the tolerance",
            ));
        }
        Ok(distance)
    }

    /// Not the fork (#17875): a chamfer of the circle class (the chord turned about the
    /// faces' common axis, WR-421): the surface `net` is by its own form ([`own_chord`]: a
    /// cone or cylinder label, a plane, or a revolution of a line), proved to hold that form
    /// to rounding ([`lies_on`]), and how far it is from the class's surface through the
    /// feet ([`circle_chord_implicit`]: a cone, or for feet at one height the plane of the
    /// annulus) over the net. Two cones: the turn of the net's axis over its reach from the
    /// class's axis point (with the turn's second-order move of the heights along the slope),
    /// its axis's distance from the class's, and the larger of the radii's differences at
    /// the net's lowest and highest points along the axis (the radii are linear in the
    /// height, so the difference is largest at an end). Two planes: the turn over the reach
    /// and the distance between them along the class's axis. The extents are the net's
    /// control points' (the net lies in their hull), and the sum is grown by the rounding of
    /// its terms. The net is turned from station points the solver traced, so, as the circle
    /// class's torus ([`ExactRound::supports_distance`]), it is its own surface, a stated
    /// distance from the class's: returned, refused past the tolerance the class was read
    /// within.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for sizes that do not give the offsets, a sagitta, supports with no
    /// surface of the class, a net of no such form or off it, a net and class of different
    /// forms (a cone against a plane) or further apart than the tolerance; those of reading
    /// the net's NURBS form and [`lies_on`].
    fn circle_chord_distance(
        &self,
        k: &Kernel,
        net: &Surface,
        blend: &crate::blend::fillet_exact::class::ExactBlend,
    ) -> Result<f64> {
        let refused = |why| SolidError::invalid_input(OP_CIRCLE_CHORD, why);
        let sized = self
            .chamfer
            .is_some_and(|c| c.holds(self.inputs.offsets.map(f64::abs)));
        if !sized {
            return Err(refused("the chord's sizes do not give its offsets"));
        }
        if self.sagitta != 0.0 {
            return Err(refused("a chord turned about an axis has no sagitta"));
        }
        let class = circle_chord_implicit(blend)
            .ok_or_else(|| refused("the supports give the chord no surface"))?;
        let form = crate::blend::fillet_section::station::as_b_spline(k, net)?
            .ok_or_else(|| refused("the net has no NURBS form to check"))?;
        let own = own_chord(net)?.ok_or_else(|| refused("the net is no cone, plane or annulus"))?;
        if !lies_on(&form, &own)? {
            return Err(refused("the net is off its own surface"));
        }
        // the net's control points (it lies in their hull), homogeneous where rational
        let nurb = form
            .gw_nurb()
            .ok_or_else(|| refused("the net has no NURBS form to check"))?;
        let mut points = Vec::new();
        for c in nurb.cpts().into_iter().flatten() {
            #[allow(clippy::float_cmp)] // the "no weight" marker, as stored
            let w = if c.w == crate::nurbs::math::NOW {
                1.0
            } else {
                c.w
            };
            if !(w.is_finite() && w > 0.0) {
                return Err(refused("the net's weights are not positive"));
            }
            points.push(Vec3::new(c.x, c.y, c.z) * (1.0 / w));
        }
        let distance = match (class, own) {
            (
                Implicit::Cone {
                    origin: o,
                    axis: d,
                    radius: r,
                    tan_angle: t,
                },
                Implicit::Cone {
                    origin: o2,
                    axis: d2,
                    radius: r2,
                    tan_angle: t2,
                },
            ) => {
                let (mut reach, mut low, mut high) = (0.0_f64, f64::INFINITY, f64::NEG_INFINITY);
                for x in &points {
                    reach = reach.max((*x - o).length());
                    let h = (*x - o).dot(d);
                    low = low.min(h);
                    high = high.max(h);
                }
                let sense = d2.dot(d).signum();
                let turn = det::atan2(d2.cross(d).length(), d2.dot(d).abs());
                let shift = o2 - o;
                let apart = (shift - d * shift.dot(d)).length();
                let z0 = shift.dot(d);
                // the radii at height h along the class's axis, the net's taken sign by sign
                // (its implicit squares them), the better of the two signs over both ends
                let gap = |sign: f64| {
                    [low, high]
                        .into_iter()
                        .map(|h| ((r + t * h) - sign * (r2 + t2 * sense * (h - z0))).abs())
                        .fold(0.0_f64, f64::max)
                };
                let scale = reach + r.abs() + r2.abs() + shift.length();
                turn * reach * (1.0 + t2.abs())
                    + apart
                    + gap(1.0).min(gap(-1.0))
                    + 64.0 * f64::EPSILON * scale * (1.0 + t.abs() + t2.abs())
            }
            (
                Implicit::Plane {
                    origin: o,
                    normal: n,
                },
                Implicit::Plane {
                    origin: o2,
                    normal: n2,
                },
            ) => {
                let reach = points
                    .iter()
                    .map(|x| (*x - o).length())
                    .fold(0.0_f64, f64::max);
                let turn = det::atan2(n2.cross(n).length(), n2.dot(n).abs());
                turn * (reach + (o2 - o).length())
                    + (o2 - o).dot(n).abs()
                    + 64.0 * f64::EPSILON * (reach + (o2 - o).length())
            }
            _ => return Err(refused("the net is not of the chord's form")),
        };
        let within = matches!(
            distance.partial_cmp(&self.inputs.tol),
            Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
        );
        if !within {
            return Err(refused(
                "the net is further from the chord's surface than the tolerance",
            ));
        }
        Ok(distance)
    }
}
