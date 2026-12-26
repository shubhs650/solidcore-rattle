// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::exact` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;

use crate::blend::fillet_exact::class::arc_section_implicit;
use crate::blend::fillet_exact::class::circle_chord_implicit;
use crate::blend::fillet_exact::class::class_surface;
use crate::blend::fillet_exact::class::BlendSpine;
use crate::blend::fillet_exact::class::ClassInputs;
use crate::blend::fillet_exact::class::QuadricKind;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::knots::Side;
use crate::surface::implicit::lies_on;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::implicit::ClassSurface;
use crate::surface::implicit::ExactNetCheck;
use crate::surface::implicit::Implicit;
use crate::surface::implicit::LeaderMap;
use crate::surface::procedural_blend::bead::BeadDefinition;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;
use crate::surface::surface::Surface;

/// Not the fork (#17875): the surface a circle-class chamfer's net is by its own form: its
/// cone, cylinder or plane label, or for a revolution of a line the cone the line through
/// its generator's ends turns on about the revolution's axis, the plane square to it for
/// ends at one height (a generator read back from a record may carry more control points;
/// [`lies_on`] then proves the net on that surface or refuses it). `None` for any other net.
///
/// # Errors
///
/// Those of reading the generator's control points.
pub fn own_chord(net: &Surface) -> Result<Option<Implicit>> {
    use crate::curve::curve::{Curve, CurveKind};
    use crate::surface::surface::SurfaceKind;
    match net.kind() {
        SurfaceKind::Cone(_) | SurfaceKind::Plane(_) => Ok(AnalyticSupport::of(net)
            .as_ref()
            .map(AnalyticSupport::implicit)),
        SurfaceKind::SurfOfRevolution(rev) => {
            let Some(CurveKind::BSpline(line)) = rev.gen_curve().map(Curve::kind) else {
                return Ok(None);
            };
            let (points, _) = line.control_polygon()?;
            let (Some(p0), Some(p1)) = (points.first(), points.last()) else {
                return Ok(None);
            };
            let position = rev.position();
            let (o, axis) = (
                position.origin(),
                position.x_axis().cross(position.y_axis()),
            );
            let Ok(axis) = axis.unitize() else {
                return Ok(None);
            };
            let (h0, h1) = ((*p0 - o).dot(axis), (*p1 - o).dot(axis));
            let rho = |p: Point3, h: f64| (p - o - axis * h).length();
            let (r0, r1) = (rho(*p0, h0), rho(*p1, h1));
            if (h1 - h0).abs() <= EFF_ZERO * (1.0 + r0.max(r1)) {
                return Ok(Some(Implicit::Plane {
                    origin: o + axis * h0,
                    normal: axis,
                }));
            }
            Ok(Some(Implicit::Cone {
                origin: o + axis * h0,
                axis,
                radius: r0,
                tan_angle: (r1 - r0) / (h1 - h0),
            }))
        }
        _ => Ok(None),
    }
}

/// The torus a round of the circle class is: a surface of revolution's, about its
/// placement's axis, of the circle its generating arc is on (the centre of a rational quadratic
/// arc from its first span's control points: the midpoint of the chord pushed away from the
/// middle point by `a^2 / h`, `a` the half chord, `h` the middle point's distance from the
/// chord's midpoint); or a torus label's own. `None` for any other surface.
///
/// # Errors
///
/// Those of reading the arc's control polygon.
pub fn own_torus(net: &Surface) -> Result<Option<Implicit>> {
    use crate::curve::curve::{Curve, CurveKind};
    use crate::surface::surface::SurfaceKind;
    match net.kind() {
        SurfaceKind::Torus(_) => Ok(AnalyticSupport::of(net)
            .as_ref()
            .map(AnalyticSupport::implicit)),
        SurfaceKind::SurfOfRevolution(rev) => {
            let Some(CurveKind::BSpline(arc)) = rev.gen_curve().map(Curve::kind) else {
                return Ok(None);
            };
            let (points, _) = arc.control_polygon()?;
            let [p0, p1, p2, ..] = points.as_slice() else {
                return Ok(None);
            };
            let mid = (*p0 + *p2) * 0.5;
            let (a, h) = ((*p0 - mid).length(), (mid - *p1).length());
            if h.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
                return Ok(None);
            }
            let centre = mid + (mid - *p1) * (a * a / (h * h));
            let position = rev.position();
            let (o, axis) = (
                position.origin(),
                position.x_axis().cross(position.y_axis()),
            );
            let along = (centre - o).dot(axis);
            let across = (centre - o) - axis * along;
            Ok(Some(Implicit::Torus {
                centre: o + axis * along,
                axis,
                major: across.length(),
                minor: (*p0 - centre).length(),
            }))
        }
        _ => Ok(None),
    }
}

/// Not upstream (#10876): the torus `net` is when it is a round of the circle class kept as
/// its definition ([`ExactClass::Circle`], whose net is re-certified on that torus by an
/// identity), as its centre, unit axis, and major and minor radii; `None` for any other
/// surface.
///
/// # Errors
///
/// Those of reading the arc's control polygon.
pub fn circle_round_torus(net: &Surface) -> Result<Option<(Point3, Vec3, f64, f64)>> {
    let circle = matches!(
        net.procedural_blend(),
        Some(crate::surface::procedural_blend::BlendRef::Exact { round, .. })
            if round.class() == ExactClass::Circle
    );
    if !circle {
        return Ok(None);
    }
    Ok(match own_torus(net)? {
        Some(Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        }) => Some((centre, axis, major, minor)),
        _ => None,
    })
}

/// Not upstream (#10876): the torus a surface of revolution of a circular arc (or a torus) is,
/// read off its generating arc's control polygon as the circle class's own check reads it,
/// as its centre, unit axis, and major and minor radii; `None` for any other surface. A
/// reading, not a certificate: the caller proves what it relies on.
///
/// # Errors
///
/// Those of reading the arc's control polygon.
pub fn revolved_circle_torus(net: &Surface) -> Result<Option<(Point3, Vec3, f64, f64)>> {
    Ok(match own_torus(net)? {
        Some(Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        }) => Some((centre, axis, major, minor)),
        _ => None,
    })
}

/// The definition of an exact round: its supports, its ball, its section, its leader and
/// what its class was read with.
#[derive(Debug, Clone)]
pub struct ExactRound {
    /// The class.
    pub class: ExactClass,
    /// The supports S1, S2 the ball rolls on (the faces the class was read off).
    pub supports: [Box<Surface>; 2],
    /// The ball's radius (0 for the chord, whose offsets are its inputs').
    pub radius: f64,
    /// The section's order: 1, the ball's circle; 0, the chord.
    pub order: u32,
    /// A chamfer's sizes (the chord, #2486).
    pub chamfer: Option<ChamferDefinition>,
    /// The order-0 section's sagitta (#15129): the arc's middle off the chord, away from the
    /// edge for a positive one; 0 for the chord. Always 0 for a round.
    pub sagitta: f64,
    /// The leader (the centre line), where the class's construction makes one.
    pub leader: Option<BSplineCurve>,
    /// What the class was read with beside the supports.
    pub inputs: ClassInputs,
    /// How the net's parameter runs along the leader (the identity in u as built; the
    /// net's reversals, reparametrisations and swaps move it).
    pub map: LeaderMap,
}

/// Not upstream (check-once): the content digest ([`crate::geom::content`]) of everything an
/// exact round's definition evaluates: its class, its supports' own digests, its radius,
/// section order, chamfer, sagitta, leader, class inputs and leader map. So the faces of a round
/// a later feature leaves as they were are met as clean by the body check, not tested against
/// the exact round again at every step after it. A support with no digest of its own (another
/// blend) leaves the round with none, as before.
impl crate::geom::content::Content for ExactRound {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            class,
            supports,
            radius,
            order,
            chamfer,
            sagitta,
            leader,
            inputs,
            map,
        } = self;
        d.tag(0xE7AC);
        for support in supports {
            support.as_ref().content(d)?;
        }
        d.f64(*radius);
        d.u64(u64::from(*order));
        d.f64(*sagitta);
        match leader {
            Some(leader) => {
                d.bool(true);
                leader.content(d)?;
            }
            None => d.bool(false),
        }
        // (plain numbers and tags: their derived debug text writes every double so that it
        // reads back exactly)
        let _ = std::fmt::write(d, format_args!("{class:?}|{chamfer:?}|{inputs:?}|{map:?}"));
        Some(())
    }
}

impl ExactRound {

    /// A chamfer's sizes (the chord).
    #[must_use]
    pub const fn chamfer(&self) -> Option<&ChamferDefinition> {
        self.chamfer.as_ref()
    }

    /// The order-0 section bulged to an arc of `sagitta` between the feet (#15129, a weld
    /// bead): the chord's definition with the sagitta beside its sizes. A sagitta of 0 is the
    /// chord.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a definition that is not the chord, and for a sagitta not finite or
    /// past its bound at the chamfer's sizes ([`BeadDefinition::new`]).
    pub fn with_sagitta(mut self, sagitta: f64) -> Result<Self> {
        if sagitta == 0.0 {
            self.sagitta = 0.0;
            return Ok(self);
        }
        let (ExactClass::Chord, Some(chamfer)) = (self.class, self.chamfer) else {
            return Err(SolidError::invalid_input(
                "surface::procedural_blend::exact::ExactRound::with_sagitta",
                "only the chord (order 0) bulges to an arc",
            ));
        };
        BeadDefinition::new(chamfer, sagitta)?;
        self.sagitta = sagitta;
        Ok(self)
    }

    /// The order-0 section's sagitta: 0 for the chord and for every round.
    #[must_use]
    pub const fn sagitta(&self) -> f64 {
        self.sagitta
    }

    /// The class.
    #[must_use]
    pub const fn class(&self) -> ExactClass {
        self.class
    }

    /// `GetSupport(i)`: the surface S1 (0) or S2 (1) the ball rolls on.
    #[must_use]
    pub fn support(&self, i: usize) -> Option<&Surface> {
        self.supports.get(i).map(AsRef::as_ref)
    }

    /// The ball's radius.
    #[must_use]
    pub const fn radius(&self) -> f64 {
        self.radius
    }

    /// The section's order (1: the ball's circle; 0: the chord).
    #[must_use]
    pub const fn order(&self) -> u32 {
        self.order
    }

    /// The leader, where the class's construction makes one.
    #[must_use]
    pub const fn leader(&self) -> Option<&BSplineCurve> {
        self.leader.as_ref()
    }

    /// What the class was read with beside the supports.
    #[must_use]
    pub const fn inputs(&self) -> &ClassInputs {
        &self.inputs
    }

    /// How the net's parameter runs along the leader.
    #[must_use]
    pub const fn leader_map(&self) -> &LeaderMap {
        &self.map
    }

    /// The net's parameter in `u` (or v) became `w'` with `w = alpha + beta w'` (a
    /// reversal or reparametrisation of the net): the leader's map follows.
    pub(crate) fn reparametrize_map(&mut self, u: bool, alpha: f64, beta: f64) {
        self.map.reparametrize(u, alpha, beta);
    }

    /// The net's u and v swapped: the leader's map follows.
    pub(crate) fn swap_map(&mut self) {
        self.map.swap();
    }

    /// The net's certified distance from the definition: 0, the net is S.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        0.0
    }
}
