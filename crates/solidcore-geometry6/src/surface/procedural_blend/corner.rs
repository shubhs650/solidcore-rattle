// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A blend corner's face by its definition (#2488): the corner kinds the blend corner
//! builds ([`crate::blend::blend_corner`]) keep, beside the face's surface (their net), what
//! the surface was built from, with the contract of [`super::ProceduralBlend`] and of
//! [`super::exact::ExactRound`]: the definition, the net's certified distance from it (its
//! bound), re-certification against it, and a plain-data record
//! ([`super::record::CornerRecord`]).
//!
//! Each kind is defined by its construction:
//! - [`BallDefinition`]: the Ball's patch (#2357), its sphere (the corner ball's centre and
//!   radius) bounded by the patch's loop (its three sections), the net a
//!   [`BallPatch`] (bound 0). Re-certified by `IsOnSphere`'s certificate
//!   ([`BallPatch::is_on_sphere`], [`BallPatch::is_curve_on_sphere`] at
//!   [`ON_SPHERE_REL_TOL`]): the net and every curve of the loop on the sphere, decided on
//!   their control nets, and the net's own sphere the definition's.
//! - [`SweptDefinition`]: a Swept turn, the end section of two rounds revolved about the
//!   side edge, an exact torus (bound 0): the common face the rounds meet, the side edge's
//!   line, the balls' centres at the side vertex and their radius. Re-certified by its label
//!   (the net is a torus, its NURBS form on it, [`lies_on`]) and the torus derived from the
//!   definition being the net's, the definition on its common face, to the construction's
//!   tolerance.
//! - [`EndDefinition`]: an End's patch, its support face's surface (or that face's
//!   extension) bounded by the patch's loop (bound 0). Re-certified by the net lying on its
//!   support ([`lies_on`] on the support's analytic surface, or the same NURBS form).
//! - [`SetbackDefinition`]: one of a Setback's 2n fill patches, by the fill's definition
//!   ([`SetbackFill`]): its boundary and cross-boundary derivatives (the rounds at their end
//!   sections, the faces' planes the setback's edges lie on) and the fill rule
//!   ([`crate::blend::blend_setback::fill_hole`] at its order and tolerance). The net is the
//!   rule's patch (bound 0); its certificate is the rule's own: G1 (or G2) to the rounds
//!   and to the other patches exactly in homogeneous coordinates, a G1 fill certified convex,
//!   and the fill within the corner's half-spaces ([`crate::blend::blend_setback::containment_kept`],
//!   certified by the convex hull). Re-certified by running the rule again from the
//!   definition: the fill and its certificates are made anew and the net must be its patch,
//!   number for number.
//! - [`MixedDefinition`]: one of a Mixed corner's two faces, by its rule: the bicubically
//!   blended Coons patch in R^4 (the chamfer's for chamfers) of its four sides and their ribbons
//!   ([`crate::blend::blend_corner::mixed::algebra::coons`]), the sides made from the two
//!   trimmed blends (the trimline and the blend's cross partial along it) and the conic
//!   inflection X-V in T. Its supports are the two blends and T. Re-certified by running
//!   the rule again on the sides (the net within the convex hull's distance of its patch,
//!   held to the construction's tolerance, its bound), the trimline ending on its blend
//!   and the conic lying in T.
//!
//! The corner face stays its own kind ([`crate::surface::surface::SurfaceKind`]: a torus, a
//! plane, a B-spline patch), so every match on that kind still sees it; its definition
//! rides on the surface and [`crate::surface::surface::Surface::procedural_blend`] is the one
//! way to it. Like an exact round's, a corner's definition is a set's: a piece, a copy or an
//! edit of the net's parametrization carries it unchanged; a motion moves it
//! ([`CornerDefinition::transform`]).
//!
//! Not upstream. Deviations: none (no upstream counterpart). No recursion: the supports are
//! kept as surfaces without definitions of their own, walked one level.
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;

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

/// The Ball's definition (#2357): the corner ball's sphere (its centre and radius) and the
/// patch's boundary, its loop's curves (the three sections, the pole left out).
#[derive(Debug, Clone)]
pub struct BallDefinition {
    /// The sphere's centre.
    pub centre: Point3,
    /// The sphere's radius.
    pub radius: f64,
    /// The patch's loop's curves, as NURBS curves.
    pub boundary: Vec<BSplineCurve>,
}

/// A Swept turn's definition: the end section of its two rounds (balls of radius `radius`
/// centred at `centres` at the side vertex) revolved about the side edge's line
/// (`axis_point`, the unit `axis`), the torus about the centres' common foot on the line,
/// its major radius their distance from it, its minor radius the balls'; the rounds' common
/// face, a plane, square to the line and tangent to the tube.
#[derive(Debug, Clone)]
pub struct SweptDefinition {
    /// The face both rounds meet (a plane).
    pub common: Box<Surface>,
    /// A point of the side edge's line.
    pub axis_point: Point3,
    /// The side edge's unit direction.
    pub axis: Vec3,
    /// The two rounds' balls' centres at the side vertex.
    pub centres: [Point3; 2],
    /// The balls' radius.
    pub radius: f64,
    /// The tolerance the construction decided the turn within (the rounds').
    pub tol: f64,
}

/// An End's definition: its support face's surface (the face the round ends on, or its
/// extension) and the patch's boundary, its loop's curves.
#[derive(Debug, Clone)]
pub struct EndDefinition {
    /// The support face's surface.
    pub support: Box<Surface>,
    /// The patch's loop's curves, as NURBS curves.
    pub boundary: Vec<BSplineCurve>,
}

/// A round at a Setback, as the fill reads it ([`Round`]): its surface, its rails'
/// direction, the rail parameter of its end section and the corner's side of it.
#[derive(Debug, Clone)]
pub struct SetbackRound {
    /// Its surface (the round's net, a support of the fill).
    pub surface: Box<Surface>,
    /// Its rails' direction.
    pub along: SurfParamType,
    /// The rail parameter of its end section.
    pub end: f64,
    /// Whether the corner lies at rail parameters above `end`.
    pub corner_above: bool,
}

/// A Setback's fill by its definition: the faces (planes, or beside a curved face the
/// quadrics they are, #2343), the rounds at their end sections,
/// the fill's order, the tolerance it matched them to, the corner's convexity, and the
/// certificate it was built with (the most it stands past a face).
#[derive(Debug, Clone)]
pub struct SetbackFill {
    /// The faces, normals out of the material: planes, or the quadrics they are.
    pub faces: Vec<Face>,
    /// The rounds, in the corner's order.
    pub rounds: Vec<SetbackRound>,
    /// The fill's order (1: G1, 2: G2).
    pub order: usize,
    /// The length the faces and the rounds' ends are matched to.
    pub tol: f64,
    /// Whether the corner's edges are convex.
    pub convex: bool,
    /// The certified containment: the most the fill stands past a face (at most `tol`).
    pub containment: f64,
    /// Whether the fill was built with the convexity certificate (the growth's, #13775):
    /// the refill re-runs the rule at the same certification, so the degree it picks
    /// matches the fill's own.
    pub certified: bool,
    /// The axial spring shifts in face order, or empty for an unshifted fill.
    pub spring_lifts: Vec<f64>,
}

/// One of a Setback's fill patches: the fill's definition (shared by its patches) and the
/// patch's index in it (setback patches `0 .. n`, interior parts `n .. 2 n`).
#[derive(Debug, Clone)]
pub struct SetbackDefinition {
    /// The fill's definition.
    pub fill: Arc<SetbackFill>,
    /// The patch's index.
    pub patch: usize,
}

/// One of a Mixed corner's faces by its rule: the Coons patch of its four sides (`c0`, `c1`,
/// `d0`, `d1`), bicubically blended (or the chamfer's, G0), turned (`u`, `v` swapped)
/// where its normal must leave the material; the two trimmed blends and T, its supports; the
/// trimline's side, the blend it lies on and its uv on it; the conic X-V's side in T.
#[derive(Debug, Clone)]
pub struct MixedDefinition {
    /// The two blends B1 (convex) and B2 (concave).
    pub blends: [Box<Surface>; 2],
    /// T, the plane the blends' rails cross on.
    pub common: Box<Surface>,
    /// The four sides and their ribbons.
    pub sides: Box<[Side; 4]>,
    /// Whether the rule is the chamfer's Coons patch ([`algebra::coons_chamfer`], G0).
    pub bilinear: bool,
    /// Whether the patch is turned.
    pub transposed: bool,
    /// The blend the trimline side lies on (0: B1, 1: B2).
    pub blend: usize,
    /// The trimline's side.
    pub trim_side: usize,
    /// The trimline's uv on its blend.
    pub trim_uv: Crv,
    /// The conic X-V's side, in T.
    pub conic_side: usize,
    /// The tolerance the construction matched its curves to.
    pub tol: f64,
}

/// A tight-corner bridge patch's definition (#17346 / solidcore#2546): a round of radius `R >= r`
/// crossing a same-convexity vertical cylinder of radius `r` (concave pocket corner or convex
/// outer corner) between two planar walls square to the base plane, derived in closed form from
/// its four actual support surfaces (`base`, `cylinder`, `walls`) and represented by the exact
/// `3 x 3` rational biquadratic Bézier patch (bound 0).
#[derive(Debug, Clone)]
pub struct TightCornerDefinition {
    /// The base plane face (floor / top plane `F`).
    pub base: Box<Surface>,
    /// The vertical corner cylinder face `Cr` of radius `r`.
    pub cylinder: Box<Surface>,
    /// The two flanking planar wall faces `[W1, W2]` in `u = 0, u = 1` order.
    pub walls: [Box<Surface>; 2],
    /// The exact geometric specification derived from the supports.
    pub spec: TightCornerSpec,
    /// The tolerance the construction checked the supports and net within.
    pub tol: f64,
}

impl TightCornerDefinition {
    /// The base plane support surface.
    #[must_use]
    pub fn base(&self) -> &Surface {
        &self.base
    }

    /// The vertical corner cylinder support surface.
    #[must_use]
    pub fn cylinder(&self) -> &Surface {
        &self.cylinder
    }

    /// The two flanking planar wall support surfaces `[W1, W2]` in `u = 0, u = 1` order.
    #[must_use]
    pub fn walls(&self) -> [&Surface; 2] {
        [&self.walls[0], &self.walls[1]]
    }

    /// The exact geometric specification.
    #[must_use]
    pub const fn spec(&self) -> TightCornerSpec {
        self.spec
    }

    /// The construction tolerance.
    #[must_use]
    pub const fn tol(&self) -> f64 {
        self.tol
    }
}

/// A blend corner's face's definition.
#[derive(Debug, Clone)]
pub enum CornerDefinition {
    /// The Ball's patch.
    Ball(BallDefinition),
    /// A Swept turn's torus.
    Swept(SweptDefinition),
    /// An End's patch.
    End(EndDefinition),
    /// A Setback's fill patch.
    Setback(SetbackDefinition),
    /// A Mixed corner's face.
    Mixed(MixedDefinition),
    /// A tight-corner bridge patch (#17346 / solidcore#2546).
    TightCorner(TightCornerDefinition),
}

impl BallDefinition {
    /// The sphere's centre.
    #[must_use]
    pub const fn centre(&self) -> Point3 {
        self.centre
    }

    /// The sphere's radius.
    #[must_use]
    pub const fn radius(&self) -> f64 {
        self.radius
    }

    /// The patch's loop's curves.
    #[must_use]
    pub fn boundary(&self) -> &[BSplineCurve] {
        &self.boundary
    }
}

impl SweptDefinition {
    /// The torus the definition gives: its centre (the centres' common foot on the side
    /// edge's line), its major radius (their distance from it) and its minor radius, the
    /// two centres' feet and distances agreeing within the tolerance.
    pub fn torus(&self) -> Option<(Point3, f64)> {
        let [c0, c1] = self.centres;
        let foot = |c: Point3| self.axis_point + self.axis * (c - self.axis_point).dot(self.axis);
        let (f0, f1) = (foot(c0), foot(c1));
        let (r0, r1) = ((c0 - f0).length(), (c1 - f1).length());
        (f0.distance(f1) <= self.tol && (r0 - r1).abs() <= self.tol).then_some((f0, r0))
    }
}

impl SetbackFill {

    /// Keep the cylindrical spring coefficients selected when this fill was built.
    ///
    /// # Errors
    /// A malformed list of lifts or one that would move a non-cylindrical spring.
    pub fn with_spring_lifts(mut self, lifts: Vec<f64>) -> Result<Self> {
        if !valid_spring_lifts(&self.faces, &lifts) {
            return Err(refuse(
                "a setback needs one finite spring lift per face, zero off cylinders",
            ));
        }
        self.spring_lifts = lifts;
        Ok(self)
    }

    /// Whether the definition holds `faces` and `rounds` number for number as the rule
    /// ([`fill_hole_with_spring_lifts`]) reads them: the faces, each round's rail direction,
    /// end, side and NURBS form. The caller supplies the same spring lifts when it creates
    /// the fill and keeps its definition.
    ///
    /// # Errors
    ///
    /// Those of `same_surface`.
    pub fn holds(
        &self,
        faces: &[Face],
        rounds: &[Round<'_>],
        mut same_surface: impl FnMut(&Surface, &Surface) -> Result<bool>,
    ) -> Result<bool> {
        if self.faces.as_slice() != faces || self.rounds.len() != rounds.len() {
            return Ok(false);
        }
        for (own, round) in self.rounds.iter().zip(rounds) {
            if own.along != round.along
                || own.end.to_bits() != round.end.to_bits()
                || own.corner_above != round.corner_above
            {
                return Ok(false);
            }
            if !same_surface(&own.surface, round.surface)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether `fill` is this definition's patches, number for number.
    #[must_use]
    pub fn is_fill(&self, fill: &Fill, patches: &[BSplineSurface]) -> bool {
        fill.patches.len() == patches.len()
            && fill
                .patches
                .iter()
                .zip(patches)
                .all(|(a, b)| same_form(a, b))
    }
}

impl MixedDefinition {
    /// The rule run on the sides: the patch.
    ///
    /// # Errors
    ///
    /// Those of the rule.
    pub fn patch(&self) -> Result<BSplineSurface> {
        let [c0, c1, d0, d1] = &*self.sides;
        let mut srf = if self.bilinear {
            algebra::coons_chamfer(c0, c1, d0, d1, self.tol)?
        } else {
            algebra::coons(c0, c1, d0, d1)?
        };
        if self.transposed {
            srf = algebra::srf_transpose(&srf)?;
        }
        algebra::srf_to_bspline(&srf)
    }

    pub fn side(&self, i: usize) -> Result<&Side> {
        self.sides
            .get(i)
            .ok_or_else(|| refuse("a mixed face has four sides"))
    }

    /// The rigid motion of every homogeneous point and derivative the sides hold:
    /// `(w x, w) -> (R (w x) + w o, w)`.
    pub fn transform(&mut self, rotate_n_move: &Axis2Placement) {
        let o = rotate_n_move.transform_point(Point3::default());
        let map = |q: &mut V4| {
            let r = rotate_n_move.transform_vector(Vec3::new(q[0], q[1], q[2]));
            *q = [r.x + q[3] * o.x, r.y + q[3] * o.y, r.z + q[3] * o.z, q[3]];
        };
        let crv = |c: &mut Crv| {
            for seg in &mut c.seg {
                seg.iter_mut().for_each(map);
            }
        };
        for s in &mut *self.sides {
            crv(&mut s.c);
            crv(&mut s.dir);
            crv(&mut s.t);
            s.dir_val.iter_mut().for_each(map);
            s.dir_der.iter_mut().for_each(map);
            s.dir_k.iter_mut().for_each(map);
        }
    }
}

impl CornerDefinition {

    /// The Ball's definition: the sphere of centre `centre` and radius `radius`, bounded by
    /// `boundary`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a centre not finite, a radius not finite and positive, or an
    /// empty boundary.
    pub fn ball(centre: Point3, radius: f64, boundary: Vec<BSplineCurve>) -> Result<Self> {
        let finite = centre.x.is_finite() && centre.y.is_finite() && centre.z.is_finite();
        if !(finite && radius.is_finite() && radius > 0.0) || boundary.is_empty() {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a ball's sphere has a finite centre and a positive radius, and its patch is bounded",
            ));
        }
        Ok(Self::Ball(BallDefinition {
            centre,
            radius,
            boundary,
        }))
    }

    /// Patch `patch` of the Setback fill `fill`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a patch past the fill's 2 n.
    pub fn setback(fill: Arc<SetbackFill>, patch: usize) -> Result<Self> {
        if patch >= 2 * fill.rounds.len() {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a setback's fill has two patches per round",
            ));
        }
        Ok(Self::Setback(SetbackDefinition { fill, patch }))
    }

    /// The kind.
    #[must_use]
    pub const fn kind(&self) -> CornerKind {
        match self {
            Self::Ball(_) => CornerKind::Ball,
            Self::Swept(_) => CornerKind::Swept,
            Self::End(_) => CornerKind::End,
            Self::Setback(_) => CornerKind::Setback,
            Self::Mixed(_) => CornerKind::Mixed,
            Self::TightCorner(_) => CornerKind::TightCorner,
        }
    }

    /// Whether the net is an analytic surface that is the definition's (an exact kind); a
    /// Setback's patch is the B-spline its rule makes.
    #[must_use]
    pub const fn is_exact(&self) -> bool {
        matches!(
            self,
            Self::Ball(_) | Self::Swept(_) | Self::End(_) | Self::TightCorner(_)
        )
    }

    /// The net's certified distance from the definition: 0 for an exact kind (the net is
    /// the definition's surface); for a Setback's patch, the fill's tolerance, within which
    /// re-certification holds the net to the rule's patch made again (the net is that patch
    /// where it was built; moved or read back, it is within the rounding of making it again).
    #[must_use]
    pub fn bound(&self) -> f64 {
        match self {
            Self::Ball(_) | Self::Swept(_) | Self::End(_) | Self::TightCorner(_) => 0.0,
            Self::Setback(d) => d.fill.tol,
            Self::Mixed(d) => d.tol,
        }
    }

    /// The order the face meets its neighbours to (1: G1, 2: G2).
    #[must_use]
    pub fn order(&self) -> u32 {
        match self {
            Self::Ball(_) | Self::Swept(_) | Self::End(_) | Self::TightCorner(_) => 1,
            Self::Setback(d) => u32::try_from(d.fill.order).unwrap_or(u32::MAX),
            Self::Mixed(d) => u32::from(!d.bilinear),
        }
    }

    /// The `i`-th surface the face is built on: a Swept turn's common face, an End's
    /// support face, a `TightCorner`'s base, cylinder and two flanking walls (a Ball's patch
    /// keeps none: its sphere is its definition).
    #[must_use]
    pub fn support(&self, i: usize) -> Option<&Surface> {
        match (self, i) {
            (Self::Swept(d), 0) => Some(&d.common),
            (Self::End(d), 0) => Some(&d.support),
            (Self::Setback(d), i) => d.fill.rounds.get(i).map(|r| &*r.surface),
            (Self::Mixed(d), 2) => Some(&d.common),
            (Self::Mixed(d), i) => d.blends.get(i).map(|b| &**b),
            (Self::TightCorner(d), 0) => Some(&d.base),
            (Self::TightCorner(d), 1) => Some(&d.cylinder),
            (Self::TightCorner(d), 2) => Some(&d.walls[0]),
            (Self::TightCorner(d), 3) => Some(&d.walls[1]),
            _ => None,
        }
    }

    /// A Swept turn's definition.
    #[must_use]
    pub const fn as_swept(&self) -> Option<&SweptDefinition> {
        match self {
            Self::Swept(d) => Some(d),
            Self::Ball(_)
            | Self::End(_)
            | Self::Setback(_)
            | Self::Mixed(_)
            | Self::TightCorner(_) => None,
        }
    }

    /// The Ball's definition.
    #[must_use]
    pub const fn as_ball(&self) -> Option<&BallDefinition> {
        match self {
            Self::Ball(d) => Some(d),
            Self::Swept(_)
            | Self::End(_)
            | Self::Setback(_)
            | Self::Mixed(_)
            | Self::TightCorner(_) => None,
        }
    }

    /// An End's definition.
    #[must_use]
    pub const fn as_end(&self) -> Option<&EndDefinition> {
        match self {
            Self::End(d) => Some(d),
            Self::Ball(_)
            | Self::Swept(_)
            | Self::Setback(_)
            | Self::Mixed(_)
            | Self::TightCorner(_) => None,
        }
    }

    /// A Setback patch's definition.
    #[must_use]
    pub const fn as_setback(&self) -> Option<&SetbackDefinition> {
        match self {
            Self::Setback(d) => Some(d),
            Self::Ball(_)
            | Self::Swept(_)
            | Self::End(_)
            | Self::Mixed(_)
            | Self::TightCorner(_) => None,
        }
    }

    /// A Mixed face's definition.
    #[must_use]
    pub const fn as_mixed(&self) -> Option<&MixedDefinition> {
        match self {
            Self::Mixed(d) => Some(d),
            Self::Ball(_)
            | Self::Swept(_)
            | Self::End(_)
            | Self::Setback(_)
            | Self::TightCorner(_) => None,
        }
    }

    /// A tight-corner bridge patch's definition.
    #[must_use]
    pub const fn as_tight_corner(&self) -> Option<&TightCornerDefinition> {
        match self {
            Self::TightCorner(d) => Some(d),
            Self::Ball(_) | Self::Swept(_) | Self::End(_) | Self::Setback(_) | Self::Mixed(_) => {
                None
            }
        }
    }
}
