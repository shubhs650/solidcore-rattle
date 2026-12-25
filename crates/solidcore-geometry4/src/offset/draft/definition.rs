// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The draft's definition: the pull, the drafted surface it certifies and how it is rebuilt
//! (`offset::draft`'s module docs). The surface layer names it, so the kernel keeps it; the
//! draft operation is the offset layer's.

use crate::blend::fillet_section::interval::Ivl;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{above, distance, unit, unit_error};
use crate::geom::tol::are_same;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::ControlPointForm;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::surface::implicit::lies_on;
use crate::surface::implicit::Implicit;
use crate::{Result, SolidError};

/// The operation a draft's failures name.
pub const OP: &str = "offset::draft";

pub const OP_RECERTIFY: &str = "offset::draft::DraftDefinition::recertify";

/// The largest departure of |axis · pull| from 1 at which a cone's axis counts as along the
/// pull (the capi's).
pub const AXIS_ALONG_PULL: f64 = 1e-9;

/// The largest |n · pull| at which a plane counts as parallel to the pull (the capi's input
/// threshold, compared as computed).
const PLANE_ACROSS_PULL: f64 = 1e-6;

/// The smallest |pull · neutral normal| (or |axis · neutral normal|) at which the neutral
/// plane crosses the pull (the capi's input threshold, compared as computed).
pub const PULL_ACROSS_PLANE: f64 = 1e-12;

/// How well `1 - (n . N)^2`, the divisor that places a plane's hinge, must be known: its
/// enclosure's width at most this fraction of its lower end. Below it the hinge's point and
/// direction are not known to the rounding the re-certification checks, and the face is
/// refused ([`DraftRefusal::PlaneParallelToNeutral`]): an angle below about 3e-5 radians
/// between the face and the neutral plane.
const HINGE_CONDITION: f64 = 1.0 / 1_048_576.0;

/// A vector of rounded intervals ([`Ivl`]): each component holds the exact value of the
/// expression it was computed by, on the given doubles it started from.
pub type Ivl3 = [Ivl; 3];

/// A given vector as point intervals.
fn ivl3(v: Vec3) -> Ivl3 {
    [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)]
}

fn ivl3_sub(a: Ivl3, b: Ivl3) -> Ivl3 {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [a0 - b0, a1 - b1, a2 - b2]
}

fn ivl3_scaled(a: Ivl3, s: Ivl) -> Ivl3 {
    let [a0, a1, a2] = a;
    [a0 * s, a1 * s, a2 * s]
}

fn ivl3_dot(a: Ivl3, b: Ivl3) -> Ivl {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    a0 * b0 + a1 * b1 + a2 * b2
}

fn ivl3_cross(a: Ivl3, b: Ivl3) -> Ivl3 {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0]
}

/// The sign of the exact value an interval holds: `Some(1.0)` or `Some(-1.0)` when the
/// interval proves it, `None` when it holds 0 (or is not a number).
pub fn proved_sign(x: Ivl) -> Option<f64> {
    if above(x.lo, 0.0) {
        Some(1.0)
    } else if above(0.0, x.hi) {
        Some(-1.0)
    } else {
        None
    }
}

/// A draft: the neutral plane through `neutral_origin` with the unit normal `neutral_normal`,
/// the unit `pull`, and the draft angle in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Draft {
    pub neutral_origin: Point3,
    pub neutral_normal: Vec3,
    pub pull: Vec3,
    /// The draft angle, in radians.
    pub angle: f64,
}

/// Why a face cannot be drafted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DraftRefusal {
    /// The face's surface is neither a plane nor a cone or cylinder, nor straight in one
    /// direction (a sweep, whose drafted wall is [`DraftRefusal::NotExtrusionAlongPull`]'s).
    NotPlaneOrCone,
    /// The face is a plane not parallel to the pull.
    PlaneAcrossPull,
    /// The face is a plane and the pull lies in the neutral plane.
    PullInNeutralPlane,
    /// The face is a plane parallel to the neutral plane, or so near it that its hinge is
    /// not proved to [`HINGE_CONDITION`]: it has no hinge to turn about.
    PlaneParallelToNeutral,
    /// The face is a plane whose hinge makes too small an angle α with the pull for the
    /// draft: no turn about it leaves the face at the draft angle θ to the pull
    /// (|sin θ| > sin α).
    AngleBeyondHinge,
    /// The face is a plane whose hinge runs along the pull: no sense leans it in.
    HingeAlongPull,
    /// The face is a cone or cylinder whose axis does not run along the pull.
    AxisNotAlongPull,
    /// The face is a cone or cylinder whose axis lies in the neutral plane.
    AxisInNeutralPlane,
    /// The face is a cone or cylinder whose sense (towards or away from its axis) is not
    /// proved: its normal is square to the direction away from the axis within rounding, or
    /// its net is not clamped in both directions (the sense is read at the net's corners;
    /// a periodic or unclamped net is refused, not guessed).
    SenseNotProved,
    /// The face is a cone whose radius where its axis crosses the neutral plane is not
    /// positive: the neutral plane is at or past its apex, so there is no hinge circle.
    NeutralPlanePastApex,
    /// The drafted cone would close within the face's span (its radius at a control point
    /// not positive, its slope infinite), or its net could not be edited.
    ConeCloses,
    /// The face's surface is straight in one direction but not swept along the pull from a
    /// section across it: only such a side is drafted as a ruled wall so far (#22809).
    NotExtrusionAlongPull,
    /// The face is swept along the pull and the neutral plane does not run across the pull.
    NeutralNotAcrossPull,
    /// The face is swept along the pull and its drafted wall folds: the draft moves a section
    /// past a centre of its curvature within the wall's span.
    WallFolds,
    /// The face is swept along the pull and its drafted wall is not certified within its
    /// bound (its offset sections not proved regular, or not reached).
    WallNotCertified,
}

impl Draft {
    /// A draft about the plane through `neutral_origin` with normal `neutral_normal`,
    /// pulled along `pull`, by `angle` radians; the directions are made unit.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a direction not finite or not longer than 1e-12, or
    /// an origin or angle not finite.
    pub fn new(
        neutral_origin: Point3,
        neutral_normal: Vec3,
        pull: Vec3,
        angle: f64,
    ) -> Result<Self> {
        let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        let unit = |v: Vec3| {
            unit(v).ok_or_else(|| {
                SolidError::invalid_input(OP, "a direction not finite or not longer than 1e-12")
            })
        };
        let neutral_normal = unit(neutral_normal)?;
        let pull = unit(pull)?;
        if !finite(neutral_origin) || !angle.is_finite() {
            return Err(SolidError::invalid_input(
                OP,
                "neutral origin or angle not finite",
            ));
        }
        Ok(Self {
            neutral_origin,
            neutral_normal,
            pull,
            angle,
        })
    }

    /// The neutral plane's origin.
    #[must_use]
    pub const fn neutral_origin(&self) -> Point3 {
        self.neutral_origin
    }

    /// The neutral plane's unit normal.
    #[must_use]
    pub const fn neutral_normal(&self) -> Vec3 {
        self.neutral_normal
    }

    /// The unit pull.
    #[must_use]
    pub const fn pull(&self) -> Vec3 {
        self.pull
    }

    /// The angle, radians.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.angle
    }

    /// A draft from its stored numbers, bit for bit (a record's): the directions must be
    /// unit to the rounding of making them so. [`unit`] leaves each component within
    /// [`unit_error`] of the exact unit vector's, so the vector within `2 unit_error`
    /// (`sqrt 3 < 2`) of length 1; its computed length is within [`distance`]'s bound of
    /// that; `len - 1` is exact (Sterbenz) and the check's own two roundings are covered by
    /// `1 + gamma_2`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a number not finite or a direction not unit.
    pub fn from_parts(
        neutral_origin: Point3,
        neutral_normal: Vec3,
        pull: Vec3,
        angle: f64,
    ) -> Result<Self> {
        let unit = |v: Vec3| {
            let len = distance(v, Point3::ZERO);
            v.x.is_finite()
                && v.y.is_finite()
                && v.z.is_finite()
                && (len.value - 1.0).abs() <= (2.0 * unit_error() + len.bound) * (1.0 + gamma(2))
        };
        let finite = neutral_origin.x.is_finite()
            && neutral_origin.y.is_finite()
            && neutral_origin.z.is_finite();
        if !(unit(neutral_normal) && unit(pull) && finite && angle.is_finite()) {
            return Err(SolidError::invalid_input(
                OP,
                "a draft's directions are unit and its numbers finite",
            ));
        }
        Ok(Self {
            neutral_origin,
            neutral_normal,
            pull,
            angle,
        })
    }

    /// This draft moved by `rotate_n_move` after the uniform scale `factor`, its directions
    /// made unit as [`Draft::new`] makes them.
    pub fn moved(&self, rotate_n_move: &Axis2Placement, factor: f64) -> Result<Self> {
        let unit = |v: Vec3| {
            unit(v).ok_or_else(|| {
                SolidError::invalid_input(OP, "a moved direction not finite or too short")
            })
        };
        Ok(Self {
            neutral_origin: rotate_n_move.transform_point(self.neutral_origin * factor),
            neutral_normal: unit(rotate_n_move.transform_vector(self.neutral_normal))?,
            pull: unit(rotate_n_move.transform_vector(self.pull))?,
            angle: self.angle,
        })
    }
}

/// A plane's drafted plane: the hinge's point and unit direction, the turn about it that
/// leaves the face at the draft angle to the pull, and the drafted unit normal.
#[derive(Debug, Clone, Copy)]
pub struct PlaneDraft {
    /// A point of the hinge.
    pub hinge: Point3,
    /// The hinge's unit direction.
    pub axis: Vec3,
    /// The turn about the hinge, in radians.
    pub turn: f64,
    pub normal: Vec3,
}

/// The plane through `origin` with outward unit normal `n` drafted by `draft`.
pub fn plane_draft(
    origin: Point3,
    n: Vec3,
    draft: &Draft,
) -> std::result::Result<PlaneDraft, DraftRefusal> {
    let (p, big_n, angle) = (draft.pull, draft.neutral_normal, draft.angle);
    if n.dot(p).abs() > PLANE_ACROSS_PULL {
        return Err(DraftRefusal::PlaneAcrossPull);
    }
    if p.dot(big_n).abs() < PULL_ACROSS_PLANE {
        return Err(DraftRefusal::PullInNeutralPlane);
    }
    // the hinge's direction n x N, and m . N, the divisor that places it (m = N - n (n . N),
    // the neutral normal's part in the face's plane): enclosed in rounded intervals on the
    // given n and N, and refused unless m . N is known to HINGE_CONDITION of itself
    let (ni, big_ni) = (ivl3(n), ivl3(big_n));
    let along_i = ivl3_cross(ni, big_ni);
    let m_i = ivl3_sub(big_ni, ivl3_scaled(ni, ivl3_dot(ni, big_ni)));
    let m_n = ivl3_dot(m_i, big_ni);
    if !above(m_n.lo, 0.0) || above(m_n.hi - m_n.lo, HINGE_CONDITION * m_n.lo) {
        return Err(DraftRefusal::PlaneParallelToNeutral);
    }
    let Some(mut axis) = unit(n.cross(big_n)) else {
        return Err(DraftRefusal::PlaneParallelToNeutral);
    };
    // the side the plane leans to: d x n along the pull, d = (n x N) / |n x N|, so the
    // sign of ((n x N) x n) . p, proved on the same intervals
    let Some(lean) = proved_sign(ivl3_dot(ivl3_cross(along_i, ni), ivl3(p))) else {
        return Err(DraftRefusal::HingeAlongPull);
    };
    if lean < 0.0 {
        axis = -axis;
    }
    // the point of both planes: from the face's plane's origin along m = N - n (n . N),
    // the neutral normal's part in the face's plane
    let m = big_n - n * n.dot(big_n);
    let hinge = origin + m * ((draft.neutral_origin - origin).dot(big_n) / m.dot(big_n));
    if !(hinge.x.is_finite() && hinge.y.is_finite() && hinge.z.is_finite()) {
        return Err(DraftRefusal::PlaneParallelToNeutral);
    }
    // the turn that leaves the face at the draft angle to the pull: sin(turn) sin(alpha) =
    // sin(angle), sin(alpha) = (d x n) . p, positive by the lean's sign
    let lean_dir = axis.cross(n);
    let sin_alpha = lean_dir.dot(p);
    let ratio = det::sin(angle) / sin_alpha;
    if !above(sin_alpha, 0.0) || ratio.is_nan() || above(ratio.abs(), 1.0) {
        return Err(DraftRefusal::AngleBeyondHinge);
    }
    let turn = det::asin(ratio);
    let normal = n * det::cos(turn) + lean_dir * det::sin(turn);
    Ok(PlaneDraft {
        hinge,
        axis,
        turn,
        normal,
    })
}

/// A cone's drafted cone: the hinge circle's centre and its height on the cone, the radius
/// there, the slope along the pull before and after the draft, `sense`, the pull along the
/// cone's axis (1) or against it (−1), and `lean`, the face looking away from the axis (1)
/// or towards it (−1).
#[derive(Debug, Clone, Copy)]
pub struct ConeDraft {
    /// The cone's own unit axis, the way the pull runs (the pull is along it within the
    /// capi's 1e-9; the drafted cone is about the cone's axis, so it stays a cone).
    pub along: Vec3,
    /// The centre of the cone's circle on the neutral plane.
    pub centre: Point3,
    pub v0: f64,
    /// The radius on the neutral plane.
    pub r0: f64,
    /// The slope of the radius along the pull.
    pub slope: f64,
    pub turned: f64,
    pub sense: f64,
    /// Which way the drafted face leans: away from the axis (+1) or towards it (-1).
    pub lean: f64,
}

/// The sign of `r . (S_u x S_v)` on the net `net` of a surface about the axis through
/// `on_axis` along `x_axis x y_axis`, `r` the direction away from the axis: 1 where the
/// surface's normal looks away from its axis, -1 where it looks towards it; `None` where no
/// corner of the net proves it, or two corners disagree.
///
/// The sign is proved, not estimated. At a corner of a net clamped in both directions
/// (end knots of multiplicity degree + 1, the first and last spans not empty) the surface
/// is the corner control point `P_c`, and each first derivative is a positive multiple of
/// `±(P_n - P_c)`, `P_n` the corner's neighbour in that direction (+ at the start of the
/// knots, − at the end), the multiple `p / span · w_n / w_c` (Piegl and Tiller, *The NURBS
/// Book*, 2nd ed., eq. 4.9 and §4.4). With the stored homogeneous points `Pw` and positive
/// weights, `w_c w_n (P_n - P_c) = w_c Pw_n - w_n Pw_c` and `w_c (P_c - O) = Pw_c - w_c O`,
/// and with `z = x_axis x y_axis` unnormalised, `|z|^2 r = |z|^2 d - (d . z) z`: so the
/// sign is that of `|z|^2 (d . N) - (d . z)(z . N)`, `d = Pw_c - w_c O` and
/// `N = a_u x a_v` the two scaled derivatives, a polynomial in the stored numbers. It is
/// evaluated in rounded interval arithmetic ([`Ivl`]), which encloses the exact value, and
/// read only where the enclosure excludes 0. The four corners are tried (a cone's corner at
/// its apex has a zero derivative); the sign of a cone's normal against its radial
/// direction is the same everywhere off the apex, so proved corners agree on a valid net.
///
/// # Errors
///
/// Those of reading the net's knots and control points.
pub fn net_sense(
    net: &BSplineSurface,
    on_axis: Point3,
    x_axis: Vec3,
    y_axis: Vec3,
) -> Result<Option<f64>> {
    // the corner indices and the sign of the first derivative's difference at each end,
    // for a clamped direction with at least two control points
    let ends = |param: SurfParamType| -> Result<Option<[(usize, usize, f64); 2]>> {
        let (knots, mult) = net.knots(param, None)?;
        let clamped = |m: Option<&usize>| m == Some(&(net.degree(param) + 1));
        let spans = match (knots.first(), knots.get(1)) {
            (Some(&a), Some(&b)) => above(b, a),
            _ => false,
        } && match (
            knots.last(),
            knots.len().checked_sub(2).and_then(|i| knots.get(i)),
        ) {
            (Some(&b), Some(&a)) => above(b, a),
            _ => false,
        };
        let last = net.number_control_points(param).checked_sub(1);
        Ok(match last {
            Some(last) if last > 0 && spans && clamped(mult.first()) && clamped(mult.last()) => {
                // `last > 0`: `last - 1` does not wrap
                Some([(0, 1, 1.0), (last, last - 1, -1.0)])
            }
            _ => None,
        })
    };
    let (Some(us), Some(vs)) = (ends(SurfParamType::U)?, ends(SurfParamType::V)?) else {
        return Ok(None);
    };
    let o = ivl3(on_axis);
    let z = ivl3_cross(ivl3(x_axis), ivl3(y_axis));
    let zz = ivl3_dot(z, z);
    let mut proved: Option<f64> = None;
    for (iu, nu, su) in us {
        for (iv, nv, sv) in vs {
            let at = |i: usize, j: usize| -> Result<(Ivl3, Ivl, bool)> {
                let (pw, w) = net.control_point(ControlPointForm::HomogeneousRational, i, j)?;
                Ok((ivl3(pw), Ivl::from(w), above(w, 0.0)))
            };
            let (pc, wc, okc) = at(iu, iv)?;
            let (pu, wu, oku) = at(nu, iv)?;
            let (pv, wv, okv) = at(iu, nv)?;
            if !(okc && oku && okv) {
                return Ok(None);
            }
            let a_u = ivl3_scaled(
                ivl3_sub(ivl3_scaled(pu, wc), ivl3_scaled(pc, wu)),
                Ivl::from(su),
            );
            let a_v = ivl3_scaled(
                ivl3_sub(ivl3_scaled(pv, wc), ivl3_scaled(pc, wv)),
                Ivl::from(sv),
            );
            let n = ivl3_cross(a_u, a_v);
            let d = ivl3_sub(pc, ivl3_scaled(o, wc));
            let value = zz * ivl3_dot(d, n) - ivl3_dot(d, z) * ivl3_dot(z, n);
            match (proved, proved_sign(value)) {
                (Some(was), Some(now)) if was != now => return Ok(None),
                (None, now @ Some(_)) => proved = now,
                _ => {}
            }
        }
    }
    Ok(proved)
}

/// Maps a net edit that fails with an operation failure (`SolidError::is_operation_failure`)
/// to the refusal [`DraftRefusal::ConeCloses`]; any other error is passed on.
pub fn cone_edit<T>(r: Result<T>) -> Result<std::result::Result<T, DraftRefusal>> {
    match r {
        Ok(v) => Ok(Ok(v)),
        Err(e) if e.is_operation_failure() => Ok(Err(DraftRefusal::ConeCloses)),
        Err(e) => Err(e),
    }
}

/// How far past the face's own span along the pull a drafted extrusion's wall is built, as a
/// fraction of that span, at each end: its two rows of rulings stand off the face, so the
/// faces beside it meet the wall inside its net rather than on its edge.
pub const WALL_MARGIN: f64 = 0.125;

/// The source of a drafted extrusion's wall ([`wall_of`]): the face's surface, a surface
/// swept straight along the pull, as its net with the straight direction as v (two columns),
/// continued straight to the wall's two rows.
pub struct Wall {
    /// The source's net continued to `[v_a, v_b]`, its straight direction v.
    pub net: Nurb,
    /// Whether the source's straight direction is its u (the net above is its transpose).
    pub swapped: bool,
    /// The signed distances along the net's normal (`S_u x S_v`) of the two rows'
    /// sections: `-h tan(angle)` outward, `h` a row's height along the pull above the
    /// neutral plane.
    pub d: [f64; 2],
    /// The rounding of continuing the source's rows to the wall's.
    pub rounding: f64,
}

/// The Euclidean point of a control point (its weight divided out).
pub fn euclid(c: CPoint) -> Point3 {
    if c.w == NOW {
        Point3::new(c.x, c.y, c.z)
    } else {
        Point3::new(c.x / c.w, c.y / c.w, c.z / c.w)
    }
}
