// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What a sweep path of lines and arcs is: one line ([`path_as_line`]), arcs about one
//! axis ([`path_as_arc`]), or lines and arcs end to end, each leaving in the direction
//! the one before arrives in ([`path_as_segments`], checked by [`segments_join`]). Each
//! comparison is certified: a quantity within its rounding bound of its tolerance
//! answers [`PathShape::Undecided`].
//!
//! A straight or round path is read on positions, against the path's own gap: every
//! vertex within it of the line from the path's start to its end, or every arc's end
//! within it of the first arc's circle where the run has turned to; so the sweep that
//! follows the reading ends where the path does.
//!
//! Not upstream: SolidCraft's sweep dispatch (`straight`, `circular`, `segmented`), and how
//! its curve sweep reads a closed path and a profile's loops ([`ends_meet`], [`loop_runs`]).
//! Deviations: none (no upstream counterpart). No recursion.

use std::f64::consts::TAU;

use crate::curve::arc::{arcs_on_one_circle, at_angle, ArcDefinition};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    distance, dot, gamma, one_minus_dot, unit, unit_error, unit_error_of, Bounded, Verdict,
};
use crate::geom::vector3d::{Point3, Vec3};

/// The tolerances a path is read with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathTolerances {
    /// How far apart consecutive pieces' ends may be, and how far a straight or round
    /// path's points from the line or circle it is read as.
    pub gap: f64,
    /// How far from 1 the cosine of the turn between the directions of consecutive
    /// segments may be where they join.
    pub turn: f64,
    /// How short a line (or an arc's radius) may be and still count as one.
    pub length: f64,
    /// How far apart a path's ends must be to be open.
    pub closed: f64,
}

/// Which comparison of a path query was left undecided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PathCheck {
    /// A piece starting where the one before ends, to the gap.
    Gap,
    /// A line (or the whole straight path) longer than the length tolerance, or an arc's
    /// radius.
    Length,
    /// A line going forward along the straight path's chord.
    Forward,
    /// A point within the gap of the straight path's chord.
    OffLine,
    /// An arc on the first arc's circle.
    Circle,
    /// An arc's end where the run of arcs has turned to.
    Reached,
    /// A segment leaving in the direction the one before arrives in.
    Turn,
    /// The path's ends apart (an open path).
    Open,
}

/// The first comparison a path query left undecided: its piece (index in the path) and
/// which comparison.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PathDoubt {
    /// The piece's index in the path.
    pub piece: usize,
    /// The comparison.
    pub check: PathCheck,
}

/// What a path is, as a query answers.
#[derive(Debug, Clone, PartialEq)]
pub enum PathShape<T> {
    /// Proved.
    Is(T),
    /// Proved not.
    Not,
    /// A comparison lies within its rounding bound of its tolerance: the first such.
    Undecided(PathDoubt),
}

/// A running answer: `Not` stops, the first undecided comparison is remembered.
pub struct Reading {
    pub doubt: Option<PathDoubt>,
}

impl Reading {
    pub const NEW: Self = Self { doubt: None };

    /// Whether the reading goes on after `v`, piece `piece`'s condition `check`.
    pub fn need(&mut self, v: Verdict, piece: usize, check: PathCheck) -> bool {
        match v {
            Verdict::Yes => true,
            Verdict::No => false,
            Verdict::Undecided => {
                self.doubt.get_or_insert(PathDoubt { piece, check });
                true
            }
        }
    }

    pub fn give<T>(&self, value: T) -> PathShape<T> {
        match self.doubt {
            Some(d) => PathShape::Undecided(d),
            None => PathShape::Is(value),
        }
    }
}

/// The unit direction from `a` to `b` given `|b - a|`, with each component's error:
/// the difference rounds once per component (`gamma_1` of the length), then
/// [`unit`]'s own rounding ([`unit_error_of`]).
pub fn direction(a: Point3, b: Point3, length: f64) -> Option<(Vec3, f64)> {
    Some((unit(b - a)?, unit_error_of(gamma(1) * length, length)))
}

/// The distance of `p` from the line through `a` along the unit `u` (each component
/// within `eu`), certified: `w = p - a` rounds once per component (moving the distance
/// by at most `gamma_1 |w|`), `u`'s error moves `|w x u|` by at most `2 eu |w|`, the
/// cross's two products and difference per component by `4 gamma_2 |w|` over the
/// vector, the length by `gamma_4` of itself.
pub fn off_line(p: Point3, a: Point3, u: Vec3, eu: f64) -> Bounded {
    let w = p - a;
    let value = w.cross(u).length();
    let wl = w.length() * (1.0 + gamma(5));
    Bounded {
        value,
        bound: (gamma(1) + 2.0 * eu + 4.0 * gamma(2)) * wl * (1.0 + gamma(4)) + gamma(4) * value,
    }
}

/// A straight path: its unit direction and its length.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinePath {
    /// The unit direction from the path's start to its end.
    pub direction: Vec3,
    /// The distance from the path's start to its end.
    pub length: f64,
}

/// A path of arcs about one axis: the first's centre, its unit axis and the total turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArcPath {
    /// The first arc's centre.
    pub centre: Point3,
    /// The first arc's unit axis, which the path turns about counter-clockwise.
    pub axis: Vec3,
    /// The sum of the arcs' sweeps (radians).
    pub angle: f64,
}

/// One segment of a path of lines and arcs, from its start point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Segment {
    /// A line from `start` to `end`.
    Line {
        /// Its start.
        start: Point3,
        /// Its end.
        end: Point3,
    },
    /// An arc from `start`, turning `angle` (radians, positive) right-handed about the
    /// `axis` (any length) through `centre`.
    Arc {
        /// Its start.
        start: Point3,
        /// A point of the axis.
        centre: Point3,
        /// The axis.
        axis: Vec3,
        /// The turn.
        angle: f64,
    },
}

/// The rotation by `angle` right-handed about `axis` through `centre`, as a placement
/// ([`Axis2Placement::rotate_about_axis_at_point`]).
#[must_use]
pub fn rotation(centre: Point3, axis: Vec3, angle: f64) -> Axis2Placement {
    let mut r = Axis2Placement::IDENTITY;
    r.rotate_about_axis_at_point(angle, centre, axis);
    r
}

/// The bound on where [`rotation`] carries a point `w` from its centre, against the
/// exact rotation about the exact unit axis: the rotation's entries (the axis made
/// unit, `t a a + c` and `t a a +- s a`, within `7 e + gamma_4`, `e` the
/// [`unit_error`]), made unit twice and re-orthogonalised by two crosses (each doubling
/// it, plus their own rounding), the point's three products and sums (`gamma_4`): the
/// entries within `64 e`, so the point within `3 * 64 e |w|` (`sqrt 3 < 2`, three
/// entries a coordinate), counted as `256 e |w|`; the move to and from the centre
/// rounds once each, `2 gamma_1 (|centre| + |w|)` over the vector.
pub fn rotation_error(centre: Point3, w: f64) -> f64 {
    256.0 * unit_error() * w + 4.0 * gamma(1) * (centre.length() + w)
}

impl Segment {
    /// Where it starts.
    #[must_use]
    pub const fn start(&self) -> Point3 {
        match *self {
            Self::Line { start, .. } | Self::Arc { start, .. } => start,
        }
    }

    /// For an arc, its radius: the distance of its start from its axis.
    fn radius(&self) -> Option<f64> {
        match *self {
            Self::Line { .. } => None,
            Self::Arc {
                start,
                centre,
                axis,
                ..
            } => {
                let k = unit(axis)?;
                let w = start - centre;
                Some((w - k * w.dot(k)).length())
            }
        }
    }

    /// Its length along the path: a line's, an arc's radius times its turn.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an arc whose axis has no length.
    pub fn length(&self) -> Result<f64> {
        match *self {
            Self::Line { start, end } => Ok((end - start).length()),
            Self::Arc { angle, .. } => match self.radius() {
                Some(r) => Ok(r * angle),
                None => Err(SolidError::invalid_input(
                    "curve::path::Segment::length",
                    "an arc whose axis has no length",
                )),
            },
        }
    }

    /// Where it ends, with the bound on its rounding.
    pub fn end(&self) -> (Point3, f64) {
        match *self {
            Self::Line { end, .. } => (end, 0.0),
            Self::Arc {
                start,
                centre,
                axis,
                angle,
            } => (
                rotation(centre, axis, angle).transform_point(start),
                rotation_error(centre, (start - centre).length()),
            ),
        }
    }

    /// The unit direction it leaves its start in and arrives at its end in, each with
    /// its components' error; `None` for a line without a length or an arc without an
    /// axis or a radius.
    fn directions(&self) -> Option<[(Vec3, f64); 2]> {
        match *self {
            Self::Line { start, end } => {
                let d = direction(start, end, (end - start).length())?;
                Some([d, d])
            }
            Self::Arc {
                start,
                centre,
                axis,
                angle,
            } => {
                // The tangent k x (p - c) made unit: p - c rounds once per component,
                // the cross takes the axis's error and its own two roundings.
                let k = unit(axis)?;
                let w = start - centre;
                let c = k.cross(w);
                let wl = w.length() * (1.0 + gamma(5));
                let ec = (2.0 * unit_error() + 2.0 * gamma(1) + gamma(2)) * wl * (1.0 + gamma(2));
                let leaving = (unit(c)?, unit_error_of(ec, c.length()));
                // Arriving: the leaving tangent turned with the arc.
                let turned = rotation(Point3::ZERO, axis, angle).transform_point(leaving.0);
                let arriving = (
                    unit(turned)?,
                    leaving.1 + rotation_error(Point3::ZERO, 1.0) + unit_error(),
                );
                Some([leaving, arriving])
            }
        }
    }
}

/// Whether `segments` make one path: each line longer than `tol.length`; each arc with
/// an axis, a radius longer than `tol.length` and a turn in `(0, 2 pi]` (to a relative
/// `1e-12`); each segment starting within `tol.gap` of where the one before ends, and
/// leaving in the direction it arrives in (`1 - cos` within `tol.turn`). Certified: `Not`
/// at the first condition proved false, `Undecided` (naming it) when one is within its rounding
/// bound of its tolerance.
#[must_use]
pub fn segments_join(segments: &[Segment], tol: &PathTolerances) -> PathShape<()> {
    let mut reading = Reading::NEW;
    if segments.is_empty() {
        return PathShape::Not;
    }
    let mut before: Option<((Point3, f64), (Vec3, f64))> = None;
    for (i, g) in segments.iter().enumerate() {
        let finite = match *g {
            Segment::Line { start, end } => [start, end]
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite()),
            Segment::Arc {
                start,
                centre,
                axis,
                angle,
            } => {
                [start, centre, axis]
                    .iter()
                    .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
                    && angle.is_finite()
            }
        };
        if !finite {
            return PathShape::Not;
        }
        let long = match *g {
            Segment::Line { start, end } => distance(end, start).above(tol.length),
            Segment::Arc {
                start,
                centre,
                angle,
                ..
            } => {
                if !(angle > 0.0 && angle <= TAU * (1.0 + 1e-12)) {
                    return PathShape::Not;
                }
                let Some(r) = g.radius() else {
                    return PathShape::Not;
                };
                // The radius: the difference, the projection's dot and product, the
                // difference and the length, within gamma_9 of |start - centre|, and
                // the unit axis's error (4 e of it).
                Bounded {
                    value: r,
                    bound: (gamma(9) + 4.0 * unit_error()) * (start - centre).length(),
                }
                .above(tol.length)
            }
        };
        if !reading.need(long, i, PathCheck::Length) {
            return PathShape::Not;
        }
        let Some([leaving, arriving]) = g.directions() else {
            return PathShape::Not;
        };
        if let Some(((end, end_bound), (d, ed))) = before {
            let gap = distance(g.start(), end);
            let joined = Bounded {
                value: gap.value,
                bound: gap.bound + end_bound,
            };
            let turn = one_minus_dot(leaving.0, d, leaving.1, ed).at_most(tol.turn);
            let ok = reading.need(joined.at_most(tol.gap), i, PathCheck::Gap)
                && reading.need(turn, i, PathCheck::Turn);
            if !ok {
                return PathShape::Not;
            }
        }
        before = Some((g.end(), arriving));
    }
    reading.give(())
}

/// Whether `segments` make one closed path: they make one path ([`segments_join`]) and
/// the first carries on from the last as each carries on from the one before (starting
/// within `tol.gap` of where it ends, leaving in the direction it arrives in). The
/// undecided check names the closing join by the last segment's index.
#[must_use]
pub fn segments_close(segments: &[Segment], tol: &PathTolerances) -> PathShape<()> {
    let mut reading = Reading::NEW;
    match segments_join(segments, tol) {
        PathShape::Is(()) => {}
        PathShape::Not => return PathShape::Not,
        PathShape::Undecided(d) => reading.doubt = Some(d),
    }
    let (Some(&first), Some(&last)) = (segments.first(), segments.last()) else {
        return PathShape::Not;
    };
    match segments_join(&[last, first], tol) {
        PathShape::Is(()) => {}
        PathShape::Not => return PathShape::Not,
        PathShape::Undecided(d) => {
            let piece = segments.len().saturating_sub(1);
            reading.doubt.get_or_insert(PathDoubt {
                piece,
                check: d.check,
            });
        }
    }
    reading.give(())
}

/// `|(p - c) . n|`, the distance of `p` from the plane through `c` square to the unit `n`
/// (each component within `en`), certified: `p - c` rounds once per component (moving
/// the distance by at most `2 gamma_1 |w|`, `w = p - c`), `n`'s error by `2 en |w|`, the
/// dot's three products and two sums by `gamma_3` of `|w|`.
pub fn off_plane(p: Point3, c: Point3, n: Vec3, en: f64) -> Bounded {
    let w = p - c;
    let value = w.dot(n).abs();
    Bounded {
        value,
        bound: (2.0 * gamma(1) + 2.0 * en + 2.0 * gamma(3)) * w.length() * (1.0 + gamma(5)),
    }
}
