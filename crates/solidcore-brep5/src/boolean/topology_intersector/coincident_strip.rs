// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::coincident_strip` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::boolean::topology_intersector::coincident_strip::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::curve::proximity::foot_on;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d, USE_DEFAULT};
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::{object_zone_tol_3d, ClassObject, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::math::gamma;
use crate::surface::normal_cone::{may_have_normal_cones, seam_strip_width};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::topology::face::p2 as face_p2;
use crate::topology::proto_topology::DeclaredContact;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge, Brep, EdgeId};

use super::p1::{can_imprint, ignore_soft, FaceIntersection};

pub const OP_STRIP: &str =
    "boolean::topology_intersector::coincident_strip::crossing_inside_coincident_pair";
pub const OP_STRIP_CONTACTS: &str = "boolean::topology_intersector::coincident_strip::strip_contacts";
pub const OP_SEAM_STRIP: &str = "boolean::topology_intersector::coincident_strip::seam_strip_contacts";

/// An edge definition (or a curve interval of a face pair that becomes one) as the strip
/// test reads it: what it is (`id`: its index), its
/// source objects and their classification types in B-reps 1 and 2, the start and end of its
/// curve over its interval, the points whose convex hull holds the curve there (`None`: no
/// certified hull), and its tolerance.
pub struct Def<O, I> {
    pub id: I,
    pub src: [(PointClassType, Option<O>); 2],
    pub ends: [Point3; 2],
    pub hull: Option<Vec<(Point3, f64)>>,
    pub tol: f64,
}

/// One side of a strip: the offset of its bounding edge from the crossing line, the
/// tolerance within which that edge covers the crossing's length, and how far its ends lie
/// from the offset across the line and along it beyond `end_tol` ([`band_offset`]): a
/// contact at a crossing's end reaches the edge's end there within `end_tol + slack`.
#[derive(Clone, Copy, Debug)]
pub struct Side {
    pub off: Vec3,
    pub end_tol: f64,
    pub slack: f64,
}

impl Side {
    /// How far the side's points at a crossing's end reach from its contact segment.
    fn reach(self) -> f64 {
        (self.end_tol + self.slack) * (1.0 + gamma(1))
    }
}

/// The strip about a crossing: the sides edge-on-face definitions give it, and the two sides
/// that close it when it is bounded on both.
pub struct Strip {
    pub sides: Vec<Side>,
    pub closed: Option<[Side; 2]>,
}

/// Origin and unit normal of a planar face's surface.
#[derive(Clone, Copy)]
pub struct PlanePos {
    pub origin: Point3,
    pub unit_normal: Vec3,
}

impl PlanePos {
    /// The signed distance of `pt` from the plane, and a bound on its rounding: the
    /// difference, the dot product and the normal's own normalisation, each a few
    /// rounded operations on coordinates no larger than `|pt| + |origin|`.
    fn signed_distance(self, pt: Point3) -> (f64, f64) {
        let rounding = gamma(16) * (pt.length() + self.origin.length());
        ((pt - self.origin).dot(self.unit_normal), rounding)
    }

    /// An upper bound of the distance from the plane of the point `q` whose coordinates are
    /// within `e` of it: the difference rounds by `γ_1` and the dot by `γ_3` of `|q - origin|`
    /// per component, the normal is unit within `γ_8` (as `curve::plane_of`).
    pub fn distance_bound(self, q: Point3, e: f64) -> f64 {
        let w = q - self.origin;
        (w.dot(self.unit_normal).abs() * (1.0 + gamma(8))
            + 2.0 * (gamma(1) + gamma(3)) * w.length() * (1.0 + gamma(5))
            + 2.0 * e)
            * (1.0 + gamma(2))
    }
}

/// One edge's hull points, each with the error bound of its coordinates.
pub type Hull = Vec<(Point3, f64)>;

/// How far, in the distance to the other plane, the face's own boundary can be from the hull
/// point `q` of one of its edges (coordinates within `e`): the face is the region of its own
/// plane `own` its trims bound, and the edge's 3D curve lies within the edge's zone
/// tolerance `edge_zone` of them (validity invariant: an edge is within its tolerance of
/// its faces' trims). A boundary point `p` near `q` lies in `own`, so `p - q` has the
/// component `-h` along `own`'s normal (`h` the signed distance of `q` from `own`, with its
/// rounding) and an in-plane part no longer than `edge_zone + e`. The other plane's unit
/// normal has a component of length `sine` in `own`'s plane and one of at most 1 along its
/// normal, so the distance changes by at most `|h| + sine (edge_zone + e)`; with `q`'s own
/// error `e` that is the slack. A grown edge tolerance, or an edge off its face's plane,
/// widens it. NaN propagates (and refuses where it is compared).
pub fn boundary_slack(own: PlanePos, sine: f64, edge_zone: f64, q: Point3, e: f64) -> f64 {
    let (h, h_rounding) = own.signed_distance(q);
    (e + h.abs() + h_rounding + sine * (edge_zone + e)) * (1.0 + gamma(4))
}

/// Whether every hull point of a boundary edge (`hull`, each with the error bound of its
/// coordinates) lies strictly below `tol` in the signed distance `sense · g` from `plane`,
/// with the point's error and the distance's rounding added: the edge lies in the convex
/// hull of these points and `g` is affine in the point, so the edge's points do too. Each
/// point is compared on its own and the comparison is written so that a NaN distance or
/// error refuses (no `f64::max`, which drops a NaN).
pub fn hull_within_band_on_side(hull: &[(Point3, f64)], plane: PlanePos, sense: f64, tol: f64) -> bool {
    hull.iter().all(|&(q, e)| {
        let (g, rounding) = plane.signed_distance(q);
        sense * g + e + rounding < tol
    })
}

/// Whether the face near its edge end `q` (an edge of zone tolerance `edge_zone`, the face
/// on plane `own`) lies strictly above `plane`, and whether strictly below: the signed
/// distance must pass the end's [`boundary_slack`] (with the evaluated point's error,
/// a few units in the last place of `|q|`) and the distance's rounding. NaN counts on
/// neither side.
pub fn beside(own: PlanePos, plane: PlanePos, sine: f64, edge_zone: f64, q: Point3) -> (bool, bool) {
    let (g, rounding) = plane.signed_distance(q);
    let margin = boundary_slack(own, sine, edge_zone, q, gamma(8) * q.length()) + rounding;
    (g > margin, g < -margin)
}

/// The two contacts [`seam_strip_contacts`] declares for the curve `curve` over `ivl`, the
/// intersection of the surfaces `[own, crossing]`, and the seam edge `e` of a face on `own`;
/// none where the strip is not proved.
pub fn seam_strip_ends(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    curve: &Curve,
    ivl: &Extent1d,
    surfaces: [&Surface; 2],
    tol: f64,
) -> Result<Vec<DeclaredContact>> {
    let [own, crossing] = surfaces;
    if !may_have_normal_cones(own, crossing) {
        return Ok(Vec::new());
    }
    let Some(seam) = edge::curve(b, e)? else {
        return Ok(Vec::new());
    };
    let seam_ivl = edge::interval(b, e)?;
    let band = tol + edge::tolerance(b, e)?.min(b.tolerance());
    let ends = [
        curve.evaluate_point(k, ivl.min())?,
        curve.evaluate_point(k, ivl.max())?,
    ];
    let mut feet = [0.0; 2];
    for (foot, end) in feet.iter_mut().zip(ends) {
        let Some((s, _)) = foot_on(k, seam, &seam_ivl, end)? else {
            return Ok(Vec::new());
        };
        *foot = s;
    }
    let [s0, s1] = feet;
    let (lo, hi) = (s0.min(s1), s0.max(s1));
    let ordered = lo < hi;
    if !ordered {
        return Ok(Vec::new());
    }
    let piece = Extent1d::from_min_max(lo, hi);
    let Some(width) = seam_strip_width(k, curve, ivl, own, crossing, seam, &piece, band)? else {
        return Ok(Vec::new());
    };
    let mut contacts = Vec::new();
    for (end, s) in ends.into_iter().zip(feet) {
        let on = seam.evaluate_point(k, s)?;
        let gap = end.distance(on) + gamma(8) * (end.length() + on.length());
        let within = gap <= width;
        if !within {
            return Ok(Vec::new());
        }
        contacts.push(DeclaredContact {
            a: end,
            b: on,
            radius: band,
        });
    }
    if !curve.proved_together(k, ivl, seam, &piece, width, &[])? {
        return Ok(Vec::new());
    }
    Ok(contacts)
}

impl Strip {
    /// The contacts at the crossing's end `end`: the segment across the strip between its
    /// two closing sides, or the half strip to each side when it is not closed, each
    /// reaching its sides' ends there ([`Side::reach`]).
    pub fn contacts_at(&self, end: Point3) -> Vec<DeclaredContact> {
        if let Some([a, b]) = self.closed {
            return vec![DeclaredContact {
                a: end + a.off,
                b: end + b.off,
                radius: a.reach().max(b.reach()),
            }];
        }
        self.sides
            .iter()
            .map(|side| DeclaredContact {
                a: end,
                b: end + side.off,
                radius: side.reach(),
            })
            .collect()
    }
}

/// Whether no side of `all` lies between `side` and the crossing: none on its side of the
/// line (offsets at an acute angle) nearer the line. A strip ends at its innermost side;
/// one farther out bounds nothing beside the crossing.
pub fn is_innermost(side: &Side, all: &[Side]) -> bool {
    let reach = side.off.length();
    !all.iter()
        .any(|t| t.off.dot(side.off) > 0.0 && t.off.length() < reach)
}

/// The two sides that close the strip: an innermost side of `first` and one of `other` on
/// opposite sides of the crossing, innermost among `first`, `other` and `between` (sides
/// that cannot close the strip with these but still lie between, or not); `None` where no
/// such pair is innermost.
pub fn closing_pair(first: &[Side], other: &[Side], between: &[Side]) -> Option<[Side; 2]> {
    let all: Vec<Side> = first.iter().chain(other).chain(between).copied().collect();
    first
        .iter()
        .filter(|a| is_innermost(a, &all))
        .find_map(|&a| {
            other
                .iter()
                .filter(|b| is_innermost(b, &all))
                .find(|b| a.off.dot(b.off) < 0.0)
                .map(|&b| [a, b])
        })
}

/// The offset from the crossing line (through `p0` along unit `dir`, `len` long) of the
/// curve with ends `[q0, q1]` and certified hull `hull` (points with the error bounds of
/// their coordinates), when every point of the curve lies within `tol` of the offset of the
/// ends' midpoint (an enclosure over `hull`, [`offset_bound`]), the ends' offsets are within
/// `tol` of each other, the curve covers `[0, len]` within `end_tol` and lies farther from
/// the line than `tol`; else `None`. With it, how far the ends may lie beyond what
/// `end_tol` accepts: across the line, their distance from the offset ([`offset_bound`] of
/// each end, its evaluation error a few units in the last place of its coordinates), and
/// along it, the rounding of their positions along the line (`γ_8` of their distance from
/// `p0` and `len`). An end the test accepts at the extreme, `end_tol` along and that far
/// across, lies within `end_tol` plus that slack of the offset at the crossing's end.
pub fn band_offset(
    p0: Point3,
    dir: Vec3,
    len: f64,
    [q0, q1]: [Point3; 2],
    hull: &[(Point3, f64)],
    tol: f64,
    end_tol: f64,
) -> Option<(Vec3, f64)> {
    let (s0, s1) = ((q0 - p0).dot(dir), (q1 - p0).dot(dir));
    let r0 = (q0 - p0) - dir * s0;
    let r1 = (q1 - p0) - dir * s1;
    let off = (r0 + r1) / 2.0;
    let parallel = (r0 - r1).length() <= tol
        && hull
            .iter()
            .all(|&(q, e)| offset_bound(p0, dir, off, q, e) <= tol);
    let covers = s0.min(s1) <= end_tol && s0.max(s1) >= len - end_tol;
    if !(parallel && covers && off.length() > tol) {
        return None;
    }
    let across = |q: Point3| offset_bound(p0, dir, off, q, gamma(8) * q.length());
    let along = gamma(8) * ((q0 - p0).length().max((q1 - p0).length()) + len);
    let slack = (across(q0).max(across(q1)) + along) * (1.0 + gamma(2));
    (!slack.is_nan()).then_some((off, slack))
}

/// An upper bound of `|r(q) - off|`, with `r(q) = (q - p0) - dir ((q - p0) . dir)` the
/// offset of `q` from the line through `p0` along `dir` (unit within rounding), for the
/// point `q` whose coordinates are within `e` of it. `r` is affine in `q` and the norm is
/// convex, so the bound over the points of a convex hull bounds it over the hull. Rounding:
/// the difference `w` rounds by `γ_1 |w|`, the dot by `γ_3 |w|`, the product and the
/// subtraction by `γ_2 |w|` more; a coordinate error `e` moves `r` by at most `2 √3 e`; the
/// final norm rounds by `γ_4`. `NaN` propagates, so a caller comparing with `<=` refuses it.
pub fn offset_bound(p0: Point3, dir: Vec3, off: Vec3, q: Point3, e: f64) -> f64 {
    let w = q - p0;
    let r = w - dir * w.dot(dir);
    ((r - off).length() + 4.0 * gamma(8) * w.length() + 4.0 * e) * (1.0 + gamma(4))
}
