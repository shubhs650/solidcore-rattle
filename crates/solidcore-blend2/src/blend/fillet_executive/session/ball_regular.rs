// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::ball_regular` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::HashMap;

use crate::blend::fillet_exact::CollapsedBallZone;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p1::SeamDomain;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{edge, Brep, EdgeId};

pub const OP: &str = "blend::fillet_executive::session::ball_regular";

/// The caller's solver without an offset surface it reads
/// ([`SolverFailure::OffsetSurfaceMissing`]): the solver is the caller's, passed in through
/// the public entry points, so its state is the caller's input. Status
/// `SM_ERR_NULL_POINTER`, the fork's `NER`, as the phrase cause it replaces had.
pub fn offset_surface_missing() -> SolidError {
    Failure::new(
        OP,
        BlendFailure::Solver(SolverFailure::OffsetSurfaceMissing),
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}

/// A reviewed defect: [`judge_ball_at`] reads an offset surface of the solver after checking
/// both are there, and nothing between removes one (status `SM_ERR_NULL_POINTER`, the fork's
/// `NER`, as the phrase cause it replaces had).
pub fn surfaces_checked() -> SolidError {
    Failure::new(
        OP,
        BlendFailure::Defect {
            why: "both offset surfaces of the solver are checked present before the station reads one, and setting its offsets removes none",
        },
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}

/// `lSteps`: the sections along the edge.
pub const STEPS: usize = 32;

/// `lBisections`: the bisection (and half the golden-section) steps.
pub const BISECTIONS: usize = 40;

/// Not the fork's: how far below a constant ball's least limit found so far (relative) a
/// section, or the stretch about the least one, is first tried at. A section whose ball of
/// that radius is regular has its limit bisected only between there and the least (a few
/// solves); the least itself is bisected in full once per solver. Where the stretch about the
/// least holds at that radius, that radius is the size named: the largest one shown regular at
/// every section tried, never a bisection's upper end or a probe that was not tried. Some 450
/// rounding units: above the noise of a section's solves (a ball a few units over a face's own
/// radius can read as regular), far below any tolerance a size is read to.
pub const LIMIT_SLACK: f64 = 1.0e-13;

/// Not the fork's: the relative width the bisection of a section's limit within
/// [`LIMIT_SLACK`] of the least stops at, a sixteenth of what the [`BISECTIONS`] halvings of a
/// whole limit's bracket end at.
pub const RESOLUTION: f64 = 1.0 / (1u64 << (BISECTIONS + 4)) as f64;

/// Not the fork's: how closely (relative) the two sections of a regular solver's margin search
/// agree once that search has found the margin's least to its rounding.
pub const MARGIN_SETTLED: f64 = 1.0e-10;

/// Not the fork's: the sections the stretch about the failing section is tried at, a ball of
/// the least limit less [`LIMIT_SLACK`], before its golden-section search.
pub const REFINE_PROBES: usize = 16;

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The first check of a station that fails (`SmBallStation::SM_BS_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BallCheck {
    /// `SM_BS_UNJUDGED`: not judged (a pole, a section not found, contacts that meet).
    #[default]
    Unjudged,
    /// `SM_BS_REGULAR`: every check passes.
    Regular,
    /// `SM_BS_NOT_ENCLOSED`: a face curves tighter than the ball (`1 - r k < 0`).
    NotEnclosed,
    /// `SM_BS_REGRESSIVE`: a point of the section is not progressive (`f_tt <= 0`).
    Regressive,
    /// Not the fork's (#16768): no section of the ball is found at any station along the
    /// edge, and one of its faces is as wide as the ball by its definition, its offset by the
    /// ball collapsed
    /// ([`ball_as_wide_as_a_face_along_the_edge`](crate::blend::fillet_exact::ball_as_wide_as_a_face_along_the_edge)).
    Collapsed,
    /// Not the fork's (#16768): as [`BallCheck::Collapsed`], but sections of the ball are
    /// found at some stations, none of them judged (a singular face jet, contacts that meet):
    /// the face's offset collapses all the same, by its definition.
    CollapsedUnjudged,
}

/// `SmBallStation`: the rolling ball's local regularity at a station of a blend.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallStation {
    /// `m_lCheck`: the first check that fails, or [`BallCheck::Regular`].
    pub check: BallCheck,
    /// `m_dRadius`: the ball's radius there.
    pub radius: f64,
    /// `m_dEnclosed`: the least over the two faces of `1 - r k` (`BIG_DOUBLE`: not judged).
    pub enclosed: f64,
    /// `m_dProgress`: the least of `f_tt / |c'|^2` over the section's points.
    pub progress: f64,
    /// `m_dWorks`: the radius that works.
    pub works: f64,
    /// `m_dFits`: the least over the faces of `1 / k`.
    pub fits: f64,
    /// `m_bLaw`: the radius follows a law along the edge.
    pub law: bool,
    /// `m_bBall`: one ball rolls on both faces (`false`: unequal offsets, check 1 only).
    pub ball: bool,
}

impl Default for BallStation {
    fn default() -> Self {
        Self {
            check: BallCheck::Unjudged,
            radius: 0.0,
            enclosed: BIG_DOUBLE,
            progress: BIG_DOUBLE,
            works: 0.0,
            fits: BIG_DOUBLE,
            law: false,
            ball: true,
        }
    }
}

/// `GetBallLaw`'s outputs: whether one ball rolls on both faces, whether its radius
/// follows a law along the edge, `r, r', r''` and, on the edge, `C, C', C'', C'''`.
#[derive(Debug, Clone, Copy)]
pub struct BallLaw {
    /// `rbBall`.
    pub ball: bool,
    /// `rbOnEdge`.
    pub on_edge: bool,
    /// `adR`.
    pub r: [f64; 3],
    /// `asC`.
    pub c: [Vec3; 4],
}

/// A face's surface, its normal's derivatives and its fundamental forms at a contact
/// (`sm_FaceJet`), the normal toward the ball.
#[derive(Debug, Clone, Copy)]
pub struct FaceJet {
    pub s: Vec3,
    pub su: Vec3,
    pub sv: Vec3,
    pub suu: Vec3,
    pub suv: Vec3,
    pub svv: Vec3,
    pub n: Vec3,
    pub nu: Vec3,
    pub nv: Vec3,
    pub nuu: Vec3,
    pub nuv: Vec3,
    pub nvv: Vec3,
    pub e: f64,
    pub f: f64,
    pub g: f64,
    pub l: f64,
    pub m: f64,
    pub nn: f64,
    /// The jet of an edge support: its base is singular across the fan, so the curvature
    /// toward the centre is the curve's ([`edge_curvature_toward_ball`]).
    pub edge: bool,
}

/// `D[i][j]` of an evaluation, `Vec3::UNDEF` where it is missing.
fn d_at(d: &[Vec<Vec3>], i: usize, j: usize) -> Vec3 {
    d.get(i)
        .and_then(|row| row.get(j))
        .copied()
        .unwrap_or(Vec3::UNDEF)
}

/// `sm_FaceJetAt`: the face's jet at `uv` with its normal toward `centre`; `None` at a
/// pole (`Su x Sv = 0`).
fn face_jet_at(k: &Kernel, surface: &Surface, uv: Point2, centre: Vec3) -> Result<Option<FaceJet>> {
    // Evaluate with three derivatives each way, upper half
    let flags = EvaluateFlags {
        u_side: Side::Left,
        v_side: Side::Left,
        only_upper_half: true,
        non_zero_tangents: false,
    };
    let d = surface.evaluate(k, uv, 3, 3, flags)?;
    let s = d_at(&d, 0, 0);
    let sv = d_at(&d, 0, 1);
    let svv = d_at(&d, 0, 2);
    let su = d_at(&d, 1, 0);
    let suv = d_at(&d, 1, 1);
    let suu = d_at(&d, 2, 0);
    let s_vvv = d_at(&d, 0, 3);
    let s_uvv = d_at(&d, 1, 2);
    let s_uuv = d_at(&d, 2, 1);
    let s_uuu = d_at(&d, 3, 0);

    let m = su.cross(sv);
    let dl = m.length();
    if !(dl > EFF_ZERO * su.length() * sv.length()) || !(dl > 0.0) {
        return Ok(None);
    }
    let mu = suu.cross(sv) + su.cross(suv);
    let mv = suv.cross(sv) + su.cross(svv);
    let muu = s_uuu.cross(sv) + 2.0 * suu.cross(suv) + su.cross(s_uuv);
    let muv = s_uuv.cross(sv) + suu.cross(svv) + su.cross(s_uvv);
    let mvv = s_uvv.cross(sv) + 2.0 * suv.cross(svv) + su.cross(s_vvv);

    let n = m / dl;
    let dlu = n.dot(mu);
    let dlv = n.dot(mv);
    let nu = (mu - n * dlu) / dl;
    let nv = (mv - n * dlv) / dl;
    let dluu = nu.dot(mu) + n.dot(muu);
    let dluv = nv.dot(mu) + n.dot(muv);
    let dlvv = nv.dot(mv) + n.dot(mvv);
    let nuu = (muu - nu * (2.0 * dlu) - n * dluu) / dl;
    let nuv = (muv - nu * dlv - nv * dlu - n * dluv) / dl;
    let nvv = (mvv - nv * (2.0 * dlv) - n * dlvv) / dl;

    let side = if n.dot(centre - s) < 0.0 { -1.0 } else { 1.0 };
    let n = n * side;
    Ok(Some(FaceJet {
        s,
        su,
        sv,
        suu,
        suv,
        svv,
        n,
        nu: nu * side,
        nv: nv * side,
        nuu: nuu * side,
        nuv: nuv * side,
        nvv: nvv * side,
        e: su.dot(su),
        f: su.dot(sv),
        g: sv.dot(sv),
        l: suu.dot(n),
        m: suv.dot(n),
        nn: svv.dot(n),
        edge: false,
    }))
}

/// The jet of `surface` at `uv` for the ball `centre`: [`face_jet_at`], or for an edge support
/// (`onto_edge`: an offset over a base singular across the fan, so no jet at its pole) the pipe's
/// jet moved in onto the edge. The pipe's point at `uv` is the centre, so its normal points from
/// the edge to the centre whatever the offset's sign.
pub fn support_jet(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    centre: Vec3,
    onto_edge: bool,
) -> Result<Option<FaceJet>> {
    let SurfaceKind::OffsetSurface(off) = surface.kind() else {
        return face_jet_at(k, surface, uv, centre);
    };
    if !onto_edge {
        return face_jet_at(k, surface, uv, centre);
    }
    let foot = surface.evaluate_point(k, uv)?;
    let Some(p) = face_jet_at(k, off.base_surface(), uv, centre * 2.0 - foot)? else {
        return Ok(None);
    };
    let d = off.offset_distance().abs();
    let su = p.su - p.nu * d;
    let sv = p.sv - p.nv * d;
    let suu = p.suu - p.nuu * d;
    let suv = p.suv - p.nuv * d;
    let svv = p.svv - p.nvv * d;
    let n = p.n;
    Ok(Some(FaceJet {
        s: p.s - n * d,
        su,
        sv,
        suu,
        suv,
        svv,
        n,
        nu: p.nu,
        nv: p.nv,
        nuu: p.nuu,
        nuv: p.nuv,
        nvv: p.nvv,
        e: su.dot(su),
        f: su.dot(sv),
        g: sv.dot(sv),
        l: suu.dot(n),
        m: suv.dot(n),
        nn: svv.dot(n),
        edge: true,
    }))
}

/// The curvature toward the centre of an edge jet along its curve: `sv` vanishes there, so
/// [`largest_curvature_toward_ball`] would divide by zero.
pub fn edge_curvature_toward_ball(j: &FaceJet) -> f64 {
    if j.e >= j.g {
        j.l / j.e
    } else {
        j.nn / j.g
    }
}

/// `sm_LargestCurvatureTowardBall`: the largest root `k` of
/// `(L - k E)(N - k G) - (M - k F)^2 = 0`.
pub fn largest_curvature_toward_ball(j: &FaceJet) -> f64 {
    let a = j.l * j.nn - j.m * j.m;
    let b = j.e * j.nn + j.g * j.l - 2.0 * j.f * j.m;
    let c = j.e * j.g - j.f * j.f;
    let disc = b * b - 4.0 * a * c;
    (b + (if disc > 0.0 { disc } else { 0.0 }).sqrt()) / (2.0 * c)
}

/// `sm_Solve4`: `A x = b` by Gaussian elimination with partial pivoting; `None` where `A`
/// is singular to working precision (its determinant over Hadamard's bound at most
/// `SM_EFF_ZERO`).
pub fn solve4(a: &[[f64; 4]; 4], b: &[f64; 4]) -> Option<[f64; 4]> {
    let mut hadamard = 1.0;
    for j in 0..4 {
        let mut col = 0.0;
        for row in a {
            let v = row.get(j).copied().unwrap_or(0.0);
            col += v * v;
        }
        hadamard *= f64::sqrt(col);
    }
    let mut mm = [[0.0_f64; 5]; 4];
    for ((dst, src), &bi) in mm.iter_mut().zip(a).zip(b) {
        for (d, s) in dst.iter_mut().zip(src) {
            *d = *s;
        }
        if let Some(last) = dst.get_mut(4) {
            *last = bi;
        }
    }
    let at = |mm: &[[f64; 5]; 4], i: usize, j: usize| -> f64 {
        mm.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0)
    };
    let mut det = 1.0;
    for kk in 0..4 {
        let mut pivot = kk;
        for i in kk + 1..4 {
            if at(&mm, i, kk).abs() > at(&mm, pivot, kk).abs() {
                pivot = i;
            }
        }
        if pivot != kk {
            mm.swap(kk, pivot);
            det = -det;
        }
        let diag = at(&mm, kk, kk);
        det *= diag;
        if diag == 0.0 {
            break;
        }
        let pivot_row = mm.get(kk).copied().unwrap_or([0.0; 5]);
        for row in mm.iter_mut().skip(kk + 1) {
            let f = row.get(kk).copied().unwrap_or(0.0) / diag;
            for (j, v) in row.iter_mut().enumerate().skip(kk) {
                *v -= f * pivot_row.get(j).copied().unwrap_or(0.0);
            }
        }
    }
    let singular = !(hadamard > 0.0) || !(det.abs() > EFF_ZERO * hadamard);
    if singular {
        return None;
    }
    let mut x = [0.0_f64; 4];
    for i in (0..4).rev() {
        let mut d = at(&mm, i, 4);
        for j in i + 1..4 {
            d -= at(&mm, i, j) * x.get(j).copied().unwrap_or(0.0);
        }
        if let Some(xi) = x.get_mut(i) {
            *xi = d / at(&mm, i, i);
        }
    }
    Some(x)
}

/// The seeds of one scan of a solver's edge ([`ball_is_regular_scan`]): [`seed_guesses`]'s
/// answer for each edge point and pair of domains it was asked for. The scan asks again at one
/// point for each radius it tries there (a limit's bisection: some 40 radii), and the answer
/// does not depend on the radius: the edge's point and the faces' base surfaces are the
/// solver's own whatever its ball's radius, and the domains the drops run on, which may, are
/// part of the key. A drop on a free-form face is a global solve, most of such a scan's time
/// (`every-fillet-after-fillet-curvature-front-then-side-r3`: 95% of its seeds asked again).
/// Kept only for the scan: its solver, target and edge stay the same throughout.
#[derive(Default)]
pub struct Seeds(RefCell<HashMap<SeedKey, ([Point2; 2], bool)>>);

/// [`Seeds`]' key: the bits of the edge point and of the two domains.
pub type SeedKey = [u64; 11];

impl Seeds {
    /// The key of `point` dropped on the two `domains`: their bits.
    pub fn key(point: Point3, domains: &[Extent2d; 2]) -> SeedKey {
        let [d0, d1] = domains;
        [
            point.x.to_bits(),
            point.y.to_bits(),
            point.z.to_bits(),
            d0.min.x.to_bits(),
            d0.min.y.to_bits(),
            d0.max.x.to_bits(),
            d0.max.y.to_bits(),
            d1.min.x.to_bits(),
            d1.min.y.to_bits(),
            d1.max.x.to_bits(),
            d1.max.y.to_bits(),
        ]
    }

    pub fn get(&self, key: &SeedKey) -> Option<([Point2; 2], bool)> {
        self.0.borrow().get(key).copied()
    }

    pub fn keep(&self, key: SeedKey, guesses: [Point2; 2], dropped: bool) {
        self.0.borrow_mut().insert(key, (guesses, dropped));
    }
}

/// The section near the next one (`rNear`, `rbNear` of the fork).
#[derive(Debug, Clone, Default)]
pub struct Near(pub Option<TsectPnt>);

/// Exact rigid symmetry of a constant-ball blend's sections along its edge (not upstream):
/// when the edge and both base surfaces are invariant under a 1-parameter rigid group
/// (translation along a line, or rotation about a circle's axis), every station along the
/// edge has congruent differential geometry and a rigidly transformed ball section.
#[derive(Debug, Clone, Copy)]
pub enum SectionSymmetry {
    /// Straight edge between two planes parallel to the edge.
    Translational,
    /// Circular edge between two surfaces (planes and/or cones/cylinders) invariant under
    /// rotation about `(center, axis)`.
    Rotational { center: Point3, axis: Vec3 },
}

impl SectionSymmetry {
    /// Maps a section `[centre, rail1, rail2]` solved at edge point `p_ref` onto the station
    /// at edge point `p_at` by the exact rigid isometry of this symmetry.
    pub fn transform_section(
        self,
        p_ref: Point3,
        p_at: Point3,
        pts: [Point3; 3],
    ) -> Option<[Point3; 3]> {
        match self {
            Self::Translational => {
                let shift = p_at - p_ref;
                Some([pts[0] + shift, pts[1] + shift, pts[2] + shift])
            }
            Self::Rotational { center, axis } => {
                let u0 = (p_ref - center) - axis * (p_ref - center).dot(axis);
                let u1 = (p_at - center) - axis * (p_at - center).dot(axis);
                let (len0, e0) = u0.length_and_unit()?;
                let (len1, e1) = u1.length_and_unit()?;
                if (len0 - len1).abs() > EFF_ZERO * (1.0 + len0) {
                    return None;
                }
                let cos_a = e0.dot(e1).clamp(-1.0, 1.0);
                let sin_a = axis.dot(e0.cross(e1));
                let rot = |pt: Point3| {
                    let v = pt - center;
                    center
                        + v * cos_a
                        + axis.cross(v) * sin_a
                        + axis * (axis.dot(v) * (1.0 - cos_a))
                };
                Some([rot(pts[0]), rot(pts[1]), rot(pts[2])])
            }
        }
    }
}

/// Whether `surface` is globally invariant under rotation about the line through `center`
/// along unit `axis`: a plane orthogonal to `axis`, or a cone/cylinder coaxial with it.
pub fn is_rotationally_invariant(surface: &Surface, center: Point3, axis: Vec3) -> bool {
    match surface.kind() {
        SurfaceKind::Plane(pl) => pl
            .evaluate_normal()
            .unitize()
            .is_ok_and(|n| n.cross(axis).length() <= EFF_ZERO),
        SurfaceKind::Cone(co) => {
            let can = co.canonical();
            let Ok(co_axis) = can.origin.z_axis().unitize() else {
                return false;
            };
            if co_axis.cross(axis).length() > EFF_ZERO {
                return false;
            }
            let diff = can.origin.origin() - center;
            diff.cross(axis).length() <= EFF_ZERO * (1.0 + diff.length())
        }
        _ => false,
    }
}

/// Extracts the active NURB sub-curve of `curve` restricted to `ivl`, borrowing when `ivl`
/// already matches the curve's full knot domain. Edges on composite sketches often share a
/// multi-span B-spline whose individual edge spans are straight lines or circular arcs.
pub fn bspline_segment_on<'a>(
    curve: &'a crate::nurbs::b_spline_curve::BSplineCurve,
    ivl: &Extent1d,
) -> Option<Cow<'a, crate::nurbs::crv_basic::Curve>> {
    let cur = curve.nurb_ref().ok()?;
    let knots = cur.knots();
    let p = cur.degree();
    let u_min = *knots.get(p)?;
    let u_max = *knots.get(knots.len().checked_sub(p + 1)?)?;
    let ul = ivl.min();
    let ur = ivl.max();
    if !(ul.is_finite() && ur.is_finite() && ul < ur) {
        return None;
    }
    if (ul - u_min).abs() <= EFF_ZERO * (1.0 + u_min.abs())
        && (ur - u_max).abs() <= EFF_ZERO * (1.0 + u_max.abs())
    {
        return Some(Cow::Borrowed(cur));
    }
    let ul = ul.max(u_min).min(u_max);
    let ur = ur.max(u_min).min(u_max);
    if !(ul < ur) {
        return None;
    }
    cur.extract_seg(ul, ur).ok().map(Cow::Owned)
}

/// Unit direction of a straight NURB curve of any degree (finite positive weights and all
/// control points collinear on the line through its ends, so by the convex hull property the
/// entire curve lies on that line); `None` for any curved or degenerate NURB.
pub fn straight_nurb_direction(cur: &crate::nurbs::crv_basic::Curve) -> Option<Vec3> {
    let cpts = cur.cpts();
    if cpts.len() < 2 {
        return None;
    }
    let euclid = |i: usize| -> Option<Point3> {
        let (p, w) = cpts.get(i)?.to_euclid_and_w();
        let w = if w == crate::nurbs::math::NOW { 1.0 } else { w };
        (w.is_finite() && w > 0.0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .then_some(p)
    };
    let p0 = euclid(0)?;
    let p_last = euclid(cpts.len() - 1)?;
    let dir = (p_last - p0).unitize().ok()?;
    for i in 1..cpts.len() {
        let p = euclid(i)?;
        let d = p - p0;
        let len = d.length();
        if d.cross(dir).length() > EFF_ZERO * (1.0 + len) {
            return None;
        }
    }
    Some(dir)
}

/// Bernstein-enclosed check that a degree-2 clamped rational Bezier-span NURB `cur`
/// (interior knots all multiplicity 2, as built by `BSplineCurve::create_circle_segment`
/// and `Ellipse::make_nurb`) is a circular arc coaxial with `(center, axis)` in a plane
/// orthogonal to unit `axis`.
///
/// Because every control weight is positive, the rational Bezier span lies in the convex
/// hull of its control points, so the maximum axial deviation over the full span is
/// enclosed by `max_i |(P_i - plane_center) · axis|`. Likewise, the squared radial error
/// `|C_perp(t)|^2 - R^2 = Q(t) / D(t)^2` is enclosed over the full span by the five
/// degree-4 Bernstein coefficients of `Q(t)` divided by `min_i(w_i)^2`. Both enclosed
/// deviations (including outward Higham rounding) must stay within `EFF_ZERO * (1 + R)`.
pub fn nurb_is_coaxial_circle(
    cur: &crate::nurbs::crv_basic::Curve,
    center: Point3,
    axis: Vec3,
) -> bool {
    use crate::geom::certified::{gamma, next_down, next_up};

    if cur.degree() != 2 {
        return false;
    }
    let knots = cur.knots();
    let cpts = cur.cpts();
    // Distinct knots with multiplicities: clamped ends (3), interior Bezier breaks (2).
    let mut mults: Vec<(f64, usize)> = Vec::new();
    for &u in knots {
        if !u.is_finite() {
            return false;
        }
        match mults.last_mut() {
            Some((v, count)) if *v == u => *count += 1,
            _ => mults.push((u, 1)),
        }
    }
    let Some(last) = mults.len().checked_sub(1) else {
        return false;
    };
    if last == 0
        || !mults
            .iter()
            .enumerate()
            .all(|(i, &(_, c))| c == if i == 0 || i == last { 3 } else { 2 })
        || cpts.len() != 2 * last + 1
    {
        return false;
    }
    let point = |i: usize| -> Option<(Point3, f64, f64)> {
        let (p, w) = cpts.get(i)?.to_euclid_and_w();
        let w = if w == crate::nurbs::math::NOW { 1.0 } else { w };
        if !(w.is_finite() && w > 0.0 && p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return None;
        }
        // Coordinate rounding from `to_euclid_and_w` (`1/w` multiply per coordinate).
        let p_err = next_up(gamma(4) * p.length());
        p_err.is_finite().then_some((p, w, p_err))
    };
    let Some((first_p, _, _)) = point(0) else {
        return false;
    };
    let plane_h = (first_p - center).dot(axis);
    let plane_center = center + axis * plane_h;
    let radius = (first_p - plane_center).length();
    if !(radius.is_finite() && radius > EFF_ZERO) {
        return false;
    }
    let r2 = radius * radius;
    let limit = EFF_ZERO * (1.0 + radius);
    if !(r2.is_finite() && limit.is_finite()) {
        return false;
    }
    for s in 0..last {
        let (Some((p0, w0, e0)), Some((p1, w1, e1)), Some((p2, w2, e2))) =
            (point(2 * s), point(2 * s + 1), point(2 * s + 2))
        else {
            return false;
        };
        // Full-span axial enclosure via positive-weight convex hull property.
        let mut r_perp = [Vec3::ZERO; 3];
        let mut r_hi = [0.0_f64; 3];
        let mut r_err = [0.0_f64; 3];
        for (idx, (p, pe)) in [(p0, e0), (p1, e1), (p2, e2)].into_iter().enumerate() {
            let diff = p - plane_center;
            let diff_len = diff.length();
            let h = diff.dot(axis);
            let axial_hi = next_up(next_up(h.abs() + next_up(gamma(8) * diff_len)) + pe);
            if !(axial_hi.is_finite() && axial_hi <= limit) {
                return false;
            }
            let rp = diff - axis * h;
            let rp_err = next_up(next_up(gamma(8) * diff_len) + pe);
            let rp_hi = next_up(rp.length() + rp_err);
            if !(rp_err.is_finite() && rp_hi.is_finite()) {
                return false;
            }
            if let Some(slot) = r_perp.get_mut(idx) {
                *slot = rp;
            }
            if let Some(slot) = r_hi.get_mut(idx) {
                *slot = rp_hi;
            }
            if let Some(slot) = r_err.get_mut(idx) {
                *slot = rp_err;
            }
        }
        // Require positive-arc orientation (middle control on the same half-space as both ends).
        if !(r_perp[0].dot(r_perp[1]) > 0.0 && r_perp[2].dot(r_perp[1]) > 0.0) {
            return false;
        }
        let ws = [w0, w1, w2];
        // Outward error bound on `w_i * w_j * (r_i · r_j - R^2)`.
        let term = |i: usize, j: usize| -> Option<(f64, f64)> {
            let wi = *ws.get(i)?;
            let wj = *ws.get(j)?;
            let ri = *r_perp.get(i)?;
            let rj = *r_perp.get(j)?;
            let hi_i = *r_hi.get(i)?;
            let hi_j = *r_hi.get(j)?;
            let er_i = *r_err.get(i)?;
            let er_j = *r_err.get(j)?;
            let ww = wi * wj;
            let val = ww * (ri.dot(rj) - r2);
            let mag = next_up(next_up(ww) * next_up(next_up(hi_i * hi_j) + r2));
            let pert = next_up(next_up(ww) * next_up(next_up(er_i * hi_j) + next_up(er_j * hi_i)));
            let err = next_up(next_up(gamma(24) * mag) + pert);
            (val.is_finite() && err.is_finite()).then_some((val, err))
        };
        let (
            Some((a00, e00)),
            Some((a01, e01)),
            Some((a02, e02)),
            Some((a11, e11)),
            Some((a12, e12)),
            Some((a22, e22)),
        ) = (
            term(0, 0),
            term(0, 1),
            term(0, 2),
            term(1, 1),
            term(1, 2),
            term(2, 2),
        )
        else {
            return false;
        };
        // Degree-4 Bernstein coefficients of Q(t) = |N_perp(t)|^2 - R^2 D(t)^2:
        // q0 = a00, q1 = a01, q2 = (1/3) a02 + (2/3) a11, q3 = a12, q4 = a22.
        let q0_hi = next_up(a00.abs() + e00);
        let q1_hi = next_up(a01.abs() + e01);
        let q2_val = (a02 + 2.0 * a11) / 3.0;
        let q2_err = next_up(
            next_up(next_up(e02 + next_up(2.0 * e11)) / 3.0) + next_up(gamma(4) * q2_val.abs()),
        );
        let q2_hi = next_up(q2_val.abs() + q2_err);
        let q3_hi = next_up(a12.abs() + e12);
        let q4_hi = next_up(a22.abs() + e22);
        let q_max_hi = q0_hi.max(q1_hi).max(q2_hi).max(q3_hi).max(q4_hi);
        let w_min = w0.min(w1).min(w2);
        let w_min_sq = next_down(w_min * w_min);
        if !(q_max_hi.is_finite() && w_min_sq > 0.0) {
            return false;
        }
        // | |C_perp(t)| - R | <= | |C_perp(t)|^2 - R^2 | / R <= q_max_hi / (w_min^2 * R).
        let radial_err = next_up(next_up(q_max_hi / w_min_sq) / radius);
        if !(radial_err.is_finite() && radial_err <= limit) {
            return false;
        }
    }
    true
}

pub enum FaceDomainCheck {
    Plane {
        p_mid: Point3,
        uv_mid: Point2,
        du: Vec3,
        dv: Vec3,
        e: f64,
        f: f64,
        g: f64,
        inv_det: f64,
        domain: Extent2d,
        natural_domain: Extent2d,
    },
    /// Coaxial cone/cylinder where `rail_mid` lies in the same meridian half-plane as
    /// `p_mid`: every rotated contact keeps the exact same height and shares the edge's
    /// meridian angle, so it stays inside the extended domain automatically.
    CoaxialCone,
}

/// The least depth in degrees of a wedge's dip below the nearer of its neighbouring peaks along
/// the edge for it to be judged (#3459): a shallower one varies as slowly as the scan's
/// stations resolve.
const DIP_DEPTH: f64 = 1.0;

/// The golden-section steps that locate a dip's least wedge, and those of its refine.
const DIP_STEPS: usize = 25;

/// The quick pass's radii, as factors on the ball's: each a step of the climb below the last
/// (0.8 = 1 / [`CLIMB`]).
pub const QUICK: [f64; 3] = [1.0, 0.8, 0.64];

/// The climb's step up, as a factor on the radius.
pub const CLIMB: f64 = 1.25;

/// The climb's steps up at most: from r/64 by [`CLIMB`] past r takes 19.
pub const CLIMB_STEPS: usize = 24;

/// The climb's halvings down from the ball's radius (r/2 ... r/64).
pub const HALVINGS: usize = 6;

/// The bisection steps between the last regular radius and the first that is not.
pub const DIP_BISECTIONS: usize = 24;

/// A section of a constant ball tried at a station by the dip pass (#3459).
#[derive(Debug, Clone, Copy)]
pub struct DipTrial {
    /// Found, its centre in the station's plane (to the solver's tolerance), and judged
    /// [`BallCheck::Regular`].
    pub good: bool,
    /// Found in the station's plane and judged not regular: a fold (`Regressive`) or a face
    /// curving tighter than the ball (`NotEnclosed`).
    pub judged_not: Option<BallCheck>,
    /// The ball's centre, the first face's offset point.
    pub centre: Point3,
}

/// The least of `f` over `[a, b]` by [`DIP_STEPS`] golden-section steps: where, and its value.
pub fn golden_least(a: f64, b: f64, mut f: impl FnMut(f64) -> Result<f64>) -> Result<(f64, f64)> {
    let golden = 0.5 * (f64::sqrt(5.0) - 1.0);
    let (mut da, mut db) = (a, b);
    let mut x1 = db - golden * (db - da);
    let mut x2 = da + golden * (db - da);
    let mut f1 = f(x1)?;
    let mut f2 = f(x2)?;
    for _ in 0..DIP_STEPS {
        if f1 < f2 {
            db = x2;
            x2 = x1;
            f2 = f1;
            x1 = db - golden * (db - da);
            f1 = f(x1)?;
        } else {
            da = x1;
            x1 = x2;
            f1 = f2;
            x2 = da + golden * (db - da);
            f2 = f(x2)?;
        }
    }
    Ok(if f1 < f2 { (x1, f1) } else { (x2, f2) })
}

/// The stations of a dip in `wedges` (the scan's stations' wedges along an edge, `closed` or
/// not): a local least (across the ends of a closed edge; an open edge's interior only; of two
/// equal stations the later) at least [`DIP_DEPTH`] below the nearer of the peaks either side.
pub fn dips(wedges: &[f64], closed: bool) -> Vec<usize> {
    let n = wedges.len();
    // the station after (`up`) or before `j`, across a closed edge's ends
    let next = |j: usize, up: bool| -> Option<usize> {
        if up {
            if j + 1 < n {
                Some(j + 1)
            } else {
                closed.then_some(0)
            }
        } else if j > 0 {
            Some(j - 1)
        } else if closed {
            n.checked_sub(1)
        } else {
            None
        }
    };
    let wedge = |j: Option<usize>| j.and_then(|j| wedges.get(j)).copied();
    // the peak reached climbing from `j` one way, within one lap
    let peak = |j: usize, up: bool| -> f64 {
        let (mut i, mut most) = (j, wedge(Some(j)).unwrap_or(BIG_DOUBLE));
        for _ in 0..n {
            match next(i, up).and_then(|k| wedge(Some(k)).map(|v| (k, v))) {
                Some((k, v)) if v >= most => (i, most) = (k, v),
                _ => break,
            }
        }
        most
    };
    (0..n)
        .filter(|&j| {
            let (Some(here), Some(before), Some(after)) =
                (wedge(Some(j)), wedge(next(j, false)), wedge(next(j, true)))
            else {
                return false;
            };
            here <= before
                && here < after
                && smos_min(peak(j, false), peak(j, true)) - here >= DIP_DEPTH
        })
        .collect()
}
