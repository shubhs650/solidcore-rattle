// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::ball` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::BlendCornerEvent;
use crate::blend::fillet_custom_solver::{offset_local_point_solve, offset_natural_uv_domain};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::krawczyk::{contraction, k_operator};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::KnotType;
use crate::nurbs::b_spline_surface::p1::{BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::BallPatch;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{vertex, Brep, EdgeuseId, FaceId, VertexId};

pub const OP_CLASSIFY: &str = "blend::blend_corner::ball::classify_ball";
const OP_QUADRIC: &str = "blend::blend_corner::ball::ball_face_quadric";
pub const OP_CENTRE: &str = "blend::blend_corner::ball::ball_centre";
pub const OP_PLACE: &str = "blend::blend_corner::ball::place_ball_contacts";
pub const OP_BUILD: &str = "blend::blend_corner::ball::ball_corner_edge_geom";
const OP_PATCH_NET: &str = "blend::blend_corner::ball::ball_triangle_patch";
pub const OP_PATCH: &str = "blend::blend_corner::ball::create_ball_patch";

/// A defect of `op`: a step the corner's own checks or constructions (the ball's, or the
/// setback fill's) promise did not hold (`why`).
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// A defect of `op` where something the kernel built is missing (`why`), with the
/// `SM_ERR_NULL_POINTER` status of the `NER` it replaces.
#[track_caller]
pub fn missing_defect(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Invalid input to `op`: the caller's corner, fillet B-rep or body is not what the corner's
/// construction reads (`input`), about `entity` where the check reads one, with the status
/// the site returned before ([`CornerInput::upstream_status`]). The entry points are public
/// and take a caller's corner.
#[track_caller]
pub fn bad_input(
    op: &'static str,
    input: CornerInput,
    entity: Option<EntityRef>,
) -> SolidError {
    corner_input(op, input, entity).into_error()
}

/// The [`Failure`] of [`bad_input`], located at `entity` where there is one.
#[track_caller]
pub fn corner_input(
    op: &'static str,
    input: CornerInput,
    entity: Option<EntityRef>,
) -> Failure {
    let failure = Failure::new(op, BlendFailure::CornerInputInvalid { input, entity });
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
}

/// A face of the caller's body that the corner reads, `face`, has no surface: the caller's
/// input, [`BlendFailure::FaceHasNoSurface`] at the face, status `SM_ERR_NULL_POINTER` (the
/// site's).
#[track_caller]
pub fn face_without_surface(op: &'static str, face: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// An edge use of the caller's body or fillet B-rep, `edgeuse`, has no edge: the caller's
/// input, [`BlendFailure::EdgeUseWithoutEdge`] at the edge use, status
/// `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_use_without_edge(op: &'static str, edgeuse: EdgeuseId) -> SolidError {
    SolidError::blend_at(
        op,
        BlendFailure::EdgeUseWithoutEdge,
        EntityRef::Edgeuse(edgeuse),
    )
}

/// Invalid input to `op`: the caller's fillet solver set-up lacks what the corner reads
/// (`cause`, [`BlendFailure::Solver`]), about `entity` where the check reads one; status
/// the cause's, `SM_ERR_NULL_POINTER`, the site's.
#[track_caller]
pub fn solver_input(
    op: &'static str,
    cause: SolverFailure,
    entity: Option<EntityRef>,
) -> SolidError {
    let failure = Failure::new(op, BlendFailure::Solver(cause));
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
    .into_error()
}

/// Invalid input to `op`: a link of the caller's fillet structures that the corner reads is
/// not there (`part`), about `entity` where the check reads one; status
/// `SM_ERR_NULL_POINTER`, the site's.
#[track_caller]
pub fn bad_setup(
    op: &'static str,
    part: FilletSetUp,
    entity: Option<EntityRef>,
) -> SolidError {
    let failure = Failure::new(op, BlendFailure::FilletSetUpInvalid(part));
    match entity {
        Some(at) => failure.at(at),
        None => failure,
    }
    .into_error()
}

/// The corner has no construction at `step` (status `SM_ERR`).
#[track_caller]
pub fn unbuildable(op: &'static str, step: CornerStep) -> SolidError {
    SolidError::blend(op, BlendFailure::CornerUnbuildable(step))
}

/// [`unbuildable`] with the `SM_ERR_NULL_POINTER` status of the site it replaces.
#[track_caller]
pub fn unbuildable_missing(op: &'static str, step: CornerStep) -> SolidError {
    Failure::new(op, BlendFailure::CornerUnbuildable(step))
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// `a[i]` of a triple, the last for any `i` past the second (the callers' indices are
/// below 3).
pub fn of3<T: Copy>(a: &[T; 3], i: usize) -> T {
    let [x, y, z] = *a;
    match i {
        0 => x,
        1 => y,
        _ => z,
    }
}

/// A Ball's own members on its corner, from the edge geometry until the patches take
/// them: the faces' surfaces (`m_vBallSurfaces`, the `n - 2` patches of the n-gon fanned
/// from contact 0, smlib#125 278bf77), each patch's count of loop curves (`m_vBallLoops`)
/// and the loops (`m_vBall3d`, `m_vBallUV`, `m_vBallOrients`: each patch's natural
/// iso-curves, the pole left out, in turn).
#[derive(Debug, Clone, Default)]
pub struct BallCorner {
    /// `m_vBallSurfaces`.
    pub surfaces: Vec<Surface>,
    /// `m_vBallLoops`: each patch's count of curves in the arrays below, in turn.
    pub loops: Vec<usize>,
    /// `m_vBall3d`.
    pub curves_3d: Vec<Curve>,
    /// `m_vBallUV`.
    pub uv_curves: Vec<Curve>,
    /// `m_vBallOrients`.
    pub orients: Vec<OrientType>,
}

impl BallCorner {
    /// `DeleteBallSurface`.
    pub fn delete_surface(&mut self) {
        self.curves_3d.clear();
        self.uv_curves.clear();
        self.orients.clear();
        self.surfaces.clear();
        self.loops.clear();
    }
}

pub fn min(a: f64, b: f64) -> f64 {
    // smos_Min
    if a < b {
        a
    } else {
        b
    }
}

/// `sm_BallPlanesMeet` (smlib#125 278bf77): the point `C` on three offset planes (point
/// `on[i]`, unit normal `normal[i]`), `normal[i] . (C - on[i]) = 0`, by Cramer's rule.
pub fn planes_meet(on: &[Point3; 3], normal: &[Vec3; 3]) -> Result<Point3> {
    let [n0, n1, n2] = *normal;
    let det = n0.dot(n1.cross(n2));
    if det.abs() <= EFF_ZERO {
        // the offset planes' normals are the first three faces' normals, which
        // classify_ball checked are independent (|det| > EFF_ZERO_SQRT)
        return Err(unbuildable(
            OP_CLASSIFY,
            CornerStep::BallOffsetPlanesDegenerate,
        ));
    }
    let mut rhs = [0.0; 3];
    for ((r, n), p) in rhs.iter_mut().zip(normal.iter()).zip(on.iter()) {
        *r = n.x * p.x + n.y * p.y + n.z * p.z;
    }
    let c = n1.cross(n2) * (rhs[0] / det)
        + n2.cross(n0) * (rhs[1] / det)
        + n0.cross(n1) * (rhs[2] / det);
    Ok(Point3::new(c.x, c.y, c.z))
}

fn max(a: f64, b: f64) -> f64 {
    // smos_Max
    if a > b {
        a
    } else {
        b
    }
}

/// `sm_BallFaceQuadric` (the fork's 7048946): the quadric (a plane or a natural quadric) a
/// ring face lies on, [`QuadricKind::None`] where it lies on none.
pub fn ball_face_quadric(k: &Kernel, b: &Brep, face: FaceId, tol: f64) -> Result<BlendQuadric> {
    let surface = face2::surface(b, face)?.ok_or_else(|| face_without_surface(OP_QUADRIC, face))?;
    let q = BlendQuadric::from_surface(k, surface, face2::uv_domain(b, face)?.mid(), tol)?;
    if !matches!(
        q.kind,
        QuadricKind::Plane | QuadricKind::Sphere | QuadricKind::Cylinder | QuadricKind::Cone
    ) {
        return Ok(BlendQuadric::default());
    }
    Ok(q)
}

/// A 3x3 matrix entry, `0` out of range (never: the indices are below 3).
fn at3(m: &[[f64; 3]; 3], i: usize, j: usize) -> f64 {
    m.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0)
}

/// `SmBallImplicit` (the fork's 7048946): a quadric's implicit form
/// `f(x) = x.A.x + 2 b.x + c` about an origin (`x = point - origin`).
#[derive(Debug, Clone, Copy, Default)]
pub struct BallImplicit {
    pub a: [[f64; 3]; 3],
    pub b: [f64; 3],
    pub c: f64,
}

impl BallImplicit {
    /// `Set`: the quadric's form about `at`.
    pub fn new(quadric: &BlendQuadric, at: Point3) -> Self {
        let mut local = *quadric;
        local.point = Point3::new(
            quadric.point.x - at.x,
            quadric.point.y - at.y,
            quadric.point.z - at.z,
        );
        let (a, b, c) = local.implicit();
        Self { a, b, c }
    }

    /// `Value`: `f(x)`, and the sum of its terms' magnitudes (`pdBound`).
    pub fn value(&self, x: &[f64; 3]) -> (f64, f64) {
        let mut d = self.c;
        let mut abs = self.c.abs();
        for ((bi, row), xi) in self.b.iter().zip(self.a.iter()).zip(x.iter()) {
            let t = 2.0 * bi * xi;
            d += t;
            abs += t.abs();
            for (aij, xj) in row.iter().zip(x.iter()) {
                let u = xi * aij * xj;
                d += u;
                abs += u.abs();
            }
        }
        (d, abs)
    }

    /// `Value` over a box, in rounded intervals: `c + Σ_i (2 b_i x_i + Σ_j x_i a_ij x_j)`,
    /// the terms in [`Self::value`]'s order.
    fn value_over(&self, x: &[Ivl; 3]) -> Ivl {
        let mut d = Ivl::from(self.c);
        for ((bi, row), xi) in self.b.iter().zip(self.a.iter()).zip(x.iter()) {
            d = d + Ivl::from(2.0 * bi) * *xi;
            for (aij, xj) in row.iter().zip(x.iter()) {
                d = d + *xi * Ivl::from(*aij) * *xj;
            }
        }
        d
    }

    /// `Gradient` over a box, in rounded intervals: `2 (A x + b)`, exact as an enclosure for
    /// the affine gradient (component `j`: `2 (Σ_l a_jl x_l + b_j)`).
    fn gradient_over(&self, x: &[Ivl; 3]) -> [Ivl; 3] {
        core::array::from_fn(|j| {
            let row = self.a.get(j).copied().unwrap_or([f64::NAN; 3]);
            let mut g = Ivl::from(self.b.get(j).copied().unwrap_or(f64::NAN));
            for (ajl, xl) in row.iter().zip(x.iter()) {
                g = g + Ivl::from(*ajl) * *xl;
            }
            Ivl::from(2.0) * g
        })
    }

    /// `Gradient`: `2 (A x + b)`.
    fn gradient(&self, x: &[f64; 3]) -> [f64; 3] {
        let [x0, x1, x2] = *x;
        let mut g = [0.0; 3];
        for ((gi, row), bi) in g.iter_mut().zip(self.a.iter()).zip(self.b.iter()) {
            let [r0, r1, r2] = *row;
            *gi = 2.0 * (r0 * x0 + r1 * x1 + r2 * x2 + bi);
        }
        g
    }
}

/// `sm_BallInverse` (the fork's 7048946): the inverse of `m` by its adjugate, `None` where
/// its determinant is below `SM_EFF_ZERO_SQRT` of its largest entry cubed.
fn ball_inverse(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let e = |i, j| at3(m, i, j);
    let det = e(0, 0) * (e(1, 1) * e(2, 2) - e(1, 2) * e(2, 1))
        - e(0, 1) * (e(1, 0) * e(2, 2) - e(1, 2) * e(2, 0))
        + e(0, 2) * (e(1, 0) * e(2, 1) - e(1, 1) * e(2, 0));
    let mut scale = 0.0;
    for row in m {
        for v in row {
            scale = max(scale, v.abs());
        }
    }
    // !(|det| > ...), NaN included
    if det
        .abs()
        .partial_cmp(&(EFF_ZERO_SQRT * scale * scale * scale))
        != Some(std::cmp::Ordering::Greater)
    {
        return None;
    }
    let mut inv = [[0.0; 3]; 3];
    for (i, row) in inv.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            let (i1, i2, j1, j2) = ((j + 1) % 3, (j + 2) % 3, (i + 1) % 3, (i + 2) % 3);
            *v = (e(i1, j1) * e(i2, j2) - e(i1, j2) * e(i2, j1)) / det;
        }
    }
    Some(inv)
}

/// `sm_BallCertifiedRoot` (the fork's 7048946): the one point near the origin where three
/// quadrics' implicit equations vanish: Newton's method from the origin, then Krawczyk's
/// test on the box of half-width `half` about the iterate, which proves it holds exactly
/// one root (the gradients are affine, so the Jacobian over the box is the iterate's plus
/// `2 A` times the box, exactly), through the crate's one Krawczyk operator in rounded
/// intervals (`geom::krawczyk`, tangency-labs/solidcraft#15140; the fork bounds the rounding
/// by the terms' magnitudes in floating point instead). The iterate, and whether it is
/// proved (`false` where Newton fails or the test does not prove the box). Bounded: at most
/// 50 Newton steps.
pub fn ball_certified_root(f: &[BallImplicit; 3], half: f64) -> ([f64; 3], bool) {
    let mut x = [0.0; 3];
    let mut fx = [0.0; 3];
    let mut jac = [[0.0; 3]; 3];
    for it in 0..50 {
        for ((fi, ji), fq) in fx.iter_mut().zip(jac.iter_mut()).zip(f.iter()) {
            *fi = fq.value(&x).0;
            *ji = fq.gradient(&x);
        }
        let Some(y) = ball_inverse(&jac) else {
            return (x, false);
        };
        let mut step = 0.0;
        for (xi, yi) in x.iter_mut().zip(y.iter()) {
            let [y0, y1, y2] = *yi;
            let [f0, f1, f2] = fx;
            let d = y0 * f0 + y1 * f1 + y2 * f2;
            *xi -= d;
            step = max(step, d.abs());
        }
        if step <= 0.01 * half && it > 0 {
            break;
        }
    }
    // Krawczyk's test on ball's own box X = x ± half, through the crate's one operator
    // (#15140): Y the inverse of F′ at the iterate, F(x) and F′(X) in rounded intervals
    // (the gradients are affine, so F′(X) = 2 (A_i X + b_i) exactly as intervals), and
    // K = x − Y F(x) + (I − Y F′(X)) (X − x) strictly inside X proves exactly one root in X
    for (ji, fq) in jac.iter_mut().zip(f.iter()) {
        *ji = fq.gradient(&x);
    }
    let Some(y) = ball_inverse(&jac) else {
        return (x, false);
    };
    let xi = x.map(Ivl::from);
    let xb = x.map(|m| Ivl::new(m - half, m + half));
    let at_x: [Ivl; 3] = core::array::from_fn(|i| {
        f.get(i)
            .map_or_else(|| Ivl::from(f64::NAN), |q| q.value_over(&xi))
    });
    let over: [[Ivl; 3]; 3] = core::array::from_fn(|i| {
        f.get(i)
            .map_or_else(|| [Ivl::from(f64::NAN); 3], |q| q.gradient_over(&xb))
    });
    let (c, _) = contraction(&y, &over);
    let k = k_operator(&x, &y, &at_x, &c, &xb);
    let inside = k.iter().zip(&xb).all(|(a, b)| a.lo > b.lo && a.hi < b.hi);
    (x, inside)
}

/// Half-width of the box in which the ball centre is proved, at the supports' scale.
pub fn ball_root_half(k: &Kernel, b: &Brep, faces: impl Iterator<Item = FaceId>) -> Result<f64> {
    let mut size = 0.0;
    for face in faces {
        let bx = crate::query::face::p1::calculate_bounding_box(k, b, face, false)?;
        size = max(size, (bx.max - bx.min).length());
    }
    Ok(1e-12 * max(size, 1.0))
}

/// Prove a common centre near the corner. Three offsets locate it. Each further sphere
/// must contain the entire root box within its tolerance band.
pub fn spherical_offsets_meet(
    k: &Kernel,
    b: &Brep,
    vertex: Point3,
    faces: &[Option<FaceId>],
    offsets: &[BlendQuadric],
    tol: f64,
) -> Result<bool> {
    let [first, second, third, rest @ ..] = offsets else {
        return Ok(false);
    };
    let half = ball_root_half(k, b, faces.iter().take(3).copied().flatten())?;
    let equations = [first, second, third].map(|offset| BallImplicit::new(offset, vertex));
    k.work_counters.add_ball_certified_root();
    let (root, proved) = ball_certified_root(&equations, half);
    if !proved {
        return Ok(false);
    }
    let bounds = ball_root_box(root, half);
    for offset in rest {
        k.check_cancelled(OP_CLASSIFY)?;
        if !sphere_offset_contains_root(offset, vertex, bounds, tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

pub fn ball_root_box(root: [f64; 3], half: f64) -> [Ivl; 3] {
    root.map(|value| Ivl::from(value) + Ivl::new(-half, half))
}

/// Bound the gap using the local position of the sphere centre, so translating the part
/// does not widen the root box in world coordinates before subtracting the centre.
pub fn sphere_offset_contains_root(
    sphere: &BlendQuadric,
    origin: Point3,
    bounds: [Ivl; 3],
    tol: f64,
) -> bool {
    let [x, y, z] = bounds;
    let dx = Ivl::from(origin.x) - Ivl::from(sphere.point.x) + x;
    let dy = Ivl::from(origin.y) - Ivl::from(sphere.point.y) + y;
    let dz = Ivl::from(origin.z) - Ivl::from(sphere.point.z) + z;
    let gap = (dx.square() + dy.square() + dz.square()).sqrt() - Ivl::from(sphere.radius);
    gap.lo >= -tol && gap.hi <= tol
}

/// `SmBallPoly`: a polynomial in `(s, t)` of degree `(m, n)` in the Bernstein basis,
/// `c[i][j]` the coefficient of `B^m_i(s) B^n_j(t)`; degrees up to `(4, 2)`.
#[derive(Debug, Clone, Copy, Default)]
pub struct BallPoly {
    m: usize,
    n: usize,
    c: [[f64; 3]; 5],
}

impl BallPoly {
    fn at(&self, i: usize, j: usize) -> f64 {
        self.c
            .get(i)
            .and_then(|row| row.get(j))
            .copied()
            .unwrap_or(0.0)
    }

    /// Sets `c[i][j]`; nothing out of range (never: the degrees are at most `(4, 2)`).
    fn set(&mut self, i: usize, j: usize, v: f64) {
        if let Some(slot) = self.c.get_mut(i).and_then(|row| row.get_mut(j)) {
            *slot = v;
        }
    }
}

/// `sm_Choose`: the binomial coefficient, as a product.
pub fn choose(n: usize, k: usize) -> f64 {
    let mut d = 1.0;
    for i in 1..=k {
        d = d * (n - k + i) as f64 / i as f64;
    }
    d
}

/// `sm_BallTimes`: the product of two polynomials in the Bernstein basis.
fn times(a: &BallPoly, b: &BallPoly) -> BallPoly {
    let mut p = BallPoly {
        m: a.m + b.m,
        n: a.n + b.n,
        ..BallPoly::default()
    };
    for i in 0..=p.m {
        for j in 0..=p.n {
            let mut d = 0.0;
            for ai in 0..=a.m {
                for bj in 0..=a.n {
                    if ai > i || bj > j || i - ai > b.m || j - bj > b.n {
                        continue;
                    }
                    d += a.at(ai, bj)
                        * b.at(i - ai, j - bj)
                        * choose(a.m, ai)
                        * choose(b.m, i - ai)
                        * choose(a.n, bj)
                        * choose(b.n, j - bj);
                }
            }
            p.set(i, j, d / (choose(p.m, i) * choose(p.n, j)));
        }
    }
    p
}

/// `sm_BallSum`: `da a + db b`, of one degree.
fn sum(da: f64, a: &BallPoly, db: f64, b: &BallPoly) -> BallPoly {
    let mut p = *a;
    for i in 0..=p.m {
        for j in 0..=p.n {
            p.set(i, j, da * a.at(i, j) + db * b.at(i, j));
        }
    }
    p
}

/// The far side of the ball's triangle `dirs` (unit directions from the ball's centre) as
/// [`ball_triangle_patch`] takes it with the pole at `pole`: the frame of the sphere's
/// stereographic projection from the pole's antipode (`e3` towards that antipode), and in
/// its plane the far side's ends `a` (of contact `pole + 1`) and `b` (of `pole + 2`), the
/// centre `o` and radius `r` of the circle the far side's great circle projects to, the
/// ends' unit directions from `o` (`ua`, `ub`) with their cosine, and where the far side's
/// middle lies along the bisector of those directions (`middle`).
pub struct FarSide {
    e1: Vec3,
    e2: Vec3,
    e3: Vec3,
    a: [f64; 2],
    b: [f64; 2],
    o: [f64; 2],
    r: f64,
    ua: [f64; 2],
    ub: [f64; 2],
    cos: f64,
    middle: f64,
}

impl FarSide {
    /// Whether the far side's image is one rational quadratic arc: the arc from `a` to `b`
    /// through the middle's image, under a half turn (its middle control point is where
    /// the tangents at its ends cross, its weight the cosine of half its angle). A triangle
    /// with a side so long that no pole makes it one is not one patch: the ball's triangle
    /// at a corner sharper than a regular tetrahedron's (three faces whose normals stand
    /// arccos(-1/3) apart) is the first.
    pub fn is_one_arc(&self) -> bool {
        1.0 + self.cos > EFF_ZERO_SQRT && self.middle > 0.0
    }
}

/// The far side of the triangle `dirs` from the pole at `pole` ([`FarSide`]); `None` where
/// it has no image to judge: a contact lies at the pole's antipode, or the far side runs
/// through the pole (no triangle).
///
/// # Errors
///
/// Those of the unit vectors.
pub fn far_side(dirs: &[Vec3; 3], pole: usize) -> Result<Option<FarSide>> {
    let (Some(&d_pole), Some(&d_from), Some(&d_to)) = (
        dirs.get(pole),
        dirs.get((pole + 1) % 3),
        dirs.get((pole + 2) % 3),
    ) else {
        return Ok(None);
    };
    let e3 = -d_pole;
    let e1 = (d_from - e3 * d_from.dot(e3)).unitize()?;
    let e2 = e3.cross(e1);
    // the projection: p -> (p.e1, p.e2) / (1 - p.e3)
    let mid = (d_from + d_to).unitize()?;
    let mut out = [[0.0; 2]; 3];
    for (p, o) in [d_from, d_to, mid].iter().zip(out.iter_mut()) {
        let den = 1.0 - p.dot(e3);
        if den <= EFF_ZERO {
            return Ok(None);
        }
        *o = [p.dot(e1) / den, p.dot(e2) / den];
    }
    let [a, b, m] = out;
    // the third side's great circle (normal m) projects to the circle about -(m1, m2) / m3,
    // of radius^2 1 + (m1^2 + m2^2) / m3^2
    let sm = d_from.cross(d_to).unitize()?;
    let m3 = sm.dot(e3);
    if m3.abs() <= EFF_ZERO {
        return Ok(None); // the third side runs through the pole: no triangle
    }
    let o = [-sm.dot(e1) / m3, -sm.dot(e2) / m3];
    let r = (1.0 + (o[0] * o[0] + o[1] * o[1])).sqrt();
    let ua = [(a[0] - o[0]) / r, (a[1] - o[1]) / r];
    let ub = [(b[0] - o[0]) / r, (b[1] - o[1]) / r];
    let cos = ua[0] * ub[0] + ua[1] * ub[1];
    let middle = (m[0] - o[0]) * (ua[0] + ub[0]) + (m[1] - o[1]) * (ua[1] + ub[1]);
    Ok(Some(FarSide {
        e1,
        e2,
        e3,
        a,
        b,
        o,
        r,
        ua,
        ub,
        cos,
        middle,
    }))
}

/// The point a ball's triangle `dirs` is fanned about where it is not one patch: the point of
/// the sphere equally far from its three corners, on their side. `None` where that point is
/// not inside the triangle: about a point outside it (an obtuse triangle's) or on a side, the
/// three triangles (centre, i, i + 1) would overlap or fold, not cover it once; and where the
/// corners lie on one great circle, which has no such point. Inside means on the triangle's
/// side of each of its three great circles.
pub fn fan_centre(dirs: &[Vec3; 3]) -> Option<Vec3> {
    let [d0, d1, d2] = *dirs;
    let (_, mut mid) = (d1 - d0).cross(d2 - d0).length_and_unit()?;
    if mid.dot(d0) < 0.0 {
        mid = -mid;
    }
    let turn = d0.dot(d1.cross(d2));
    let inside = [(d0, d1), (d1, d2), (d2, d0)]
        .iter()
        .all(|&(a, b)| mid.dot(a.cross(b)) * turn > EFF_ZERO);
    inside.then_some(mid)
}

/// The corner of three equal rounds as [`ball_corner_edge_geom`] makes it where its triangle
/// is one patch: the ball of `radius` about `centre` between the contacts in the unit
/// directions `dirs`, its pole at contact 0, carrying its sphere ([`BallPatch`]), its normal
/// out of the material (towards the centre where the rounds add material, `adds_material`).
/// For a construction that knows the ball already (the closed-form rounds between planes,
/// [`crate::blend::exact_round`]). `None` where the triangle is not one patch (a fan's) or
/// neither turn of the patch faces the material's way.
///
/// # Errors
///
/// Those of the patch's construction and evaluation.
pub fn ball_triangle_face(
    k: &Kernel,
    centre: Point3,
    radius: f64,
    dirs: &[Vec3; 3],
    adds_material: bool,
) -> Result<Option<Surface>> {
    if !far_side(dirs, 0)?.is_some_and(|far| far.is_one_arc()) {
        return Ok(None);
    }
    for turn in 0..2 {
        let (net, _, _) = ball_triangle_patch(centre, radius, dirs, 0, turn == 1)?;
        let patch = Surface::from(net.clone());
        let mid = patch.natural_uv_domain_with_nurb(k)?.evaluate(0.5, 0.5);
        let at = patch.evaluate_point(k, mid)?;
        let normal = patch.evaluate_normal(k, mid, Side::Left, Side::Left)?;
        if (normal.dot(at - centre) < 0.0) == adds_material {
            return Ok(Some(Surface::from(BallPatch::create(
                &net, centre, radius,
            )?)));
        }
    }
    Ok(None)
}

/// `sm_BallTrianglePatch` (the fork's a6243fa): the ball's triangle between the
/// contacts as one rational patch of degree `(4, 2)` on the sphere about `centre`
/// (`dirs` the unit contact directions), the pole at contact `pole`: `t = 0` the pole,
/// `s = 0` and `s = 1` its sides through the pole, `t = 1` the third. The sphere's
/// stereographic projection from the pole's antipode takes the third side to a circle's
/// arc, a rational quadratic; the sector `t c(s)` taken back by the inverse projection is
/// the patch. With `reverse_s`, `s` runs the other way. Returns the patch and the
/// contacts at `s = 0` and `s = 1` (`t = 1`).
pub fn ball_triangle_patch(
    centre: Point3,
    radius: f64,
    dirs: &[Vec3; 3],
    pole: usize,
    reverse_s: bool,
) -> Result<(BSplineSurface, usize, usize)> {
    let not_one_patch =
        || SolidError::blend(OP_PATCH_NET, BlendFailure::BallTriangleNotOnePatch { pole });
    let mut from = (pole + 1) % 3;
    let mut to = (pole + 2) % 3;
    // the arc from A to B through the middle's image, less than a half turn: its middle
    // control point where the tangents at A and B cross, its weight the cosine of half its
    // angle
    let Some(far) = far_side(dirs, pole)?.filter(FarSide::is_one_arc) else {
        return Err(not_one_patch());
    };
    let FarSide {
        e1,
        e2,
        e3,
        a,
        b,
        o,
        r,
        ua,
        ub,
        cos,
        ..
    } = far;
    let w = (0.5 * (1.0 + cos)).sqrt();
    let d = [
        o[0] + r * (ua[0] + ub[0]) / (1.0 + cos),
        o[1] + r * (ua[1] + ub[1]) / (1.0 + cos),
    ];

    // (U, V, T) of degree (2, 1)
    let base = BallPoly {
        m: 2,
        n: 1,
        ..BallPoly::default()
    };
    let (mut pu, mut pv, mut pt) = (base, base, base);
    let xs = [a[0], w * d[0], b[0]];
    let ys = [a[1], w * d[1], b[1]];
    let wts = [1.0, w, 1.0];
    for (i, ((&x, &y), &wt)) in xs.iter().zip(&ys).zip(&wts).enumerate() {
        pu.set(i, 1, x);
        pv.set(i, 1, y);
        pt.set(i, 0, wt);
        pt.set(i, 1, wt);
    }
    let ut = times(&pu, &pt);
    let vt = times(&pv, &pt);
    let sq = sum(1.0, &times(&pu, &pu), 1.0, &times(&pv, &pv));
    let tt = times(&pt, &pt);
    let h3 = sum(1.0, &sq, -1.0, &tt);
    let h4 = sum(1.0, &sq, 1.0, &tt);

    // control points, s (u) outer, t (v) inner
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for ii in 0..=4 {
        let i = if reverse_s { 4 - ii } else { ii };
        for j in 0..=2 {
            let wij = h4.at(i, j);
            if wij <= EFF_ZERO {
                return Err(not_one_patch());
            }
            let off = (e1 * (2.0 * ut.at(i, j)) + e2 * (2.0 * vt.at(i, j)) + e3 * h3.at(i, j))
                * (radius / wij);
            points.push(centre + off);
            weights.push(wij);
        }
    }
    if reverse_s {
        std::mem::swap(&mut from, &mut to);
    }
    let knots = [0.0, 1.0];
    let patch = BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 4,
        v_degree: 2,
        control_points: &points,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[5, 5],
        v_multiplicities: &[3, 3],
        u_knots: &knots,
        v_knots: &knots,
        knot_type: KnotType::PiecewiseBezierKnots,
        weights: Some(&weights),
        uv_domain: None,
    })?;
    Ok((patch, from, to))
}
