// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::support_plan` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::support_plan::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::tangent_rollover::Inputs;
use super::session_corner_of_vertex;
use crate::blend::fillet_corner::p3::FilletCornerKind;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::query::brep::LazyBrep;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

/// The tolerance within which an edge's curve is proved to lie on a line.
pub const CURVE_TOL: f64 = 1.0e-8;

/// The most intervals [`trig_roots`] holds at once.
pub const TRIG_INTERVALS: usize = 256;

/// The half width, in radians, below which [`trig_roots`] gives an interval up as undecided.
pub const TRIG_WIDTH: f64 = 1.0e-10;

/// The operation a cancellation found while the roots are isolated is reported in.
pub const OP_ROOTS: &str = "blend::fillet_executive::session::support_plan::trig_roots";

/// Whether the face beyond a smooth edge lies on the surface of the face rolled off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferKind {
    /// The same surface, held as two faces.
    SameSurface,
    /// Another surface, tangent along the edge.
    NewSurface,
}

/// A rail's crossing of a smooth edge of its face onto the face beyond.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transfer {
    pub side: usize,
    pub edge: EdgeId,
    pub edge_param: f64,
    pub from: FaceId,
    pub onto: FaceId,
    pub kind: TransferKind,
    /// Whether the reached face's normal opposes the normal of the face rolled off.
    pub opposite: bool,
    pub section: Section,
}

/// A rail's end: its crossing of a sharp edge of its face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndEvent {
    pub side: usize,
    pub edge: EdgeId,
    pub edge_param: f64,
    pub section: Section,
}

/// How the cutting face's plane meets the ball sections of the transfers.
#[derive(Debug, Clone, PartialEq)]
pub enum RunOut {
    /// Each of the last `ks.len()` sections is crossed once, at these points in order toward
    /// the end; no earlier one is met.
    Chain { ks: Vec<Point3> },
    /// The last section is crossed twice, no other is met.
    Twice { k_plane: Point3, k_side: Point3 },
}

/// The plan of one end of a solver; it exists only where it is kept.
#[derive(Debug, Clone, PartialEq)]
pub struct EndPlan {
    /// The body vertex of the end.
    pub at: VertexId,
    pub transfers: Vec<Transfer>,
    /// By side: the end of the rail on the fixed face and of the rail that transfers.
    pub end_events: [EndEvent; 2],
    pub cutting_face: FaceId,
    pub run_out: RunOut,
    pub bound: Section,
    pub event_radius: f64,
}

/// Why an end has no plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoPlan {
    /// Not a constant round of circular section (G1).
    NotARound,
    /// Not an End of one blended edge at its vertex (G2).
    NotAnEnd,
    /// A support that is neither a plane nor a circular cylinder, or an edge of a face
    /// visited whose curve is of no class read here.
    Class,
    /// No fixed plane: both first supports are curved, or the fixed plane is parallel to the
    /// side's cylinder (G3).
    FixedSupport,
    /// An event could not be certified or validated (G5), with the check that failed.
    Uncertified(&'static str),
    /// The rail on the fixed face transfers (G4).
    FixedTransfers,
    /// The rails end on different faces, or the cutting face is not a plane (G3).
    CuttingFace,
    /// Not exactly one transfer onto another surface, or it reaches no plane (G4).
    Transfers,
    /// The run-out is neither a chain nor twice, or the cutting plane reaches the solver's far
    /// end, or the last piece is parallel to the cutting plane (G6).
    RunOut,
    /// The piece on the reached face is below the tolerance's resolution (T2).
    BelowResolution,
}

/// Two unit vectors square to the unit `axis` and to each other, right-handed with it.
pub fn frame_of(axis: Vec3) -> Option<(Vec3, Vec3)> {
    let seed = if axis.x.abs() <= axis.y.abs() && axis.x.abs() <= axis.z.abs() {
        Vec3::new(1.0, 0.0, 0.0)
    } else if axis.y.abs() <= axis.z.abs() {
        Vec3::new(0.0, 1.0, 0.0)
    } else {
        Vec3::new(0.0, 0.0, 1.0)
    };
    let e1 = across(seed, axis).unitize().ok()?;
    Some((e1, axis.cross(e1)))
}

/// The roots of a locus on a surface: the centres, or `None` where they are not certified.
pub type Roots = Option<Vec<Point3>>;

/// `h0 + h1 cos t + h2 sin t + h3 cos 2t + h4 sin 2t` and its derivative at `t`.
pub fn trig_eval(h: [f64; 5], t: f64) -> (f64, f64) {
    let [h0, h1, h2, h3, h4] = h;
    let (c, s) = (det::cos(t), det::sin(t));
    let (c2, s2) = (det::cos(2.0 * t), det::sin(2.0 * t));
    (
        h0 + h1 * c + h2 * s + h3 * c2 + h4 * s2,
        -h1 * s + h2 * c - 2.0 * h3 * s2 + 2.0 * h4 * c2,
    )
}

/// The face's plane or cylinder with its surface's normal.
pub fn face_quadric(k: &Kernel, b: &Brep, face: FaceId, tol: f64) -> Result<Option<BlendQuadric>> {
    let Some(surface) = face2::surface(b, face)? else {
        return Ok(None);
    };
    let q = BlendQuadric::from_surface(k, surface, face2::uv_domain(b, face)?.mid(), tol)?;
    Ok(matches!(q.kind, QuadricKind::Plane | QuadricKind::Cylinder).then_some(q))
}

/// A root on an edge of a face a rail rolls on.
#[derive(Debug, Clone, Copy)]
pub struct Candidate {
    /// 0: the fixed side's rail, 1: the rail that transfers (walk order, not the solver's).
    pub walker: usize,
    pub edge: EdgeId,
    pub edge_param: f64,
    pub centre: Point3,
    pub advance: f64,
    /// Strictly inside its edge: not within the tolerance of an end of it.
    pub clean: bool,
}
