// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::convert` has in this crate, besides all that the crates below have under this name.


use super::bead::BeadFace;
use super::chamfer::{ChamferDefinition, ChamferSize};
use super::exact::ExactClass;
use super::record::{
    BeadEndRecord, EndOrderRecord, FootBlendRecord, FootRampRecord, MotionRecord,
    SectionBlendRecord, SectionFrameRecord,
};
use super::record::{
    BezierCurveRecord, BlendDefinitionRecord, ChamferKindRecord, ChamferRecord, ChamferSizeRecord,
    ClassInputsRecord, CornerRecord, DraftRecord, EndCornerRecord, ExactClassRecord,
    ExactNetKindRecord, ExactNetRecord, ExactRoundDefinition, ExactRoundRecord, FaceDefinition,
    LeaderMapRecord, MixedCornerRecord, MixedSideRecord, NurbsCurveRecord, NurbsSurfaceRecord,
    OffsetDefinitionRecord, ParameterMapRecord, PlaneRecord, PlaneSupportRecord,
    ProceduralBlendRecord, QuadricKindRecord, QuadricRecord, RadiusRecord, RevolutionRecord,
    SetbackCornerRecord, SetbackRoundRecord, SupportKindRecord, SupportRecord, SweptCornerRecord,
    TightCornerRecord,
};
use super::BLEND_MAX_DEPTH;
use crate::blend::blend_corner::mixed::algebra::{Crv, Side};
use crate::blend::blend_setback::Face;
use crate::blend::blend_setback::FaceKind;
use crate::blend::fillet_exact::class::BlendSpine;
use crate::blend::fillet_exact::class::ClassInputs;
use crate::error::surface::SurfaceFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certificates::{self, Proof};
use crate::geom::content::ContentId;
use crate::geom::vector2d::Point2;
use crate::math::Point3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::implicit::LeaderMap;
use crate::surface::implicit::SupportKind;
use crate::topology::FaceId;

pub const OP_TO: &str = "surface::procedural_blend::convert::to_record";
pub const OP_SUPPORT: &str = "surface::procedural_blend::convert::surface_of_support";
pub const OP_FROM: &str = "surface::procedural_blend::convert::from_record";
pub const OP_FACE: &str = "surface::procedural_blend::convert::rebuild_for_face";

/// The kernel's kind a record's label names.
pub const fn kind_of(k: SupportKindRecord) -> Option<SupportKind> {
    match k {
        SupportKindRecord::Free => None,
        SupportKindRecord::Plane => Some(SupportKind::Plane),
        SupportKindRecord::Cylinder => Some(SupportKind::Cylinder),
        SupportKindRecord::Cone => Some(SupportKind::Cone),
        SupportKindRecord::Sphere => Some(SupportKind::Sphere),
        SupportKindRecord::Torus => Some(SupportKind::Torus),
    }
}

pub fn to_u32(x: usize) -> Result<u32> {
    u32::try_from(x).map_err(|_| SolidError::invalid_input(OP_TO, "a count past u32"))
}

/// A NURBS curve's stored numbers.
pub fn curve_record(c: &BSplineCurve) -> Result<NurbsCurveRecord> {
    let nurb = c
        .nurb
        .as_ref()
        .ok_or_else(|| SolidError::surface(OP_TO, SurfaceFailure::CurveWithoutNurb))?;
    let rational = nurb.is_rational();
    let points_3d = nurb.is_3d();
    let cpts = nurb.cpts();
    Ok(NurbsCurveRecord {
        dim: u32::try_from(c.dim)
            .map_err(|_| SolidError::surface(OP_TO, SurfaceFailure::CurveDimensionTooLarge))?,
        points_3d,
        degree: to_u32(nurb.degree())?,
        knots: nurb.knots().to_vec(),
        points: cpts
            .iter()
            .map(|p| [p.x, p.y, if points_3d { p.z } else { 0.0 }])
            .collect(),
        weights: rational.then(|| cpts.iter().map(|p| p.w).collect()),
    })
}

/// A NURBS surface's stored numbers.
pub fn surface_record(s: &BSplineSurface) -> Result<NurbsSurfaceRecord> {
    let nurb = s.gw_nurb().ok_or_else(|| {
        Failure::new(OP_TO, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let rational = nurb.is_rational();
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for row in nurb.rows() {
        for p in row {
            points.push([p.x, p.y, p.z]);
            weights.push(p.w);
        }
    }
    Ok(NurbsSurfaceRecord {
        u_degree: to_u32(nurb.p())?,
        v_degree: to_u32(nurb.q())?,
        u_count: to_u32(nurb.n().saturating_add(1))?,
        v_count: to_u32(nurb.m().saturating_add(1))?,
        u_knots: nurb.u_knots().to_vec(),
        v_knots: nurb.v_knots().to_vec(),
        points,
        weights: rational.then_some(weights),
    })
}

/// `degree` as a kernel degree: 1 to `NL_MAXDEG` (the NURBS evaluators size their stack
/// arrays by it, as the database readers check).
fn degree_of(degree: u32) -> Result<usize> {
    let p = degree as usize;
    if !(1..=MAX_DEGREE).contains(&p) {
        return Err(SolidError::invalid_input(
            OP_FROM,
            "a degree is 1 to the kernel's highest",
        ));
    }
    Ok(p)
}

fn non_decreasing(knots: &[f64]) -> Result<()> {
    if knots.windows(2).all(|w| matches!(w, [a, b] if a <= b)) {
        Ok(())
    } else {
        Err(SolidError::invalid_input(
            OP_FROM,
            "a knot vector decreases",
        ))
    }
}

/// The stored point `i` of a record (weighted when rational).
fn stored_point(
    points: &[[f64; 3]],
    weights: Option<&Vec<f64>>,
    i: usize,
    z: bool,
) -> Result<CPoint> {
    let [x, y, pz] = *points.get(i).ok_or_else(|| {
        SolidError::surface(
            OP_FROM,
            SurfaceFailure::Defect {
                why: "a stored point past the record's points was asked for, though its readers ask only below its point count (a surface's u_count * v_count), which the record's check or the kernel's own writing of it guarantees",
            },
        )
    })?;
    let w = match weights {
        Some(ws) => {
            let w = *ws.get(i).ok_or_else(|| {
                SolidError::surface(
                    OP_FROM,
                    SurfaceFailure::Defect {
                        why: "a stored weight past the record's weights was asked for, though a rational record has a weight per point, which its check or the kernel's own writing of it guarantees",
                    },
                )
            })?;
            if w.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
                return Err(SolidError::invalid_input(
                    OP_FROM,
                    "a weight is not positive",
                ));
            }
            w
        }
        None => NOW,
    };
    Ok(CPoint::new(x, y, if z { pz } else { NOZ }, w))
}

/// The curve a record holds, its NURB as stored (no knot fix-up).
pub fn curve_of(r: &NurbsCurveRecord) -> Result<BSplineCurve> {
    let p = degree_of(r.degree)?;
    non_decreasing(&r.knots)?;
    let mut pw = Vec::new();
    for i in 0..r.points.len() {
        pw.push(stored_point(&r.points, r.weights.as_ref(), i, r.points_3d)?);
    }
    let nurb = NurbCurve::new(pw, p, r.knots.clone())?;
    let dim = u64::from(r.dim);
    Ok(BSplineCurve {
        nurb: Some(nurb),
        ..BSplineCurve::new(dim)
    })
}

/// The surface a record holds, its NURB as stored (no knot fix-up).
pub fn surface_of(r: &NurbsSurfaceRecord) -> Result<BSplineSurface> {
    let p = degree_of(r.u_degree)?;
    let q = degree_of(r.v_degree)?;
    non_decreasing(&r.u_knots)?;
    non_decreasing(&r.v_knots)?;
    let (nu, nv) = (r.u_count as usize, r.v_count as usize);
    let mut net = Vec::new();
    for i in 0..nu {
        let mut row = Vec::new();
        for j in 0..nv {
            let at = i
                .checked_mul(nv)
                .and_then(|x| x.checked_add(j))
                .ok_or_else(|| {
                    SolidError::surface(
                        OP_FROM,
                        SurfaceFailure::Defect {
                            why: "a stored point's index i * v_count + j overflows, though it is below u_count * v_count, the point count, which the record's check or the kernel's own writing of it guarantees",
                        },
                    )
                })?;
            row.push(stored_point(&r.points, r.weights.as_ref(), at, true)?);
        }
        net.push(row);
    }
    let nurb = NurbSurface::new(net, p, q, r.u_knots.clone(), r.v_knots.clone())?;
    Ok(BSplineSurface {
        nurb: Some(nurb).into(),
        ..BSplineSurface::new()
    })
}

pub const OP_EXACT_TO: &str = "surface::procedural_blend::convert::exact_to_record";
pub const OP_EXACT_FROM: &str = "surface::procedural_blend::convert::exact_from_record";

pub const OP_ADOPT: &str = "surface::procedural_blend::convert::adopt_definitions";

/// Whether [`definition_surface_proved`] takes a proof the kernel's certificates keep.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Remembered {
    /// Taken where kept, kept where made.
    Taken,
    /// Proved now.
    Ignored,
}

/// What [`proved_remembered`] proves for a procedural blend's record.
pub const PROOF_PROCEDURAL: Proof = Proof::ProceduralBlend;
/// What it proves for an exact round's record.
pub const PROOF_EXACT: Proof = Proof::ExactRound;

/// A chamfer's sizes as their record (#2486).
pub fn chamfer_record(c: ChamferDefinition) -> ChamferRecord {
    ChamferRecord {
        size: match c.size {
            ChamferSize::Distances(x) => ChamferSizeRecord::Distances(x),
            ChamferSize::DistanceAngle { distance, angle } => {
                ChamferSizeRecord::DistanceAngle { distance, angle }
            }
            ChamferSize::Chord(l) => ChamferSizeRecord::Chord(l),
        },
        wedge: c.wedge,
        kind: ChamferKindRecord::Offsets,
    }
}

/// The refusal of a chamfer whose setbacks hold at every station
/// ([`ChamferKindRecord::Setbacks`], [`RadiusRecord::Edge`]): its record is defined, its
/// construction and certificate not yet, and reading it as offsets would build another body.
pub fn setbacks_not_built() -> SolidError {
    SolidError::Unsupported {
        operation: OP_CHAMFER_OF,
        reason: "a chamfer whose setbacks hold at every station is not built yet",
    }
}

const OP_CHAMFER_OF: &str = "surface::procedural_blend::convert::chamfer_of";

/// The chamfer's sizes a record holds, checked ([`ChamferDefinition::new`]); a chamfer of
/// setbacks is refused ([`setbacks_not_built`]).
///
/// # Errors
///
/// `Unsupported` for a chamfer of setbacks; those of [`ChamferDefinition::new`].
pub fn chamfer_of(c: &ChamferRecord) -> Result<ChamferDefinition> {
    if c.is_setbacks() {
        return Err(setbacks_not_built());
    }
    ChamferDefinition::new(
        match c.size {
            ChamferSizeRecord::Distances(x) => ChamferSize::Distances(x),
            ChamferSizeRecord::DistanceAngle { distance, angle } => {
                ChamferSize::DistanceAngle { distance, angle }
            }
            ChamferSizeRecord::Chord(l) => ChamferSize::Chord(l),
        },
        c.wedge,
    )
}

pub const OP_CORNER_TO: &str = "surface::procedural_blend::convert::corner_to_record";
pub const OP_CORNER_FROM: &str = "surface::procedural_blend::convert::corner_from_record";

/// A piecewise Bezier curve's record.
/// A Setback face's quadric as a record (#2343); `None` for a plane.
pub fn quadric_record(f: &Face) -> Option<QuadricRecord> {
    let kind = match f.kind {
        FaceKind::Plane => return None,
        FaceKind::Cylinder => QuadricKindRecord::Cylinder,
        FaceKind::Cone => QuadricKindRecord::Cone,
        FaceKind::Sphere => QuadricKindRecord::Sphere,
    };
    Some(QuadricRecord {
        kind,
        axis: [f.axis.x, f.axis.y, f.axis.z],
        radius: f.radius,
        slope: f.slope,
        side: f.side,
    })
}

/// A Setback face from its record: its plane, or the quadric it is (#2343).
pub fn setback_face_of(f: &PlaneRecord) -> Face {
    let p = |a: [f64; 3]| Point3::new(a[0], a[1], a[2]);
    let plane = Face::plane(p(f.point), p(f.normal));
    match &f.quadric {
        None => plane,
        Some(q) => Face {
            kind: match q.kind {
                QuadricKindRecord::Cylinder => FaceKind::Cylinder,
                QuadricKindRecord::Cone => FaceKind::Cone,
                QuadricKindRecord::Sphere => FaceKind::Sphere,
            },
            axis: p(q.axis),
            radius: q.radius,
            slope: q.slope,
            side: q.side,
            ..plane
        },
    }
}

pub fn bezier_record(c: &Crv) -> BezierCurveRecord {
    BezierCurveRecord {
        brk: c.brk.clone(),
        seg: c.seg.clone(),
    }
}

/// The piecewise Bezier curve a record holds.
pub fn bezier_of(r: &BezierCurveRecord) -> Crv {
    Crv {
        brk: r.brk.clone(),
        seg: r.seg.clone(),
    }
}

/// A Mixed side's record.
pub fn side_record(s: &Side) -> MixedSideRecord {
    MixedSideRecord {
        c: bezier_record(&s.c),
        dir: bezier_record(&s.dir),
        shared: s.shared,
        val: s.val,
        der: s.der,
        dir_val: s.dir_val,
        dir_der: s.dir_der,
        dir_k: s.dir_k,
        t: bezier_record(&s.t),
        has_t: s.has_t,
    }
}

/// The Mixed side a record holds.
pub fn side_of(r: &MixedSideRecord) -> Side {
    Side {
        c: bezier_of(&r.c),
        dir: bezier_of(&r.dir),
        shared: r.shared,
        val: r.val,
        der: r.der,
        dir_val: r.dir_val,
        dir_der: r.dir_der,
        dir_k: r.dir_k,
        t: bezier_of(&r.t),
        has_t: r.has_t,
    }
}

pub const OP_DRAFT_TO: &str = "surface::procedural_blend::convert::draft_to_record";

pub const OP_SECTION_TO: &str = "surface::procedural_blend::convert::section_blend_to_record";
pub const OP_SECTION_FROM: &str = "surface::procedural_blend::convert::section_blend_from_record";

pub const OP_FOOT_TO: &str = "surface::procedural_blend::convert::foot_blend_to_record";
pub const OP_FOOT_FROM: &str = "surface::procedural_blend::convert::foot_blend_from_record";
