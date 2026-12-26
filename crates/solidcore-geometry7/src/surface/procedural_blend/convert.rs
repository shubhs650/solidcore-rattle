// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::convert` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
use crate::methods::*;

use super::bead::BeadFace;
use super::chamfer::{ChamferDefinition, ChamferSize};
use super::corner::{CornerDefinition, SetbackFill};
use super::exact::{ExactClass, ExactRound};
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
use super::{BlendDefinitionInput, BlendRef, ProceduralBlend, BLEND_MAX_DEPTH};
use crate::blend::blend_corner::mixed::algebra::{Crv, Side};
use crate::blend::blend_setback::{Face, FaceKind, Round};
use crate::blend::fillet_exact::class::BlendSpine;
use crate::blend::fillet_exact::class::ClassInputs;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::error::surface::SurfaceFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certificates::{self, Proof};
use crate::geom::content::ContentId;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::implicit::{AnalyticSupport, LeaderMap, SupportKind};
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::FaceId;

/// The plane `s` is, as stored. `None` for any other surface.
pub fn plane_record(s: &Surface) -> Option<PlaneSupportRecord> {
    let AnalyticSupport::Plane {
        placement,
        uv_scale,
        ..
    } = AnalyticSupport::of(s)?
    else {
        return None;
    };
    let o = placement.origin();
    let x = placement.x_axis();
    let y = placement.y_axis();
    Some(PlaneSupportRecord {
        origin: [o.x, o.y, o.z],
        x_axis: [x.x, x.y, x.z],
        y_axis: [y.x, y.y, y.z],
        uv_scale: [uv_scale.x, uv_scale.y],
    })
}

/// The cone or cylinder `s` is, as stored. `None` for any other surface.
pub fn revolution_record(s: &Surface) -> Option<RevolutionRecord> {
    let (placement, radius, semi_angle_deg) = match AnalyticSupport::of(s)? {
        AnalyticSupport::Cylinder { placement, radius } => (placement, radius, 0.0),
        AnalyticSupport::Cone {
            placement,
            base_radius,
            semi_angle_deg,
        } => (placement, base_radius, semi_angle_deg),
        _ => return None,
    };
    let o = placement.origin();
    let x = placement.x_axis();
    let y = placement.y_axis();
    Some(RevolutionRecord {
        origin: [o.x, o.y, o.z],
        x_axis: [x.x, x.y, x.z],
        y_axis: [y.x, y.y, y.z],
        radius,
        semi_angle_deg,
    })
}

/// The key a proof of `record` is kept under in the kernel's certificates
/// ([`crate::geom::certificates`]): the 128-bit digest of what is proved (`kind`), every bit of
/// the record (its debug text, which writes each double so that it reads back exactly), and the
/// kernel's tolerances and fixes. `None` when the kernel keeps no memo
/// ([`Kernel::memoize_curve_caches`] off).
///
/// The blend and offset faces of a record are certified once: when a reader's proof finishes,
/// and when a body is written to its record ([`face_definition`]), since every blend face of a
/// body is certified within its bound (docs/definitions-and-certificates.md §7 inv. 1) and its
/// record rebuilds bit for bit (inv. 9). A body that goes through one operation after another
/// comes back from each as a record, and its blends are certified once where they are made, not
/// again at every import. A procedural blend's entry written that way is its stated bound, at
/// least what the proof gives; the reader asks only whether the net is certified within it.
/// (Until solidcore#3551 this was a memo of its own, keyed by the records' text: an offset sheet
/// of a lofted face is megabytes of it, and a shell of 64 such faces emptied it again and again.)
pub fn proof_key(k: &Kernel, kind: Proof, record: &dyn std::fmt::Debug) -> Option<ContentId> {
    certificates::key_of_record(k, kind, record)
}

/// The proof `prove` gives for `record` (`kind` says what it proves; [`proof_key`]), from the
/// kernel's certificates when it finished that proof before, else proved now and kept. Only
/// a proof that finished is kept, never a refusal or a cancel.
pub fn proved_remembered(
    k: &Kernel,
    kind: Proof,
    record: &dyn std::fmt::Debug,
    prove: impl FnOnce() -> Result<f64>,
) -> Result<f64> {
    // (a record's proof takes a stated bound with "Certify geometry" off: kept at that rigor)
    let key = proof_key(k, kind, record);
    certificates::proved_once(k, key, certificates::Rigor::of(k), prove)
}

/// Keeps `bound` as the proof of `key` in the kernel's certificates, at the kernel's rigor: what
/// a kernel with "Certify geometry" off states without proving it never stands for a proof
/// ([`certificates::Rigor`]).
pub fn remember_proof(k: &Kernel, key: ContentId, bound: f64) {
    certificates::keep(k, Some(key), bound);
}

/// A face use's UV trim and the drop record beside it, as [`take_uv_trims`] takes them.
pub type HeldTrim = (
    crate::topology::EdgeuseId,
    crate::curve::curve::Curve,
    Option<Box<crate::surface::surface::p2::DropCurveFail<crate::topology::ObjectHandle>>>,
);

/// Gives each use the UV trim [`take_uv_trims`] took off it back, as it held it.
pub fn put_back_uv_trims(b: &mut crate::topology::Brep, held: Vec<HeldTrim>) -> Result<()> {
    for (eu, c, fail) in held {
        let r = b.edgeuse_mut(eu)?;
        r.uv_trim_curve = Some(c);
        r.drop_curve_fail = fail;
    }
    Ok(())
}

/// The record of a multi-section blend's surface (`sweep::section_blend`, #3140): its
/// definition and its net, every number as the kernel stores it.
///
/// # Errors
///
/// `InvalidInput` for a surface that is not a section blend's, or a net that is not a
/// B-spline surface; those of the form.
pub fn section_blend_to_record(surface: &Surface) -> Result<SectionBlendRecord> {
    use crate::sweep::section_blend::EndOrder;
    let Some(BlendRef::SectionBlend { blend, net }) = surface.procedural_blend() else {
        return Err(SolidError::invalid_input(
            OP_SECTION_TO,
            "the surface is not a section blend's",
        ));
    };
    let SurfaceKind::BSpline(form) = net.kind() else {
        return Err(SolidError::invalid_input(
            OP_SECTION_TO,
            "a section blend's net is a B-spline surface",
        ));
    };
    let xyz = |p: Point3| [p.x, p.y, p.z];
    let order = |o: EndOrder| match o {
        EndOrder::G0 => EndOrderRecord::G0,
        EndOrder::G1 => EndOrderRecord::G1,
        EndOrder::G2 => EndOrderRecord::G2,
        EndOrder::G3 => EndOrderRecord::G3,
    };
    let [o0, o1] = blend.orders();
    Ok(SectionBlendRecord {
        sections: blend
            .sections()
            .iter()
            .map(|section| {
                section
                    .iter()
                    .map(|f| SectionFrameRecord {
                        p: xyz(f.p),
                        leave: xyz(f.leave),
                        bend: xyz(f.bend),
                        bend_change: xyz(f.bend_change),
                    })
                    .collect()
            })
            .collect(),
        orders: [order(o0), order(o1)],
        crown: blend.crown(),
        motions: blend
            .motions()
            .iter()
            .map(|m| MotionRecord {
                origin: xyz(m.rotate_n_move.origin()),
                x_axis: xyz(m.rotate_n_move.x_axis()),
                y_axis: xyz(m.rotate_n_move.y_axis()),
                scale: m.scale.map(xyz),
            })
            .collect(),
        net: surface_record(form)?,
    })
}

/// The multi-section blend's surface a record holds, its definition kept on it, not yet
/// re-certified: [`section_blend_rebuild`] does that.
///
/// # Errors
///
/// `InvalidInput` for a record its structural check refuses
/// ([`SectionBlendRecord::validate`]); those of making the net.
pub fn section_blend_from_record(rec: &SectionBlendRecord) -> Result<Surface> {
    use crate::geom::axis2_placement::Axis2Placement;
    use crate::sweep::section_blend::{EndOrder, Motion, SectionBlendDefinition, SectionFrame};
    rec.validate()
        .map_err(|e| SolidError::invalid_input(OP_SECTION_FROM, e.reason))?;
    let p = |a: [f64; 3]| Point3::new(a[0], a[1], a[2]);
    let order = |o: EndOrderRecord| match o {
        EndOrderRecord::G0 => EndOrder::G0,
        EndOrderRecord::G1 => EndOrder::G1,
        EndOrderRecord::G2 => EndOrder::G2,
        EndOrderRecord::G3 => EndOrder::G3,
    };
    let sections = rec
        .sections
        .iter()
        .map(|section| {
            section
                .iter()
                .map(|f| SectionFrame {
                    p: p(f.p),
                    leave: p(f.leave),
                    bend: p(f.bend),
                    bend_change: p(f.bend_change),
                })
                .collect()
        })
        .collect();
    let motions = rec
        .motions
        .iter()
        .map(|m| Motion {
            rotate_n_move: Axis2Placement::from_stored(p(m.origin), p(m.x_axis), p(m.y_axis)),
            scale: m.scale.map(p),
        })
        .collect();
    let [o0, o1] = rec.orders;
    let definition =
        SectionBlendDefinition::from_parts(sections, [order(o0), order(o1)], rec.crown, motions);
    let mut net = Surface::from(surface_of(&rec.net)?);
    net.set_section_blend_definition(definition);
    Ok(net)
}

/// [`section_blend_from_record`] and the net re-certified against the definition
/// ([`crate::sweep::section_blend::SectionBlendDefinition::recertify`]): refused unless the
/// definition rebuilds it exactly.
///
/// # Errors
///
/// Those of [`section_blend_from_record`] and of the re-certification.
pub fn section_blend_rebuild(rec: &SectionBlendRecord) -> Result<Surface> {
    let net = section_blend_from_record(rec)?;
    if let Some(BlendRef::SectionBlend { blend, net: n }) = net.procedural_blend() {
        blend.recertify(n)?;
    }
    Ok(net)
}
