// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::convert` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
pub(crate) use ::solidcore_geometry10::surface::procedural_blend::convert::*;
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
use crate::blend::fillet_exact::class::{classify_supports, BlendSpine, ClassInputs};
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::station::as_b_spline;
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

/// [`exact_from_record`] and the net re-certified against the definition
/// ([`ExactRound::recertify`]: the class read again from the supports, the net on its
/// surface), refused unless it is.
///
/// # Errors
///
/// Those of [`exact_from_record`] and [`ExactRound::recertify`].
pub fn exact_rebuild(k: &Kernel, rec: &ExactRoundRecord) -> Result<Surface> {
    let net = exact_from_record(k, rec)?;
    if let Some(blend) = net.procedural_blend() {
        blend.recertify(k)?;
    }
    Ok(net)
}

/// The surface a face's definition makes on its net `net` (the face's surface as built from its
/// record, a NURBS surface): the definition made from the record exactly ([`from_record`],
/// [`exact_from_record`]) and the net certified against it again. `Ok(Err(eps))`, with the bound
/// the definition states, where the net is not certified: the definition and its net disagree.
///
/// # Errors
///
/// `InvalidInput` for a net that is not a NURBS surface; those of the rebuilds; a cancel as it is.
pub fn definition_surface(
    k: &Kernel,
    definition: &FaceDefinition,
    net: &Surface,
) -> Result<std::result::Result<Surface, f64>> {
    definition_surface_proved(k, definition, net, Remembered::Taken)
}

/// Not the fork (#23148): [`definition_surface`] with a procedural blend's or an exact round's
/// proof run now, never taken from the kernel's certificates: what a reader on another kernel
/// proves. The writer keeps the proof of the definition it writes as finished
/// ([`face_definition`]), and an exact round's proof made from the record classifies its
/// supports again, so a check that the record reads back elsewhere runs it here. An offset's
/// proof is on the numbers themselves, as kept.
///
/// # Errors
///
/// Those of [`definition_surface`].
pub fn definition_surface_afresh(
    k: &Kernel,
    definition: &FaceDefinition,
    net: &Surface,
) -> Result<std::result::Result<Surface, f64>> {
    definition_surface_proved(k, definition, net, Remembered::Ignored)
}

/// [`definition_surface`], its proofs taken from the kernel's certificates or run now.
fn definition_surface_proved(
    k: &Kernel,
    definition: &FaceDefinition,
    net: &Surface,
    remembered: Remembered,
) -> Result<std::result::Result<Surface, f64>> {
    let Some(form) = as_b_spline(k, net)? else {
        return Err(SolidError::invalid_input(
            OP_ADOPT,
            "a blend face's net is not a NURBS surface",
        ));
    };
    let net = surface_record(&form)?;
    // (a cancel, or a certificate's work budget spent, ends the operation; any other failure
    // of the certificate refuses the net)
    let certified = |r: Result<f64>, eps: f64| match r {
        Ok(_) => Ok(Ok(())),
        Err(e) if e.is_cancelled() || e.is_not_certified() => Err(e),
        Err(_) => Ok(Err(eps)),
    };
    Ok(match definition {
        FaceDefinition::Procedural(d) => {
            let record = ProceduralBlendRecord {
                definition: (**d).clone(),
                net,
            };
            let mut pb = from_record(k, &record)?;
            // A fast read takes the stated bound and marks the blend. A certifying read still
            // proves it, and does not mark it.
            if k.uncertified() {
                pb.mark_uncertified();
            }
            let proof = match remembered {
                Remembered::Taken => recertify_remembered(k, &pb, &record),
                Remembered::Ignored => pb.recertify(k),
            };
            certified(proof, d.bound)?.map(|()| Surface::from(pb))
        }
        FaceDefinition::ExactRound(d) => {
            let rec = ExactRoundRecord {
                class: d.class,
                supports: d.supports.clone(),
                radius: d.radius,
                order: d.order,
                leader: d.leader.clone(),
                inputs: d.inputs,
                chamfer: d.chamfer,
                leader_map: d.leader_map,
                net: ExactNetRecord {
                    kind: d.net_kind,
                    form: net,
                },
            };
            let made = exact_from_record(k, &rec)?;
            let proved = match made.procedural_blend() {
                // "Certify geometry" off takes a record's exact round as it is stated (§4.7); it
                // was proved where it was built (`ExactRound::recertify`)
                Some(_) if k.uncertified() => Ok(()),
                Some(blend) => {
                    let proof = match remembered {
                        Remembered::Taken => {
                            proved_remembered(k, PROOF_EXACT, &rec, || blend.recertify(k))
                        }
                        Remembered::Ignored => blend.recertify(k),
                    };
                    certified(proof, 0.0)?
                }
                None => Ok(()),
            };
            proved.map(|()| made)
        }
        FaceDefinition::Offset(d) => {
            let mut definition = OffsetDefinition::from_record(k, d)?;
            let sheet = form.into_owned();
            // a net the certificate refuses for its own reason (a rational one) refuses typed; a net
            // proved past the stored bound is not certified within it, unless the bound is the one
            // stated for these numbers before the proof counted its rounding (#28777): it takes
            // the bound proved now
            let proved = proved_offset(k, d, &definition, &sheet)?;
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
            if !(proved <= d.bound) && !definition.take_proof_of_old_bound(k, &sheet, proved)? {
                return Ok(Err(proved));
            }
            // As the procedural arm: a fast read marks the stated bound; a certifying read does not.
            if k.uncertified() {
                crate::surface::offset_definition::mark_uncertified(&mut definition);
            }
            let mut surface = Surface::from(sheet);
            surface.set_offset_definition(definition);
            Ok(surface)
        }
        FaceDefinition::BlendOffset(_) => {
            return Err(SolidError::Unsupported {
                operation: OP_ADOPT,
                reason: "an offset of a blend by its definition needs the first-order certificate, which this kernel does not have",
            });
        }
    })
}

/// Give each face of `faces` its definition back: its net is the face's surface as it was
/// built (a NURBS surface), the definition is made from the record exactly ([`from_record`],
/// [`exact_from_record`]) and the net certified against it again, and the face's surface becomes
/// the blend (`SetSurface`; `key_of` names a face as the body's notifications do). A net its
/// definition does not certify refuses the face ([`SolidError::DefinitionNotCertified`]): a
/// record's blend is never an operand until it is certified (docs/definitions-and-certificates.md
/// §7 inv. 8).
///
/// # Errors
///
/// [`SolidError::DefinitionNotCertified`] naming the first face refused; `InvalidInput` for a
/// face without a NURBS surface; those of the rebuilds and of `SetSurface`. A cancel passes
/// through as it is.
pub fn adopt_definitions(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    key_of: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
    faces: &[(FaceId, FaceDefinition)],
) -> Result<()> {
    for (f, definition) in faces {
        let face = *f;
        let made = {
            let surface =
                b.face(face)?.surface.as_ref().ok_or_else(|| {
                    SolidError::invalid_input(OP_ADOPT, "a face without a surface")
                })?;
            definition_surface(k, definition, surface)?
        };
        let made = made.map_err(|eps| SolidError::DefinitionNotCertified {
            operation: OP_ADOPT,
            face: EntityRef::Face(face),
            eps,
        })?;
        // the blend is its net with the definition over it, on the net's parameters: the UV
        // trims the face's uses hold on the net (the record's, as the blend's own trims were
        // written) are its trims still, so they are kept across the surface change, which
        // drops them (`SetSurface`'s `ChangeGeometry`); the gaps it resets were the net's
        let trims = take_uv_trims(b, face)?;
        crate::topology::face::p1::set_surface(
            k,
            b,
            face,
            key_of(EntityRef::Face(face)),
            made,
            true,
        )?;
        put_back_uv_trims(b, trims)?;
    }
    Ok(())
}

/// Takes the UV trims (and their drop records) off the uses of face `f`'s loops, on both of
/// its face uses, for [`put_back_uv_trims`].
fn take_uv_trims(b: &mut crate::topology::Brep, f: FaceId) -> Result<Vec<HeldTrim>> {
    let mut held = Vec::new();
    for eu in crate::topology::face::p4::upward_edgeuses(b, f, false, None)? {
        let mate = crate::topology::edgeuse::p1::mate(b, eu)?;
        for x in [Some(eu), mate].into_iter().flatten() {
            let r = b.edgeuse_mut(x)?;
            if let Some(c) = r.uv_trim_curve.take() {
                held.push((x, c, r.drop_curve_fail.take()));
            }
        }
    }
    Ok(held)
}

/// [`adopt_definitions`] for faces the caller knows were built with "Certify geometry" off
/// (docs/definitions-and-certificates.md §4.7): a procedural blend's definition is made from
/// the record and marked ([`ProceduralBlend::is_uncertified`]), its stated bound taken as it is
/// and never refused; any other definition is adopted as [`adopt_definitions`] adopts it.
///
/// # Errors
///
/// Those of [`adopt_definitions`], but for a procedural blend's net not certified.
pub fn adopt_unchecked_definitions(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    key_of: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
    faces: &[(FaceId, FaceDefinition)],
) -> Result<()> {
    for (f, definition) in faces {
        if let FaceDefinition::Offset(d) = definition {
            adopt_unchecked_offset(k, b, key_of, *f, d)?;
            continue;
        }
        let FaceDefinition::Procedural(d) = definition else {
            adopt_definitions(k, b, key_of, &[(*f, definition.clone())])?;
            continue;
        };
        let face = *f;
        let made = {
            let surface =
                b.face(face)?.surface.as_ref().ok_or_else(|| {
                    SolidError::invalid_input(OP_ADOPT, "a face without a surface")
                })?;
            let Some(form) = as_b_spline(k, surface)? else {
                return Err(SolidError::invalid_input(
                    OP_ADOPT,
                    "a blend face's net is not a NURBS surface",
                ));
            };
            let record = ProceduralBlendRecord {
                definition: (**d).clone(),
                net: surface_record(&form)?,
            };
            let mut pb = from_record(k, &record)?;
            pb.mark_uncertified();
            Surface::from(pb)
        };
        // the blend is its net with the definition over it, on the net's parameters: the
        // face's uses keep the UV trims the record gives them across the surface change, as
        // [`adopt_definitions`] keeps them (else the first check, bounds or measure of the
        // body made each again, dropping points on the definition S)
        let trims = take_uv_trims(b, face)?;
        crate::topology::face::p1::set_surface(
            k,
            b,
            face,
            key_of(EntityRef::Face(face)),
            made,
            true,
        )?;
        put_back_uv_trims(b, trims)?;
    }
    Ok(())
}

/// [`adopt_unchecked_definitions`] for an offset sheet built with "Certify geometry" off: its
/// definition made from the record exactly, its stated bound taken as it is and marked
/// ([`crate::surface::offset_definition::OffsetDefinition::is_uncertified`]), never refused for
/// want of a proof.
fn adopt_unchecked_offset(
    k: &Kernel,
    b: &mut crate::topology::Brep,
    key_of: &dyn Fn(EntityRef) -> crate::geom::object::ObjectRef,
    face: FaceId,
    d: &OffsetDefinitionRecord,
) -> Result<()> {
    let made = {
        let surface = b
            .face(face)?
            .surface
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP_ADOPT, "a face without a surface"))?;
        let Some(form) = as_b_spline(k, surface)? else {
            return Err(SolidError::invalid_input(
                OP_ADOPT,
                "an offset face's net is not a NURBS surface",
            ));
        };
        let mut definition = OffsetDefinition::from_record(k, d)?;
        crate::surface::offset_definition::mark_uncertified(&mut definition);
        let mut surface = Surface::from(form.into_owned());
        surface.set_offset_definition(definition);
        surface
    };
    // (the sheet is its net, on the net's parameters: its uses keep their UV trims across the
    // surface change, as [`adopt_definitions`] keeps them)
    let trims = take_uv_trims(b, face)?;
    crate::topology::face::p1::set_surface(k, b, face, key_of(EntityRef::Face(face)), made, true)?;
    put_back_uv_trims(b, trims)?;
    Ok(())
}

/// [`corner_from_record`] and the net re-certified against the definition
/// ([`CornerDefinition::recertify`]), refused unless it is.
///
/// # Errors
///
/// Those of [`corner_from_record`] and [`CornerDefinition::recertify`].
pub fn corner_rebuild(k: &Kernel, rec: &CornerRecord) -> Result<Surface> {
    let net = corner_from_record(k, rec)?;
    if let Some(blend) = net.procedural_blend() {
        blend.recertify(k)?;
    }
    Ok(net)
}

/// [`draft_from_record`] and the net re-certified against the definition
/// ([`crate::offset::draft::definition::DraftDefinition::recertify`]), refused unless it is.
///
/// # Errors
///
/// Those of [`draft_from_record`] and of the re-certification.
pub fn draft_rebuild(k: &Kernel, rec: &DraftRecord) -> Result<Surface> {
    let net = draft_from_record(k, rec)?;
    if let Some(d) = net.procedural_blend() {
        d.recertify(k)?;
    }
    Ok(net)
}

/// [`foot_blend_from_record`] and the net checked against the definition
/// ([`crate::blend::foot_blend::FootBlendDefinition::recertify`]): refused unless the
/// definition rebuilds it, to rounding.
///
/// # Errors
///
/// Those of [`foot_blend_from_record`] and of the check.
pub fn foot_blend_rebuild(k: &Kernel, rec: &FootBlendRecord) -> Result<Surface> {
    let net = foot_blend_from_record(k, rec)?;
    if let Some(blend) = net.procedural_blend() {
        blend.recertify(k)?;
    }
    Ok(net)
}
