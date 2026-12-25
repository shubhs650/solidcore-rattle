// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::piecewise` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::invalid;
use super::FilletObject;
use crate::blend::fillet_geom::p1::{FilletGeomType, FilletSurfaceStorage};
use crate::boolean::merge::p4::{notification_key, KernelManifoldIntersector};
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{ids, Attribute, AttributeValue, Behavior, ObjectKey};
use crate::geom::context::{MarkLock, MarkType, ALL_MARKS};
use crate::geom::object::ObjectRef;
use crate::geom::tol::Relation;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3, EFF_ZERO};
use crate::nurbs::knots::Side;
use crate::sweep::topology_sweep::access::SweepAccess;
use crate::sweep::topology_sweep::store::{SweepIdentities, SweepStore};
use crate::topology::brep::p3::{seed_records, topology_ref};
use crate::topology::brep::{p1, p2, p5};
use crate::topology::{
    edgeuse, face, vertex, Brep, BrepId, EdgeId, FaceId, NamingScheme, RegionId,
};

const OP: &str = "blend::fillet_executive::session::piecewise";

/// A reviewed defect for something of the merge or of the body it built that the kernel
/// made and should be there, `why` saying why (status `SM_ERR_NULL_POINTER`, upstream `NER`).
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A face of the target without a surface ([`BlendFailure::FaceHasNoSurface`] at the face;
/// status `SM_ERR_NULL_POINTER`, upstream `NER` of `GetSurface()`). After the merge the
/// target holds the caller's faces and the fillet faces merged in. Each fillet face was made
/// on its surface (`make_face_with_curves` takes the `Surface` by value and sets it), and the
/// merge moves or splits faces together with their surfaces, so a face here without one is
/// one of the caller's faces.
pub fn face_without_surface(face: FaceId) -> SolidError {
    Failure::new(OP, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// Why a face use of the merged body has its mate and shell: a face is made with a pair of
/// mated face uses, each in a shell, and the merge keeps them so.
pub const FACEUSE_LINKS: &str = "a face use of the merged body has no mate or no shell: every face \
     is made with two mated face uses, each in a shell, and the merge keeps them so";

/// The store handle of the target (the first body the store receives).
pub const TARGET: BrepId = BrepId::from_index(0);
/// The store handle of the intermediate body.
pub const INTERMEDIATE: BrepId = BrepId::from_index(1);

/// Identities of the merge's bodies: the target's and the intermediate body's are
/// their session identities (`topology_ref` of their issued serials, the B-rep's own
/// key), every later body's (the stand-alone face B-reps) the merge namespace of its
/// handle.
pub struct PiecewiseIdentities {
    pub target: (u64, ObjectKey),
    pub intermediate: (u64, ObjectKey),
}

impl PiecewiseIdentities {
    fn body(&self, brep: BrepId) -> Option<(u64, ObjectKey)> {
        match brep {
            TARGET => Some(self.target),
            INTERMEDIATE => Some(self.intermediate),
            _ => None,
        }
    }
    /// The namespace identity of an unissued curve of a stand-alone face B-rep the
    /// store allocated (the target's and intermediate body's curves all carry their
    /// actual identities before adoption).
    fn face_brep_curve(brep: BrepId, edge: EdgeId, type_code: i64) -> ObjectRef {
        ObjectRef {
            type_code,
            key: notification_key(brep.index().saturating_add(1), true, EntityRef::Edge(edge)).key,
        }
    }
}

impl SweepIdentities for PiecewiseIdentities {
    fn topology(&self, brep: BrepId, entity: EntityRef) -> ObjectRef {
        match self.body(brep) {
            Some((serial, key)) => {
                let identity = topology_ref(serial, entity);
                if matches!(entity, EntityRef::Brep(_)) {
                    ObjectRef { key, ..identity }
                } else {
                    identity
                }
            }
            None => notification_key(brep.index().saturating_add(1), false, entity),
        }
    }
    fn owned_auxiliary_objects(&self, brep: BrepId, model: &Brep) -> Vec<ObjectKey> {
        if self.body(brep).is_some() {
            // the session keeps the target's and the intermediate body's objects
            return Vec::new();
        }
        let mut keys = Vec::new();
        for (edge, record) in model.edges().iter() {
            if let Some(curve) = &record.curve {
                keys.push(self.curve(brep, edge, curve).key);
            }
        }
        for (face, record) in model.faces().iter() {
            if record.surface.is_some() {
                if let Ok(surface) = KernelManifoldIntersector::surface_identity(model, face) {
                    keys.push(surface.key);
                }
            }
        }
        keys
    }
    fn curve(&self, brep: BrepId, edge: EdgeId, curve: &Curve) -> ObjectRef {
        // the actual Curve identity (issued before adoption, or at construction)
        curve.notify_key().map_or_else(
            || Self::face_brep_curve(brep, edge, curve.type_code()),
            |key| ObjectRef {
                key,
                type_code: curve.type_code(),
            },
        )
    }
    fn new_curve(&self, _brep: BrepId, _edge: EdgeId, _type_code: i64) -> Result<ObjectRef> {
        // A split curve takes its actual identity when it is constructed
        // (`actual_curve_identities`); no edge slot names a curve object.
        Err(invalid(
            "a new piecewise merge curve takes its actual identity at construction",
        ))
    }
    fn actual_curve_identities(&self) -> bool {
        true
    }
    fn source_lists(&self, brep: BrepId, region: RegionId) -> Result<[ObjectRef; 2]> {
        let namespace = u64::from(brep.index().saturating_add(1));
        Ok([13_u64, 14].map(|kind| ObjectRef {
            type_code: 0,
            key: ObjectKey((namespace << 37) | (kind << 32) | u64::from(region.index())),
        }))
    }
}

/// Issues the actual Curve identity of every edge curve of `b` through `context`
/// (the slot each curve object already carries; an issued one is kept), before `b`
/// is adopted by the merge's store. Owners, geometry and naming are untouched: the
/// native operands enter `PiecewiseMerge` as they are, and the store names each
/// existing curve by this identity ([`PiecewiseIdentities::curve`]).
pub fn issue_actual_curve_identities(
    context: &mut crate::geom::context::Context,
    b: &mut Brep,
) -> Result<()> {
    let edges: Vec<EdgeId> = b.edges().ids().collect();
    for edge in edges {
        crate::topology::brep::p3::edge_curve_identity(context, b, edge)?;
    }
    Ok(())
}

/// After the merge, the geometry the store's Boolean bound to `b`'s edges, edge uses
/// (their UV trim curves) and faces under their session identity (`session`) is rebound to the same entity's
/// identity in `b`'s naming (`to`): the owner is the same edge or face, only its
/// key's namespace changes. Geometry owned under any other identity is untouched.
pub fn normalize_session_owners(
    b: &mut Brep,
    session: impl Fn(EntityRef) -> ObjectRef,
    to: impl Fn(EntityRef) -> ObjectRef,
) -> Result<()> {
    crate::topology::brep::p3::rebind_geometry_owners(b, session, to)
}

/// The identity a B-rep of naming `naming` that records `recorded` for `e` owns `e`'s
/// geometry under ([`Brep::owner_identity`]), `None` for an unknown scheme.
pub fn naming_owner(
    naming: NamingScheme,
    recorded: Option<ObjectRef>,
    e: EntityRef,
) -> Option<ObjectRef> {
    match naming {
        NamingScheme::Unknown => None,
        naming => Some(crate::topology::owner_identity_of(naming, recorded, e)),
    }
}

/// `pRegion->IsVoid()` of the region of `brep`'s edge use (`NER` on each null).
pub fn edgeuse_region_is_void(brep: &Brep, eu: Option<crate::topology::EdgeuseId>) -> Result<i32> {
    let eu = eu.ok_or_else(|| {
        null_defect(
            "a solver of the merge has no first edge use: every solver is set up on the \
             filleted edge's edge uses",
        )
    })?;
    brep.edgeuse(eu)?.edge.ok_or_else(|| {
        null_defect(
            "a solver's first edge use has no edge: the solver was set up on that edge use of \
             the filleted edge",
        )
    })?;
    let shell = edgeuse::p1::shell(brep, eu)?.ok_or_else(|| {
        null_defect(
            "a solver's first edge use is in no shell: it is an edge use of a face of the \
             target, whose face uses are each in a shell",
        )
    })?;
    // pShell->GetRegion()->IsVoid() dereferences the region unchecked.
    let region = brep
        .shell(shell)?
        .region
        .ok_or_else(|| invalid("fillet edge use shell has no region"))?;
    Ok(brep.region(region)?.is_void())
}

/// The surface identity of `brep`'s face, `None` without a surface.
pub fn surface_of(brep: &Brep, face: FaceId) -> Result<Option<ObjectRef>> {
    if brep.face(face)?.surface.is_none() {
        return Ok(None);
    }
    KernelManifoldIntersector::surface_identity(brep, face).map(Some)
}

/// The identities a B-rep's own edge or face geometry is owned under: the one of
/// its naming scheme ([`naming_owner`]) and the recorded one. Another scheme's
/// identity with an equal raw key names a different owner and is not accepted.
fn own_identities(b: &Brep, e: EntityRef) -> Vec<ObjectRef> {
    let mut ids = Vec::new();
    ids.extend(naming_owner(b.naming(), b.geometry_owner_key(e), e));
    ids.extend(b.geometry_owner_key(e));
    ids
}

/// The surface identity of a target face as the merge names it: its session face
/// identity when the face owns its surface, else the surface's owner.
pub fn target_surface(b: &Brep, serial: u64, face: FaceId) -> Result<Option<ObjectRef>> {
    let Some(surface) = surface_of(b, face)? else {
        return Ok(None);
    };
    let e = EntityRef::Face(face);
    let session = topology_ref(serial, e);
    Ok(Some(
        if surface == session || own_identities(b, e).contains(&surface) {
            session
        } else {
            surface
        },
    ))
}
