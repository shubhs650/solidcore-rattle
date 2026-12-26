// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Piecewise merges, list booleans and postfix CSG evaluation.
//!
//! Upstream: `source/SMLib/src/SmMerge.cpp`, `source/SMLib/inc/SmMerge.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`piecewise_merge`] | `SmMerge::PiecewiseMerge` |
//! | [`merge_breps`] | `SmMerge::merge_breps` |
//! | [`boolean_lists`] | `SmMerge::BooleanLists` |
//! | [`boolean_lists_with_notifications`] | `SmMerge::BooleanLists` with caller notification state |
//! | [`boolean_trees`] | `SmMerge::BooleanTrees` |
//! | [`non_manifold_boolean`] | `SmMerge::NonManifoldBoolean` |
//!
//! Deviations: nullable owned arena B-reps replace pointers; `BooleanDriver` and
//! `PiecewiseAccess` borrow the dependency owners' engine/storage rather than
//! copying their implementations. Tree inputs retain null slots on failure;
//! invalid indices and null operands dereferenced by a binary operation return
//! `InvalidInput` instead of upstream
//! undefined behavior, and an `InvalidInput` from `ManifoldBoolean` (undefined
//! behaviour the port detects) is returned as is rather than as
//! `SM_ERR`. List inputs are copied once, as upstream requires. Debug
//! drawing and the compile-time false IO experiment are omitted. No recursion;
//! connected-component extraction is bounded by the initial face count, with an
//! error if removal fails to make progress.
//! `PiecewiseMerge` ends on an error of its first `IntersectInsertRelate` (SolidCraft
//! fix, tangency-labs/smlib af8db37, UB-242), where upstream ignores the status and
//! goes on with half-imprinted B-reps.
//! `BooleanLists` copies its surface operands with the virtual `Copy` (the derived surface,
//! its natural domain and its kind; the function's documented intent), and its planar
//! outputs too. Upstream's base copy constructor slices every derived surface to a
//! geometry-less `SmSurface` (WR-196), so there a surface list always fails with `SM_ERR`
//! and the planar 2D path is never taken.
//! Component-copy notifications use caller-owned records/attributes through
//! `boolean_lists_with_notifications`; the arena-only entry passes an arena-only
//! notification store (default topology records, no attributes), because the arena
//! carries no attribute records, so upstream's attribute propagation has nothing to act
//! on.
//! Skip relations reuse `geom::tol::Relation` and its documented sorted-handle
//! query order, rather than upstream's address-dependent hash order.
//! `DependencyMerge` runs `ManifoldBoolean` through the `boolean.merge_p4` port
//! on the engine members `SmMerge::SmMerge` (`boolean.merge_p2`) builds
//! ([`MergeEngine::from_merge`]); called before `construct` it refuses rather than
//! default the engine's state.
pub(crate) use ::solidcore_brep5::boolean::merge::p3::*;
use crate::methods::*;

use super::p1::{MergeOptions, MergeState};
use super::p2::MergeOperand;
use super::p4::{BooleanKernels, KernelManifoldIntersector, ManifoldState};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::AttributeStore;
use crate::geom::context::{with_mark_lock, MarkLock, ALL_MARKS};
use crate::geom::tol::Relation;
use crate::kernel::Kernel;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::Surface;
use crate::topology::brep::{p1 as bp, p7 as bp7};
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::topology_traverser::{collect_faces, Marks};
use crate::topology::{Brep, FaceId};

/// The `SmMerge` the API wrappers drive: `construct` (`boolean.merge_p2`) builds the
/// engine and `ManifoldBoolean` runs the `boolean.merge_p4` port on it. A default
/// adapter has none until it is constructed. No engine state or operand result is faked.
///
/// A driver made by [`DependencyMerge::carrying_attributes`] also carries the
/// operands' own attributes ([`Brep::add_attribute`]) through each merge it runs
/// (not upstream: upstream's live on the objects the merge edits): `construct` moves
/// them into the engine's store ([`MergeEngine::seed_operand_attributes`]) and
/// `ManifoldBoolean` gives the survivors back to the B-reps it leaves
/// ([`MergeEngine::restore_operand_attributes`]).
#[derive(Debug, Default)]
pub struct DependencyMerge {
    engine: Option<MergeEngine>,
    carry_attributes: bool,
    constrain_mated_regions: bool,
    diagnose_empty: bool,
}

impl DependencyMerge {
    /// A fresh, unconstructed copy of this driver's configuration flags, used when a boolean
    /// retries with tightened operand tolerances after [`crate::error::boolean::BooleanFailure::FaceLoopsTouch`].
    pub(crate) fn fresh_copy(&self) -> Self {
        Self {
            engine: None,
            carry_attributes: self.carry_attributes,
            constrain_mated_regions: self.constrain_mated_regions,
            diagnose_empty: self.diagnose_empty,
        }
    }
}

/// The `SmMerge` members that `ManifoldBoolean` reads and writes. Their owner
/// reads results (such as `ExtractSeparate`'s component arrays) through
/// [`DependencyMerge::engine`] or takes them back with [`DependencyMerge::into_engine`].
#[derive(Debug)]
pub struct MergeEngine {
    /// `m_vTI` and the merge options, tolerances and mates (canonical adapter).
    pub intersector: KernelManifoldIntersector,
    /// Retained intersection lists, extracted components and traversal marks.
    pub state: ManifoldState,
    /// The attribute store the merge's notifications and region data use.
    pub attributes: AttributeStore,
}

impl MergeEngine {
    /// The engine members of a merge built by `SmMerge(context, pBrep, pOtherBrep,
    /// dApproxTol3d, dAngleTolRadians, pOptMergeOptions)` ([`MergeState::with_breps`]):
    /// its options, tag and `m_bManifoldBoolean`, its intersector's (possibly computed)
    /// tolerances and `m_bIntersectionLoopClosed`. The engine owns a fresh attribute
    /// store, so its notification keys use namespace 0. The adapter always names both
    /// operand slots; a null other B-rep is refused by `ManifoldBoolean` itself.
    ///
    /// # Errors
    /// None in practice (namespace 0 is valid); those of [`KernelManifoldIntersector::new`].
    pub fn from_merge(merge: &MergeState<TopologyIntersector<MergeOperand>>) -> Result<Self> {
        let mut intersector = KernelManifoldIntersector::new(0)?;
        intersector.merge.options = merge.options;
        intersector.merge.tag_id = merge.tag_id;
        intersector.merge.manifold_boolean = merge.manifold_boolean;
        intersector.merge.intersection_loop_closed = merge.intersection_loop_closed;
        intersector.set_intersection_tolerances(
            merge.intersector.this_approx_tol_3d(),
            merge.intersector.this_ang_tol_rad(),
        );
        let mut state = ManifoldState::default();
        if let Some(closed) = merge.intersection_loop_closed {
            state.intersection_loop_closed = closed;
        }
        Ok(Self {
            intersector,
            state,
            attributes: AttributeStore::default(),
        })
    }

    /// Hand geometry created under this engine's notification namespace back to each
    /// operand's recorded naming scheme ([`Brep::naming`](crate::topology::Brep::naming)).
    ///
    /// # Errors
    /// [`SolidError::NotFound`] for a dangling topology record (none in practice).
    pub fn adopt_operand_owners(
        &self,
        primary: Option<&mut Brep>,
        other: Option<&mut Brep>,
    ) -> Result<()> {
        if let Some(namespace) = self.intersector.namespace() {
            for (body, is_other) in [(primary, false), (other, true)] {
                if let Some(body) = body {
                    crate::boolean::merge::p4::adopt_namespace_owners(body, namespace, is_other)?;
                }
            }
        }
        Ok(())
    }

    /// (not upstream: upstream's attributes stay on the operands' objects, which the
    /// merge edits in place.) Moves each operand's own attributes
    /// ([`Brep::add_attribute`]) into the engine's store under the merge's names of
    /// their objects, so the merge's notifications propagate them with SMLib's
    /// handlers. Pair with [`Self::restore_operand_attributes`].
    ///
    /// # Errors
    /// [`SolidError::InvalidInput`] for an engine using the caller's identities (it has
    /// no names of its own for the operands) or an attribute list whose key names no
    /// object.
    pub fn seed_operand_attributes(
        &mut self,
        primary: Option<&mut Brep>,
        other: Option<&mut Brep>,
    ) -> Result<()> {
        const SEED: &str = "boolean::merge::p3::MergeEngine::seed_operand_attributes";
        let namespace = self
            .intersector
            .namespace()
            .ok_or(SolidError::invalid_input(
                SEED,
                "the engine names no operand objects",
            ))?;
        for (body, is_other) in [(primary, false), (other, true)] {
            let Some(body) = body else { continue };
            let store = body.take_attributes();
            self.attributes.absorb(store, &|key| {
                crate::topology::loopuse::entity_of_notify_key(key)
                    .map(|e| {
                        crate::boolean::merge::p4::notification_key(namespace, is_other, e).key
                    })
                    .ok_or(SolidError::invalid_input(
                        SEED,
                        "attribute list names no object",
                    ))
            })?;
        }
        Ok(())
    }

    /// (not upstream) Hands the engine's attributes back to the B-reps the merge
    /// leaves: each live object of `result` (the primary slot's arena) and of a kept
    /// `other` gets the attribute list the merge's notifications left on it; every other
    /// object's list (an object the merge deleted, or of the other operand when it is
    /// consumed) is cleared as upstream's object destructor does. A reference attribute
    /// on objects of both returned B-reps becomes one attribute per B-rep.
    ///
    /// # Errors
    /// None in practice.
    pub fn restore_operand_attributes(
        &mut self,
        result: Option<&mut Brep>,
        other: Option<&mut Brep>,
    ) -> Result<()> {
        let Some(namespace) = self.intersector.namespace() else {
            return Ok(());
        };
        for (body, is_other) in [(result, false), (other, true)] {
            let Some(body) = body else { continue };
            let mut store = self.attributes.clone();
            let live = &*body;
            let listed = live.listed_entities();
            store.retain_rekeyed(&|key| {
                crate::boolean::merge::p4::entity_of_notification_key(namespace, key)
                    .filter(|&(o, e)| o == is_other && live.still_has(&listed, e))
                    .map(|(_, e)| crate::topology::loopuse::notify_ref(e).key)
            })?;
            body.set_attributes(store);
        }
        Ok(())
    }
}

impl DependencyMerge {
    /// Adopt the members of a constructed `SmMerge`. For the constructor's owner.
    #[must_use]
    pub fn with_engine(engine: MergeEngine) -> Self {
        Self {
            engine: Some(engine),
            carry_attributes: false,
            constrain_mated_regions: false,
            diagnose_empty: false,
        }
    }

    /// The adopted engine, if any.
    #[must_use]
    pub fn engine(&self) -> Option<&MergeEngine> {
        self.engine.as_ref()
    }

    /// Not upstream (tangency-labs/solidcraft#24694): a driver set as this one before it ran,
    /// for a second try of the same boolean; `None` for one that adopted an engine, which a
    /// second try could not share.
    #[must_use]
    pub fn unstarted_copy(&self) -> Option<Self> {
        self.engine.is_none().then_some(Self {
            engine: None,
            carry_attributes: self.carry_attributes,
            constrain_mated_regions: self.constrain_mated_regions,
            diagnose_empty: self.diagnose_empty,
        })
    }

    /// A driver whose merges carry the operands' own attributes (see the type).
    #[must_use]
    pub fn carrying_attributes() -> Self {
        Self {
            engine: None,
            carry_attributes: true,
            constrain_mated_regions: false,
            diagnose_empty: false,
        }
    }

    /// Constrain `find_region_of_other_face` to mated-edge regions and the operation's kept
    /// void/solid side when placing faces of the other operand.
    #[must_use]
    pub(crate) const fn with_constrain_mated_regions(mut self, yes: bool) -> Self {
        self.constrain_mated_regions = yes;
        self
    }

    pub(crate) const fn with_empty_crossing_diagnostic(mut self) -> Self {
        self.diagnose_empty = true;
        self
    }

    /// The adopted engine, mutably, if any.
    pub fn engine_mut(&mut self) -> Option<&mut MergeEngine> {
        self.engine.as_mut()
    }

    /// Give the adopted engine back to its owner, with every result written to it,
    /// including after a failed call.
    #[must_use]
    pub fn into_engine(self) -> Option<MergeEngine> {
        self.engine
    }
}

impl BooleanDriver for DependencyMerge {
    type Operand = Brep;

    fn same_operand(&self, _left: &Brep, _right: &Brep) -> bool {
        false
    }

    fn construct(
        &mut self,
        k: &mut Kernel,
        primary: &mut Option<Brep>,
        other: &mut Option<Brep>,
        approx_tol: f64,
        angle_tol: f64,
        options: Option<&MergeOptions>,
    ) -> Result<()> {
        // SM_ASSERT(pBrep != NULL); the other B-rep may be null (the stitch methods).
        let first = primary.as_ref().ok_or(SolidError::invalid_input(
            OP,
            "the merge has no primary B-rep",
        ))?;
        let merge = MergeState::with_breps(
            k,
            (first, MergeOperand::Primary),
            other.as_ref().map(|o| (o, MergeOperand::Other)),
            approx_tol,
            angle_tol,
            options,
        )?;
        let mut engine = MergeEngine::from_merge(&merge)?;
        engine.intersector.constrain_mated_regions = self.constrain_mated_regions;
        engine.state.diagnose_empty = self.diagnose_empty;
        if self.carry_attributes {
            // (not upstream) the operands' attributes go to the merge's objects
            engine.seed_operand_attributes(primary.as_mut(), other.as_mut())?;
        }
        self.engine = Some(engine);
        Ok(())
    }

    /// The operands share `k` (one context). An assigned `rpResult` is the
    /// primary B-rep, moved out of its slot; `ExtractSeparate` leaves it
    /// unassigned and its components in the engine's manifold state.
    fn manifold_boolean(
        &mut self,
        k: &mut Kernel,
        primary: &mut Option<Brep>,
        other: &mut Option<Brep>,
        manifold: &mut bool,
        lamina_edges: &mut u64,
        operation: BooleanOperation,
        caller_lock: Option<&mut MarkLock>,
    ) -> Result<Option<Brep>> {
        // A member function of a constructed SmMerge: `construct` comes first.
        let Some(engine) = self.engine.as_mut() else {
            return Err(SolidError::invalid_input(
                OP,
                "the Boolean runs before the merge is constructed",
            ));
        };
        engine.intersector.set_intersect_lamina_edges(*lamina_edges);
        engine.intersector.recheck_mated_regions = matches!(
            operation,
            BooleanOperation::Difference | BooleanOperation::Intersection
        );
        let mut kernels = BooleanKernels {
            primary: k,
            other: None,
        };
        let assigned = engine.intersector.manifold_boolean(
            &mut kernels,
            primary,
            other,
            &mut engine.state,
            &mut engine.attributes,
            *manifold,
            operation,
            caller_lock,
        )?;
        // The engine's notification namespace (and its attribute store) ends with the
        // merge: geometry the merge made owns under the record's own name in the
        // B-rep's scheme, as every other record's geometry (upstream's owner is the
        // record itself).
        engine.adopt_operand_owners(primary.as_mut(), other.as_mut())?;
        if self.carry_attributes {
            // (not upstream) the attributes the merge's notifications left on the
            // result's (the primary slot's arena) and the kept other B-rep's objects
            // go back to those B-reps
            engine.restore_operand_attributes(primary.as_mut(), other.as_mut())?;
        }
        Ok(if assigned { primary.take() } else { None })
    }
}

/// Read/edit access needed by `PiecewiseMerge`. Surface and B-rep values are
/// stable handles in the implementation's canonical storage. Attribute methods
/// refer to the shared `SM_AI_SURFACEMAP` attribute and its live user list.
/// No second relationship map or surface table is maintained by this unit.
/// The sweep store supplies its retained merge engine and caller-owned bodies;
/// the unit's test drivers also exercise skipped-surface bookkeeping.
pub trait PiecewiseAccess: BooleanDriver {
    /// Stable surface identity (including the containing B-rep).
    type Surface: Copy;
    /// Current `m_vTI.m_pBrep` and `m_vTI.m_pOther` handles.
    fn operands(&self) -> (Option<Self::Operand>, Option<Self::Operand>);
    /// Replace the intersector's operand pointers. Deleted handles must remain
    /// invalid: a saved handle reinstalled after an upstream deletion must be
    /// rejected on access, never alias a subsequently allocated arena slot.
    fn set_operands(&mut self, primary: Option<Self::Operand>, other: Option<Self::Operand>);
    /// `GetSurfaces`, in B-rep list order.
    fn surfaces(&self, brep: Self::Operand) -> Result<Vec<Self::Surface>>;
    /// `IntersectInsertRelate()`. Its error ends the merge (SolidCraft fix
    /// tangency-labs/smlib af8db37; upstream ignores the status).
    fn intersect_insert_relate(&mut self, k: &mut Kernel) -> Result<()>;
    /// `m_pBToO->RemoveAll(); m_pOToB->RemoveAll()`.
    fn clear_relationships(&mut self) -> Result<()>;
    /// `SetSubset`, copying the supplied list.
    fn set_subset(&mut self, surfaces: &[Self::Surface]);
    /// Add a new reference `SM_AI_SURFACEMAP` pointer attribute. When
    /// `only_if_missing` is true, preserve an existing attribute.
    fn surface_map(&mut self, surface: Self::Surface, only_if_missing: bool) -> Result<()>;
    /// `FindAttribute(SM_AI_SURFACEMAP)->GetUsers()`. None means no attribute.
    fn surface_map_users(&self, surface: Self::Surface) -> Result<Option<Vec<Self::Surface>>>;
    /// A new empty B-rep in the output context, SetTolerance(source tolerance,
    /// TRUE, TRUE) in the reference old-tolerance build, editing enabled.
    fn new_face_brep(&mut self, k: &mut Kernel, source: Self::Operand) -> Result<Self::Operand>;
    /// The manifold flag (`m_bManifoldBoolean`).
    fn manifold_flag(&self) -> bool;
    /// Set the manifold flag and wire/lamina-edge intersection controls.
    fn set_controls(&mut self, manifold: bool, wires: bool, lamina: u64);
    /// `ProcessWiresAndShellVertices(Merge, keep, mark1, mark2)`. Its keep list
    /// is local and discarded, as upstream. `lock` is the preceding call's lock.
    fn process_wires(&mut self, k: &mut Kernel, lock: &MarkLock) -> Result<()>;
    /// Release the paired mark lock against the real operand contexts on every
    /// exit, including an error from `ManifoldBoolean` or wire processing.
    fn release_marks(&mut self, k: &mut Kernel, lock: &mut MarkLock) -> Result<()>;
    /// `RegisterExistingSSI(skip, user, empty3d, emptyuv1, emptyuv2,
    /// emptyorientations, emptydeviations)` (all five arrays are initially empty).
    fn register_empty_ssi(&mut self, skip: Self::Surface, user: Self::Surface) -> Result<()>;
    /// `ClearExistingSSI()` after the second merge of a stand-alone face.
    fn clear_existing_ssi(&mut self) -> Result<()>;
    /// `Notify(PreEdit, primary, NULL, NULL)`; ordinary failure is ignored.
    fn notify_pre_edit(&mut self, k: &mut Kernel, primary: Self::Operand) -> Result<()>;
    /// Delete the current other operand, then set that pointer to null.
    fn delete_other(&mut self, k: &mut Kernel) -> Result<()>;
}

/// Merge each surface of the other operand, optionally through a stand-alone
/// face B-rep. `skip_pairs` is the surface relation (other surface, skipped primary
/// surface); an empty non-null relation still enables attribute and SSI cleanup.
/// `use_existing_topology` is deliberately unused upstream.
pub fn piecewise_merge<D: PiecewiseAccess>(
    k: &mut Kernel,
    driver: &mut D,
    skip_pairs: Option<&Relation<D::Surface, D::Surface>>,
    use_existing_topology: bool,
    create_new_breps_for_faces: bool,
) -> Result<Option<D::Operand>>
where
    D::Operand: Copy,
    D::Surface: Ord,
{
    let (final_result, original_other) = driver.operands();
    final_result.ok_or_else(|| SolidError::boolean(OP, BooleanFailure::MergeWithoutOperands))?;
    let original_other = original_other
        .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::MergeWithoutOperands))?;
    // The first surface query is observable even though upstream overwrites it.
    let _ = driver.surfaces(original_other)?;
    // SER: a failed IntersectInsertRelate (a failed imprint leaves both B-reps
    // half edited) ends the merge (SolidCraft change, tangency-labs/smlib af8db37;
    // upstream ignores its status).
    driver.intersect_insert_relate(k)?;
    piecewise_merge_related(
        k,
        driver,
        skip_pairs,
        use_existing_topology,
        create_new_breps_for_faces,
    )
}

/// [`piecewise_merge`] after its leading `m_vTI.IntersectInsertRelate()`: the caller
/// has already intersected, inserted and related the operands on the intersector
/// that `SmMerge::m_vTI` names (as `SmFilletExecutive::DoPiecewiseMerge` does with
/// its own `m_vTI`, which carries its corners' registered SSI), and the
/// face-at-a-time merges follow on `driver`.
///
/// # Errors
/// As [`piecewise_merge`].
pub fn piecewise_merge_related<D: PiecewiseAccess>(
    k: &mut Kernel,
    driver: &mut D,
    skip_pairs: Option<&Relation<D::Surface, D::Surface>>,
    use_existing_topology: bool,
    create_new_breps_for_faces: bool,
) -> Result<Option<D::Operand>>
where
    D::Operand: Copy,
    D::Surface: Ord,
{
    let (final_result, original_other) = driver.operands();
    let final_result = final_result
        .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::MergeWithoutOperands))?;
    let original_other = original_other
        .ok_or_else(|| SolidError::boolean(OP, BooleanFailure::MergeWithoutOperands))?;
    let surfaces = driver.surfaces(original_other)?;
    driver.clear_relationships()?;
    if let Some(pairs) = skip_pairs {
        for &surface in &surfaces {
            driver.surface_map(surface, false)?;
            for skip in pairs.seconds(surface) {
                driver.surface_map(skip, true)?;
            }
        }
    }
    for (index, &surface) in surfaces.iter().enumerate() {
        driver.set_subset(&[surface]);
        // bUseExistingTopology's upstream branch contains comments only.
        let _ = use_existing_topology;
        if create_new_breps_for_faces {
            let new_brep = driver.new_face_brep(k, final_result)?;
            driver.set_operands(Some(new_brep), Some(original_other));
        }
        let mut manifold = driver.manifold_flag();
        driver.set_controls(manifold, false, 0);
        let (mut primary, mut other) = driver.operands();
        let mut lock = MarkLock::unbound();
        let first = driver.manifold_boolean(
            k,
            &mut primary,
            &mut other,
            &mut manifold,
            &mut 0,
            BooleanOperation::PartialMerge,
            Some(&mut lock),
        );
        driver.set_operands(primary, other);
        let stage = first.and_then(|_| {
            if index + 1 == surfaces.len() {
                driver.process_wires(k, &lock)?;
            }
            Ok(())
        });
        let release = driver.release_marks(k, &mut lock);
        stage?;
        ignored(release)?;
        driver.clear_relationships()?;
        if create_new_breps_for_faces {
            if let Some(pairs) = skip_pairs {
                let users = driver.surface_map_users(surface)?.ok_or_else(|| {
                    SolidError::boolean_null_defect(
                        OP,
                        BooleanStage::Tree,
                        "the merged surface has no entry in the surface map, though with skip \
                         pairs every surface of the other B-rep was added to the map first",
                    )
                })?;
                for user in users {
                    for skip in pairs.seconds(surface) {
                        if let Some(skip_users) = driver.surface_map_users(skip)? {
                            for skip_user in skip_users {
                                driver.register_empty_ssi(skip_user, user)?;
                            }
                        }
                    }
                }
            }
            let (new_brep, _) = driver.operands();
            driver.set_operands(Some(final_result), new_brep);
            driver.set_subset(&[]);
            driver.set_controls(false, false, 3);
            ignored(driver.notify_pre_edit(k, final_result))?;
            let (mut primary, mut other) = driver.operands();
            let merged = driver.manifold_boolean(
                k,
                &mut primary,
                &mut other,
                &mut false,
                &mut 3,
                BooleanOperation::Merge,
                None,
            );
            driver.set_operands(primary, other);
            if let Err(error) = merged {
                if driver.operands().1.is_some() {
                    driver.delete_other(k)?;
                }
                return Err(error);
            }
            driver.clear_relationships()?;
            if skip_pairs.is_some() {
                driver.clear_existing_ssi()?;
            }
        }
    }
    let (result, _) = driver.operands();
    if create_new_breps_for_faces {
        driver.set_operands(result, Some(original_other));
    }
    Ok(result)
}

/// `new SmBrep(source, pOptCopyBrepMap, pOptReverseMap, bCopyAttributes, bAddAnalytics)`
/// (`topology::brep::p3::copy_brep`): the list operands carry no notification state, so
/// the copy notifies through an arena-only store (`ArenaNotifyState`: default records,
/// no context), as the arena entry's component copies do. (not upstream) The store holds
/// the source's own attributes under [`source_ref`], so the copy's `SM_NO_COPY`
/// notifications give the copy's objects theirs; the copy keeps them.
pub fn copy_brep(
    k: &mut Kernel,
    source: &Brep,
    copy_map: Option<&mut CopyBrepMap<EntityRef>>,
    reverse_map: Option<&mut CopyBrepMap<EntityRef>>,
    copy_attributes: bool,
    add_analytics: bool,
) -> Result<Brep> {
    let mut state = crate::topology::brep::p2::ArenaNotifyState::default();
    crate::topology::brep::p2::seed_brep_attributes(
        &mut state.attributes,
        source.attribute_store().clone(),
        &source_ref,
    )?;
    let mut brep = crate::topology::brep::p3::copy_brep(
        k,
        &mut state.env(None),
        source,
        &source_ref,
        copy_map,
        reverse_map,
        copy_attributes,
        add_analytics,
    )?;
    brep.set_naming(crate::topology::NamingScheme::Notify);
    state.restore_attributes(&mut brep)?;
    Ok(brep)
}

pub fn stitch_and_orient(
    k: &mut Kernel,
    brep: &mut Brep,
    tolerance: f64,
    allow_spine_edges: bool,
    faces_to_swap: Option<&mut Vec<FaceId>>,
    just_unify: Option<&mut bool>,
) -> Result<()> {
    crate::topology::brep::p5::stitch_and_orient(
        k,
        brep,
        &crate::topology::brep::p5::StitchAndOrientOptions {
            stitch_tolerance: tolerance,
            allow_spine_edges,
            faces_to_swap: faces_to_swap.map(|faces| faces.clone()),
            just_unify: just_unify.map(|value| *value),
        },
    )
}

pub fn remove_faces(k: &mut Kernel, brep: &mut Brep, faces: &[FaceId]) -> Result<()> {
    let editing_enabled = brep.editing_enabled();
    crate::topology::brep::p5::remove_faces(k, brep, editing_enabled, faces)
}

pub fn list_operand(k: &mut Kernel, breps: &[Brep], surfaces: &[Surface]) -> Result<(Brep, bool)> {
    let (mut result, planar) = if let Some((first, rest)) = breps.split_first() {
        let mut result = copy_brep(k, first, None, None, true, true)?;
        // (one record store for the merges: each costs its B-rep, not the operand so far)
        let mut records = crate::topology::topology::NotifyRecords::new();
        for source in rest {
            // MergeBrep's ordinary status is ignored upstream.
            combine_brep_keeping(k, &mut records, &mut result, source, None, None, true)?;
        }
        (result, false)
    } else {
        if surfaces.is_empty() {
            return Err(SolidError::boolean(OP, BooleanFailure::NoSurfacesToMerge));
        }
        let mut result = empty_brep(
            k,
            crate::geom::tol::USE_DEFAULT,
            crate::geom::tol::USE_DEFAULT,
            None,
        )?;
        let mut planar = false;
        // surfaces, make into single brep with multiple faces.
        for source in surfaces {
            // Upstream records ONLY the last surface's kind ("we hope they are all the
            // same").
            // the virtual Copy: the derived surface, its natural domain and its kind, where
            // upstream's base copy constructor slices the surface (WR-196)
            let copy = source.copy(k)?;
            planar = copy.is_kind_of(PLANE_TYPE)?;
            let domain = copy.natural_uv_domain_with_nurb(k)?;
            crate::topology::brep::sheet::face_on(k, &mut result, copy, &domain)?;
        }
        (result, planar)
    };
    stitch_and_orient(k, &mut result, -0.1, false, None, None)?;
    Ok((result, planar))
}

/// `CopyFaces(faces, component, use_merge = TRUE)` of the arena-only list entry
/// (`topology::brep::p7::copy_faces`'s merge branch): the copy notifies through an
/// arena-only store whose source identities ([`source_ref`]) are distinct from the
/// component's (`loopuse::notify_ref`, faces by `face_ref`), seeded with `result`'s own
/// attributes and the component's; the component gets the attributes its objects end
/// with. The ordinary status is not acted on, as `copy_faces`' merge branch does not.
pub fn copy_component(
    k: &mut Kernel,
    result: &mut Brep,
    connected: &[FaceId],
    component: &mut Brep,
    face_ref: &dyn Fn(FaceId) -> crate::geom::object::ObjectRef,
) -> Result<()> {
    use crate::topology::loopuse::notify_ref;
    use crate::topology::{EdgeId, VertexId};
    let mut state = crate::topology::brep::p2::ArenaNotifyState::new(result);
    state.seed(component);
    crate::topology::brep::p3::seed_records(&mut state.records, result, &source_ref);
    crate::topology::brep::p2::seed_brep_attributes(
        &mut state.attributes,
        result.attribute_store().clone(),
        &source_ref,
    )?;
    // the component's own attributes (none for a new component), under its names
    let own = component.take_attributes();
    crate::topology::brep::p2::seed_brep_attributes(&mut state.attributes, own, &|e| match e {
        EntityRef::Face(f) => face_ref(f),
        _ => notify_ref(e),
    })?;
    {
        let mut copy = super::p2::TopologyCopy {
            vertices: super::p1::VertexCopy {
                records: &mut state.records,
                attributes: &mut state.attributes,
                source_key: &|v: VertexId| source_ref(EntityRef::Vertex(v)),
                destination_key: &notify_ref,
            },
            edge_source_key: &|e: EdgeId| source_ref(EntityRef::Edge(e)),
            edge_destination_key: &|e: EdgeId| notify_ref(EntityRef::Edge(e)),
            face_source_key: &|f: FaceId| source_ref(EntityRef::Face(f)),
            // (`result`'s lists, a surface's included, are under `source_ref` here, so
            // the surface copy's read under a surface owner's own name could only find a
            // list of the component's: none of the result surface's own)
            surface_attributes: false,
            face_destination_key: face_ref,
        };
        ignored(bp7::copy_faces_with_merge(
            super::p2::MergeContext::Split(k, None),
            result,
            connected,
            component,
            &mut crate::boolean::topology_intersector::p1::Relations::default(),
            &mut copy,
        ))?;
    }
    // the component's faces are named by `face_ref` (the raw arena index), its other
    // objects by `notify_ref`
    let faces: std::collections::BTreeMap<u64, FaceId> = bp::faces(component, None)?
        .into_iter()
        .map(|f| (face_ref(f).key.0, f))
        .collect();
    crate::topology::brep::p2::restore_decoded_attributes(
        component,
        core::mem::take(&mut state.attributes),
        &|key| match faces.get(&key.0) {
            Some(&f) => Some(EntityRef::Face(f)),
            None => crate::topology::loopuse::entity_of_notify_key(key)
                .filter(|e| !matches!(e, EntityRef::Face(_) | EntityRef::Brep(_))),
        },
    )
}
