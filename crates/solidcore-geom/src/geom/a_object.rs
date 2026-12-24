// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Attributed objects (`SmAObject`): change notification that propagates
//! attributes, the attribute copy of the copy constructor, per-object cache slots
//! and the cache manager veneer (`SmCacheMgr`, `SmCacheCheckOutIn`), the
//! stand-alone-with-graphics base (`SmSAGObject`), and two inline NLib point helpers.
//!
//! Upstream: `source/SMLib/src/SmAObject.cpp`, `source/SMLib/inc/SmAObject.h`,
//! `source/SMLib/src/SmCacheMgr.cpp`, `source/SMLib/inc/SmCacheMgr.h`,
//! `source/SMLib/src/SmSAGObject.cpp`, `source/SMLib/inc/SmSAGObject.h`,
//! `source/SMLib/inc/NLI_Math.h`.
//!
//! | Rust                                   | Upstream                                              |
//! |----------------------------------------|-------------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`] | `SmAObject::GetType` / `GetClassType`, `GetTypeString`, `GetClassString` |
//! | [`is_kind_of`]                         | `SmAObject::IsKindOf`                                 |
//! | [`assert_valid`]                       | `SmAObject::AssertValid`                              |
//! | [`notify`]                             | `SmAObject::Notify`                                   |
//! | [`copy_construct`]                     | `SmAObject::SmAObject(const SmAObject&)`              |
//! | [`AObject`]                            | `SmAObject` (its `m_pCacheObj` slot)                  |
//! | [`AObject::cache_obj`], [`AObject::set_cache_obj`] | `SmAObject::GetCacheObj`, `SetCacheObj`   |
//! | [`AObject::destroy`]                   | `SmAObject::~SmAObject`                               |
//! | [`cache_make_or_validate`]             | `SmAObject::CacheMakeOrValidate`                      |
//! | [`CacheObj`], [`CacheStore`], [`CacheId`] | `SmCacheObj` and the heap holding cache objects    |
//! | [`CacheStore::check_out_cache`]        | `SmCacheMgr::CheckOutCache`                           |
//! | [`CacheStore::check_in_cache`]         | `SmCacheMgr::CheckInCache`                            |
//! | [`CacheStore::soft_delete`]            | `SmCacheMgr::SoftDelete`                              |
//! | [`get_or_create_object_cache`]         | `SmCacheMgr::GetOrCreateObjectCache`                  |
//! | [`get_object_cache`]                   | `SmCacheMgr::GetObjectCache`                          |
//! | [`delete_objects_cache`]               | both `SmCacheMgr::DeleteObjectsCache` overloads       |
//! | [`CacheCheckOutIn`]                    | `SmCacheCheckOutIn` (constructor, destructor)         |
//! | [`ObjectCacheType`]                    | `SmObjectCacheType`                                   |
//! | [`CacheMaker`]                         | the virtual dispatch of `CacheMakeOrValidate`         |
//! | [`SAG_TYPE`], [`SAG_TYPE_STRING`], [`SAG_CLASS_STRING`] | `SmSAGObject::GetType`, `GetTypeString`, `GetClassString` |
//! | [`sag_is_kind_of`]                     | `SmSAGObject::IsKindOf`                               |
//! | [`sag_notify`]                         | `SmSAGObject::Notify`                                 |
//! | [`sag_cache_make_or_validate`]         | `SmSAGObject::CacheMakeOrValidate`                    |
//! | `Drop` (implicit)                      | `SmSAGObject::~SmSAGObject`, `SmCacheMgr::~SmCacheMgr` |
//! | [`BooleanOperation`]                   | `SmBooleanOperationType`                              |
//! | [`cpt_to_pt_euclid_specialized`]       | `NI_CPtToPtEuclid_specialized`                        |
//! | [`vector_blend_cpt_specialized`]       | `NI_VectorBlendCPt_specialized`                       |
//! | [`reverse_knots`]                      | `NI_ReverseKnots`                                     |
//!
//! Deviations:
//! - **Object model.** There is no class hierarchy: an attributed object is an
//!   [`ObjectRef`] (type code plus [`ObjectKey`]) whose attribute list lives in an
//!   [`AttributeStore`] (the list methods `AddAttribute`, `RemoveAttribute`,
//!   `ClearAttributes`, `GetAttributes` and `FindAttribute` were co-ported there by
//!   unit `geom.attribute`), plus an [`AObject`] holding its cache slot. The context
//!   an object reaches through `GetContext` is passed explicitly (`None` for a null
//!   context). Virtual dispatch of `Notify` and `CacheMakeOrValidate` becomes the
//!   caller choosing [`notify`] / [`sag_notify`] and a [`CacheMaker`].
//! - **Type checks.** `SM_CAST_PTR(SmRegion, ...)`, `SM_CAST_PTR(SmBrep, ...)` and
//!   `SM_CAST_PTR(SmPolyBrep, ...)` compare the object's type code with
//!   `SmRegion_TYPE`, `SmBrep_TYPE` and `SmPolyBrep_TYPE` (no class derives from
//!   these).
//! - **Undefined behaviour.** Where upstream would dereference a null data object
//!   (a handler called with a missing child or target), read a dead attribute, cast
//!   a missing or foreign `SM_AI_OTHER_REGION_ID` attribute, or touch a deleted
//!   cache, Rust returns [`SolidError::InvalidInput`] instead.
//! - **Caches.** Cache objects live in a [`CacheStore`] (append-only slots addressed
//!   by [`CacheId`]); `delete pCache` frees the slot. The no-context check of
//!   `GetOrCreateObjectCache` reads the `context` argument.
//! - **Region lookup.** [`notify_with_regions`] resolves implicit native region
//!   pointers through borrowed live typed records, preserving raw void flags.
//!   The legacy entry point returns an explicit context error only when a region
//!   query is actually needed; generic attribute operations remain available.
//! - **Cache factories.** A new B-rep, curve or surface cache requires its source
//!   geometry. The object-level validators reuse existing caches; callers building
//!   new ones use `make_brep_cache`, `make_curve_cache` or the surface factories.
//!   Calling without that geometry returns [`SolidError::InvalidInput`].
//! - **Graphics and debug.** The display list of `SmSAGObject` (reset on edits and
//!   destruction), `SE_MSG` / `SM_ASSERT*` (compiled out of the release reference
//!   build) and `Dump` are not ported. `SmAObject::AssertValid`'s two checks (the
//!   attribute pointer's class, the attributes' context) cannot fail in this data
//!   model, so it reports success, as upstream does for every well-formed object.
//! - **Inline helpers.** The `NLI_Math.h` functions return their result instead of
//!   writing an out-parameter.

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::math::Vec3;
use crate::nurbs::math::NOW;
use crate::nurbs::math::NOZ;
use crate::topology;

/// `SmAObject_TYPE` (`CONT_BASE_TYPE + 60`).
pub const TYPE: i64 = 12060;

/// `SmAObject::GetTypeString`.
pub const TYPE_STRING: &str = "SmAObject_TYPE";

/// `SmAObject::GetClassString`.
pub const CLASS_STRING: &str = "SmAObject";

/// `SmSAGObject_TYPE` (`TOPO_BASE_TYPE + 50`).
pub const SAG_TYPE: i64 = 16050;

/// `SmSAGObject::GetTypeString`.
pub const SAG_TYPE_STRING: &str = "SmSAGObject_TYPE";

/// `SmSAGObject::GetClassString`.
pub const SAG_CLASS_STRING: &str = "SmSAGObject";

/// `SmRegion_TYPE` (`TOPO_BASE_TYPE + 12`).
pub const REGION_TYPE: i64 = 16012;

/// `SmBrep_TYPE` (`TOPO_BASE_TYPE + 11`).
pub const BREP_TYPE: i64 = 16011;

/// `SmPolyBrep_TYPE` (`POLY_BASE_TYPE + 1`).
pub const POLY_BREP_TYPE: i64 = 18001;

/// Boolean operation recorded on a merge-region attribute (`SmBooleanOperationType`),
/// as read by the region propagation of [`notify`]. The discriminants are the
/// upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum BooleanOperation {
    /// `SM_BO_UNKNOWN`.
    Unknown = 0,
    /// `SM_BO_UNION`.
    Union = 1,
    /// `SM_BO_INTERSECTION`.
    Intersection = 2,
    /// `SM_BO_DIFFERENCE`.
    Difference = 3,
    /// `SM_BO_EXCLUSIVE_OR`.
    ExclusiveOr = 4,
    /// `SM_BO_MERGE`.
    Merge = 5,
    /// `SM_BO_PARTIAL_MERGE`.
    PartialMerge = 6,
    /// `SM_BO_IMPRINT`.
    Imprint = 7,
    /// `SM_BO_IMPRINT_CLASSIFY`.
    ImprintClassify = 8,
    /// `SM_BO_EXTRACT_SEPARATE`.
    ExtractSeparate = 9,
    /// `SM_BO_SLICE`.
    Slice = 10,
}

impl BooleanOperation {
    /// The operation with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::Unknown),
            1 => Some(Self::Union),
            2 => Some(Self::Intersection),
            3 => Some(Self::Difference),
            4 => Some(Self::ExclusiveOr),
            5 => Some(Self::Merge),
            6 => Some(Self::PartialMerge),
            7 => Some(Self::Imprint),
            8 => Some(Self::ImprintClassify),
            9 => Some(Self::ExtractSeparate),
            10 => Some(Self::Slice),
            _ => None,
        }
    }
}

/// `SmAObject::IsKindOf`: [`TYPE`], then the `SmObject` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        object::is_kind_of(t)
    }
}

/// `SmSAGObject::IsKindOf`: [`SAG_TYPE`], then the `SmAObject` chain (upstream skips
/// `SmOwningTopology` / `SmTopology` here).
#[must_use]
pub const fn sag_is_kind_of(t: i64) -> bool {
    if t == SAG_TYPE {
        true
    } else {
        is_kind_of(t)
    }
}

/// `SmAObject::AssertValid`: the `SmObject` checks (skipped when the tests are given
/// explicitly, `level_given`), then the attribute-list class and context checks,
/// which always hold here (see the module docs).
#[must_use]
pub const fn assert_valid(level_given: bool) -> bool {
    level_given || object::assert_valid()
}

/// The object an attribute handler needs, or the error upstream's null dereference
/// becomes.
pub fn need(o: Option<ObjectRef>, reason: &'static str) -> Result<ObjectKey> {
    o.map(|r| r.key).ok_or(SolidError::InvalidInput {
        operation: "geom::a_object::notify",
        reason,
    })
}

/// The live attribute `h`, or the error upstream's dead-pointer read becomes.
pub fn attribute_of(attributes: &AttributeStore, h: AttributeHandle) -> Result<&Attribute> {
    attributes.get(h).ok_or(SolidError::InvalidInput {
        operation: "geom::a_object::notify",
        reason: "attribute was deleted",
    })
}

/// The duplicate-call check of the two merges: on the second source (`ii == 1`), an
/// attribute whose id is on the first source's list was already merged.
pub fn do_merge_call(
    attributes: &AttributeStore,
    ii: usize,
    attrs1: &[AttributeHandle],
    h: AttributeHandle,
) -> Result<bool> {
    if ii != 1 {
        return Ok(true);
    }
    let id = attribute_of(attributes, h)?.attribute_id();
    for &a in attrs1 {
        if attribute_of(attributes, a)?.attribute_id() == id {
            return Ok(false);
        }
    }
    Ok(true)
}

/// What region propagation does with one attribute (`SmAction`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// `SM_ACT_NONE`.
    None,
    /// `SM_ACT_KEEP_THIS`.
    KeepThis,
    /// `SM_ACT_SET_FROM_OTHER`.
    SetFromOther,
    /// `SM_ACT_MERGE`.
    Merge,
}

/// The copy constructor `SmAObject(const SmAObject&)`: `Copy(from, to)` of every
/// attribute of `from`, so `to` gets a copy of (or a reference to) each.
///
/// # Errors
///
/// Errors of [`AttributeStore::copy`].
pub fn copy_construct(
    attributes: &mut AttributeStore,
    from: ObjectKey,
    to: ObjectKey,
) -> Result<()> {
    for h in attributes.attributes(from) {
        attributes.copy(h, from, to)?;
    }
    Ok(())
}

// ---- caches ---------------------------------------------------------------------

/// The kind of cache asked for (`SmObjectCacheType`). The discriminants are the
/// upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum ObjectCacheType {
    /// `SM_OC_CURVE`.
    Curve = 0,
    /// `SM_OC_SURFACE`.
    Surface = 1,
    /// `SM_OC_TRIMSRF`.
    TrimSrf = 2,
    /// `SM_OC_BREP`.
    Brep = 3,
}

impl ObjectCacheType {
    /// The cache type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::Curve),
            1 => Some(Self::Surface),
            2 => Some(Self::TrimSrf),
            3 => Some(Self::Brep),
            _ => None,
        }
    }
}

/// Address of a cache object in a [`CacheStore`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CacheId(u32);

impl CacheId {
    /// Slot index.
    #[must_use]
    pub const fn index(self) -> usize {
        self.0 as usize
    }
}

/// A cache object (`SmCacheObj`): its data plus the use count that delays its
/// deletion.
#[derive(Debug, Clone, PartialEq)]
pub struct CacheObj<T> {
    /// `m_lUseCount`: check-outs not yet checked in.
    use_count: u64,
    /// `m_bDeleted`: deletion was asked for while checked out.
    deleted: bool,
    /// The cached data (the derived cache class).
    data: T,
}

impl<T> CacheObj<T> {
    /// `SmCacheObj()`: not checked out, not deleted.
    pub const fn new(data: T) -> Self {
        Self {
            use_count: 0,
            deleted: false,
            data,
        }
    }

    /// `m_lUseCount`.
    #[must_use]
    pub const fn use_count(&self) -> u64 {
        self.use_count
    }

    /// `m_bDeleted`.
    #[must_use]
    pub const fn is_deleted(&self) -> bool {
        self.deleted
    }

    /// The cached data.
    #[must_use]
    pub const fn data(&self) -> &T {
        &self.data
    }

    /// The cached data, mutably.
    pub fn data_mut(&mut self) -> &mut T {
        &mut self.data
    }
}

/// Owner of cache objects (the heap they are `new`ed on). Slots are never reused, so
/// a stale [`CacheId`] reports "not live".
#[derive(Debug, Clone, PartialEq)]
pub struct CacheStore<T> {
    slots: Vec<Option<CacheObj<T>>>,
}

impl<T> Default for CacheStore<T> {
    fn default() -> Self {
        Self { slots: Vec::new() }
    }
}

fn dead_cache(operation: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation,
        reason: "cache object was deleted",
    }
}

impl<T> CacheStore<T> {
    /// An empty store.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Takes ownership of a new cache object.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when the store is full.
    pub fn insert(&mut self, data: T) -> Result<CacheId> {
        let index = u32::try_from(self.slots.len()).map_err(|_| SolidError::InvalidInput {
            operation: "geom::a_object::CacheStore::insert",
            reason: "too many cache objects",
        })?;
        self.slots.push(Some(CacheObj::new(data)));
        Ok(CacheId(index))
    }

    /// The cache object, if live.
    #[must_use]
    pub fn get(&self, id: CacheId) -> Option<&CacheObj<T>> {
        self.slots.get(id.index()).and_then(Option::as_ref)
    }

    /// The cache object, mutably, if live.
    pub fn get_mut(&mut self, id: CacheId) -> Option<&mut CacheObj<T>> {
        self.slots.get_mut(id.index()).and_then(Option::as_mut)
    }

    /// Whether the cache object has not been deleted.
    #[must_use]
    pub fn is_live(&self, id: CacheId) -> bool {
        self.get(id).is_some()
    }

    /// `SmCacheMgr::CheckOutCache`: one more use of the cache (no-op for `None`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted cache.
    pub fn check_out_cache(&mut self, cache: Option<CacheId>) -> Result<()> {
        if let Some(id) = cache {
            let c = self
                .get_mut(id)
                .ok_or_else(|| dead_cache("geom::a_object::CacheStore::check_out_cache"))?;
            c.use_count = c.use_count.wrapping_add(1);
        }
        Ok(())
    }

    /// `SmCacheMgr::CheckInCache`: one use less; a cache whose deletion was asked for
    /// is soft-deleted again (deleted once no use is left). No-op for `None`. The
    /// count wraps like upstream's `ULONG`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted cache.
    pub fn check_in_cache(&mut self, cache: Option<CacheId>) -> Result<()> {
        if let Some(id) = cache {
            let c = self
                .get_mut(id)
                .ok_or_else(|| dead_cache("geom::a_object::CacheStore::check_in_cache"))?;
            c.use_count = c.use_count.wrapping_sub(1);
            if c.deleted {
                self.soft_delete(id)?;
            }
        }
        Ok(())
    }

    /// `SmCacheMgr::SoftDelete`: deletes the cache when unused, else marks it for
    /// deletion at its last check-in. Returns whether it was deleted.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted cache.
    pub fn soft_delete(&mut self, cache: CacheId) -> Result<bool> {
        let c = self
            .get_mut(cache)
            .ok_or_else(|| dead_cache("geom::a_object::CacheStore::soft_delete"))?;
        if c.use_count == 0 {
            if let Some(slot) = self.slots.get_mut(cache.index()) {
                *slot = None;
            }
            Ok(true)
        } else {
            c.deleted = true;
            Ok(false)
        }
    }
}

/// The part of an attributed object that is not its attribute list (kept in an
/// [`AttributeStore`]): its cache slot (`m_pCacheObj`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AObject {
    /// `m_pCacheObj`.
    cache: Option<CacheId>,
}

impl AObject {
    /// `SmAObject()` and the copy constructor's members: no cache.
    #[must_use]
    pub const fn new() -> Self {
        Self { cache: None }
    }

    /// `GetCacheObj`.
    #[must_use]
    pub const fn cache_obj(&self) -> Option<CacheId> {
        self.cache
    }

    /// `SetCacheObj`.
    pub fn set_cache_obj(&mut self, cache: Option<CacheId>) {
        self.cache = cache;
    }

    /// `~SmAObject`: `ClearAttributes`, then `SmCacheMgr::DeleteObjectsCache(this)`.
    ///
    /// # Errors
    ///
    /// Errors of [`AttributeStore::clear_attributes`] and [`delete_objects_cache`].
    pub fn destroy<T>(
        mut self,
        key: ObjectKey,
        attributes: &mut AttributeStore,
        caches: &mut CacheStore<T>,
    ) -> Result<()> {
        attributes.clear_attributes(key)?;
        delete_objects_cache(caches, &mut self)
    }
}

/// `SmCacheMgr::GetObjectCache`: the object's cache, `None` without an object (the
/// cache type is not used).
#[must_use]
pub fn get_object_cache(_cache_type: ObjectCacheType, object: Option<&AObject>) -> Option<CacheId> {
    object.and_then(AObject::cache_obj)
}

/// `SmCacheMgr::DeleteObjectsCache` (both overloads; the cache type is not used):
/// soft-deletes the object's cache, if any, and clears its slot.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] when the slot holds a deleted cache.
pub fn delete_objects_cache<T>(caches: &mut CacheStore<T>, object: &mut AObject) -> Result<()> {
    if let Some(c) = object.cache {
        caches.soft_delete(c)?;
    }
    object.cache = None;
    Ok(())
}

/// Which `CacheMakeOrValidate` override an object has (its class).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheMaker {
    /// `SmAObject::CacheMakeOrValidate` (regions, topology, volumes, ...).
    AObject,
    /// `SmSAGObject::CacheMakeOrValidate` (B-reps, poly B-reps, assemblies).
    SagObject,
    /// `SmCurve::CacheMakeOrValidate`.
    Curve,
    /// `SmSurface::CacheMakeOrValidate`.
    Surface,
}

/// `SmAObject::CacheMakeOrValidate`: an object without a cache kind has no cache
/// (success, `None`).
#[must_use]
pub const fn cache_make_or_validate(
    _cache_type: ObjectCacheType,
    _old: Option<CacheId>,
) -> Option<CacheId> {
    None
}

/// `SmSAGObject::CacheMakeOrValidate` for a target object of type `target_type`: a
/// B-rep or poly B-rep reuses its existing cache `old`; without one a new
/// `SmBrepCache` is built (and stored in `this`).
///
/// # Errors
///
/// `SM_ERR` ([`GeomFailure`](crate::error::geom::GeomFailure)) when the target is neither a B-rep nor a poly
/// B-rep; [`SolidError::InvalidInput`] when a new cache needs source geometry.
pub fn sag_cache_make_or_validate(
    _cache_type: ObjectCacheType,
    target_type: i64,
    old: Option<CacheId>,
) -> Result<Option<CacheId>> {
    // check that object is an SmBrep or SmPolyBrep object
    if target_type != BREP_TYPE && target_type != POLY_BREP_TYPE {
        return Err(SolidError::geom(
            "geom::a_object::sag_cache_make_or_validate",
            GeomFailure::UnsupportedTargetType { target_type },
        ));
    }
    // low work - use OldCache when its given
    if let Some(old) = old {
        return Ok(Some(old));
    }
    Err(SolidError::invalid_input(
        "geom::a_object::sag_cache_make_or_validate",
        "new B-rep cache requires its geometry (make_brep_cache)",
    ))
}

/// `SmCacheMgr::GetOrCreateObjectCache`: the object's cache, validated or built by its
/// class's `CacheMakeOrValidate` (`maker`, `object_type` its type code). `None` when
/// the object has no context (upstream also signals `SM_ERR`), its class keeps no
/// cache, or the maker fails.
///
/// # Errors
///
/// [`SolidError::Unported`] when the maker needs an unported unit.
pub fn get_or_create_object_cache(
    cache_type: ObjectCacheType,
    context: Option<&Context>,
    maker: CacheMaker,
    object_type: i64,
    object: &AObject,
) -> Result<Option<CacheId>> {
    // check state - the object must have a memory context.
    if context.is_none() {
        return Ok(None);
    }
    let old = object.cache_obj();
    let made = match maker {
        CacheMaker::AObject => Ok(cache_make_or_validate(cache_type, old)),
        CacheMaker::SagObject => match sag_cache_make_or_validate(cache_type, object_type, old) {
            // Like curve/surface factories, construction needs source geometry.
            Err(e @ (SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. })) => {
                return Err(e)
            }
            made => made,
        },
        CacheMaker::Curve => match crate::curve::curve::p5::validate_curve_cache(cache_type, old) {
            Ok(Some(old)) => Ok(Some(old)),
            // a new curve cache needs the curve: built with `make_curve_cache`
            Ok(None) => {
                return Err(SolidError::invalid_input(
                    "geom::a_object::get_or_create_object_cache",
                    "a new curve cache is built from the curve (make_curve_cache)",
                ))
            }
            Err(e) => Err(e),
        },
        CacheMaker::Surface => {
            // The face state of an old trimmed cache (m_bFaceWasModified, the B-rep's
            // m_bEditingEnabled) is not known here: an old cache is always reused. A
            // caller holding the cache and its face must pass that state to
            // validate_surface_cache itself (no caller yet).
            match crate::surface::surface::p1::validate_surface_cache(cache_type, old, false, false)
            {
                Ok(Some(old)) => Ok(Some(old)),
                // a new surface cache needs the surface: built with make_trim_srf_cache /
                // make_surface_cache
                Ok(None) => {
                    return Err(SolidError::invalid_input(
                        "geom::a_object::get_or_create_object_cache",
                        "a new surface cache is built from the surface (make_surface_cache)",
                    ))
                }
                Err(e) => Err(e),
            }
        }
    };
    match made {
        Ok(cache) => Ok(cache),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        // a failing CacheMakeOrValidate: no cache
        Err(_) => Ok(None),
    }
}

/// A checked-out cache (`SmCacheCheckOutIn`): a check-out on creation, the matching
/// check-in on [`CacheCheckOutIn::release`] (the destructor).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "release the guard to check the cache back in"]
pub struct CacheCheckOutIn {
    /// `m_pCache`.
    cache: Option<CacheId>,
}

impl CacheCheckOutIn {
    /// `SmCacheCheckOutIn(pCache)`: checks the cache out.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted cache.
    pub fn new<T>(caches: &mut CacheStore<T>, cache: Option<CacheId>) -> Result<Self> {
        caches.check_out_cache(cache)?;
        Ok(Self { cache })
    }

    /// The guarded cache.
    pub const fn cache(&self) -> Option<CacheId> {
        self.cache
    }

    /// `~SmCacheCheckOutIn`: checks the cache back in (deleting it if its deletion
    /// was asked for and this was its last use).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a deleted cache.
    pub fn release<T>(self, caches: &mut CacheStore<T>) -> Result<()> {
        caches.check_in_cache(self.cache)
    }
}

/// `NI_ReverseKnots`: the knots `u[0..=m]` reversed, `v[i] = u[0] + u[m] - u[m - i]`,
/// with the end values swapped exactly (a knot equal to `u[m]` becomes `u[0]` and one
/// equal to `u[0]` becomes `u[m]`), so a clamped end block is copied bit for bit and only
/// the other knots go through the subtraction. `v` may hold the same values as `u` (the
/// in-place form): each pair is read before it is written.
///
/// # Errors
///
/// `InvalidInput` when `u` or `v` has fewer than `m + 1` knots.
pub fn reverse_knots(u: &[f64], m: usize, v: &mut [f64]) -> Result<()> {
    const OP: &str = "geom::a_object::reverse_knots";
    let short = || SolidError::invalid_input(OP, "fewer than m + 1 knots");
    if u.len() <= m || v.len() <= m {
        return Err(short());
    }
    let u0 = *u.first().ok_or_else(short)?;
    let um = *u.get(m).ok_or_else(short)?;
    let c = u0 + um;
    let rev = |x: f64| {
        if x == um {
            u0
        } else if x == u0 {
            um
        } else {
            c - x
        }
    };
    for i in 0..=m / 2 {
        let a = *u.get(i).ok_or_else(short)?;
        let b = *u.get(m - i).ok_or_else(short)?;
        *v.get_mut(i).ok_or_else(short)? = rev(b);
        *v.get_mut(m - i).ok_or_else(short)? = rev(a);
    }
    Ok(())
}
