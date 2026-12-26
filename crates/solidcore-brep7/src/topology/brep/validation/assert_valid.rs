// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::*;
use crate::methods::*;

pub mod brep;
pub(crate) mod edge {
    pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::edge::*;
    pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::edge::*;
}
pub(crate) mod face {
    pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::face::*;
    pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::face::*;
}
pub(crate) mod seams {
    pub(crate) use ::solidcore_brep2::topology::brep::validation::assert_valid::seams::*;
    pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::seams::*;
    pub(crate) use ::solidcore_brep6::topology::brep::validation::assert_valid::seams::*;
}
pub(crate) use face::assert_test_face34;

pub(crate) use edge::edge_ends;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{
    object_info, validate_pointers_excluding, validate_pointers_traced, Object, PointerCheck,
    UV_TRIM_SPACE,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::{
    obj_type_string, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, FaceId, NamingScheme};

/// [`check_brep_with_keys`] with the geometry-owner identities of `b`'s naming scheme
/// ([`Brep::owner_identity`]): the Euler operators' notification identities for a
/// [`NamingScheme::Notify`](crate::topology::NamingScheme::Notify) B-rep; for a
/// [`NamingScheme::Caller`](crate::topology::NamingScheme::Caller) B-rep the caller
/// key recorded where the entity was built or its geometry bound (an imported body,
/// [`crate::topology::brep::p3::api_brep_copy`], an operation on either), else the
/// arena identities ([`crate::topology::brep_cache::arena_identity`]), which the
/// binders name an entity with no recorded key by too.
///
/// A B-rep of [`NamingScheme::Unknown`] (a bare [`Brep::new`] or
/// [`Brep::new_with_infinite_region`] built on without recording a scheme) is refused:
/// its builders left geometry unowned or named it by the caller's own identities, not
/// by the arena identities a check would fall back to, so the check reported false
/// failures with no sign of the cause (every edge's curve owner,
/// `SmBrep::ValidatePointers` test 61).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a [`NamingScheme::Unknown`] B-rep (record its
/// scheme with [`Brep::set_naming`] or [`Brep::use_arena_naming`], or pass the
/// builder's identities to [`check_brep_with_keys`]); those of
/// [`check_brep_with_keys`].
pub fn check_brep(k: &mut Kernel, b: &mut Brep, level: CheckLevel) -> Result<BrepCheck> {
    check_brep_scoped(k, b, level, ValidityScope::Body)
}

/// [`check_brep`] holding the tolerance pass to `scope`.
///
/// # Errors
///
/// As [`check_brep`].
pub fn check_brep_scoped(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    scope: ValidityScope,
) -> Result<BrepCheck> {
    Ok(check_brep_counted(k, b, level, scope)?.0)
}

/// (not upstream) [`check_brep_scoped`] in full, the verify mode: with every memo and
/// result-invariant shortcut off ([`Kernel::memoize_curve_caches`] off for the call), so
/// nothing an earlier check or operation worked out about `b`'s geometry
/// ([`crate::geom::check_memo`]) is read back. The memos never change a result, so this
/// reports what [`check_brep_scoped`] does, only slower; it is there to show that.
///
/// # Errors
///
/// As [`check_brep`].
pub fn check_brep_full(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    scope: ValidityScope,
) -> Result<BrepCheck> {
    let memoize = std::mem::replace(&mut k.memoize_curve_caches, false);
    let out = check_brep_scoped(k, b, level, scope);
    k.memoize_curve_caches = memoize;
    out
}

/// [`check_brep_scoped`], also saying how many `ValidatePointers` passes its `AssertValid` ran
/// (0 when [`check_brep_with_keys`] skipped it, or when `AssertValid` did not run).
pub fn check_brep_counted(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    scope: ValidityScope,
) -> Result<(BrepCheck, usize)> {
    let naming = b.naming();
    if naming == NamingScheme::Unknown {
        return Err(SolidError::invalid_input(
            "topology::brep::validation::check_brep",
            "the B-rep records no naming scheme, so its geometry owners cannot be checked; \
             set one (Brep::set_naming, Brep::use_arena_naming) or use check_brep_with_keys",
        ));
    }
    let recorded = b.geometry_owner_keys().clone();
    let keys =
        |e: EntityRef| crate::topology::owner_identity_of(naming, recorded.get(&e).copied(), e);
    check_with_keys_counted(k, b, level, &keys, scope)
}

/// The capi `smlib_brep_check(brep, level)`: [`validate_pointers`](super::validate_pointers) at `level` (its
/// default `SM_NO_WALK`) into its own report list; when it reports no failure, [`assert_valid`] at `level` with the
/// walk. `keys` gives the identities the geometry owners use (as for
/// [`validate_pointers`](super::validate_pointers)).
///
/// (not upstream) `AssertValid` starts with `ValidatePointers` again, at level 0 with the
/// walk. With [`Kernel::memoize_curve_caches`] that second pass is skipped when the first
/// reported nothing, checked every face whole and left the body unwritten
/// ([`Brep::write_stamps`]): the level changes no pointer test, and the walk only drops
/// `CheckFace`'s loop checks, so on the same body the second pass would report nothing,
/// succeed and write nothing.
///
/// (not upstream, #21105) Where a face of `b` lacks its UV trim curves, the whole check runs
/// on a copy standing for `b` (`standing_where_trims_lack`), so the trims it builds and the
/// tolerances their attaching raises stay off `b`. (not upstream, #21131) The copy gets those
/// trims once, before the passes (`give_face_trims`).
///
/// # Errors
///
/// Those of [`validate_pointers`](super::validate_pointers) and [`assert_valid`], including
/// [`crate::SolidError::Unported`] from a check not yet ported.
pub fn check_brep_with_keys(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<BrepCheck> {
    check_brep_with_keys_scoped(k, b, level, keys, ValidityScope::Body)
}

/// [`check_brep_with_keys`] holding the tolerance pass to `scope`.
///
/// # Errors
///
/// As [`check_brep_with_keys`].
pub fn check_brep_with_keys_scoped(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
    scope: ValidityScope,
) -> Result<BrepCheck> {
    Ok(check_with_keys_counted(k, b, level, keys, scope)?.0)
}

/// [`check_brep_with_keys_scoped`], also saying how many `ValidatePointers` passes its
/// `AssertValid` ran (0 or 1).
fn check_with_keys_counted(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
    scope: ValidityScope,
) -> Result<(BrepCheck, usize)> {
    use crate::geom::check_memo;
    let mut standing = standing_where_trims_lack(b)?;
    // not upstream: the incremental check ([`crate::geom::check_memo`]): the geometric
    // tests of entities whose neighbourhoods passed them before are skipped, and a body
    // found valid with no report at all leaves its neighbourhoods clean
    let salt = check_memo::salt(k, scope == ValidityScope::Stitched);
    let may_lack_trims = standing.is_some();
    // not upstream: with the memo on, a body that has its trims is checked on a copy too. A
    // check run on the body itself leaves there what it measured and linked (the gaps it caches
    // on the uses, its surfaces' owners), and one that skips the neighbourhoods an earlier check
    // found clean leaves none of it, so the body, and every operation after it, would depend on
    // whether, and when, another check had met them: a design's checks run beside its
    // evaluation and share one memo, and the same design gave other last bits from one run to
    // the next. On the copy, `b` keeps nothing of any check, as it keeps nothing of one that
    // builds missing trims (above).
    if standing.is_none() && salt.is_some() {
        standing = Some(b.clone_standing_for_self_keeping_definitions()?);
    }
    let stars = |b: &Brep, salt| {
        check_memo::Stars::of(b, salt, level.code(), |f| {
            !may_lack_trims || trims_present(b, f)
        })
    };
    if let Some(salt) = salt {
        check_memo::begin(k, stars(standing.as_ref().unwrap_or(b), salt));
    }
    let stamps = salt.map(|_| standing.as_ref().unwrap_or(b).write_stamps());
    let ran = match give_face_trims(k, standing.as_mut()) {
        Ok(given) => check_once(
            k,
            standing.as_mut().unwrap_or(b),
            level,
            keys,
            scope,
            &given,
        ),
        Err(e) => Err(e),
    };
    let b = standing.as_mut().unwrap_or(b);
    let (clean, after) = match (&ran, salt) {
        (Ok((c, _, true)), Some(salt))
            if c.pointers.is_passed()
                && c.assert_valid == Some(true)
                && c.pointer_reports.is_empty()
                && c.reports.is_empty() =>
        {
            // a check that wrote nothing left the digests it began with
            let written = stamps.as_ref() != Some(&b.write_stamps());
            (true, written.then(|| stars(b, salt)))
        }
        _ => (false, None),
    };
    check_memo::end(k, clean, after.as_ref());
    ran.map(|(c, passes, _)| (c, passes))
}

/// One run of [`check_with_keys_counted`] on the body it checks, also saying whether the
/// pointer check found every face whole. `given` names the faces [`give_face_trims`] built
/// trims for.
pub fn check_once(
    k: &mut Kernel,
    b: &mut Brep,
    level: CheckLevel,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
    scope: ValidityScope,
    given: &BTreeSet<FaceId>,
) -> Result<(BrepCheck, usize, bool)> {
    let mut pointer_reports = AssertArray::new();
    let before = b.write_stamps();
    let mut faces_whole = true;
    let (pointers, exclusion_failed) = validate_pointers_traced(
        k,
        b,
        Some(&mut pointer_reports),
        level.code(),
        false,
        keys,
        &mut faces_whole,
        false,
        given,
    )?;
    let pointers_repeat = !(k.memoize_curve_caches
        && pointers.is_passed()
        && !exclusion_failed
        && faces_whole
        && !pointer_reports.reports().iter().any(is_failure)
        && b.write_stamps() == before);
    let mut reports = AssertArray::new();
    let assert_valid = if pointer_reports.reports().iter().any(is_failure) {
        None
    } else {
        Some(assert_valid_with(
            k,
            b,
            Some(&mut reports),
            level.code(),
            true,
            keys,
            scope,
            pointers_repeat,
            given,
        )?)
    };
    // Not upstream (#21105): a warning the first pointer pass reported (a turned-back
    // curve end, test 147) is said once. The second pass (`AssertValid`'s level-0
    // `ValidatePointers`, run when the first could not be skipped) reports it again; it is
    // dropped there, so the check says the same whether that pass ran or was skipped.
    let repeated: Vec<usize> = (0..reports.len())
        .rev()
        .filter(|&i| {
            reports
                .get(i)
                .is_some_and(|r| r.is_warning() && pointer_reports.contains(r))
        })
        .collect();
    for i in repeated {
        reports.remove_at(i);
    }
    let passes = usize::from(assert_valid.is_some() && pointers_repeat);
    Ok((
        BrepCheck {
            pointers,
            pointer_reports,
            assert_valid,
            reports,
        },
        passes,
        faces_whole,
    ))
}

/// `SmBrep::AssertValid(pAList, eTestLevel, eWalkTree)`: the B-rep checks (base
/// classes, `ValidatePointers` at level 0, the validate-only tolerance pass, Brep
/// tests 0-21; not upstream's `ContainsCoincidentTopology`, see `brep`) and, with `walk`,
/// `AssertValid` of every region, shell, face, loop, edge and vertex. Failed checks are appended to `reports`
/// in native order. (not upstream, #21105) Where a face of `b` lacks its UV trim curves, it
/// runs on a copy standing for `b`, as [`check_brep_with_keys`] does. `level` is `SM_LEVEL_0`..`SM_LEVEL_GIVEN` (0..4). `keys` gives the
/// geometry owners' identities (as for [`validate_pointers`](super::validate_pointers)). Returns `false` when a
/// check failed (at once when `ValidatePointers` does not succeed).
///
/// # Errors
///
/// [`crate::SolidError::InvalidInput`] for a level above 4 or broken topology links
/// upstream would dereference; [`crate::SolidError::Unported`] from a check not yet
/// ported; those of the geometric callees.
pub fn assert_valid(
    k: &mut Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
) -> Result<bool> {
    assert_valid_scoped(k, b, reports, level, walk, keys, ValidityScope::Body)
}

/// [`assert_valid`] holding the tolerance pass to `scope`.
///
/// # Errors
///
/// As [`assert_valid`].
pub fn assert_valid_scoped(
    k: &mut Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
    scope: ValidityScope,
) -> Result<bool> {
    if level > LEVEL_GIVEN {
        return Err(super::invalid("invalid assert test level"));
    }
    let mut standing = standing_where_trims_lack(b)?;
    let given = give_face_trims(k, standing.as_mut())?;
    let b = standing.as_mut().unwrap_or(b);
    assert_valid_with(k, b, reports, level, walk, keys, scope, true, &given)
}

/// [`assert_valid_scoped`]; without `pointers`, its `ValidatePointers` pass is taken as
/// succeeding with no report (for [`check_brep_with_keys`], which has just run one that proves
/// it). `given` names the faces [`give_face_trims`] built trims for.
#[allow(clippy::too_many_arguments)]
fn assert_valid_with(
    k: &mut Kernel,
    b: &mut Brep,
    reports: Option<&mut AssertArray>,
    level: u8,
    walk: bool,
    keys: &dyn Fn(EntityRef) -> ObjectRef,
    scope: ValidityScope,
    pointers: bool,
    given: &BTreeSet<FaceId>,
) -> Result<bool> {
    if level > LEVEL_GIVEN {
        return Err(super::invalid("invalid assert test level"));
    }
    let index = base::Index::new(b);
    let mut cx = Cx {
        rep: Rep {
            array: reports,
            level,
            stitched: scope == ValidityScope::Stitched,
        },
        keys,
        given,
        index,
        edge_sets: edge::EdgeSets::default(),
        net_gaps: NetGapCache::default(),
        face_surfaces: FaceSurfaceCache::default(),
    };
    brep::brep(k, b, &mut cx, walk, pointers)
}

pub(crate) use brep::ToleranceGaps;
