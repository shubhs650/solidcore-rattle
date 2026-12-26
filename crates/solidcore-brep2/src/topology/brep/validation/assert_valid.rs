// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;
pub(crate) use ::solidcore_brep1::topology::brep::validation::assert_valid::*;
use crate::methods::*;

pub mod base;
pub mod curves;
pub mod edge;
pub mod seams;

pub use edge::edge_ends;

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

/// The existing virtual curve check for owned geometry outside an edge or UV trim.
/// A curve-bounded surface uses it for its contained 3D and UV boundary curves.
pub fn standalone_curve_assert_valid(
    k: &Kernel,
    curve: &mut crate::curve::curve::Curve,
    list: Option<&mut AssertArray>,
    level: u8,
    key: ObjectKey,
    polar_key: ObjectKey,
) -> Result<bool> {
    edge::curve(k, curve, list, level, key, polar_key, None, None)
}

/// `SM_LEVEL_GIVEN`: every test, no base classes.
pub const LEVEL_GIVEN: u8 = 4;

/// Per-run upper bounds computed via certified B-spline nets during a validate-only
/// `AssertValid` run, reused across `brep::tolerances`, Edge test 13, and Vertex test 1 so
/// exact procedural definitions `S` need not be solved when the net triangle inequality
/// already bounds the check.
///
/// `certified_vertex_face` holds exact single-point proofs (`|V - N(uv)| + bound`) keyed per
/// vertex use so one use's certificate never masks another use's cached or uncached gap on
/// the same `(vertex, face)`.
/// `sampled_edge_face` holds sampled measurements over the same 20 sample parameters as
/// `GapFunction::crv_srf_gap`, bounded per sample via `N` + `bound` — it is NOT a full-span
/// curve-to-surface certificate (`docs/validity-and-tolerances.md` §10).
#[derive(Default)]
pub struct NetGapCache {
    pub sampled_edge_face: BTreeMap<crate::topology::EdgeuseId, f64>,
    pub certified_vertex_face: BTreeMap<crate::topology::VertexuseId, f64>,
    pub certified_vertex_edge:
        BTreeMap<(crate::topology::VertexId, crate::topology::EdgeId), f64>,
}

/// Per-face `(natural_uv_domain, closed_u, closed_v)` cached for one `AssertValid` run
/// while the B-rep's face arena is untouched (`Brep::faces_write_stamp`).
#[derive(Default)]
pub struct FaceSurfaceCache {
    origin: Option<crate::topology::stamped::Origin>,
    faces_writes: u64,
    entries: BTreeMap<FaceId, (crate::geom::extent2d::Extent2d, bool, bool)>,
}

impl FaceSurfaceCache {
    pub(super) fn get_or_compute(
        &mut self,
        k: &Kernel,
        b: &Brep,
        f: FaceId,
    ) -> Result<Option<(crate::geom::extent2d::Extent2d, bool, bool)>> {
        let (cur_origin, cur_writes) = b.faces_write_stamp();
        if self.origin.as_ref() != Some(cur_origin) || self.faces_writes != cur_writes {
            self.entries.clear();
            self.origin = Some(cur_origin.clone());
            self.faces_writes = cur_writes;
        }
        if let Some(&cached) = self.entries.get(&f) {
            return Ok(Some(cached));
        }
        let Some(s) = b.face(f)?.surface.as_ref() else {
            return Ok(None);
        };
        let domain = s.natural_uv_domain_with_nurb(k)?;
        let closed_u = s
            .is_closed(
                k,
                &domain,
                crate::nurbs::b_spline_surface::SurfParamType::U,
                None,
                false,
            )?
            .0;
        let closed_v = s
            .is_closed(
                k,
                &domain,
                crate::nurbs::b_spline_surface::SurfParamType::V,
                None,
                false,
            )?
            .0;
        let val = (domain, closed_u, closed_v);
        self.entries.insert(f, val);
        Ok(Some(val))
    }
}

/// The state of one `AssertValid` run: the reports, the requested level, the geometry
/// owner identities and the list membership index.
pub struct Cx<'a> {
    pub rep: Rep<'a>,
    pub keys: &'a dyn Fn(EntityRef) -> ObjectRef,
    /// The faces whose trims the check built, or tried to, before its passes
    /// ([`give_face_trims`]), which its `ValidatePointers` checks on a copy.
    pub given: &'a BTreeSet<FaceId>,
    pub index: base::Index,
    pub edge_sets: edge::EdgeSets,
    pub net_gaps: NetGapCache,
    pub face_surfaces: FaceSurfaceCache,
}

impl Cx<'_> {
    /// Whether the base-class checks run (`eTestLevel != SM_LEVEL_GIVEN`).
    pub const fn bases(&self) -> bool {
        self.rep.level != LEVEL_GIVEN
    }
}

/// The reports of a run and its level (`pAList`, `eTestLevel`).
pub struct Rep<'a> {
    pub array: Option<&'a mut AssertArray>,
    pub level: u8,
    /// The tolerance pass runs under [`ValidityScope::Stitched`].
    pub stitched: bool,
}

/// The key of a curve or surface object (see the `seams` key note): the shim's
/// identity space and index.
pub fn geometry_key(space: u64, index: u32) -> ObjectKey {
    ObjectKey((space << 32) | u64::from(index))
}

/// Identity given to the UV spline while the validator checks an edge use.
pub fn uv_trim_reporter(edge_use: crate::topology::EdgeuseId) -> ObjectKey {
    geometry_key(UV_TRIM_SPACE, edge_use.index())
}

/// One report of the release macros: who runs it, about which object, and its
/// tolerance, value and optional message.
pub struct Test<'m> {
    pub class: i64,
    pub list: u64,
    pub index: u64,
    pub reporter: Object,
    pub owner: Object,
    pub owner_type: i64,
    pub tol: f64,
    pub message: Option<Cow<'m, str>>,
}

impl Rep<'_> {
    /// `SM_ASSERT_TEST_NEED`: the test of level `test_level` runs
    /// (`!(eTestLevel < TestLevel)`).
    pub const fn need(&self, test_level: u8) -> bool {
        self.level >= test_level
    }

    /// `SM_ASSERT_TEST_NEED(.., test_level)` (no test requests): the level is
    /// `SM_LEVEL_0`..`SM_LEVEL_2` and at least `test_level`.
    pub const fn test_need(&self, test_level: u8) -> bool {
        self.level <= 2 && self.level >= test_level
    }

    /// `SM_ASSERT_BOOLEAN_REPORT(index, ..)` in a method of class `class` run by
    /// `this`: `ok` is the already level-gated predicate.
    pub fn this_bool(
        &mut self,
        b: &Brep,
        class: i64,
        this: impl Into<Object>,
        index: u64,
        ok: bool,
    ) -> Result<bool> {
        let this = this.into();
        self.add(
            b,
            ok,
            Test {
                class,
                list: 0,
                index,
                reporter: this,
                owner: this,
                owner_type: class,
                tol: UNDEF_DOUBLE,
                message: None,
            },
            || UNDEF_DOUBLE,
        )
    }

    /// `SM_ASSERT_VALUE_REPORT(index, .., tol, value, ..)` in a method of class
    /// `class` run by `this`; `value` is evaluated only when the test fails.
    pub fn this_value(
        &mut self,
        b: &Brep,
        class: i64,
        this: impl Into<Object>,
        index: u64,
        ok: bool,
        tol: f64,
        value: impl FnOnce() -> f64,
    ) -> Result<bool> {
        let this = this.into();
        self.add(
            b,
            ok,
            Test {
                class,
                list: 0,
                index,
                reporter: this,
                owner: this,
                owner_type: class,
                tol,
                message: None,
            },
            value,
        )
    }

    /// The release `SM_ASSERT_OBJ_*_REPORT` body: on a pass clears `GetLastAdd`, on a
    /// failure adds the report (when there is a list) and returns `false`.
    pub fn add(
        &mut self,
        b: &Brep,
        ok: bool,
        test: Test<'_>,
        value: impl FnOnce() -> f64,
    ) -> Result<bool> {
        let Some(array) = self.array.as_deref_mut() else {
            return Ok(ok);
        };
        if ok {
            array.set_last_add(false);
            return Ok(true);
        }
        let (reporter, _, _) = object_info(b, test.reporter)?;
        let (owner, _, owner_name) = object_info(b, test.owner)?;
        array.add_unique_delete_duplicate(AssertReport::new(ReportSpec {
            reporter: Some(reporter),
            test_index: test.index,
            test_class: test.class,
            owner: Some(owner),
            owner_type: test.owner_type,
            owner_type_string: Some(owner_name),
            other: None,
            other_type: 0,
            other_type_string: Some("NULL"),
            tol3d: crate::geom::tol::tol3d(test.tol),
            value: value(),
            list_index: test.list,
            message: test.message.map(|m| Cow::Owned(m.into_owned())),
        })?);
        Ok(false)
    }
}
