// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops3::boolean::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::sync::atomic::{AtomicBool, Ordering};

use solidcore::boolean::apart::{union_if_apart, Apart};
use solidcore::boolean::api_brep::{self as sm, Boolean2dOutcome};
use solidcore::boolean::merge::MergeOptions;
use solidcore::boolean::operand_tolerances::{matched_tolerances, sized_tolerances};
use solidcore::error::boolean::BooleanFailure;
use solidcore::error::topology::TopologyFailure;
use solidcore::error::Reason;
use solidcore::geom::a_object::BooleanOperation;
use solidcore::geom::tol::{brep_zone_tol_3d, zone_tol3d, SmallTopoType};
use solidcore::heal::curve_cusps::heal_curve_cusps as kernel_heal_curve_cusps;
use solidcore::kernel::Kernel;
use solidcore::primitive::primitive_creation::p1::Boolean2d;
use solidcore::query::self_intersection::{
    face_boxes, find_non_adjacent_crossing, SelfIntersectionProbeOptions, DEFAULT_MAX_PAIR_TESTS,
};
use solidcore::topology::api_files::rebuild_native;
use solidcore::topology::brep::p3::{
    brep_copy, brep_copy_with_source_map, collapse_proved_coincident_two_edge_faces,
};
use solidcore::topology::brep::p4::shrink_folded_faces;
use solidcore::topology::brep::validation::update_tolerances_after_boolean;
use solidcore::topology::brep::validity_failure;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::Result as KernelResult;
use solidcore::{Brep, EntityRef, SolidError};

use crate::body::{finish_under, finish_under_or_keep, Body, Contract, Expect, Outward, Proof};
use crate::measure::{locate_points_with_tolerances, Located};
use crate::session::{read_locked, run_on, run_taking};
use crate::{Error, Order, Result};

/// `a` op `b` for sheets of planar faces on one plane (`SmApiBoolean2d`): `None` when either has
/// no face (where the kernel succeeds without a result) or the result is empty.
///
/// Not upstream (#27249): an operand whose faces touch with their boundaries apart
/// ([`sm::faces_that_meet`]) has each group of such faces united first ([`united_faces`]). The
/// kernel's 2D boolean relates the entities of the two operands, never those of one operand to
/// each other. A sheet of one planar face per closed outline (the copper of `PCBCraft`, made
/// with `make_face_with_curves`) gives each face its own boundary, so where two faces touch
/// at a point each keeps its own vertex there, or the touch lies inside an edge of each. A cut
/// by such a sheet related the vertex the boolean made at the touch to one face's entity and
/// was then asked for the other's ("another entity is already related to the other one",
/// refused), or classified the pieces around the touch wrongly: the cut came out empty, and
/// an intersection came out as the whole of the other operand. United, the faces share one
/// vertex at each touch, as faces that met in an earlier boolean do. As a set, an operand is
/// the union of its faces whatever its topology, so the union answers the same question; the
/// operand's faces can be fewer where touching faces were merged. An operand with no such
/// touch is used as given, with no extra work but the test ([`sm::faces_that_meet`], which
/// compares every two faces' boxes). An operand whose touching faces cannot be united is
/// refused, not used as given, as the boolean would then give the wrong result this union is
/// for.
///
/// # Errors
/// The kernel's error; those of the face test; [`Error::Refused`] (`boolean2d`, naming the
/// union of touching faces) when such a union is refused or comes out empty, the kernel's
/// words in the thread's failure detail. A cancellation, work out of fuel or a panic is
/// returned as it is.
pub fn boolean2d(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>> {
    let a = as_one_where_touching(a)?;
    let b = as_one_where_touching(b)?;
    boolean2d_as_given(a, b, op)
}

/// `x` with its touching faces united ([`united_faces`]), or `x` as given when none touch.
///
/// # Errors
/// [`boolean2d`]'s.
fn as_one_where_touching(x: Body) -> Result<Body> {
    let several = x.counts().is_ok_and(|c| c[0] > 1);
    if !several {
        return Ok(x);
    }
    Ok(united_faces(&x)?.unwrap_or(x))
}

/// Not upstream (#27249): `b` with each group of its faces that touch with their boundaries
/// apart ([`sm::faces_that_meet`]; faces that touch through others are one group) replaced by
/// their union (`SmApiBoolean2d`'s union of each face's own sheet in turn), the faces in no
/// group of two or more kept as they are; `None` when no two faces of `b` touch so. `b` is
/// unchanged. Each united face is a copy of `b` with every other face taken out, and each
/// group is folded one face at a time, then into the faces that touch nothing: the work grows
/// with the faces of `b` times those that touch, and with the number of groups times the
/// size of `b`.
///
/// # Errors
/// Those of the face test; [`Error::Refused`] when a copy or a union is refused or a union
/// comes out empty (a cancellation, work out of fuel or a panic as it is).
fn united_faces(b: &Body) -> Result<Option<Body>> {
    let order = b.own_order();
    let n = order.faces.len();
    if n < 2 {
        return Ok(None);
    }
    let groups = run_on("boolean2d_meeting_faces", &[("brep", b)], |k| {
        let g = b.lock();
        // `Some` only to make the answer one a session call can return
        sm::faces_that_meet(k, &g, &order.faces).map(Some)
    })?
    .ok_or(Error::Empty)?;
    if groups.iter().all(|group| group.len() < 2) {
        return Ok(None);
    }
    united_groups(b, &order, &groups)
        .map(Some)
        .map_err(|e| match e {
            Error::Cancelled | Error::OutOfFuel { .. } | Error::Internal(_) => e,
            _ => Error::Refused {
                operation: "boolean2d",
                reason: "an operand's faces that touch with their boundaries apart could not be \
                         united first",
            },
        })
}

/// [`united_faces`]'s union: the faces of `b` in no group of two or more as they are, then
/// each such group's faces united one by one, each from a copy of `b` with every other face
/// taken out ([`crate::trim::remove_faces`]).
///
/// # Errors
/// Those of the copies and of the unions; [`Error::Empty`] for a union that came out empty.
fn united_groups(b: &Body, order: &Order, groups: &[Vec<usize>]) -> Result<Body> {
    let n = order.faces.len();
    // `b` with only the record faces `keep`
    let only = |keep: &[usize]| -> Result<Body> {
        let mut kept = vec![false; n];
        for &i in keep {
            if let Some(slot) = kept.get_mut(i) {
                *slot = true;
            }
        }
        let others: Vec<usize> = (0..n)
            .filter(|&i| !kept.get(i).copied().unwrap_or(false))
            .collect();
        crate::trim::remove_faces(b, order, &others)
    };
    let union = |x: Body, y: Body| -> Result<Body> {
        boolean2d_as_given(x, y, BooleanOp::Union)?.ok_or(Error::Empty)
    };
    let alone: Vec<usize> = groups
        .iter()
        .filter(|group| group.len() < 2)
        .flatten()
        .copied()
        .collect();
    let mut acc = if alone.is_empty() {
        None
    } else {
        Some(only(&alone)?)
    };
    for group in groups.iter().filter(|group| group.len() > 1) {
        let mut united: Option<Body> = None;
        for &i in group {
            let face = only(&[i])?;
            united = Some(match united {
                None => face,
                Some(prev) => union(prev, face)?,
            });
        }
        if let Some(united) = united {
            acc = Some(match acc {
                None => united,
                Some(prev) => union(prev, united)?,
            });
        }
    }
    acc.ok_or(Error::Empty)
}
