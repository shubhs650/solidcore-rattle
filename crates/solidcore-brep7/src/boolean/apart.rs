// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::apart` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::boolean::apart::*;
use crate::methods::*;

use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_xsect_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::query::face::p1::{probe, proved_face_box};
use crate::topology::shell::ShellType;
use crate::topology::{vertex, Brep, FaceId};

/// The union of `a` and `b` side by side when they are proved apart (the module's proof), else
/// both back. As a boolean union does first, each operand's self-touching edge copies are glued;
/// then the two must be at the same B-rep tolerance (the side by side union keeps the first's,
/// which an entity of a finer second operand would sit below, where a boolean reconciles them),
/// both closed manifold solids (the test a boolean takes its manifold path by, on the operands
/// glued, as the boolean makes it), and every shell box of each farther from every shell box of
/// the other than the larger of their intersection tolerances. Then `b`'s topology is copied
/// into `a` (`MergeBrep`, as a list boolean merges its list operand: its regions but the infinite
/// one, which becomes `a`'s, its shells, faces, edges and vertices with their geometry and
/// attributes), and the union's tail runs: solid and void regions set again by nesting, each
/// region's outer shell first, then the zero-area inner loops where solids touch and the faces
/// of no area between coinciding edges removed, the attributes kept on the objects left. The
/// proof reads the glued B-reps and writes nothing on them (missing UV trims are made on
/// copies). A union made is counted in [`crate::kernel::WorkCounters::apart_unions`], not as a
/// boolean.
///
/// # Errors
/// A cancellation; those of the gluing, the merge and the tail. A failure of the proof itself
/// gives [`Apart::NotProved`].
pub fn union_if_apart(k: &mut Kernel, mut a: Brep, mut b: Brep) -> Result<Apart> {
    k.check_cancelled(OP)?;
    crate::boolean::api_brep::glue_self_touching_edges(k, &mut a)?;
    crate::boolean::api_brep::glue_self_touching_edges(k, &mut b)?;
    if !proved_apart(k, &a, &b)? {
        return Ok(Apart::NotProved(Box::new(a), Box::new(b)));
    }
    k.work_counters.add_apart_union();
    side_by_side(k, &mut a, &b)?;
    Ok(Apart::United(Box::new(a)))
}

/// Certified union bounding box of closed manifold solid `b` (all solid shells' certified
/// [`proved_face_box`]es united and expanded by `b`'s intersection tolerance), after gluing
/// self-touching edge copies as a boolean union does. Returns `None` when `b` is not a closed
/// manifold solid or when any face has no certified box.
///
/// Two B-reps whose [`certified_union_box`]es are disjoint (`are_disjoint(_, 0.0)`) have every
/// shell box of one farther than `max(xsect_tol(a), xsect_tol(b))` from every shell box of the
/// other, satisfying [`proved_apart`]'s geometric separation proof.
pub(crate) fn certified_union_box(k: &mut Kernel, b: &mut Brep) -> Result<Option<Extent3d>> {
    k.check_cancelled(OP)?;
    crate::boolean::api_brep::glue_self_touching_edges(k, b)?;
    if probe(crate::topology::brep::p2::is_manifold_solid(b))? != Some(true) {
        return Ok(None);
    }
    let Some(shells) = solid_shell_faces(k, b)? else {
        return Ok(None);
    };
    let Some(boxes) = shell_boxes(k, b, &shells)? else {
        return Ok(None);
    };
    let mut held = Extent3d::new();
    for x in &boxes {
        held = held.union(x);
    }
    if held.has_negative_volume() || !held.is_defined() || !held.is_bounded() {
        return Ok(None);
    }
    held.expand_absolute(brep_xsect_tol_3d(k, b, SmallTopoType::NormalSize));
    Ok(Some(held))
}

/// `b`'s topology copied into `a` and the union's tail run ([`union_if_apart`]).
///
/// # Errors
/// Those of the merge and the tail.
fn side_by_side(k: &mut Kernel, a: &mut Brep, b: &Brep) -> Result<()> {
    crate::boolean::merge::p3::combine_brep(k, a, b, None, None, true)?;
    finish_side_by_side_tail(k, a)
}

/// Runs the union merge tail once on `a` after one or more disjoint solids have been copied in:
/// solid and void regions set by nesting, outer shells first, slit loops and zero-area two-edge
/// faces removed with attributes preserved, and cached topology refreshed.
pub fn finish_side_by_side_tail(k: &mut Kernel, a: &mut Brep) -> Result<()> {
    // as a union's merge ends (`put_outer_shells_first`): solid and void regions set again by
    // nesting, each region's outer shell first
    let regions = crate::topology::brep::p1::regions(a, None)?;
    if regions.len() > 2
        && regions.first() == a.infinite_region().as_ref()
        && crate::topology::brep::p2::is_manifold_solid(a)?
    {
        crate::topology::brep::p1::set_region_is_void_flags_for_nested_solids(k, a)?;
    }
    let editing = a.editing_enabled();
    a.set_editing_enabled(true);
    let mut state = crate::topology::brep::p2::ArenaNotifyState::with_attributes_of(a);
    let tail = {
        let mut env = state.env(None);
        crate::topology::brep::p3::remove_slit_loops_where_solids_touch(k, a, &mut env).and_then(
            |_| crate::topology::brep::p3::collapse_zero_area_two_edge_faces(k, a, &mut env),
        )
    };
    let restored = state.restore_attributes(a);
    a.set_editing_enabled(editing);
    tail?;
    restored?;
    a.refresh_cached_topology();
    Ok(())
}
