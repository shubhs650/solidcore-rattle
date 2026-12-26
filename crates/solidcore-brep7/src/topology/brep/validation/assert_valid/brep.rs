// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::brep` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::brep::validation::assert_valid::brep::*;
pub(crate) use ::solidcore_brep4::topology::brep::validation::assert_valid::brep::*;

use std::collections::{BTreeMap, BTreeSet};

use super::super::PointerCheck;
use super::{base, brep_object, class, edge, face, loops, seams, shell, vertex, Cx, Rep, Test};
use crate::curve::curve::CurveKind;
use crate::error::{EntityRef, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::NOW;
use crate::query::brep::BrepQuery;
use crate::surface::plane::Plane;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::{p1, p2, p9};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge as tedge, vertex as tvertex, vertexuse as tvu};
use crate::topology::{Brep, EdgeId, EdgeuseId, RegionId, VertexId, VertexuseId};

/// `SmBrep::AssertValid`; without `pointers` its `ValidatePointers` is taken as succeeding
/// with no report (see `check_brep_with_keys`).
pub(super) fn brep(
    k: &mut Kernel,
    b: &mut Brep,
    cx: &mut Cx<'_>,
    walk: bool,
    pointers: bool,
) -> Result<bool> {
    let this = brep_object();

    // Init rtn value, and invoke higher-level checks.
    let mut rtn = true;

    // call the base class AssertValid
    if cx.bases() {
        rtn &= base::sag_object(b, cx)?;
    }

    // Old style checks: ValidatePointers() and ValidateAndUpdateTolerances().
    let (pointer_check, exclusion_failed) = if pointers {
        super::validate_pointers_excluding(
            k,
            b,
            cx.rep.array.as_deref_mut(),
            0,
            walk,
            cx.keys,
            false,
            cx.given,
        )?
    } else {
        (PointerCheck::Passed, false)
    };
    if !pointer_check.is_passed() {
        return Ok(false);
    }
    // Test #82 refused a vertex whose ball reaches other topology: reported above, and the
    // body is not valid (the walk below still runs, so its reports are not cut short).
    rtn &= !exclusion_failed;

    // old style ValidateAndUpdateTolerances check (no updating is done)
    let tolerances_ok = tolerances(k, b, cx)?;

    // new style - remember failures and keep checking
    rtn &= tolerances_ok;

    // Walk the Topology graph checks.
    let regions = p1::regions(b, None)?;
    let shells = p1::shells(k, b, None)?;
    let faces = p1::faces(b, None)?;
    let edges = p1::edges(b, None)?;
    let vertices = p1::vertices(b, None)?;
    let num_regions = regions.len();
    let num_faces = faces.len();
    let num_edges = edges.len();
    let num_vertices = vertices.len();

    // SmBrep and the objects it attaches to need to share common contexts (intrinsic);
    // the infinite region, the face, edge and vertex list heads and the deleted
    // surfaces list
    if b.infinite_region().is_some() {
        rtn &= cx.rep.this_bool(b, C, this, 0, true)?;
    }
    rtn &= cx.rep.this_bool(b, C, this, 1, true)?;
    rtn &= cx.rep.this_bool(b, C, this, 2, true)?;
    rtn &= cx.rep.this_bool(b, C, this, 5, true)?;
    rtn &= cx.rep.this_bool(b, C, this, 6, true)?;

    // Regions must be separated by closed shells, which must be Faceuse shells.
    // So if there's more than one region, we must have faces.
    if num_regions > 1 {
        let ok = !cx.rep.need(0) || num_faces >= 1;
        rtn &= cx.rep.this_bool(b, C, this, 7, ok)?;
    }

    // Check that the infinite region is actually the correct one.
    let query = BrepQuery::of_brep(b);
    let found = crate::error::ignored(p9::find_infinite_region(k, b, &query, None, None))?;
    rtn &= found.is_some();
    let found = found.flatten();
    let ok = !cx.rep.need(0) || found == b.infinite_region();
    rtn &= cx.rep.this_bool(b, C, this, 8, ok)?;

    // The infinite region must be first in the region list.
    let ok = !cx.rep.need(0) || b.infinite_region() == regions.first().copied();
    rtn &= cx.rep.this_bool(b, C, this, 9, ok)?;

    // for Non-empty Breps
    if num_faces > 0 || num_edges > 0 || num_vertices > 0 {
        // Check Region/Shell containment for every region.
        for (ii, &region) in regions.iter().enumerate() {
            let region_shells = b.region(region)?.shells.clone();
            let num_region_shells = region_shells.len();

            // Every region (except the infinite region) should have at least one shell
            let ok = !cx.rep.need(0) || num_region_shells >= 1 || num_regions <= 1;
            rtn &= cx.rep.this_bool(b, C, this, 16, ok)?;
            if num_region_shells < 1 && num_regions > 1 {
                continue;
            }

            // The infinite region has no outer shell. All other regions have one outer
            // shell, and it is first in the list.
            let outer = if ii == 0 {
                None
            } else {
                region_shells.first().copied()
            };

            // All regions other than the infinite region must be surrounded by Faces,
            // so its outer shell must be a closed Faceuse shell.
            if let Some(outer) = outer {
                let ok = !cx.rep.need(0) || b.shell(outer)?.is_faceuse_shell();
                rtn &= cx.rep.this_bool(b, C, this, 10, ok)?;
                let ok = !cx.rep.need(0) || b.shell(outer)?.is_closed(b, outer)?;
                rtn &= cx.rep.this_bool(b, C, this, 11, ok)?;
            }

            // for every inner shell - the infinite region has any number of inner shells
            let first_inner = usize::from(ii != 0);
            for &inner in region_shells.iter().skip(first_inner) {
                // ray casting makes sure that nonInfiniteRegion inner shells are
                // contained by outer shells
                let ok = !cx.rep.need(0)
                    || match outer {
                        None => true,
                        Some(outer) => seams::is_inner_shell_of(k, b, inner, outer)?,
                    };
                rtn &= cx.rep.this_bool(b, C, this, 12, ok)?;
            }
        }
    }

    // If more than one region, then the infinite region must contain at least one
    // shell that's a closed Faceuse shell.
    if num_regions > 1 {
        let mut has_closed_shell = false;
        if let Some(&infinite) = regions.first() {
            for &s in &b.region(infinite)?.shells {
                if !b.shell(s)?.is_faceuse_shell() {
                    continue;
                }
                // Check shell closure.
                if b.shell(s)?.is_closed(b, s)? {
                    has_closed_shell = true;
                    break;
                }
            }
        }
        let ok = !cx.rep.need(0) || has_closed_shell;
        rtn &= cx.rep.this_bool(b, C, this, 17, ok)?;
    }

    // All Regions must be connected to each other, across Faceuses: this Brep's list
    // of Regions against a list collected by a TopologyTraverser crawl (which does not
    // put the given region in the list).
    let mut connected = collect_regions(k, b, b.infinite_region())?;
    connected.push(b.infinite_region());

    // The number of regions found by a topology traversal should be the Brep Region
    // Count
    let ok = !cx.rep.need(0) || connected.len() == num_regions;
    rtn &= cx.rep.this_bool(b, C, this, 18, ok)?;

    // Regions found by topology traversal should be the same as the Brep's region list
    // (FindCommonElements: the connected regions that are brep regions)
    let region_set: BTreeSet<Option<RegionId>> = regions.iter().map(|&r| Some(r)).collect();
    let common = connected.iter().filter(|r| region_set.contains(r)).count();
    let ok = !cx.rep.need(0) || common == num_regions;
    rtn &= cx.rep.this_bool(b, C, this, 19, ok)?;

    // Shell context checks (intrinsic).
    for _ in &shells {
        rtn &= cx.rep.this_bool(b, C, this, 13, true)?;
    }

    // Face context checks (intrinsic).
    for _ in &faces {
        rtn &= cx.rep.this_bool(b, C, this, 14, true)?;
    }

    // warn when Shell Count == Face Count in a multi-face NonManifold model; a warning,
    // so the return value is unchanged
    let mut faceuse_shell_count = 0;
    for &s in &shells {
        if b.shell(s)?.is_faceuse_shell() {
            faceuse_shell_count += 1;
        }
    }
    let ok = !cx.rep.need(0)
        || p2::is_manifold_solid(b)?
        || faces.len() != faceuse_shell_count
        || faces.len() <= 1;
    cx.rep.this_bool(b, C, this, 21, ok)?;

    // when asked - AssertValid for a topology graph traversal
    if walk {
        rtn &= sub_topology(k, b, cx)?;
    }

    // all done
    Ok(rtn)
}

use super::super::pointers::{edge_tube_reaches, vertex_ball_reaches, GROWTH_PAST_RATIO};

/// `SmBrep::AssertSubTopology(*this)`: `AssertValid(SM_NO_WALK)` of every region,
/// shell, face, face loop, edge and vertex of the B-rep, in that order.
fn sub_topology(k: &mut Kernel, b: &mut Brep, cx: &mut Cx<'_>) -> Result<bool> {
    // (not upstream) cooperative cancellation once per entity: a check of a large body's
    // geometry runs for seconds, the edges' curve analyses most of it (solidcore#3247)
    const OP: &str = "topology::brep::validation::assert_valid::sub_topology";
    let regions = p1::regions(b, None)?;
    let shells = p1::shells(k, b, None)?;
    let faces = p1::faces(b, None)?;
    let mut face_loops = Vec::new();
    for &f in &faces {
        face_loops.extend(crate::topology::face::p2::loops(b, f, false, None)?);
    }
    let edges = p1::edges(b, None)?;
    let vertices = p1::vertices(b, None)?;

    let shell_index = shell::ShellIndex::new(b)?;
    let mut rtn = true;
    for r in regions {
        rtn &= shell::region(b, cx, r)?;
    }
    for s in shells {
        k.check_cancelled(OP)?;
        rtn &= shell::shell(k, b, cx, &shell_index, s)?;
    }
    for f in faces {
        k.check_cancelled(OP)?;
        rtn &= face::face(k, b, cx, f)?;
    }
    for l in face_loops {
        k.check_cancelled(OP)?;
        rtn &= loops::loop_(k, b, cx, l)?;
    }
    for e in edges {
        k.check_cancelled(OP)?;
        rtn &= edge::edge(k, b, cx, e)?;
    }
    for v in vertices {
        k.check_cancelled(OP)?;
        rtn &= vertex::vertex(k, b, cx, v)?;
    }
    Ok(rtn)
}
