// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::certified_line` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_base::surface::surface::certified_line::*;
pub(crate) use ::solidcore_geometry2::surface::surface::certified_line::*;
 // NaN-refusing tests

use crate::math::det;
use std::collections::BTreeMap;
use std::sync::Arc;

use crate::blend::fillet_section::interval::{cmax, cmin, round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::krawczyk::{
    contraction, inverse_of_columns2, inverse_of_columns3, k_operator, krawczyk_region, newton,
    plus_c_times, start_minus_y, Linearised, KRAWCZYK_STEPS,
};
use crate::geom::nurbs_enclosure::{nurbs_partials_over_box_about_memo, MiddleMemo};
use crate::geom::solution_array::{Contact, ContactId, SideRecord};
use crate::kernel::{CancelToken, Kernel, WorkCounters};
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
use crate::surface::implicit::{side_bounds, Revolution, SideBound};
use crate::surface::surface::Surface;

/// Methods of [`Revolved`] that need more than its own crate has.
pub trait RevolvedInGeometry6: Sized {
    fn of(surface: &Surface, net: &Nurbs) -> Option<Self>;
}

impl RevolvedInGeometry6 for Revolved {
    /// The surface of revolution of `surface` when it is a sphere, a cone or cylinder, or a
    /// ring torus whose net turns about the axis in a direction of degree 2 (each of its
    /// knot spans a rational quadratic arc, less than half a turn) and, for the sphere and
    /// the torus, whose profile circle is of degree 2 too; `None` otherwise.
    fn of(surface: &Surface, net: &Nurbs) -> Option<Self> {
        use crate::surface::surface::SurfaceKind;
        let (rev, shape) = match surface.kind() {
            SurfaceKind::Sphere(s) => (&s.base, Shape::Sphere { radius: s.radius }),
            SurfaceKind::Cone(c) => (
                &c.rev,
                Shape::Cone {
                    radius: c.base_radius,
                    slope: if c.cylinder {
                        0.0
                    } else {
                        det::tan(c.semi_angle_deg.to_radians())
                    },
                },
            ),
            SurfaceKind::Torus(t) if t.major_radius > t.minor_radius => (
                &t.base,
                Shape::Torus {
                    major: t.major_radius,
                    minor: t.minor_radius,
                },
            ),
            _ => return None,
        };
        let finite = match shape {
            Shape::Sphere { radius } => radius > 0.0 && radius.is_finite(),
            Shape::Cone { radius, slope } => radius.is_finite() && slope.is_finite(),
            Shape::Torus { major, minor } => minor > 0.0 && major.is_finite(),
        };
        let turn_in_u = !rev.swap_uv;
        let (turn_degree, profile_degree) = if turn_in_u {
            (net.p, net.q)
        } else {
            (net.q, net.p)
        };
        let torus = matches!(shape, Shape::Torus { .. });
        let circle = torus || matches!(shape, Shape::Sphere { .. });
        if !finite || turn_degree != 2 || (circle && profile_degree != 2) {
            return None;
        }
        let place = &rev.position;
        let frame = [f3(place.x_axis()), f3(place.y_axis()), f3(place.z_axis())];
        // the stored axes orthonormal to within `FRAME_DEFECT` in every entry of their Gram
        // matrix, enclosed: the frame is then nonsingular, with every eigenvalue of the Gram
        // matrix at least `GRAM_FLOOR` (Gershgorin)
        let orthonormal = frame.iter().enumerate().all(|(i, a)| {
            frame.iter().enumerate().all(|(j, b)| {
                let g = dot(*a, &b.map(Ivl::from)) - Ivl::from(if i == j { 1.0 } else { 0.0 });
                g.mag() <= FRAME_DEFECT
            })
        });
        if !orthonormal {
            return None;
        }
        Some(Self {
            origin: f3(place.origin()),
            x: f3(place.x_axis()),
            y: f3(place.y_axis()),
            z: f3(place.z_axis()),
            shape,
            turn_in_u,
        })
    }
}

/// The certified pass's search of one solve (module docs, "Reuse within an operation"):
/// each solved leaf of `leaves` searched by [`isolate`], each culled strip of `strips`
/// enclosed ([`enclose_strip`]), the drop and the components, typed. Its inputs are the
/// inputs of its [`PassKey`] and nothing else; `cancel` only stops it, and its work is
/// counted in `counters`.
///
/// # Errors
///
/// A cancel.
pub fn search(
    k: &Kernel,
    net: &LineNet,
    line: &PassLine,
    leaves: &[SolvedLeaf],
    strips: &[Extent2d],
    cancel: Option<&CancelToken>,
    counters: &WorkCounters,
) -> Result<Search> {
    let count = |n: usize| u64::try_from(n).unwrap_or(u64::MAX);
    // the leaves and the culled strips: what lies across each one's sides
    let domains: Vec<Extent2d> = leaves
        .iter()
        .map(|job| job.domain)
        .chain(strips.iter().copied())
        .collect();
    // where the solve's parameter space closes on itself across a seam
    let seams = net.seams(&line.solve_domain);
    let sides = leaf_sides(&domains, &line.solve_domain, seams);
    let mut searched: Vec<SearchedLeaf> = Vec::new();
    // the records the drop and the components read, bounded (`MAX_SOLVE_BOXES`)
    let mut records = 0_usize;
    let mut over_budget = false;
    let mut ahead = isolated_ahead(k, net, line, leaves, &sides, cancel).map(Vec::into_iter);
    for (job, job_sides) in leaves.iter().zip(&sides) {
        let found = match ahead.as_mut().and_then(Iterator::next) {
            Some(found) => found?,
            None => isolate(net, line, &job.domain, &job.interval, job_sides, cancel)?,
        };
        counters.add_line_pass(count(found.boxes), count(found.unshown), found.stop);
        counters.add_line_exclusion(count(found.exclusion.boxes), found.exclusion.out_of_budget);
        records = records.saturating_add(found.floor.len());
        over_budget |= records > MAX_SOLVE_BOXES;
        searched.push(SearchedLeaf {
            domain: job.domain,
            stop: found.stop,
            // (past the bound the records are not kept, and never read as absence)
            floor: (!over_budget).then_some(found.floor),
            roots: found.roots,
            strip: false,
            inside: job.inside,
        });
    }
    if leaves_not_run(&searched) {
        // every solved leaf's pass did not run: the record is not run whatever the strips
        // would find, so they are not enclosed (nothing but the counters would read them)
        counters.add_line_solve(0, false);
        return Ok(Search {
            leaves: searched,
            components: Components::default(),
        });
    }
    for strip in strips {
        if over_budget {
            // (past the bound nothing is read of a strip: the components are not built)
            searched.push(SearchedLeaf {
                domain: *strip,
                stop: Stop::NotRun,
                floor: None,
                roots: Vec::new(),
                strip: true,
                inside: false,
            });
            continue;
        }
        let found = enclose_strip(net, line, strip, cancel)?;
        counters.add_line_strip(count(found.boxes), found.stop);
        records = records.saturating_add(found.floor.len());
        over_budget |= records > MAX_SOLVE_BOXES;
        searched.push(SearchedLeaf {
            domain: *strip,
            stop: found.stop,
            floor: (!over_budget).then_some(found.floor),
            roots: Vec::new(),
            strip: true,
            inside: false,
        });
    }
    let mut comps = if over_budget {
        Components::over_budget()
    } else {
        let drops = drop_fenced(
            net,
            line,
            &mut searched,
            &sides,
            cancel,
            MAX_DROP_ENCLOSURES,
        )?;
        counters.add_line_drops(&drops);
        components(&searched, &sides, line.span, seams)
    };
    let at_limit = searched.iter().any(|l| !l.strip && l.stop == Stop::AtLimit);
    counters.add_line_solve(count(comps.list.len()), at_limit);
    // (a record not run is not typed)
    if !leaves_not_run(&searched) {
        type_components(net, line, &searched, &sides, &mut comps, cancel)?;
    }
    Ok(Search {
        leaves: searched,
        components: comps,
    })
}

/// Not upstream: every leaf of `leaves` searched ([`isolate`]) on worker threads beside each
/// other ([`crate::beside::work_beside`]), in their order. A leaf's search reads the net, the
/// line, its domain, its line interval and its sides alone, each worker on a net of its own
/// with the memo its thread keeps ([`LineNetParts::on_this_thread`]: the enclosures computed
/// afresh, bit for bit), so it finds what [`search`] finds itself; [`search`] takes them in
/// its order and stops at the first that fails, as before. `None`, before anything is made,
/// for fewer than two leaves, where the helper declines ([`crate::beside::declines`]) or
/// `cancel` counts its polls (polls on several threads would count in another order), or
/// where nothing is worked out beside each other: [`search`] then searches every leaf itself.
fn isolated_ahead(
    k: &Kernel,
    net: &LineNet,
    line: &PassLine,
    leaves: &[SolvedLeaf],
    sides: &[LeafSides],
    cancel: Option<&CancelToken>,
) -> Option<Vec<Result<Isolation>>> {
    if leaves.len() < 2
        || crate::beside::declines(k)
        || cancel.is_some_and(CancelToken::counts_polls)
    {
        return None;
    }
    let parts = net.parts();
    // (a leaf's search takes no kernel: nothing is counted on the workers')
    let made = crate::beside::work_beside(k, leaves.len(), |_, i| {
        let (job, job_sides) = (leaves.get(i)?, sides.get(i)?);
        let own = parts.on_this_thread();
        Some(isolate(
            &own,
            line,
            &job.domain,
            &job.interval,
            job_sides,
            cancel,
        ))
    })?;
    made.into_iter().map(|(found, _)| found).collect()
}
