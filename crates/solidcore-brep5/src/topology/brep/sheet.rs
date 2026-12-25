// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A one-face sheet on a surface's whole natural box ([`sheet_on`]), the kernel's one
//! arena-notify `CreateFaceFromSurface` wrapper, a face on a box of a surface's parameters
//! ([`face_on`]), an analytic surface made whole where it closes ([`closed_whole`]), a sheet
//! with its faces merged where they are one face ([`merged_faces`]),
//! a sheet turned over ([`turn_over_shell`], [`turn_over_sheet`]), a sheet of several faces
//! taken as the pieces of one surface and made again from it ([`one_surface`], [`sheet_of`]),
//! a planar face rebuilt as the Coons spline of its edges ([`face_spline_sheet`]), and any face
//! made a sheet with a control net ([`editable_sheet`]: an analytic face as its exact NURBS form),
//! and a sheet's loop started at a side of its box ([`start_at_side`], [`first_side`]), so a sheet
//! made again on an edited surface lists its edges as before.
//!
//! Not upstream: the composition an operation that rebuilds a face on a new surface (a sheet
//! extended past a side) makes of `new_brep` and `SmBrep::CreateFaceFromSurface`, kept in the
//! kernel so the modelling layer holds no notification plumbing; the turn-over of every
//! face of an open shell ([`crate::topology::face::p1::turn_over`]); the pieces a split
//! leaves joined back into their surface, so an operation on the surface (an extension past a
//! side) can make the pieces again, cut where they were; a planar face's spline sheet, so the
//! control-net edits of the modelling layer have a net on a flat face; and an analytic face's
//! exact-form sheet, so they have one on a cylinder, a sphere or a torus.
//!
//! Deviations: none (no upstream counterpart). No recursion.
use crate::methods::*;

use std::collections::BTreeSet;

use crate::curve::curve::CurveKind;
use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::USE_DEFAULT;
use crate::geom::tol::{context_zone_tol_3d, SmallTopoType};
use crate::kernel::Kernel;
use crate::math::{det, Point3};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::{Direction, Surface as NurbSurface};
use crate::nurbs::srf_tool::p3::join;
use crate::primitive::api_curve_ops::make_curves_compatible;
use crate::surface::cylinder_circle::Cylinder;
use crate::surface::relief_field::CylinderPatch;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1::faces;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::new_brep;
use crate::topology::brep::p8::FaceBuildEnv;
use crate::topology::edge::create_trimmed_nurbs_curve;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1::turn_over;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p2::{loops, surface as face_surface, uv_domain};
use crate::topology::loopuse;
use crate::topology::topology_traverser::Marks;
use crate::topology::{Brep, FaceId, ShellId};
use crate::EntityRef;

/// `surface`, of which a face spans the box `span` of its NURBS parameters, made whole in each
/// direction in which it closes, for Untrim's full outer boundary (tangency-labs/solidcraft#34053).
/// Only a cylinder, cone, sphere or torus (an analytic surface of revolution, whose analytic
/// domain is a sweep angle by a generator parameter and whose largest analytic domain is its own
/// natural bounds) is grown; any other kind is `None`.
///
/// Each direction of the span's analytic (STEP) box is tried, on a copy, at the surface's largest
/// analytic domain there ([`Surface::max_analytic_domain`], `AdjustSTEPUVDomain` making the NURB
/// over it). It is kept so where the copy closes on itself ([`Surface::is_closed`]: a full turn,
/// which then starts where the span starts, so the seam lies on the face's own boundary) or where
/// both its sides are proved points within `tol` ([`Surface::side_diameter`]'s upper bound: a
/// sphere's poles); every other direction keeps the span (a cylinder's or cone's height: an apex
/// is a point on one side only). A spindle torus (major radius not above its minor one) keeps
/// its tube's span: its whole tube crosses the axis and the surface would run through itself.
/// The result is the same analytic surface, its placement and radii unchanged, over that box: a
/// face on its whole natural box ([`face_on`]) closes on its seam. `None` where no direction
/// grows.
///
/// # Errors
///
/// Those of the conversions, the domain queries, `AdjustSTEPUVDomain` and the closure and
/// diameter queries.
pub fn closed_whole(
    k: &Kernel,
    surface: &Surface,
    span: &Extent2d,
    tol: f64,
) -> Result<Option<Surface>> {
    use crate::math::INFINITE_PARAMETER;
    use crate::surface::extend::round_the_axis;
    use crate::surface::implicit::AnalyticSupport;
    let tube_too = match AnalyticSupport::of(surface) {
        Some(
            AnalyticSupport::Cylinder { .. }
            | AnalyticSupport::Cone { .. }
            | AnalyticSupport::Sphere { .. },
        ) => true,
        Some(AnalyticSupport::Torus {
            major_radius,
            minor_radius,
            ..
        }) => major_radius > minor_radius,
        Some(AnalyticSupport::Plane { .. }) | None => return Ok(None),
    };
    // the sweep's NURBS direction: u unless the surface swaps them
    let Some(sweep_is_u) = round_the_axis(surface, BoxSide::UMin) else {
        return Ok(None);
    };
    // the span in the analytic parameters (angle, generator), each converted monotonically
    let mut step = Extent2d::new();
    for (i, j) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
        step.add_point(surface.convert_uv_from_nurbs_to_step(k, span.evaluate(i, j))?);
    }
    let most = surface.max_analytic_domain(k)?;
    let mut whole = step;
    let mut grew = false;
    // the analytic u is the sweep, v the generator; each one's NURBS direction and sides
    for analytic_u in [true, false] {
        if !analytic_u && !tube_too {
            continue;
        }
        let (from, to) = interval(&most, analytic_u);
        let (a, b) = interval(&step, analytic_u);
        let bounded = from.abs() < INFINITE_PARAMETER && to.abs() < INFINITE_PARAMETER;
        if !bounded || (from >= a && to <= b) {
            continue;
        }
        let asked = with_interval(&step, analytic_u, from, to);
        let mut grown = surface.copy(k)?;
        grown.adjust_step_uv_domain(k, &asked)?;
        let dom = grown.natural_uv_domain_with_nurb(k)?;
        let nurbs_u = analytic_u == sweep_is_u;
        let (param, lo, hi) = if nurbs_u {
            (SurfParamType::U, BoxSide::UMin, BoxSide::UMax)
        } else {
            (SurfParamType::V, BoxSide::VMin, BoxSide::VMax)
        };
        if grown.is_closed(k, &dom, param, None, false)?.0 {
            // the full turn from where the span starts
            whole = with_interval(&whole, analytic_u, a, a + (to - from));
            grew = true;
        } else if grown.side_diameter(k, &dom, lo)?.upper <= tol
            && grown.side_diameter(k, &dom, hi)?.upper <= tol
        {
            whole = with_interval(&whole, analytic_u, from, to);
            grew = true;
        }
    }
    if !grew {
        return Ok(None);
    }
    let mut grown = surface.copy(k)?;
    grown.adjust_step_uv_domain(k, &whole)?;
    Ok(Some(grown))
}

/// `bx`'s interval in u (`u`) or v.
fn interval(bx: &Extent2d, u: bool) -> (f64, f64) {
    let i = if u { bx.u_interval() } else { bx.v_interval() };
    (i.min(), i.max())
}

/// `bx` with its interval in u (`u`) or v made `from..to`.
fn with_interval(bx: &Extent2d, u: bool, from: f64, to: f64) -> Extent2d {
    let (lo, hi) = (bx.min(), bx.max());
    if u {
        Extent2d::from_bounds(from, lo.y, to, hi.y)
    } else {
        Extent2d::from_bounds(lo.x, from, hi.x, to)
    }
}

const OP_SIDE: &str = "topology::brep::sheet::first_side";

/// Face `f`'s loop made to start at the edge on side `first` of its box, the others following
/// round the loop as before (its upward use's first loop use, and its mate from the mate of
/// that edge use): a sheet made again on an edited surface then lists its edges in the order the
/// sheet it replaces did ([`first_side`]). Unchanged where no edge lies on `first` (a side
/// collapsed to a point).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without its upward use, loop or surface; those of
/// the UV ends and of `SetEdgeuse`.
pub fn start_at_side(k: &Kernel, b: &mut Brep, f: FaceId, first: BoxSide) -> Result<()> {
    let (lu, uses) = outer_loop_uses(b, f)?;
    for eu in uses {
        if side_of_use(k, b, f, eu)? == Some(first) {
            loopuse::set_edgeuse(b, lu, Some(eu))?;
            if let (Some(mate_eu), Some(mate_lu)) = (eu1::mate(b, eu)?, b.loopuse(lu)?.mate) {
                loopuse::set_edgeuse(b, mate_lu, Some(mate_eu))?;
            }
            b.refresh_cached_topology();
            break;
        }
    }
    Ok(())
}

/// The side of face `f`'s parameter box its loop's first edge use runs along (its upward use's
/// first loop, as the loop is listed), the side both its UV ends lie on; `None` where they lie
/// on no one side (an edge inside the box).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without its upward use, loop or surface; those of the
/// UV ends.
pub fn first_side(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<Option<BoxSide>> {
    let (_, uses) = outer_loop_uses(b, f)?;
    let Some(&eu) = uses.first() else {
        return Ok(None);
    };
    side_of_use(k, b, f, eu)
}

/// The face's upward use's first loop use and its edge uses, as it lists them.
fn outer_loop_uses(
    b: &Brep,
    f: FaceId,
) -> Result<(crate::topology::LoopuseId, Vec<crate::topology::EdgeuseId>)> {
    let fu = fp2::upward_faceuse(b, f)?
        .ok_or_else(|| SolidError::invalid_input(OP_SIDE, "a face without its upward use"))?;
    let lu = eu1::faceuse_loopuses(b, fu, false, None)?
        .first()
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP_SIDE, "a face without its loop"))?;
    Ok((lu, loopuse::edgeuses(b, lu, None, None)?))
}

/// The side of face `f`'s box edge use `eu` runs along: the one side both its UV ends lie on,
/// within a millionth of the box's size.
fn side_of_use(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    eu: crate::topology::EdgeuseId,
) -> Result<Option<BoxSide>> {
    use crate::geom::extent2d::{SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
    let dom = face_surface(b, f)?
        .ok_or_else(|| SolidError::invalid_input(OP_SIDE, "a face without a surface"))?
        .natural_uv_domain_with_nurb(k)?;
    let (start, end) = crate::topology::trimming_tools::edge_uv_ends(k, b, eu)?;
    let size = dom.x_length().max(dom.y_length());
    let tol = crate::math::EFF_ZERO_SQRT * (1.0 + size);
    let on = dom.point_boundaries(start, tol) & dom.point_boundaries(end, tol);
    Ok(match on {
        SS_UMIN => Some(BoxSide::UMin),
        SS_UMAX => Some(BoxSide::UMax),
        SS_VMIN => Some(BoxSide::VMin),
        SS_VMAX => Some(BoxSide::VMax),
        _ => None,
    })
}

pub const OP_MERGED: &str = "topology::brep::sheet::merged_faces";

/// A sheet with its faces merged where they are one face ([`merged_faces`]), and where each of
/// the sheet's faces and edges went.
#[derive(Debug)]
pub struct Merged {
    /// The merged copy.
    pub brep: Brep,
    /// Each face of the sheet and the face of `brep` it is now part of.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Each edge of the sheet and the edge of `brep` it is now part of, or `None` for an edge
    /// that is gone (between two faces merged into one).
    pub edges: Vec<(crate::topology::EdgeId, Option<crate::topology::EdgeId>)>,
}

const OP_TURN: &str = "topology::brep::sheet::turn_over_shell";

/// Turns the open shell `s` over: each of its faces ([`turn_over`], `SmFace::SwapUV`), so each
/// face's side is the other one, its edges as they were; the body stays valid. Turning a shell
/// over twice gives it back.
///
/// A loop of [`turn_over`], not `SmBrep::SwapUV` or `OrientSheetSurfaces(same = false)`: those
/// ignore a face's failed swap (upstream's `sm_SwapFaceUV` is void), and a turn-over that stops
/// part way must say so and leave the shell as it was to the caller's rollback.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a closed shell (one whose faces' other uses lie in another
/// shell: turned over, the body would be inside out), before anything changes;
/// [`SolidError::InvalidInput`] for a shell of no faces; those of [`turn_over`].
pub fn turn_over_shell(k: &Kernel, b: &mut Brep, s: ShellId) -> Result<()> {
    let faces = open_shell_faces(b, s)?;
    for f in faces {
        turn_over(k, b, f)?;
    }
    b.refresh_cached_topology();
    Ok(())
}

/// Turns every shell of faces of `b` over ([`turn_over_shell`]): a sheet turned over.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for a body with a closed shell (a solid), before anything
/// changes; those of [`turn_over`].
pub fn turn_over_sheet(k: &Kernel, b: &mut Brep) -> Result<()> {
    let mut faces = Vec::new();
    let shells: Vec<ShellId> = b.shells().ids().collect();
    for s in shells {
        if b.shell(s)?.is_faceuse_shell() {
            faces.extend(open_shell_faces(b, s)?);
        }
    }
    for f in faces {
        turn_over(k, b, f)?;
    }
    b.refresh_cached_topology();
    Ok(())
}

/// The faces of the open shell `s`, each once, in the order of their uses.
fn open_shell_faces(b: &Brep, s: ShellId) -> Result<Vec<FaceId>> {
    let shell = b.shell(s)?;
    if !shell.is_faceuse_shell() {
        return Err(SolidError::invalid_input(OP_TURN, "a shell of no faces"));
    }
    if shell.is_closed(b, s)? {
        return Err(SolidError::Unsupported {
            operation: OP_TURN,
            reason: "a closed shell: turned over, the body would be inside out",
        });
    }
    let mut seen = BTreeSet::new();
    let mut faces = Vec::new();
    for fu in shell.get_faceuses()? {
        if let Some(f) = b.faceuse(fu)?.face {
            if seen.insert(f) {
                faces.push(f);
            }
        }
    }
    Ok(faces)
}

pub const OP_SPLINE: &str = "topology::brep::sheet::face_spline_sheet";

pub fn not_rebuilt(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP_SPLINE,
        reason,
    }
}

/// The curve that stays at `p`: degree 1 on `[0, 1]`, both control points `p` (a Coons side
/// collapsed to a corner).
fn at_point(p: Point3) -> Result<BSplineCurve> {
    let points = [p, p];
    BSplineCurve::create_canonical(&CanonicalData {
        dim: 3,
        degree: 1,
        control_points: &points,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[2, 2],
        knots: &[0.0, 1.0],
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })
}

/// `c` running the other way.
fn reversed(mut c: BSplineCurve) -> Result<BSplineCurve> {
    let interval = c.natural_interval();
    c.reverse_parameterization(&interval)?;
    Ok(c)
}

/// `a` and `b` made compatible, exactly (one degree, parameter range and knot vector).
fn compatible(a: BSplineCurve, b: BSplineCurve) -> Result<[BSplineCurve; 2]> {
    let mut pair = [a, b];
    make_curves_compatible(&mut pair)?;
    Ok(pair)
}

/// The bilinear Coons patch bounded by `sides`, three or four B-spline curves running end to end
/// round one loop in their order (`c0` from `P0` to `P1`, `c1` on to `P2`, `c2` on to `P3` and
/// `c3` back to `P0`; with three, `c2` runs back to `P0` and the fourth side stays at `P0`, a
/// degenerate patch). Its sides in the patch's order are `P0` to `P1` and `P3` to `P2` (in u, at
/// v min and max) and `P0` to `P3` and `P1` to `P2` (in v, at u min and max); opposite sides are
/// made compatible first, exactly (one degree, parameter range and knot vector each pair), so
/// the patch's sides are the curves themselves (`create_coons_patch` with `tol`). Not upstream:
/// the one sequence the modelling layer's boundary patch and [`face_spline_sheet`] share.
///
/// # Errors
///
/// `InvalidInput` for other than three or four curves; those of the reversal, the
/// compatibility and the patch.
pub fn coons_patch_of_loop(sides: Vec<BSplineCurve>, tol: f64) -> Result<BSplineSurface> {
    let mut sides = sides.into_iter();
    let (Some(c0), Some(c1), Some(c2)) = (sides.next(), sides.next(), sides.next()) else {
        return Err(SolidError::invalid_input(
            OP_SPLINE,
            "a Coons patch of other than three or four sides",
        ));
    };
    let c3 = match sides.next() {
        Some(c3) => c3,
        None => at_point(c0.ends()?.start)?,
    };
    if sides.next().is_some() {
        return Err(SolidError::invalid_input(
            OP_SPLINE,
            "a Coons patch of other than three or four sides",
        ));
    }
    let [u0, u1] = compatible(c0, reversed(c2)?)?;
    let [v0, v1] = compatible(reversed(c3)?, c1)?;
    let mut quad = [u0, u1, v0, v1];
    BSplineSurface::create_coons_patch(tol, true, &mut quad, &mut [])
}

/// How far in from each corner of a Coons patch's box (a fraction of each side) its normal is
/// read for a fold ([`face_spline_sheet`]).
pub const CORNER_IN: f64 = 1e-4;

/// The edges round the first loop of face `f` of `b` as its upward use runs it, each as a B-spline
/// copy of its curve over its interval (`CreateTrimmedNURBSCurve`), end to end.
pub fn loop_sides(k: &mut Kernel, b: &Brep, f: FaceId) -> Result<Vec<BSplineCurve>> {
    let fu = fp2::upward_faceuse(b, f)?
        .ok_or_else(|| SolidError::invalid_input(OP_SPLINE, "a face without its upward use"))?;
    let lu = eu1::faceuse_loopuses(b, fu, false, None)?
        .first()
        .copied()
        .ok_or_else(|| SolidError::invalid_input(OP_SPLINE, "a face without its loop"))?;
    let mut sides = Vec::new();
    for eu in loopuse::edgeuses(b, lu, None, None)? {
        let e = eu1::edge(b, eu)?
            .ok_or_else(|| SolidError::invalid_input(OP_SPLINE, "an edge use without its edge"))?;
        let c = create_trimmed_nurbs_curve(k, b, e)?
            .ok_or_else(|| not_rebuilt("an edge with no B-spline form"))?;
        let CurveKind::BSpline(c) = c.into_kind() else {
            return Err(not_rebuilt("an edge with no B-spline form"));
        };
        // as the loop runs
        sides.push(if eu1::orientation(b, eu)? == OrientType::Same {
            c
        } else {
            reversed(c)?
        });
    }
    Ok(sides)
}

/// Face `f` of `b`, bounded by two circles and two rulings of the cylinder `on`, as its patch: the
/// first parameter along the loop's first edge and the second along the next, as its upward use
/// runs it, so the natural normal is the face's and the sheet of it that starts at v min lists its
/// edges in the face's order (as [`face_spline_sheet`]'s does). `None` for a face with holes, of
/// other than four edges, or not between two circles and two rulings within `b`'s tolerance.
///
/// # Errors
///
/// `Unsupported` for an edge with no B-spline form; those of the curves.
pub fn cylinder_patch(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
    on: &Cylinder,
) -> Result<Option<CylinderPatch>> {
    /// The points looked at along an edge: an arc between two of them is under half a turn.
    const POINTS: u32 = 16;
    if loops(b, f, false, None)?.len() != 1 {
        return Ok(None);
    }
    let sides = loop_sides(k, b, f)?;
    if sides.len() != 4 {
        return Ok(None);
    }
    let tol = b.tolerance();
    let mut round = Vec::new();
    let mut along = Vec::new();
    let mut corner = None;
    for side in &sides {
        let net = side
            .gw_nurb()
            .ok_or_else(|| not_rebuilt("an edge with no B-spline form"))?;
        let (lo, hi) = net.param_bounds();
        let mut points = Vec::new();
        for i in 0..=POINTS {
            let t = f64::from(i) / f64::from(POINTS);
            points.push(net.eval(lo + (hi - lo) * t, Side::Left)?);
        }
        let (Some(&start), Some(&end)) = (points.first(), points.last()) else {
            return Ok(None);
        };
        corner = corner.or(Some(start));
        let height = on.height(start);
        if points.iter().all(|&p| on.on_circle(p, height, tol)) {
            let turn = |(&p, &q): (&Point3, &Point3)| {
                let (x, y) = on.frame_at(p);
                det::atan2(
                    q.dot(y) - on.centre_at(q).dot(y),
                    q.dot(x) - on.centre_at(q).dot(x),
                )
            };
            along.push(None);
            round.push(Some(
                points
                    .iter()
                    .zip(points.iter().skip(1))
                    .map(turn)
                    .sum::<f64>(),
            ));
        } else if on.is_ruling(start, end, tol)
            && points
                .iter()
                .all(|&p| on.on_circle(p, on.height(p), tol) && on.is_ruling(start, p, tol))
        {
            round.push(None);
            along.push(Some(on.height(end) - height));
        } else {
            return Ok(None);
        }
    }
    let (Some(corner), [r0, r1, r2, r3], [a0, a1, a2, a3]) =
        (corner, round.as_slice(), along.as_slice())
    else {
        return Ok(None);
    };
    let (sweep, rise, round_first) = match ((r0, a1, r2, a3), (a0, r1, a2, r3)) {
        ((Some(sweep), Some(rise), Some(_), Some(_)), _) => (*sweep, *rise, true),
        (_, (Some(rise), Some(sweep), Some(_), Some(_))) => (*sweep, *rise, false),
        _ => return Ok(None),
    };
    Ok(Some(CylinderPatch {
        on: *on,
        corner,
        sweep,
        rise,
        round_first,
    }))
}

pub const OP_EDITABLE: &str = "topology::brep::sheet::editable_sheet";

const OP_PIECES: &str = "topology::brep::sheet::one_surface";

/// A sheet's faces as the pieces of one surface ([`one_surface`]): the surface, its whole box,
/// each face with its box on the surface, and the parameters the pieces are cut at.
#[derive(Debug, Clone)]
pub struct Pieces {
    /// The surface the faces are the pieces of: a B-spline surface on their parameters.
    pub surface: Surface,
    /// The surface's whole box: the faces' boxes together.
    pub whole: Extent2d,
    /// Each face and its box, by u interval, then by v interval within it: the order
    /// [`sheet_of`] makes its faces in.
    pub faces: Vec<(FaceId, Extent2d)>,
    /// The u parameters between the pieces, increasing.
    pub u_cuts: Vec<f64>,
    /// The v parameters between the pieces, increasing.
    pub v_cuts: Vec<f64>,
}

impl Pieces {
    /// Whether side `side` of a face's box `bx` is on the same side of the whole box.
    #[must_use]
    pub fn on_side(&self, bx: &Extent2d, side: BoxSide) -> bool {
        side.at(bx) == side.at(&self.whole)
    }
}

/// The one surface `b`'s faces are the pieces of, as a split (`SmBrep::CreateFacesFromSurface`,
/// [`sheet_of`]) leaves them, or `None` where they are not: each face a B-spline surface's whole
/// box bounded by one loop, the boxes tiling one box on one grid of parameters, and each piece
/// continuing its neighbour exactly (the same degrees, rationality and knots across the cut, the
/// row they share the same bit for bit, their parameters meeting). The pieces are joined back
/// ([`join`], in v within each u interval, then in u), the shared row once; a knot at a cut is
/// kept where removing it would move the net at all.
///
/// # Errors
///
/// Those of the face queries and the join.
pub fn one_surface(k: &Kernel, b: &Brep) -> Result<Option<Pieces>> {
    let mut cells: Vec<(FaceId, Extent2d, NurbSurface)> = Vec::new();
    for f in faces(b, None)? {
        let Some(s) = face_surface(b, f)? else {
            return Ok(None);
        };
        let SurfaceKind::BSpline(spline) = s.kind() else {
            return Ok(None);
        };
        let Some(net) = spline.gw_nurb() else {
            return Ok(None);
        };
        let bx = uv_domain(b, f)?;
        if !s.is_whole_box(k, &bx)? || loops(b, f, false, None)?.len() != 1 {
            return Ok(None);
        }
        cells.push((f, bx, net.clone()));
    }
    // the grid: every face's box one cell of it, each cell one face's
    let breaks = |of: &dyn Fn(&Extent2d) -> [f64; 2]| -> Vec<f64> {
        let mut x: Vec<f64> = cells.iter().flat_map(|(_, bx, _)| of(bx)).collect();
        x.sort_by(f64::total_cmp);
        x.dedup();
        x
    };
    let us = breaks(&|bx: &Extent2d| [bx.min().x, bx.max().x]);
    let vs = breaks(&|bx: &Extent2d| [bx.min().y, bx.max().y]);
    let (columns, rows) = (us.len().saturating_sub(1), vs.len().saturating_sub(1));
    if columns.checked_mul(rows) != Some(cells.len()) || cells.is_empty() {
        return Ok(None);
    }
    let interval = |x: &[f64], a: f64, b: f64| {
        x.windows(2)
            .position(|w| matches!(w, [p, q] if *p == a && *q == b))
    };
    let mut grid: Vec<Option<(FaceId, Extent2d, NurbSurface)>> = vec![None; cells.len()];
    for cell in cells {
        let bx = &cell.1;
        let (Some(i), Some(j)) = (
            interval(&us, bx.min().x, bx.max().x),
            interval(&vs, bx.min().y, bx.max().y),
        ) else {
            return Ok(None);
        };
        let Some(slot) = i
            .checked_mul(rows)
            .and_then(|x| x.checked_add(j))
            .and_then(|x| grid.get_mut(x))
        else {
            return Ok(None);
        };
        if slot.is_some() {
            return Ok(None);
        }
        *slot = Some(cell);
    }
    let grid: Vec<(FaceId, Extent2d, NurbSurface)> = grid.into_iter().flatten().collect();
    // each u interval's pieces joined in v, then the columns in u
    let mut joined_columns: Vec<NurbSurface> = Vec::new();
    for i in 0..columns {
        let column = i
            .checked_mul(rows)
            .and_then(|a| Some(a..a.checked_add(rows)?))
            .and_then(|r| grid.get(r))
            .ok_or_else(|| SolidError::invalid_input(OP_PIECES, "a column past the grid"))?;
        let Some(c) = joined(column.iter().map(|(_, _, s)| s), Direction::V)? else {
            return Ok(None);
        };
        joined_columns.push(c);
    }
    let Some(whole_net) = joined(joined_columns.iter(), Direction::U)? else {
        return Ok(None);
    };
    let surface = Surface::from(BSplineSurface::from_gw_nurb(&whole_net));
    let whole = surface.natural_uv_domain_with_nurb(k)?;
    let inner = |x: &[f64]| -> Vec<f64> {
        x.iter()
            .skip(1)
            .take(x.len().saturating_sub(2))
            .copied()
            .collect()
    };
    Ok(Some(Pieces {
        surface,
        whole,
        faces: grid.into_iter().map(|(f, bx, _)| (f, bx)).collect(),
        u_cuts: inner(&us),
        v_cuts: inner(&vs),
    }))
}

/// The pieces of `pieces` joined in `dir`, each continuing the one before exactly, or `None`
/// where one does not.
fn joined<'a>(
    mut pieces: impl Iterator<Item = &'a NurbSurface>,
    dir: Direction,
) -> Result<Option<NurbSurface>> {
    let Some(first) = pieces.next() else {
        return Err(SolidError::invalid_input(OP_PIECES, "no pieces to join"));
    };
    let mut out = first.clone();
    for next in pieces {
        if !continues(&out, next, dir)? {
            return Ok(None);
        }
        // a knot removed only where the net does not move at all
        out = join(&out, next, dir, 0.0)?;
    }
    Ok(Some(out))
}

/// Whether `b` continues `a` past its end in `dir` exactly: the same degrees and rationality,
/// the same knots and net size the other way, `b`'s parameters starting where `a`'s end, and
/// `a`'s last row `b`'s first, bit for bit.
fn continues(a: &NurbSurface, b: &NurbSurface, dir: Direction) -> Result<bool> {
    let same = |x: &[f64], y: &[f64]| {
        x.len() == y.len() && x.iter().zip(y).all(|(p, q)| p.to_bits() == q.to_bits())
    };
    let bits = |c: &CPoint| [c.x.to_bits(), c.y.to_bits(), c.z.to_bits(), c.w.to_bits()];
    if a.degrees() != b.degrees() || a.is_rational() != b.is_rational() {
        return Ok(false);
    }
    let (across, along) = if dir == Direction::U {
        ((a.v_knots(), b.v_knots()), (a.u_knots(), b.u_knots()))
    } else {
        ((a.u_knots(), b.u_knots()), (a.v_knots(), b.v_knots()))
    };
    let meet = matches!(
        (along.0.last(), along.1.first()),
        (Some(x), Some(y)) if x.to_bits() == y.to_bits()
    );
    if !same(across.0, across.1) || !meet {
        return Ok(false);
    }
    let (count, a_end) = if dir == Direction::U {
        (a.m(), a.n())
    } else {
        (a.n(), a.m())
    };
    for i in 0..=count {
        let (p, q) = if dir == Direction::U {
            (a.cpt(a_end, i)?, b.cpt(0, i)?)
        } else {
            (a.cpt(i, a_end)?, b.cpt(i, 0)?)
        };
        if bits(&p) != bits(&q) {
            return Ok(false);
        }
    }
    Ok(true)
}

pub const OP_SHEET_OF: &str = "topology::brep::sheet::sheet_of";
