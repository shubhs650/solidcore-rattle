// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p2::imprint_ends` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_brep4::topology::proto_topology::p2::imprint_ends::*;
use crate::methods::*;
 // the fork's NaN-safe tests

use super::{curve_of, dangling, ignore_soft, EdgeDefId, ProtoBrep, ProtoTopologyManager};
use super::{ProtoVertexId, Result};
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{Failure, Reason, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::are_same;
use crate::intersect::point_class::{ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::surface::p4::NoObject;

/// Methods of [`ProtoTopologyManager`] that need more than its own crate has.
pub trait ProtoTopologyManagerInBrep6Part3<O: ClassObject + 'static>: Sized {
    fn fit_edge_def_ends_to_proto_vertices(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        start_pv: ProtoVertexId,
        end_pv: ProtoVertexId,
        final_vertices: [(O, O); 2],
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn move_end_to_pole(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        gap: f64,
        pv_tol: f64,
    ) -> Result<bool>;
    fn trim_end_to_proto_vertex(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        gap: f64,
    ) -> Result<()>;
    fn attached_ends_fit_within_limit(
        &self,
        k: &Kernel,
        brep: &impl ProtoBrep<O>,
        pv: ProtoVertexId,
        at: Point3,
        limit: f64,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn extend_end_to_proto_vertex(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        end_pt: Point3,
        gap: f64,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn plan_extend_end_to_proto_vertex(
        &self,
        k: &Kernel,
        brep: &impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        end_pt: Point3,
        gap: f64,
    ) -> Result<Option<PlannedExtension>>;
    fn install_end_fit(
        &mut self,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        new_3d: Option<Curve>,
        new_uv: [Option<Curve>; 2],
        interval: Extent1d,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> ProtoTopologyManagerInBrep6Part3<O> for ProtoTopologyManager<O> {
    /// The block at the top of the fork's `SmEdgeDefinition::Imprint`: for each end of the
    /// definition's interval whose curve point is off its proto vertex, continue the
    /// curves to the vertex (WR-453) or else move the end
    /// to the curve's point nearest the vertex (WR-452).
    /// Nothing changes for a closed proto edge or where no check passes.
    ///
    /// The point an end goes to (ffaf4e8, WR-498) is the proto vertex's position when
    /// every vertex definition in it was imprinted onto `final_vertices` (the end's
    /// final vertex in B-rep 1 and in B-rep 2); otherwise it is B-rep 1's final vertex
    /// when the two final vertices lie within the definition's tolerance, and the end is
    /// left alone if not. A proto vertex that `Resolve` made several vertices of sits at
    /// their mean, which is not the vertex an end belongs to.
    ///
    /// # Errors
    ///
    /// [`crate::error::SolidError::InvalidInput`] for deleted objects or unknown handles;
    /// [`crate::error::SolidError::Unported`] from the curve evaluations.
    fn fit_edge_def_ends_to_proto_vertices(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        start_pv: ProtoVertexId,
        end_pv: ProtoVertexId,
        final_vertices: [(O, O); 2],
    ) -> Result<()> {
        if start_pv == end_pv {
            return Ok(());
        }
        for (at_end, (vtx1, vtx2)) in [false, true].into_iter().zip(final_vertices) {
            let pv = if at_end { end_pv } else { start_pv };
            let proto = self
                .proto_vertex(pv)
                .ok_or(dangling("proto vertex is deleted"))?;
            let mut one_vertex = true;
            for &vd in proto.vertex_definitions() {
                if !one_vertex {
                    break;
                }
                // A deleted definition is no vertex (the fork reads a live pointer).
                one_vertex = self.vertex_def(vd).is_some_and(|v| {
                    v.final_vertex(1) == Some(vtx1) && v.final_vertex(2) == Some(vtx2)
                });
            }
            let pv_tol = proto.raw_tolerance();
            let pv_pos = if one_vertex {
                proto.position()
            } else {
                let p1 = brep.vertex_point(vtx1)?;
                let p2 = brep.vertex_point(vtx2)?;
                if !(p1.distance(p2) <= self.ed_ref(ed)?.raw_tolerance()) {
                    continue;
                }
                p1
            };
            let d = self.ed_ref(ed)?;
            let interval = d.xsect_interval();
            let end_param = if at_end {
                interval.max()
            } else {
                interval.min()
            };
            let Some(end_pt) =
                ignore_soft(curve_of(&*brep, d.xsect_curve_3d())?.evaluate_point(k, end_param))?
            else {
                continue;
            };
            let gap = end_pt.distance(pv_pos);
            if !(gap > EFF_ZERO * (1.0 + end_pt.max_dimension())) {
                continue;
            }
            if one_vertex && self.move_end_to_pole(k, brep, ed, at_end, pv_pos, gap, pv_tol)? {
                continue;
            }
            if self.extend_end_to_proto_vertex(k, brep, ed, at_end, pv_pos, end_pt, gap)? {
                continue;
            }
            self.trim_end_to_proto_vertex(k, brep, ed, at_end, pv_pos, gap)?;
        }
        Ok(())
    }

    /// Not upstream (#16637): moves an end that stops short of its proto vertex onto it
    /// where that vertex is a pole of one of the definition's faces, by replacing the end
    /// control point of the 3d curve with the vertex's position and that of each UV curve
    /// with the vertex's parameters: on the face whose surface collapses there, the end's
    /// parameter along the degenerate side with the side's own across it (the end on the
    /// pole, inside the domain); on the other face, the vertex's foot (a local point solve
    /// from the end's parameters, within the vertex's tolerance of it).
    ///
    /// It applies when the gap (the distance from the evaluated end to the vertex,
    /// computed here) is within the proto vertex's tolerance. For a vertex that combined
    /// definitions away, that tolerance reaches the computed position and object points of
    /// each of them, and the curve ends attached when it combined them, from where the
    /// vertex now is (`ProtoVertex::set_position`); it is not a bound on where any other
    /// end lies, which is why the gap is measured. Each curve is
    /// clamped, so its end is its end control point, and moving that point by `Δ` moves
    /// every point of the curve by at most `|Δ|` (the basis functions, rational ones with
    /// positive weights included, are a partition of unity, each at most 1): the 3d curve
    /// stays within the gap of where it
    /// was, ARGUED (not asserted in code). A continuation past the end instead
    /// (`extend_end_to_proto_vertex`) follows the end span's polynomial, which near a pole
    /// runs out of the face's UV domain. Returns whether the curves were replaced.
    #[allow(clippy::too_many_arguments)]
    fn move_end_to_pole(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        gap: f64,
        pv_tol: f64,
    ) -> Result<bool> {
        // (written to accept: a NaN gap or tolerance moves nothing)
        if !(gap <= pv_tol) {
            return Ok(false);
        }
        let d = self.ed_ref(ed)?;
        let interval = d.xsect_interval();
        let end_param = if at_end {
            interval.max()
        } else {
            interval.min()
        };
        let curve = curve_of(&*brep, d.xsect_curve_3d())?;
        let natural = curve.natural_interval();
        if !are_same(
            end_param,
            if at_end { natural.max() } else { natural.min() },
        ) {
            return Ok(false);
        }
        let Some(new_3d) = curve_with_end_point_tapered(curve, at_end, pv_pos) else {
            return Ok(false);
        };
        let zero = EFF_ZERO * (1.0 + pv_pos.max_dimension());
        let mut new_uv: [Option<Curve>; 2] = [None, None];
        let mut on_pole = false;
        for (slot, which) in new_uv.iter_mut().zip([1, 2]) {
            let Some(h) = d.xsect_uv_curve(which) else {
                continue;
            };
            let uv_curve = curve_of(&*brep, Some(h))?;
            // The UV curve's end control point is its point at `end_param` only where its
            // natural interval ends there too.
            let uv_natural = uv_curve.natural_interval();
            if !are_same(
                end_param,
                if at_end {
                    uv_natural.max()
                } else {
                    uv_natural.min()
                },
            ) {
                return Ok(false);
            }
            let face = d
                .src_topo(which)
                .filter(|_| d.src_topo_type(which) == PointClassType::Face)
                .filter(|o| o.class_kind() == ClassObjectKind::Face);
            let Some(surface) = face
                .and_then(|f| brep.face_surface(f))
                .flatten()
                .and_then(|s| brep.surface(s))
            else {
                return Ok(false);
            };
            let raw_tol = d.raw_tolerance();
            let edge_tol = face
                .and_then(|f| brep.topology_tolerance(f))
                .map_or(raw_tol, |ft| raw_tol.max(ft));
            let Some(e) = ignore_soft(uv_curve.evaluate_point(k, end_param))? else {
                return Ok(false);
            };
            let Some(dom) = ignore_soft(surface.natural_uv_domain_with_nurb(k))? else {
                return Ok(false);
            };
            let sides =
                ignore_soft(surface.get_singularities(k, false, false))?.map_or(0, |r| r.singular);
            // the end on each pole side of this surface
            let mut target = None;
            for (bit, uv) in [
                (SS_UMIN, Point2::new(dom.min().x, e.y)),
                (SS_UMAX, Point2::new(dom.max().x, e.y)),
                (SS_VMIN, Point2::new(e.x, dom.min().y)),
                (SS_VMAX, Point2::new(e.x, dom.max().y)),
            ] {
                if sides & bit == 0 || target.is_some() {
                    continue;
                }
                let Some(p) = ignore_soft(surface.evaluate_point(k, uv))? else {
                    continue;
                };
                if p.distance(pv_pos) <= zero {
                    target = Some((bit, uv));
                }
            }
            let (pole_bit, uv) = if let Some((bit, uv)) = target {
                on_pole = true;
                (Some(bit), uv)
            } else {
                let solved = ignore_soft(surface.local_point_solve::<NoObject>(
                    k,
                    &dom,
                    SolverOperation::Minimize,
                    pv_pos,
                    Point2::new(e.x, e.y),
                ))?;
                let Some(r) = solved.filter(|r| r.found) else {
                    return Ok(false);
                };
                let (Ok(u), Ok(v)) = (r.solution.start.param(0), r.solution.start.param(1)) else {
                    return Ok(false);
                };
                let uv = Point2::new(u, v);
                let Some(p) = ignore_soft(surface.evaluate_point(k, uv))? else {
                    return Ok(false);
                };
                if !(p.distance(pv_pos) <= pv_tol) {
                    return Ok(false);
                }
                (None, uv)
            };
            let Some(c) = uv_curve_with_end_point(
                k,
                surface,
                &dom,
                &new_3d,
                interval,
                uv_curve,
                at_end,
                Vec3::new(uv.x, uv.y, 0.0),
                pole_bit,
                edge_tol,
            )?
            else {
                return Ok(false);
            };
            *slot = Some(c);
        }
        if !on_pole {
            return Ok(false);
        }
        self.install_end_fit(brep, ed, Some(new_3d), new_uv, interval)?;
        Ok(true)
    }

    /// WR-452 (b43876f): moves the interval end to the curve's point nearest `pv_pos`
    /// when that point is inside the interval, nearer than the end and within the
    /// definition's tolerance; the UV curves are trimmed with it, on copies, so a failure
    /// changes nothing. The 3d curve keeps its extent.
    fn trim_end_to_proto_vertex(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        gap: f64,
    ) -> Result<()> {
        let d = self.ed_ref(ed)?;
        let interval = d.xsect_interval();
        let tol = d.raw_tolerance();
        let end_param = if at_end {
            interval.max()
        } else {
            interval.min()
        };
        let curve = curve_of(&*brep, d.xsect_curve_3d())?;
        let Some(dropped) = ignore_soft(curve.drop_point(
            k,
            &interval,
            pv_pos,
            None,
            tol,
            Some(end_param),
            SolverOperation::Minimize,
        ))?
        else {
            return Ok(());
        };
        if !dropped.success
            || !(dropped.distance < gap)
            || !(dropped.distance <= tol)
            || !interval.contains_value(dropped.parameter, -EFF_ZERO)
        {
            return Ok(());
        }
        let param = dropped.parameter;
        let mut trimmed = interval;
        let moved = if at_end {
            trimmed.set_max(param)
        } else {
            trimmed.set_min(param)
        };
        // fork bcc6f01: `SER( sTrimmed.SetMin/SetMax(dParam) )` (upstream ignores it)
        moved?;
        if !(trimmed.length() > EFF_ZERO * (1.0 + param.abs())) {
            return Ok(());
        }
        // The UV curves share the 3d curve's parameter and span the edge's interval.
        let mut new_uv: [Option<Curve>; 2] = [None, None];
        for (slot, which) in new_uv.iter_mut().zip([1, 2]) {
            let Some(handle) = d.xsect_uv_curve(which) else {
                continue;
            };
            let Ok(mut copy) = curve_of(&*brep, Some(handle))?.copy(k) else {
                return Ok(());
            };
            let wanted = trimmed;
            if copy.trim(k, &mut trimmed, TrimMode::Notify).is_err()
                || !(are_same(wanted.min(), trimmed.min()) && are_same(wanted.max(), trimmed.max()))
            {
                return Ok(());
            }
            *slot = Some(copy);
        }
        if !(trimmed.length() > EFF_ZERO * (1.0 + param.abs())) {
            return Ok(());
        }
        self.install_end_fit(brep, ed, None, new_uv, trimmed)
    }

    /// Not upstream (#27975): whether every proto-edge curve end attached to `pv` either
    /// already lies within half of `limit` (`Test #82`'s ratio limit) of `at`, or will be
    /// extended/trimmed onto `at` by [`Self::plan_extend_end_to_proto_vertex`] or
    /// [`Self::trim_end_to_proto_vertex`].
    fn attached_ends_fit_within_limit(
        &self,
        k: &Kernel,
        brep: &impl ProtoBrep<O>,
        pv: ProtoVertexId,
        at: Point3,
        limit: f64,
    ) -> Result<bool> {
        let Some(p) = self.proto_vertex(pv) else {
            return Ok(false);
        };
        for &pe in p.proto_edges() {
            let Some(e) = self.proto_edge(pe) else {
                return Ok(false);
            };
            let at_start = e.start_proto_vertex() == Some(pv);
            let at_end = e.end_proto_vertex() == Some(pv);
            for &ed in e.edge_definitions() {
                let d = self.ed_ref(ed)?;
                let curve = curve_of(brep, d.xsect_curve_3d())?;
                let interval = d.xsect_interval();
                let tol = d.raw_tolerance();
                for (attached, is_end) in [(at_start, false), (at_end, true)] {
                    if !attached {
                        continue;
                    }
                    let end_param = if is_end {
                        interval.max()
                    } else {
                        interval.min()
                    };
                    let Some(end_pt) = ignore_soft(curve.evaluate_point(k, end_param))? else {
                        return Ok(false);
                    };
                    let gap = end_pt.distance(at);
                    if !gap.is_finite() {
                        return Ok(false);
                    }
                    if crate::geom::tol::vertex_tol_covering_gap(gap, at) < limit {
                        continue;
                    }
                    let can_extend = match self
                        .plan_extend_end_to_proto_vertex(k, brep, ed, is_end, at, end_pt, gap)
                    {
                        Ok(Some(_)) => true,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Ok(None) | Err(_) => false,
                    };
                    if can_extend {
                        continue;
                    }
                    let can_trim = ignore_soft(curve.drop_point(
                        k,
                        &interval,
                        at,
                        None,
                        tol,
                        Some(end_param),
                        SolverOperation::Minimize,
                    ))?
                    .is_some_and(|dropped| {
                        dropped.success
                            && dropped.distance < gap
                            && dropped.distance <= tol
                            && interval.contains_value(dropped.parameter, -EFF_ZERO)
                    });
                    if !can_trim {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }

    /// WR-453 (a8caccd, `SmEdgeDefinition::ExtendEndToProtoVertex`): continues the 3d
    /// and both UV curves past an end where they stop short of `pv_pos`, each by the
    /// polynomial of its own end span, to the parameter where the continued 3d curve
    /// passes nearest it. Applies where the interval ends where its curves do and the
    /// vertex lies ahead along the tangent within a twentieth of the interval; the new
    /// 3d end must be within the tolerance of the vertex and nearer than the old end,
    /// and each UV curve's new end must lie on its face within the tolerance. Returns
    /// whether the curves and interval were replaced.
    #[allow(clippy::too_many_arguments)] // the fork's signature plus the kernel and B-rep
    fn extend_end_to_proto_vertex(
        &mut self,
        k: &Kernel,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        end_pt: Point3,
        gap: f64,
    ) -> Result<bool> {
        let Some(planned) =
            self.plan_extend_end_to_proto_vertex(k, &*brep, ed, at_end, pv_pos, end_pt, gap)?
        else {
            return Ok(false);
        };
        self.install_end_fit(
            brep,
            ed,
            Some(planned.curve_3d),
            planned.uv_curves,
            planned.interval,
        )?;
        Ok(true)
    }

    /// Read-only core of [`Self::extend_end_to_proto_vertex`]: computes the continued 3d
    /// curve, continued UV curves, and extended interval without modifying `brep`.
    #[allow(clippy::too_many_arguments)] // matches `extend_end_to_proto_vertex`
    fn plan_extend_end_to_proto_vertex(
        &self,
        k: &Kernel,
        brep: &impl ProtoBrep<O>,
        ed: EdgeDefId,
        at_end: bool,
        pv_pos: Point3,
        end_pt: Point3,
        gap: f64,
    ) -> Result<Option<PlannedExtension>> {
        let d = self.ed_ref(ed)?;
        let interval = d.xsect_interval();
        let tol = d.raw_tolerance();
        let end_param = if at_end {
            interval.max()
        } else {
            interval.min()
        };
        let curve = curve_of(brep, d.xsect_curve_3d())?;
        let natural_end = |c: &Curve| {
            let n = c.natural_interval();
            are_same(end_param, if at_end { n.max() } else { n.min() })
        };
        if !natural_end(curve) {
            return Ok(None);
        }
        let uv_handles = [d.xsect_uv_curve(1), d.xsect_uv_curve(2)];
        for h in uv_handles.into_iter().flatten() {
            if !natural_end(curve_of(brep, Some(h))?) {
                return Ok(None);
            }
        }

        // The vertex must be ahead of the end along the tangent.
        let Some(tangent) = ignore_soft(curve.evaluate(k, end_param, 1, at_end, false))?
            .and_then(|v| v.get(1).copied())
        else {
            return Ok(None);
        };
        let speed2 = tangent.length_squared();
        if !(speed2 > 0.0) {
            return Ok(None);
        }
        let mut ahead = (pv_pos - end_pt).dot(tangent) / speed2;
        if !at_end {
            ahead = -ahead;
        }
        if !(ahead > EFF_ZERO * (1.0 + end_param.abs()))
            || !(ahead <= MAX_EXTENSION_FRACTION * interval.length())
        {
            return Ok(None);
        }

        // The 3d curve continued twice as far, and the parameter on it nearest the vertex.
        let far = if at_end {
            end_param + 2.0 * ahead
        } else {
            end_param - 2.0 * ahead
        };
        let Some(far_curve) = extended_curve(k, curve, at_end, far) else {
            return Ok(None);
        };
        let mut far_interval = Extent1d::new();
        if far_interval
            .set_min_max(end_param.min(far), end_param.max(far))
            .is_err()
        {
            return Ok(None);
        }
        let guess = if at_end {
            end_param + ahead
        } else {
            end_param - ahead
        };
        let Some(dropped) = ignore_soft(far_curve.drop_point(
            k,
            &far_interval,
            pv_pos,
            None,
            tol,
            Some(guess),
            SolverOperation::Minimize,
        ))?
        else {
            return Ok(None);
        };
        let new_param = dropped.parameter;
        if !dropped.success
            || !(dropped.distance < gap)
            || !(dropped.distance <= tol)
            || !(if at_end {
                new_param > end_param
            } else {
                new_param < end_param
            })
        {
            return Ok(None);
        }

        // All three curves continued to the new end.
        let Some(new_3d) = extended_curve(k, curve, at_end, new_param) else {
            return Ok(None);
        };
        let mut new_uv: [Option<Curve>; 2] = [None, None];
        for (slot, h) in new_uv.iter_mut().zip(uv_handles) {
            let Some(h) = h else { continue };
            match extended_curve(k, curve_of(brep, Some(h))?, at_end, new_param) {
                Some(c) => *slot = Some(c),
                None => return Ok(None),
            }
        }

        // Each UV curve's new end must lie on its face's surface at the new 3d end.
        let Some(new_end_pt) = ignore_soft(new_3d.evaluate_point(k, new_param))? else {
            return Ok(None);
        };
        for (uv, which) in new_uv.iter().zip([1, 2]) {
            let Some(uv) = uv else { continue };
            let face = d
                .src_topo(which)
                .filter(|_| d.src_topo_type(which) == PointClassType::Face)
                .filter(|o| o.class_kind() == ClassObjectKind::Face);
            let Some(surface) = face
                .and_then(|f| brep.face_surface(f))
                .flatten()
                .and_then(|s| brep.surface(s))
            else {
                return Ok(None);
            };
            let Some(p) = ignore_soft(uv.evaluate_point(k, new_param))? else {
                return Ok(None);
            };
            let Some(on_face) = ignore_soft(surface.evaluate_point(k, Point2::new(p.x, p.y)))?
            else {
                return Ok(None);
            };
            if !(on_face.distance(new_end_pt) <= tol) {
                return Ok(None);
            }
            // Not upstream (#16637): a continued UV curve whose end leaves its surface's
            // domain across a side the surface collapses on (a pole) is no trim of the face:
            // the end span's polynomial runs past the pole, where no parameter of the face
            // continues it. Not installed: the end is left as it was, as for every other
            // continuation this function declines. A continuation past any other side
            // (across a periodic seam, or a hair past an open side) is left to the checks
            // that follow, as before.
            let Some(dom) = ignore_soft(surface.natural_uv_domain_with_nurb(k))? else {
                return Ok(None);
            };
            let uv_zero = EFF_ZERO * (1.0 + dom.max_dimension());
            let sides =
                ignore_soft(surface.get_singularities(k, false, false))?.map_or(0, |r| r.singular);
            let past = [
                (SS_UMIN, p.x < dom.min().x - uv_zero),
                (SS_UMAX, p.x > dom.max().x + uv_zero),
                (SS_VMIN, p.y < dom.min().y - uv_zero),
                (SS_VMAX, p.y > dom.max().y + uv_zero),
            ];
            if past.iter().any(|&(bit, out)| out && sides & bit != 0) {
                return Ok(None);
            }
        }

        // Not upstream (#3062): where both faces are planes, cylinders, cones or spheres the
        // continued span is certified on both surfaces over its whole length, or the edge is
        // refused, naming how far
        let mut surfaces = Vec::new();
        for which in [1, 2] {
            let surface = d
                .src_topo(which)
                .filter(|_| d.src_topo_type(which) == PointClassType::Face)
                .filter(|o| o.class_kind() == ClassObjectKind::Face)
                .and_then(|f| brep.face_surface(f))
                .flatten()
                .and_then(|s| brep.surface(s));
            surfaces.extend(surface);
        }
        if let [s1, s2] = surfaces[..] {
            if let Some(bound) = span_off_surfaces(&new_3d, end_param, new_param, [s1, s2]) {
                if bound.is_nan() || bound > tol {
                    return Err(SolidError::Failed(Box::new(Failure::new(
                        OP,
                        Reason::EdgeOffItsFaces {
                            gap,
                            bound,
                            tolerance: tol,
                        },
                    ))));
                }
            }
        }

        let mut ivl = interval;
        let set = if at_end {
            ivl.set_max(new_param)
        } else {
            ivl.set_min(new_param)
        };
        if set.is_err() {
            return Ok(None);
        }
        Ok(Some(PlannedExtension {
            curve_3d: new_3d,
            uv_curves: new_uv,
            interval: ivl,
        }))
    }

    /// Replaces the definition's 3d curve (when given), its UV curves (those given) and
    /// its interval.
    fn install_end_fit(
        &mut self,
        brep: &mut impl ProtoBrep<O>,
        ed: EdgeDefId,
        new_3d: Option<Curve>,
        new_uv: [Option<Curve>; 2],
        interval: Extent1d,
    ) -> Result<()> {
        let null = || dangling("curve store is full");
        let h3 = new_3d
            .map(|c| brep.insert_curve(c).ok_or_else(null))
            .transpose()?;
        let mut huv = [None, None];
        for (slot, c) in huv.iter_mut().zip(new_uv) {
            *slot = c
                .map(|c| brep.insert_curve(c).ok_or_else(null))
                .transpose()?;
        }
        let d = self.ed_mut(ed)?;
        if let Some(h) = h3 {
            d.set_xsect_curve_3d(Some(h));
        }
        for (which, h) in [1, 2].into_iter().zip(huv) {
            if let Some(h) = h {
                d.set_xsect_curve_uv(which, Some(h));
            }
        }
        d.set_xsect_interval(interval);
        Ok(())
    }
}
