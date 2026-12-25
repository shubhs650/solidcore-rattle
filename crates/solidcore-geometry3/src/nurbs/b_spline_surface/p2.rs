// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::nurbs::BSplineFailure;
use crate::error::{ignore_status, ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::WorkCounters;
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, ControlPointForm, CurveCanonical, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::crv_point_by_insertion;
use crate::nurbs::nurbs_srf::{is_nsrf_degenerate, split_srf};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{extract_iso_crv, extract_patch, ISO_MULT_ABOVE_DEGREE};

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

/// The edit notification hook of [`BSplineSurface::set_canonical_notifying`]: called
/// with `SM_NO_PRE_EDIT` / `SM_NO_POST_EDIT` where upstream's `SetCanonical` notifies.
pub type EditNotify<'a> = dyn FnMut(NotifyOperation) -> Result<()> + 'a;
pub const OP_SPHERE: &str = "nurbs::b_spline_surface::p2::BSplineSurface::create_sphere_from_arcs";
pub const OP_EXPERT: &str = "nurbs::b_spline_surface::p2::BSplineSurface::control_points_expert";
const OP_SET_CP: &str = "nurbs::b_spline_surface::p2::BSplineSurface::set_control_point";
const OP_PATCH: &str = "nurbs::b_spline_surface::p2::BSplineSurface::copy_sub_patch";
const OP_SPLIT: &str = "nurbs::b_spline_surface::p2::BSplineSurface::split_at";

/// The block of control points [`BSplineSurface::control_points_expert`] copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlPointBlock {
    /// First u index.
    pub start_u: usize,
    /// Last u index.
    pub end_u: usize,
    /// First v index.
    pub start_v: usize,
    /// Last v index.
    pub end_v: usize,
    /// Output values between consecutive u points (`lCtrlPointUStride`).
    pub u_stride: usize,
    /// Output values between consecutive v points (`lCtrlPointVStride`).
    pub v_stride: usize,
}

/// `SmTArray<T>::Transpose(lNumRows)`: `a` read as `num_rows` columns of
/// `len / num_rows` values becomes its transpose (nothing for `num_rows == 0`).
pub fn transpose<T: Copy>(a: &mut [T], num_rows: usize) {
    if num_rows < 1 {
        return;
    }
    let num_columns = a.len() / num_rows;
    let temp = a.to_vec();
    for ii in 0..num_rows {
        for jj in 0..num_columns {
            if let (Some(dst), Some(&src)) = (
                a.get_mut(ii * num_columns + jj),
                temp.get(jj * num_rows + ii),
            ) {
                *dst = src;
            }
        }
    }
}

impl BSplineSurface {

    /// The four arcs of [`Self::sphere_from_four_arcs`] as one loop (#33152): `ends` are each
    /// arc's start and end, `m` the unit direction from the centre out to the loop. The loop
    /// starts at arc 0; each next arc is the unused one with an end at the loop's end
    /// (within `tol_3d`), [`OrientType::Same`] when it runs from that end on, else
    /// [`OrientType::Opposite`]. The loop runs counter-clockwise about `m`: the sum of
    /// `((p_i - centre) x (p_(i+1) - centre)) . m` over its corners `p_i` in order is
    /// positive, or the loop is reversed (its order turned round, every direction flipped).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when no unused arc continues the loop.
    pub fn four_arc_loop(
        ends: &[(Point3, Point3)],
        centre: Point3,
        m: Vec3,
        tol_3d: f64,
    ) -> Result<(Vec<usize>, Vec<OrientType>)> {
        let do_not_meet = || SolidError::b_spline(OP_SPHERE, BSplineFailure::ArcsDoNotMeet);
        let &(first_start, first_end) = ends.first().ok_or_else(do_not_meet)?;
        let mut order = vec![0usize];
        let mut orients = vec![OrientType::Same];
        // the loop's corners: where each arc of the loop starts, as it is run
        let mut corners = vec![first_start];
        let mut at = first_end;
        while order.len() < ends.len() {
            let next = ends.iter().enumerate().find_map(|(j, &(s, e))| {
                if order.contains(&j) {
                    None
                } else if at.distance(s) < tol_3d {
                    Some((j, OrientType::Same, e))
                } else if at.distance(e) < tol_3d {
                    Some((j, OrientType::Opposite, s))
                } else {
                    None
                }
            });
            let (j, orient, far) = next.ok_or_else(do_not_meet)?;
            order.push(j);
            orients.push(orient);
            corners.push(at);
            at = far;
        }
        let mut winding = 0.0;
        for (i, &p) in corners.iter().enumerate() {
            let q = corners
                .get(i + 1)
                .or_else(|| corners.first())
                .copied()
                .ok_or_else(do_not_meet)?;
            winding += (p - centre).cross(q - centre).dot(m);
        }
        if winding < 0.0 {
            order.reverse();
            orients.reverse();
            for o in &mut orients {
                *o = match *o {
                    OrientType::Same => OrientType::Opposite,
                    _ => OrientType::Same,
                };
            }
        }
        Ok((order, orients))
    }

    /// Whether the control net is 2 x 2 (`IsBilinear`; not necessarily planar).
    #[must_use]
    pub fn is_bilinear(&self) -> bool {
        if self.number_control_points(SurfParamType::U) != 2 {
            return false;
        }
        if self.number_control_points(SurfParamType::V) != 2 {
            return false;
        }
        true
    }

    /// Control point `[u_index][v_index]` in `form` and its weight
    /// (`GetControlPoint`): Euclidean with weight `1` for
    /// [`ControlPointForm::NonRational`], homogeneous with its weight for
    /// [`ControlPointForm::HomogeneousRational`], Euclidean with its weight for
    /// [`ControlPointForm::EuclideanRational`].
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an index outside the net; `SM_ERR` without NURB.
    pub fn control_point(
        &self,
        form: ControlPointForm,
        u_index: usize,
        v_index: usize,
    ) -> Result<(Point3, f64)> {
        // locals
        let mut tmp = [0.0, 0.0, 0.0, 1.0]; // Default for non-rational.
        let pt_size = if form == ControlPointForm::NonRational {
            3
        } else {
            4
        };
        let u_stride = pt_size; // M = 1
        let v_stride = u_stride; // N = 1

        // pass the call along
        let vals = self.control_points_expert(
            form,
            &ControlPointBlock {
                start_u: u_index,
                end_u: u_index,
                start_v: v_index,
                end_v: v_index,
                u_stride,
                v_stride,
            },
        )?;
        for (slot, v) in tmp.iter_mut().zip(&vals) {
            *slot = *v;
        }
        let [x, y, z, w] = tmp;
        Ok((Point3::new(x, y, z), w))
    }

    /// The control points of `block` in `form` (`GetControlPointsExpert`): point
    /// `[i][j]` goes to `(i - start_u) * u_stride + (j - start_v) * v_stride` as
    /// `x y z` ([`ControlPointForm::NonRational`], divided by the weight for a
    /// rational surface), `wx wy wz w` ([`ControlPointForm::HomogeneousRational`]) or
    /// `x y z w` ([`ControlPointForm::EuclideanRational`]); a missing weight is `1`.
    /// The output ends with the last value written (empty when a range is inverted,
    /// with only one point requested); other slots are `0`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for inverted or out-of-net index ranges, or (for more than one
    /// point) a `v_stride` below the point size or a `u_stride` below `v_stride`
    /// times the v count, or an output above [`crate::limits::MAX_ALLOC_BYTES`];
    /// `SM_ERR` without NURB.
    pub fn control_points_expert(
        &self,
        form: ControlPointForm,
        block: &ControlPointBlock,
    ) -> Result<Vec<f64>> {
        let ControlPointBlock {
            start_u,
            end_u,
            start_v,
            end_v,
            u_stride,
            v_stride,
        } = *block;
        // locals
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP_EXPERT, BSplineFailure::NoNurbsForm))?;
        let is_rational = self.is_rational();
        let pt_size = if form == ControlPointForm::NonRational {
            3
        } else {
            4
        };

        // when fetching just one point - don't need the stride info
        let need_stride = end_u > start_u || end_v > start_v;
        let empty = start_u > end_u || start_v > end_v;
        let outside = end_u > sur.n() || end_v > sur.m();
        if need_stride {
            // Criteria for not overwriting ourselves in the output array
            let ok_v_stride = v_stride >= pt_size;
            let row_size = end_v
                .checked_add(1)
                .and_then(|end| end.checked_sub(start_v))
                .and_then(|count| v_stride.checked_mul(count));
            let ok_u_stride = row_size.is_some_and(|size| u_stride >= size);

            // check inputs - consistent indexing and strides
            if empty || outside || !ok_u_stride || !ok_v_stride {
                return Err(SolidError::invalid_input(
                    OP_EXPERT,
                    "inconsistent input args",
                ));
            }
        }
        // nothing to copy (upstream's loops do not run)
        if empty {
            return Ok(Vec::new());
        }
        if outside {
            // upstream reads outside the net
            return Err(SolidError::invalid_input(
                OP_EXPERT,
                "control point index outside the net",
            ));
        }

        let nu = end_u - start_u;
        let nv = end_v - start_v;
        let len = u_stride
            .checked_mul(nu)
            .and_then(|a| v_stride.checked_mul(nv).and_then(|b| a.checked_add(b)))
            .and_then(|a| a.checked_add(pt_size))
            .ok_or_else(|| SolidError::invalid_input(OP_EXPERT, "output too large"))?;
        // the caller's output array upstream: allocated within limits::MAX_ALLOC_BYTES
        // here, so huge strides fail at once instead of zero-filling them
        let mut out = crate::limits::try_filled(len, 0.0)
            .ok_or_else(|| SolidError::invalid_input(OP_EXPERT, "output too large"))?;

        // copy the requested array of control points into the requested output array
        for (u_cnt, i_u) in (start_u..=end_u).enumerate() {
            for (v_cnt, i_v) in (start_v..=end_v).enumerate() {
                let cpt = sur.cpt(i_u, i_v)?;
                let (x, y, z) = (cpt.x, cpt.y, cpt.z);
                let w = if cpt.w == NOW { 1.0 } else { cpt.w };
                let vals: [Option<f64>; 4] = match form {
                    ControlPointForm::NonRational => {
                        if is_rational {
                            [Some(x / w), Some(y / w), Some(z / w), None]
                        } else {
                            [Some(x), Some(y), Some(z), None]
                        }
                    }
                    ControlPointForm::HomogeneousRational => [Some(x), Some(y), Some(z), Some(w)],
                    ControlPointForm::EuclideanRational => {
                        [Some(x / w), Some(y / w), Some(z / w), Some(w)]
                    }
                };
                let base = u_cnt * u_stride + v_cnt * v_stride;
                for (k, v) in vals.iter().enumerate() {
                    if let Some(v) = v {
                        let slot = out.get_mut(base + k).ok_or_else(|| {
                            SolidError::invalid_input(OP_EXPERT, "output slot out of range")
                        })?;
                        *slot = *v;
                    }
                }
            }
        }
        Ok(out)
    }

    /// Replaces the NURB by the one of STEP canonical data (`SetCanonical`, through
    /// [`BSplineSurface::create_canonical`] without domain); form and knot type are
    /// kept.
    ///
    /// # Errors
    ///
    /// The errors of [`BSplineSurface::create_canonical`] (the surface is unchanged).
    pub fn set_canonical(&mut self, data: &CanonicalSurfaceData<'_>) -> Result<()> {
        self.set_canonical_notifying(data, &mut |_| Ok(()))
    }

    /// [`BSplineSurface::set_canonical`] sending its `Notify(SM_NO_PRE_EDIT` /
    /// `SM_NO_POST_EDIT, this, SM_NO_GET_OWNER(this), NULL)` through `notify` around
    /// the NURB swap (after the temporary surface is built, before the analytic
    /// rebuild), as upstream does.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::set_canonical`] and of `notify`.
    pub fn set_canonical_notifying(
        &mut self,
        data: &CanonicalSurfaceData<'_>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        // Create a temporary one
        let tmp = Self::create_canonical(&CanonicalSurfaceData {
            uv_domain: None,
            ..*data
        })?;

        notify(NotifyOperation::PreEdit)?;

        // Swap Nurbs with this
        self.nurb = tmp.nurb;

        notify(NotifyOperation::PostEdit)?;

        // give analytics a chance to update their nested STEP data
        self.rebuild_step_from_nurb_parameters()
    }

    /// Sets control point `[u_index][v_index]` (`SetControlPoint`): from Euclidean
    /// coordinates and `weight` ([`ControlPointForm::EuclideanRational`]; all other
    /// points get weight 1 if they had none), from Euclidean coordinates with weight 1
    /// ([`ControlPointForm::NonRational`]) or from homogeneous coordinates and
    /// `weight`. The weight is stored only for a rational surface, `z` only for a 3D
    /// net.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an index outside the net or without NURB.
    pub fn set_control_point(
        &mut self,
        form: ControlPointForm,
        u_index: usize,
        v_index: usize,
        control_point: Point3,
        weight: f64,
    ) -> Result<()> {
        self.edit_control_points(None).set_control_point(
            form,
            u_index,
            v_index,
            control_point,
            weight,
        )
    }

    /// Holds the net for a sequence of point edits, remembering when it has weights.
    pub fn edit_control_points<'a>(
        &'a mut self,
        work_counters: Option<&'a WorkCounters>,
    ) -> ControlPointEdit<'a> {
        ControlPointEdit {
            surface: self,
            all_weights_present: false,
            work_counters,
        }
    }
}

/// A point edit that holds the sole mutable borrow of its surface between writes.
pub struct ControlPointEdit<'a> {
    surface: &'a mut BSplineSurface,
    all_weights_present: bool,
    work_counters: Option<&'a WorkCounters>,
}

impl ControlPointEdit<'_> {
    pub fn control_point(
        &self,
        form: ControlPointForm,
        u_index: usize,
        v_index: usize,
    ) -> Result<(Point3, f64)> {
        self.surface.control_point(form, u_index, v_index)
    }

    pub fn set_control_point(
        &mut self,
        form: ControlPointForm,
        u_index: usize,
        v_index: usize,
        control_point: Point3,
        weight: f64,
    ) -> Result<()> {
        // (analytic surfaces refuse control point moves: never here)
        let mut control_point = control_point;
        let mut weight = weight;
        let sur = self
            .surface
            .nurb
            .as_mut()
            .ok_or_else(|| SolidError::b_spline(OP_SET_CP, BSplineFailure::NoNurbsForm))?;

        // error check - out of bounds indices
        if u_index > sur.n() || v_index > sur.m() {
            return Err(SolidError::b_spline(
                OP_SET_CP,
                BSplineFailure::NetIndexOutside {
                    u_index,
                    v_index,
                    u_last: sur.n(),
                    v_last: sur.m(),
                },
            ));
        }

        // convert ControlPts to homogeneous rational form
        if form == ControlPointForm::EuclideanRational {
            control_point.x *= weight;
            control_point.y *= weight;
            control_point.z *= weight;

            if !self.all_weights_present {
                if let Some(counters) = self.work_counters {
                    counters.add_surface_control_net_weight_pass();
                }
                for i in 0..=sur.n() {
                    for j in 0..=sur.m() {
                        let cpti = sur.cpt_mut(i, j)?;
                        if cpti.w == NOW {
                            cpti.w = 1.0;
                        }
                    }
                }
                self.all_weights_present = true;
            }
        } else if form == ControlPointForm::NonRational {
            weight = 1.0;
        }

        // Set the Control Point value
        let is_rational = sur.cpt(0, 0)?.w != NOW;
        let cpt = sur.cpt_mut(u_index, v_index)?;
        cpt.x = control_point.x;
        cpt.y = control_point.y;
        if cpt.z != NOZ {
            cpt.z = control_point.z;
        }
        if is_rational {
            cpt.w = weight;
            // A write may put the missing-weight marker back into the net.
            self.all_weights_present &= weight != NOW;
        }
        Ok(())
    }
}

impl BSplineSurface {
    /// The part of the surface over `uv_domain` intersected with the natural domain
    /// (`CopySubPatch`, through `N_SrfExtractPatch`, which snaps the bounds to knots
    /// within `1e-8`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` without NURB or when the extraction fails (also for a domain disjoint
    /// from the natural one).
    pub fn copy_sub_patch(&self, uv_domain: &Extent2d) -> Result<Self> {
        // locals
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP_PATCH, BSplineFailure::NoNurbsForm))?;

        // Trim crUVDomain to NaturalUVDomain (a disjoint domain gives the Init state)
        let nat_uv_domain = self.natural_uv_domain();
        let uv = nat_uv_domain
            .intersect(uv_domain)
            .unwrap_or_else(|_| Extent2d::new());

        // pass the call along
        let new_sur = extract_patch(
            sur,
            Rectangle {
                ul: uv.min().x,
                ur: uv.max().x,
                vb: uv.min().y,
                vt: uv.max().y,
            },
        )
        .map_err(SolidError::nurbs_routine(OP_PATCH))?;

        // copy sNewSur back into a SmBSplineSurface object
        Ok(Self::from_gw_nurb(&new_sur))
    }

    /// Splits the surface at `param` in u ([`SurfParamType::U`]) or v
    /// ([`SurfParamType::V`]) into the parts below and above (`SplitAt`); `param`
    /// first snaps to a knot within `100 * SM_EFF_ZERO * (1 + |param|)`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for another direction, a parameter at or outside the ends, or without
    /// NURB.
    pub fn split_at(&self, param: f64, surf_param: SurfParamType) -> Result<(Self, Self)> {
        let mut param = param;
        let tol = EFF_ZERO * 100.0 * (1.0 + param.abs());

        // If we are close to a knot then split at the knot (status ignored)
        let knots = self
            .knots(surf_param, None)
            .map_or_else(|_| Vec::new(), |k| k.0);
        for &knot in &knots {
            if (knot - param).abs() < tol {
                param = knot;
            }
        }

        // locals
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP_SPLIT, BSplineFailure::NoNurbsForm))?;
        let dir = match surf_param {
            SurfParamType::U => Direction::U,
            SurfParamType::V => Direction::V,
            // NL_NO: sm_SplitSrf fails before allocating
            direction => {
                return Err(SolidError::b_spline(
                    OP_SPLIT,
                    BSplineFailure::DirectionNotUOrV { direction },
                ))
            }
        };

        // split the gw_SURFACE object
        let (sur_l, sur_r) =
            split_srf(sur, param, dir).map_err(SolidError::nurbs_routine(OP_SPLIT))?;

        // build BSplineSurfaces for each new gw_Surface object
        Ok((Self::from_nurb(sur_l, false), Self::from_nurb(sur_r, false)))
    }

    /// Swaps the u and v parametrisations (`SwapUV`), reversing the orientation.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without NURB; the errors of
    /// [`BSplineSurface::set_canonical`] (the swap bit is then restored).
    pub fn swap_uv(&mut self) -> Result<()> {
        self.swap_uv_notifying(&mut |_| Ok(()))
    }

    /// [`BSplineSurface::swap_uv`] with `SetCanonical`'s edit notifications sent
    /// through `notify` ([`BSplineSurface::set_canonical_notifying`]).
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::swap_uv`] and of `notify`.
    pub fn swap_uv_notifying(&mut self, notify: &mut EditNotify<'_>) -> Result<()> {
        // get current surface description
        let c = self.canonical()?;

        // let analytic surfaces remember that they have been swapped
        self.toggle_swap_uv_bit();

        // Transpose Weights and control points arrays
        let num_v_cpts = self.number_control_points(SurfParamType::V);
        let mut cpts = c.control_points;
        let mut weights = c.weights;
        transpose(&mut cpts, num_v_cpts);
        transpose(&mut weights, num_v_cpts);

        // Transpose Surface definition; on failure, restore the bit
        let status = self.set_canonical_notifying(
            &CanonicalSurfaceData {
                u_degree: c.v_degree,
                v_degree: c.u_degree,
                control_points: &cpts,
                form: c.form,
                u_multiplicities: &c.v_multiplicities,
                v_multiplicities: &c.u_multiplicities,
                u_knots: &c.v_knots,
                v_knots: &c.u_knots,
                knot_type: c.knot_type,
                weights: Some(&weights),
                uv_domain: None,
            },
            notify,
        );
        if status.is_err() {
            self.toggle_swap_uv_bit();
        }
        status
    }

    /// Changes the natural domain to `new_step_uv_domain` (`AdjustSTEPUVDomain`):
    /// extends the boundary spans to its bounds where needed, then trims to it.
    ///
    /// # Errors
    ///
    /// The errors of [`BSplineSurface::expand_boundary_span`] and
    /// [`BSplineSurface::trim_with_domain`].
    pub fn adjust_step_uv_domain(&mut self, new_step_uv_domain: &Extent2d) -> Result<()> {
        // Grow the surface if indicated, then trim.
        let min_max = new_step_uv_domain.min();
        self.expand_boundary_span(min_max.x, SurfParamType::U)?;
        self.expand_boundary_span(min_max.y, SurfParamType::V)?;

        let min_max = new_step_uv_domain.max();
        self.expand_boundary_span(min_max.x, SurfParamType::U)?;
        self.expand_boundary_span(min_max.y, SurfParamType::V)?;

        let mut uv_domain = *new_step_uv_domain;

        // change the domain - note: makes coincident geometry but the parameterization may change
        self.trim_with_domain(&mut uv_domain)
    }
}
