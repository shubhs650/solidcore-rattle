// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::unbend_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::unbend_volume::*;
pub(crate) use ::solidcore_geometry4::surface::unbend_volume::*;
pub(crate) use ::solidcore_geometry5::surface::unbend_volume::*;
use crate::methods::*;

use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p4::has_plane_crossings;
use crate::curve::curve::p6::calculate_bounding_box_base;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{
    approx_tol_3d, are_same, is_zero, is_zero_to_tol, SmallTopoType, ZONE_TOL_3D,
};
use crate::geom::transform::Transform;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD, EFF_ZERO_SQ, INFINITE_PARAMETER,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::surface::plane::p1::Plane;
use crate::surface::surface::p2::Surface;
use crate::surface::volume::p1::{
    concat_evals, is_kind_of as volume_is_kind_of, EvalOptions, Volume, VolumeKind,
};
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

pub(crate) use crate::surface::volume::p1::UNBEND_VOLUME_TYPE;

/// Methods of [`UnbendVolume`] that need more than its own crate has.
pub trait UnbendVolumeInGeometry9: Sized {
    fn evaluate_bounding_box_simple(
        &self,
        k: &Kernel,
        volume: &Volume,
        param_box: &Extent3d,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) -> Result<()>;
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, param_curve: &Curve) -> Result<bool>;
    fn make_exact_b_spline_1st_out_surface(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Surface,
    ) -> Result<Option<Surface>>;
    fn make_exact_b_spline_1st_out_curve(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Curve,
    ) -> Result<Option<Curve>>;
}

impl UnbendVolumeInGeometry9 for UnbendVolume {
    /// The boxes containing the image of `param_box` (`EvaluateBoundingBoxSimple`),
    /// written into the requested outputs. An unbounded `param_box` gives an
    /// unbounded box and an unbounded pseudo box on the unbend frame. Otherwise each
    /// of the box's twelve edges is mapped through `volume` (the volume holding this
    /// unbend, with its orientation and next maps) as a curve, and the edges'
    /// boxes (`SmCurve::CalculateBoundingBox`, not expanded) are united.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an edge of zero length (upstream then reads a
    /// null or deleted line); [`SolidError::Unported`] from the edge boxes.
    fn evaluate_bounding_box_simple(
        &self,
        k: &Kernel,
        volume: &Volume,
        param_box: &Extent3d,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) -> Result<()> {
        // no work - no output
        if proj_box.is_none() && proj_pseudo_box.is_none() {
            return Ok(());
        }
        let mut proj_box = proj_box;
        let mut proj_pseudo_box = proj_pseudo_box;

        // when pBox is unbounded return unbounded BBoxes
        if !param_box.is_bounded() {
            if let Some(b) = proj_box {
                b.set_unbounded();
            }
            if let Some(pb) = proj_pseudo_box {
                let mut ivl = Extent1d::new();
                ivl.set_unbounded();
                // upstream ignores the status
                let _ = pb.set_basis(
                    volume.unbend_mid_dir(),
                    volume.unbend_binormal(),
                    volume.unbend_axis(),
                );
                pb.set_intervals(ivl, ivl, ivl);
            }
            return Ok(());
        }

        // init output
        if let Some(b) = proj_box.as_deref_mut() {
            b.init();
        }
        if let Some(pb) = proj_pseudo_box.as_deref_mut() {
            // init intervals, leave basis vectors alone
            pb.init();
        }

        // locals
        let req = BoundingBoxRequest {
            normal: proj_box.is_some(),
            pseudo: proj_pseudo_box.is_some(),
            polar: false,
        };
        let mut this_bbox = Extent3d::new();
        let mut this_pseudo_box = PseudoBox::new();
        let mut cnt = 0usize;

        // for every box edge (marked by box corner pairs)
        for ii in 0..3 {
            for jj in 0..2 {
                for kk in 0..2 {
                    let (j, edge_k) = (f64::from(jj), f64::from(kk));
                    // get UVWBox corner point pairs bounding edges
                    let (pt_min, pt_max) = match ii {
                        0 => (
                            param_box.evaluate(0.0, j, edge_k),
                            param_box.evaluate(1.0, j, edge_k),
                        ),
                        1 => (
                            param_box.evaluate(j, 0.0, edge_k),
                            param_box.evaluate(j, 1.0, edge_k),
                        ),
                        _ => (
                            param_box.evaluate(j, edge_k, 0.0),
                            param_box.evaluate(j, edge_k, 1.0),
                        ),
                    };

                    // Build line from one UVWDomain corner to the other
                    let line =
                        Line::create_line_segment(3, pt_min, pt_max, None).map_err(|_| {
                            SolidError::invalid_input(
                                OP_BOX,
                                "zero-length box edge (upstream reads a null or deleted line)",
                            )
                        })?;
                    let ivl = line.natural_interval();

                    // map line to ProjSpace (through the whole volume: upstream's
                    // temporary simple-map change is commented out)
                    let map_line = Curve::from(CrvInVolume::new(
                        Curve::from(line),
                        true,
                        volume.clone(),
                        0,
                        1,
                    )?);

                    // Get mapped line's bounding box (status ignored upstream)
                    if let Some(boxes) =
                        ignored(calculate_bounding_box_base(k, &map_line, &ivl, req, false))?
                    {
                        if let Some(b) = boxes.normal {
                            this_bbox = b;
                        }
                        if let Some(pb) = boxes.pseudo {
                            this_pseudo_box = pb;
                        }
                    }

                    // union the line BBoxes into the output
                    if let Some(b) = proj_box.as_deref_mut() {
                        *b = if cnt == 0 {
                            this_bbox
                        } else {
                            b.union(&this_bbox)
                        };
                    }
                    if let Some(pb) = proj_pseudo_box.as_deref_mut() {
                        if cnt == 0 {
                            *pb = this_pseudo_box;
                        } else {
                            let current = *pb;
                            let basis = *current.basis();
                            current.union_into(&this_pseudo_box, &basis, pb);
                        }
                    }
                    cnt += 1;
                }
            }
        }
        Ok(())
    }

    /// Whether the parameter curve crosses no discontinuity
    /// (`IsCurveInParamDomainSimple`): the curve must not cross the half plane
    /// `v = 0, u < tolerance` (approximated with `SM_BIG_DOUBLE` limits).
    ///
    /// # Errors
    ///
    /// Those of `SmCurve::HasPlaneCrossings` (the plane intersector); unported callees
    /// of it return [`SolidError::Unported`].
    fn is_curve_in_param_domain_simple(&self, k: &Kernel, param_curve: &Curve) -> Result<bool> {
        // locals
        let uv_scale = Vec2::new(1.0, 1.0);
        let su = Vec3::new(1.0, 0.0, 0.0);
        let sw = Vec3::new(0.0, 0.0, 1.0);
        let plane_point = Vec3::new(0.0, 0.0, 0.0);

        // set 1/2 plane valid intervals - infinite 1/2 planes are approximated by
        // +/- SM_BIG_DOUBLE
        let u_ivl = Extent1d::from_min_max(self.singularity_tol, -BIG_DOUBLE);
        let w_ivl = Extent1d::from_min_max(-BIG_DOUBLE, BIG_DOUBLE);
        let plane_domain =
            Extent2d::from_bounds(w_ivl.min(), u_ivl.min(), w_ivl.max(), u_ivl.max());

        // make and store 1/2 infinite discontinuity plane
        let planes = [Plane::new(plane_point, sw, su, uv_scale, &plane_domain)];

        // check for curve crossing discontinuity planes
        let has_plane_crossings = has_plane_crossings(k, param_curve, &planes)?;
        Ok(!has_plane_crossings)
    }

    /// `MakeExactBSpline1stOutSurface`: the exact first out-space image of `input`
    /// (from in-space when `in_space`, else from parameter space) through the unbend
    /// `volume` (whose kind is `self`), or `None` when it is not one of the analytic
    /// cases. A cylinder about the unbend axis maps to a plane normal to the mid
    /// direction, a plane through the axis to a plane normal to the binormal, and a
    /// plane normal to the axis to a plane normal to the axis. The test samples a
    /// 6 x 6 grid of the natural domain; any sample outside the unbend's domain gives
    /// `None`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the surface or volume services.
    fn make_exact_b_spline_1st_out_surface(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Surface,
    ) -> Result<Option<Surface>> {
        // locals: ParamSpace and InSpace Unbend orientations - Unbend's Neutral plane is
        // perp to the Unbend's MidDirection
        let (param_origin, unbend_origin) = (Vec3::ZERO, volume.unbend_origin());
        let (param_mid_dir, unbend_mid_dir) = (Vec3::X, volume.unbend_mid_dir());
        let (param_axis, unbend_axis) = (Vec3::Z, volume.unbend_axis());
        let (param_binormal, unbend_binormal) = (Vec3::Y, volume.unbend_binormal());
        let unbend_neutral_dist = self.unbend_neutral_dist();

        // locals: making InputSpace either ParamSpace or InSpace
        let (input_origin, input_mid_dir, input_axis, input_binormal) = if in_space {
            (unbend_origin, unbend_mid_dir, unbend_axis, unbend_binormal)
        } else {
            (param_origin, param_mid_dir, param_axis, param_binormal)
        };

        // locals
        let mut input_pt = Vec3::UNDEF;
        let mut out_space_pt = Vec3::UNDEF;
        let mut on_axis_pt = Vec3::UNDEF;

        let approx_tol = approx_tol_3d(k, SmallTopoType::NormalSize);
        let domain = input.natural_uv_domain_with_nurb(k)?;
        let ivl_u = domain.u_interval();
        let ivl_v = domain.v_interval();

        // distances from the sample points to the planes perpendicular to the unbend
        // axes, their ranges and sums
        let mut mid_dir_ang_rad = 0.0;
        let mut axis_plane_range = Extent1d::new();
        let mut mid_dir_plane_range = Extent1d::new();
        let mut binormal_plane_range = Extent1d::new();
        let mut axis_line_range = Extent1d::new();
        let mut mid_dir_ang_rad_range = Extent1d::new();
        let mut axis_plane_sum = 0.0;
        let mut mid_dir_plane_sum = 0.0;
        let mut binormal_plane_sum = 0.0;
        let mut axis_line_sum = 0.0;
        let mut mid_dir_ang_rad_sum = 0.0;
        let mut const_axis_plane = false;
        let mut const_axis_line = false;
        let mut const_mid_dir_ang_rad = false;
        let mut out_space_bbox = PseudoBox::from_basis_intervals(
            [unbend_mid_dir, unbend_binormal, unbend_axis],
            [mid_dir_plane_range, binormal_plane_range, axis_plane_range],
        );

        // See if the InputSurface is perpendicular to any of the Unbend principle axes
        // (parallel to any Unbend principle planes)
        for ii in 0..=SMP_SIZE {
            let u = ivl_u.evaluate(f64::from(ii) / f64::from(SMP_SIZE));
            for jj in 0..=SMP_SIZE {
                let uv = Point2::new(u, ivl_v.evaluate(f64::from(jj) / f64::from(SMP_SIZE)));

                // Surface sample (status ignored)
                if let Some(p) = ignored(input.evaluate_point(k, uv))? {
                    input_pt = p;
                }

                // set one OnAxisOrigin
                if ii == 0 && jj == 0 {
                    on_axis_pt =
                        input_origin + (input_pt - input_origin).dot(input_axis) * input_axis;
                }

                // inputVec measured from on_axis_pt
                let on_axis_vec = input_pt - on_axis_pt;

                // save OutSpace Extents of the corner points
                if (ii == 0 || ii == SMP_SIZE) && (jj == 0 || jj == SMP_SIZE) {
                    // without compounding (status ignored)
                    let mapped = if in_space {
                        volume.map_point(input_pt, false)
                    } else {
                        volume.evaluate_point(input_pt, false)
                    };
                    if let Some(p) = ignored(mapped)? {
                        out_space_pt = p;
                    }
                    out_space_bbox.add_point(out_space_pt - on_axis_pt);
                }

                // no work - sample point not within bend domain
                let is_in = if in_space {
                    volume.is_point_in_in_space_domain(input_pt, true)?.0
                } else {
                    volume.is_point_in_param_domain(input_pt, true)?
                };
                if !is_in {
                    return Ok(None);
                }

                // distances to the planes through the on-axis point, the axis line and the
                // rotation angle from the mid direction
                let mid_dir_plane = unbend_mid_dir.dot(on_axis_vec);
                let binormal_plane = unbend_binormal.dot(on_axis_vec);
                let axis_plane = unbend_axis.dot(on_axis_vec);
                let axis_line =
                    (mid_dir_plane * mid_dir_plane + binormal_plane * binormal_plane).sqrt();
                if let Some(a) = ignored(input_axis.ccw_angle_between(input_mid_dir, on_axis_vec))?
                {
                    mid_dir_ang_rad = a;
                }

                // accumulate the ranges
                mid_dir_plane_range.add_value(mid_dir_plane);
                axis_plane_range.add_value(axis_plane);
                binormal_plane_range.add_value(binormal_plane);
                axis_line_range.add_value(axis_line);
                mid_dir_ang_rad_range.add_value(mid_dir_ang_rad);

                // accumulate the sums of plane distances
                axis_plane_sum += axis_plane;
                mid_dir_plane_sum += mid_dir_plane;
                binormal_plane_sum += binormal_plane;
                axis_line_sum += axis_line;
                mid_dir_ang_rad_sum += mid_dir_ang_rad;

                // remember when the surface is one of the special shapes
                const_axis_plane = axis_plane_range.length() < approx_tol;
                const_axis_line = axis_line_range.length() < approx_tol;
                const_mid_dir_ang_rad = mid_dir_ang_rad_range.length() < EFF_ZERO_RAD;

                // no work - Surface not one of the special case surfaces
                if !const_axis_line && !const_mid_dir_ang_rad && !const_axis_plane {
                    return Ok(None);
                }
            }
        }
        // the sums upstream accumulates but does not use
        let _ = (axis_plane_sum, mid_dir_plane_sum, binormal_plane_sum);
        let _ = (axis_line_sum, mid_dir_ang_rad_sum);

        // find the current input surface normal - it's a plane or a cylinder so sample it
        // once anywhere (statuses ignored)
        let mid_uv = Point2::new(ivl_u.evaluate(0.5), ivl_v.evaluate(0.5));
        let input_surface_pt = ignored(input.evaluate_point(k, mid_uv))?.unwrap_or(Vec3::UNDEF);
        let input_surface_normal =
            ignored(input.evaluate_normal(k, mid_uv, Side::Left, Side::Left))?
                .unwrap_or(Vec3::UNDEF);

        // create NewSurface locals
        let mut positive = true;
        let uv_scale = Vec2::new(1.0, 1.0);
        let mut x_vector = Vec3::UNDEF;
        let mut y_vector = Vec3::UNDEF;
        let mut uv_domain = Extent2d::new();
        let mut on_axis_offset = Vec3::UNDEF;
        let [_, box_v, box_w] = *out_space_bbox.intervals();

        // InputSpace cylinder centered on the Unbend Axis map to OutSpace planes perp to
        // InSpace Unbend MidBend axis
        if const_axis_line {
            // check orientation of surface (positive = SrfNormals pt outwards from UnbendAxis)
            positive = (input_surface_pt - on_axis_pt).dot(input_surface_normal) > 0.0;

            // offset from the OnAxisPt = Radius * UnbendMidDir
            on_axis_offset = axis_line_range.mid() * unbend_mid_dir;

            // UVDomain = BBox3d U (UnbendMidDir) and V (UnbendAxis) extents in OutSpace
            uv_domain.set_u_interval(&box_v);
            uv_domain.set_v_interval(&box_w);

            // NewPlane Axes OutSpace
            x_vector = unbend_binormal;
            y_vector = unbend_axis;
        }

        // InputSpace planes containing Outspace Axis (radiating radially) to Outspace planes
        // perp to InSpace Unbend Binormal axis
        if const_mid_dir_ang_rad {
            // check orientation of surface (positive = SrfNormals pt in CCW direction about
            // UnbendAxis
            let inspace_ang_rad = mid_dir_ang_rad_range.mid();
            positive = (det::cos(inspace_ang_rad) * input_binormal
                - det::sin(inspace_ang_rad) * input_mid_dir)
                .dot(input_surface_normal)
                > 0.0;

            // offset from the OnAxisPt = InspaceAngRad * NeutralDist * UnbendBinormal
            on_axis_offset = (inspace_ang_rad * unbend_neutral_dist) * unbend_binormal;

            // UVDomain extents in OutSpace
            uv_domain.set_u_interval(&axis_line_range);
            uv_domain.set_v_interval(&box_w);

            // NewPlane Axes OutSpace
            x_vector = unbend_mid_dir;
            y_vector = unbend_axis;
        }

        // InputSpace planes perp Unbend Axis to OutSpace planes perp to InSpace Unbend
        // BendAxis axis
        if const_axis_plane {
            // check orientation of surface
            positive = unbend_axis.dot(input_surface_normal) > 0.0;

            // offset from the OnAxisPt = (0,0,0)
            on_axis_offset = Vec3::ZERO;

            // UVDomain = BBox3d U (AxisLineRange) and V (MidDirAngRange*NeutralDist) extents
            // in OutSpace, the radius limits bumped (status ignored)
            let singularity_tol = self.singularity_tol();
            let min_x = if (axis_line_range.min() * 0.8) > (singularity_tol * 1.1) {
                axis_line_range.min() * 0.8
            } else {
                singularity_tol * 1.1
            };
            let _ = uv_domain.set_min_max_coords(
                min_x,
                mid_dir_ang_rad_range.min() * unbend_neutral_dist,
                axis_line_range.max() * 1.2,
                mid_dir_ang_rad_range.max() * unbend_neutral_dist,
            );

            // NewPlane Axes OutSpace
            x_vector = unbend_mid_dir;
            y_vector = unbend_binormal;
        }

        // when positive == FALSE, swap Plane normal
        if !positive {
            core::mem::swap(&mut x_vector, &mut y_vector);
            uv_domain.transpose();
        }

        // create new plane - positive orientation:[SrfNormal = UnbendMidDir X UnbendBinormal]
        Ok(Some(Surface::from(Plane::new(
            on_axis_pt + on_axis_offset,
            x_vector,
            y_vector,
            uv_scale,
            &uv_domain,
        ))))
    }

    /// `MakeExactBSpline1stOutCurve`: the exact first out-space image of `input` (from
    /// in-space when `in_space`, else from parameter space) through the unbend `volume`
    /// (whose kind is `self`), or `None` when it is not one of the analytic cases. A
    /// line parallel to the unbend axis, a circle centred on the axis (in a plane
    /// normal to it) and a line radiating from the axis each map to the line through
    /// the images of its ends. The test samples 12 points of the natural interval; any
    /// sample outside the unbend's domain gives `None`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the curve or volume services.
    fn make_exact_b_spline_1st_out_curve(
        &self,
        k: &Kernel,
        volume: &Volume,
        in_space: bool,
        input: &Curve,
    ) -> Result<Option<Curve>> {
        // locals: ParamSpace and InSpace Unbend orientations - Unbend's Neutral plane is
        // perp to the Unbend's MidDirection
        let (param_origin, unbend_origin) = (Vec3::ZERO, volume.unbend_origin());
        let (param_mid_dir, unbend_mid_dir) = (Vec3::X, volume.unbend_mid_dir());
        let (param_axis, unbend_axis) = (Vec3::Z, volume.unbend_axis());
        let (param_binormal, unbend_binormal) = (Vec3::Y, volume.unbend_binormal());

        // locals: making InputSpace either ParamSpace or InSpace
        let (input_origin, input_mid_dir, input_axis, input_binormal) = if in_space {
            (unbend_origin, unbend_mid_dir, unbend_axis, unbend_binormal)
        } else {
            (param_origin, param_mid_dir, param_axis, param_binormal)
        };

        // locals
        let mut input_first = Vec3::UNDEF;
        let mut input_last = Vec3::UNDEF;
        let mut out_space_first = Vec3::UNDEF;
        let mut out_space_last = Vec3::UNDEF;

        let approx_tol = approx_tol_3d(k, SmallTopoType::NormalSize);
        let ivl = input.natural_interval();
        let mut input_pt = Vec3::UNDEF;
        let mut on_axis_pt = Vec3::UNDEF;

        let mut mid_dir_ang_rad = 0.0;
        let mut axis_plane_range = Extent1d::new();
        let mut mid_dir_plane_range = Extent1d::new();
        let mut binormal_plane_range = Extent1d::new();
        let mut axis_line_range = Extent1d::new();
        let mut mid_dir_ang_rad_range = Extent1d::new();
        let mut const_axis_plane = false;
        let mut const_mid_dir_plane = false;
        let mut const_binormal_plane = false;
        let mut const_axis_line = false;
        let mut const_mid_dir_ang_rad = false;

        // See if the InputCurve is linear and parallel to one of the UnbendAxes
        // (parallel to two UnbendPlanes)
        for ii in 0..=CRV_SMP_SIZE {
            let smp_u = ivl.evaluate(f64::from(ii) / f64::from(CRV_SMP_SIZE));

            // Curve sample (status ignored)
            if let Some(p) = ignored(input.evaluate_point(k, smp_u))? {
                input_pt = p;
            }

            // no work - sample point not within bend domain
            let is_in = if in_space {
                volume.is_point_in_in_space_domain(input_pt, true)?.0
            } else {
                volume.is_point_in_param_domain(input_pt, true)?
            };
            if !is_in {
                return Ok(None);
            }

            // save 1st and last sample pts and pick a point on Axis near line to keep
            // vector sizes small
            if ii == 0 {
                input_first = input_pt;
                let to_orig_vec = input_pt - input_origin;
                on_axis_pt = input_origin + input_axis.dot(to_orig_vec) * input_axis;
            } else if ii == CRV_SMP_SIZE {
                input_last = input_pt;
            }

            // Input vec from SamplePt to OnAxisPt
            let on_axis_vec = input_pt - on_axis_pt;

            // InputSpace distances to planes perp to Unbend axes
            let axis_plane = input_axis.dot(on_axis_vec);
            let mid_dir_plane = input_mid_dir.dot(on_axis_vec);
            let binormal_plane = input_binormal.dot(on_axis_vec);
            let axis_line =
                (mid_dir_plane * mid_dir_plane + binormal_plane * binormal_plane).sqrt();
            // rot angle from sMidDirAxis (status ignored: a failure leaves the previous one)
            if let Some(a) = ignored(input_axis.ccw_angle_between(input_mid_dir, on_axis_vec))? {
                mid_dir_ang_rad = a;
            }

            // accumulate the range of Plane distances
            axis_plane_range.add_value(axis_plane);
            mid_dir_plane_range.add_value(mid_dir_plane);
            binormal_plane_range.add_value(binormal_plane);
            axis_line_range.add_value(axis_line);
            mid_dir_ang_rad_range.add_value(mid_dir_ang_rad);

            // remember when curve is const dist from bend plane
            const_axis_plane = axis_plane_range.length() < approx_tol;
            const_mid_dir_plane = mid_dir_plane_range.length() < approx_tol;
            const_binormal_plane = binormal_plane_range.length() < approx_tol;
            const_axis_line = axis_line_range.length() < approx_tol;
            const_mid_dir_ang_rad = mid_dir_ang_rad_range.length() < EFF_ZERO_RAD;

            // no work - curve not one of the special case curves
            let parallel_to_axis = const_mid_dir_plane && const_binormal_plane; // lines parallel to the Bend Axis
            let centered_on_axis = const_axis_line && const_axis_plane; // circles centered on the Bend Axis
            let radiating = const_mid_dir_ang_rad && const_axis_plane; // lines radiating radially from the Bend Axis
            if !parallel_to_axis && !centered_on_axis && !radiating {
                return Ok(None);
            }
        }

        // OutSpace 1st and Last points, without compounding (statuses ignored)
        let out_point = |p: Point3| {
            if in_space {
                volume.map_point(p, false)
            } else {
                volume.evaluate_point(p, false)
            }
        };
        if let Some(p) = ignored(out_point(input_first))? {
            out_space_first = p;
        }
        if let Some(p) = ignored(out_point(input_last))? {
            out_space_last = p;
        }

        // lines parallel to the Bend Axis             => map to OutSpace lines
        // circles centered on the Bend Axis           => map to OutSpace lines
        // lines radiating radially from the Bend Axis => map to OutSpace lines
        let mut new_curve = None;
        let parallel_to_axis = const_mid_dir_plane && const_binormal_plane;
        let centered_on_axis = const_axis_line && const_axis_plane;
        let radiating = const_mid_dir_ang_rad && const_axis_plane;
        if parallel_to_axis || centered_on_axis || radiating {
            // create the OutSpace Line
            new_curve = Some(Curve::from(Line::from_points(
                out_space_first,
                out_space_last,
                3,
            )));
        }

        // all done
        Ok(new_curve)
    }
}
