// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::fillet_executive::p3::ContextMark;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::ExecutionOptions;
use crate::blend::fillet_executive::p3::FilletExecutive;
use crate::blend::fillet_geom::p1::{FilStatus, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_section::section::{GnSectionFsg, OperationScope};
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_standard_solver::p1::{
    BoundaryTrimmingType, FilletLaw, FilletLawKind, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::Point3;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::Surface;

impl<O: ClassObject + SolutionObject + Ord + 'static> FilletExecutive<O> {

    /// Reset the execution switches and per-preparation bookkeeping shared by
    /// native parameter setup and the session's two-offset convenience setup.
    pub fn reset_parameter_state(&mut self) {
        // First set some standard flags.
        self.options = ExecutionOptions {
            piecewise_merge: false,
            topology_insertion: true,
            global_merge: false,
            trimming: true,
            classification: true,
            keep_in_fills: false,
        };
        // the fork's (WR-631): no cliff overflow, no open ends yet
        self.cliff_overflow = false;
        self.end_runs.clear();
        self.continued_cliffs.clear();
        self.open_ends.clear();
        // the fork's (WR-634): no overflow edges yet, no mitred edges (9ba2b12)
        self.overflow_edges.clear();
        self.mitred_edges.clear();
        self.overflow_end_pairs.clear();
        // Not the fork's (WR-665, e418750, clears them here): the fan split points are
        // kept. An earlier preparation's split is still in the body, and this one finds
        // those vertices split already and records nothing, so clearing them would leave
        // `JoinBlendedVertexFans` nothing to join. They are cleared by the join and when
        // the target changes (`set_fillet_parameters`).
    }
}

/// Borrow-free `SmTemporaryRadiusChange` state for concrete target [`Brep`](crate::topology::Brep)
/// callers (`blend::fillet_geom::p2::calc_rail_int_edgeuse_impl`).
#[derive(Debug, Clone)]
pub struct DirectTemporaryRadiusChange {
    saved_bsp: Option<BSplineCurve>,
    start_rad: f64,
    end_rad: f64,
}

impl Default for DirectTemporaryRadiusChange {
    fn default() -> Self {
        Self {
            saved_bsp: None,
            start_rad: -1.0,
            end_rad: -1.0,
        }
    }
}

impl DirectTemporaryRadiusChange {
    /// Construct and run `SmTemporaryRadiusChange::SetUp` (ignoring ordinary statuses
    /// just like the C++ constructor).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `set_up`.
    pub fn new(
        vrfs: Option<&mut crate::blend::fillet_standard_solver::p1::VariableRadiusFs>,
        target: &crate::topology::Brep,
        rail_index: usize,
        side_eu: crate::topology::EdgeuseId,
    ) -> Result<Self> {
        let mut change = Self::default();
        if let Some(vrfs) = vrfs {
            ignored(change.set_up(vrfs, target, rail_index, side_eu))?;
        }
        Ok(change)
    }

    fn set_up(
        &mut self,
        vrfs: &mut crate::blend::fillet_standard_solver::p1::VariableRadiusFs,
        target: &crate::topology::Brep,
        rail_index: usize,
        side_eu: crate::topology::EdgeuseId,
    ) -> Result<()> {
        use crate::topology::{edge, edgeuse};

        self.saved_bsp = None;
        self.start_rad = -1.0;
        self.end_rad = -1.0;

        if !vrfs.offset_radii_can_change()? {
            return Ok(());
        }
        let law = vrfs.fillet_law();
        let is_bspline = matches!(law.kind, FilletLawKind::BSpline { .. });
        if !is_bspline && !matches!(law.kind, FilletLawKind::Linear { .. }) {
            return Ok(());
        }
        let law_orientation = vrfs.fillet_law_orientation();
        let edge_map = law.edge_map;
        let edge_ivl = vrfs.fillet_law_interval();

        let mut at_start = crate::topology::brep_data::UNSURE;
        let eu = vrfs
            .curve_based
            .solver
            .edgeuse(rail_index)?
            .ok_or_else(|| null_defect(RAIL_EDGES))?;
        let e = edgeuse::p1::edge(target, eu)?.ok_or_else(|| null_defect(RAIL_EDGES))?;
        let edge_v1 = edge::start_vertex(target, e)?;
        let edge_v2 = match edge_v1 {
            Some(v1) => edge::other_vertex(target, e, Some(v1))?,
            None => None,
        };

        let side_edge =
            edgeuse::p1::edge(target, side_eu)?.ok_or_else(|| null_defect(RAIL_EDGES))?;
        let side_v1 = edge::start_vertex(target, side_edge)?;
        let side_v2 = match side_v1 {
            Some(v1) => edge::other_vertex(target, side_edge, Some(v1))?,
            None => None,
        };

        if edge_v1 == edge_v2 {
            at_start = 1;
        } else {
            if edge_v1 == side_v1 || edge_v1 == side_v2 {
                at_start = 1;
            }
            if edge_v2 == side_v1 || edge_v2 == side_v2 {
                at_start = 0;
            }
        }

        if law_orientation {
            at_start = i32::from(at_start == 0);
        }

        let law_t = if at_start != 0 {
            edge_map.min()
        } else {
            edge_map.max()
        };
        let unit_ivl = Extent1d::from_min_max(0.0, 1.0);
        if !unit_ivl.is_value_on_boundary(law_t, EFF_ZERO).0 {
            return Ok(());
        }

        if edge_ivl.length() <= 0.0 {
            return Ok(());
        }

        let edge_t = if at_start != 0 {
            edge_ivl.min()
        } else {
            edge_ivl.max()
        };

        let values = law_evaluate(&mut vrfs.law, edge_t, &edge_ivl, false)?;
        let [end_rad, _, _] = values;

        if is_bspline {
            let mut const_bsp = BSplineCurve::create_line_segment(
                3,
                Point3::new(end_rad, 1.0, 0.0),
                Point3::new(end_rad, 2.0, 0.0),
            )?;
            ignored(const_bsp.edit_parameterization(&unit_ivl))?;

            if let FilletLawKind::BSpline {
                law_curve,
                extended_law,
            } = &mut vrfs.law.kind
            {
                self.saved_bsp = Some(core::mem::replace(law_curve, const_bsp));
                *extended_law = None;
            }
        } else if let FilletLawKind::Linear {
            start_radius,
            end_radius,
        } = &mut vrfs.law.kind
        {
            self.start_rad = *start_radius;
            self.end_rad = *end_radius;
            *start_radius = end_rad;
            *end_radius = end_rad;
        }
        Ok(())
    }

    /// Restore the law curve or linear radii (`SmTemporaryRadiusChange::Revert`).
    pub fn revert(
        mut self,
        vrfs: Option<&mut crate::blend::fillet_standard_solver::p1::VariableRadiusFs>,
    ) {
        let Some(vrfs) = vrfs else {
            return;
        };
        if let Some(saved) = self.saved_bsp.take() {
            if let FilletLawKind::BSpline {
                law_curve,
                extended_law,
            } = &mut vrfs.law.kind
            {
                *law_curve = saved;
                *extended_law = None;
            }
        } else if self.start_rad > -EFF_ZERO && self.end_rad > -EFF_ZERO {
            if let FilletLawKind::Linear {
                start_radius,
                end_radius,
            } = &mut vrfs.law.kind
            {
                *start_radius = self.start_rad;
                *end_radius = self.end_rad;
            }
        }
    }
}
