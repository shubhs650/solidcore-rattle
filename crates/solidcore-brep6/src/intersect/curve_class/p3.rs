// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry6::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry7::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry8::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_geometry9::intersect::curve_class::p3::*;
pub(crate) use ::solidcore_brep1::intersect::curve_class::p3::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{ignore_status, EntityRef, Result, SolidError};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{
    are_parallel, are_same, are_same_to_tol, eff_zero_param, eff_zero_sq, is_zero_to_tol,
    scaled_zero_of_curve, scaled_zero_sqrt_of, xsect_tol_3d_from_zones, ScaledZero,
};
use crate::intersect::curve_class::p1::{
    object_dimension, src_zone_tol_3d_of, xsect_tol_2d_or_3d_for_classify_pair,
    CurveClassification, CurveInterval, IntervalPosition,
};
use crate::intersect::curve_class::p5::contained_mid;
use crate::intersect::curve_class::p6::{Imprint, MergeIntervalBrep, Mutable, ReadOnly};
use crate::intersect::curve_class::p7::{edge_of, vertex_of, CoincidentMaybe};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::{edge as topo_edge, vertex as topo_vertex, VertexId};

use super::p1::{missing_defect, EDGE_NO_VERTEX, PC_NO_OBJECT};
use crate::error::intersect::IntersectFailure;

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep6Part2<O: ClassObject + 'static>: Sized {
    fn insert_point_class_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        point_class: &PointClassification<O>,
        curve_param: f64,
        last_curve_param: f64,
        force_insertion: bool,
    ) -> Result<bool>;
    fn merge_point_class_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        index: usize,
        opt_new_edges: Option<&mut Vec<O>>,
        opt_new_vertices: Option<&mut Vec<O>>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> CurveClassificationInBrep6Part2<O> for CurveClassification<O> {
    /// [`CurveClassification::insert_point_class`] moving the vertex of a boundary
    /// classification a merged surf/surf/surf point propagates to
    /// (`SmVertex::SetPoint` of `Combine`) in the B-rep a [`MergeIntervalBrep`] hands
    /// out.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::insert_point_class`], without the deferral of
    /// the move; [`SolidError::InvalidInput`] for a vertex the adapter cannot resolve
    /// mutably.
    fn insert_point_class_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        point_class: &PointClassification<O>,
        curve_param: f64,
        last_curve_param: f64,
        force_insertion: bool,
    ) -> Result<bool> {
        self.insert_point_class_in(
            &mut Mutable { k, g: geometry },
            point_class,
            curve_param,
            last_curve_param,
            force_insertion,
        )
    }

    /// [`CurveClassification::merge_point_class`] editing the B-rep behind the
    /// classification object through a [`MergeIntervalBrep`]
    /// ([`PointClassification::merge_into_brep`]): the region, face, edge or vertex
    /// the point classifies to gets (or is) the vertex.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::merge_point_class`], without the deferral of the
    /// edit; [`SolidError::InvalidInput`] for an object the adapter cannot resolve
    /// mutably.
    fn merge_point_class_mut(
        &mut self,
        k: &mut Kernel,
        geometry: &mut impl MergeIntervalBrep<O>,
        index: usize,
        opt_new_edges: Option<&mut Vec<O>>,
        opt_new_vertices: Option<&mut Vec<O>>,
    ) -> Result<()> {
        self.merge_point_class_in(
            &mut Mutable { k, g: geometry },
            index,
            opt_new_edges,
            opt_new_vertices,
        )
    }
}
