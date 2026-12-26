// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::proto` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::proto_topology::p1::proto::*;
pub(crate) use ::solidcore_brep4::topology::proto_topology::p1::proto::*;
pub(crate) use ::solidcore_brep5::topology::proto_topology::p1::proto::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::Curve;
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{within_coincidence_tol, xsect_tol3d, zone_tol3d, GAP_REMEASURE_ULPS};
use crate::intersect::curve_class::{src_zone_tol_3d_of, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::face_normal_at_uv;
use crate::query::face::p2 as face_p2;
use crate::surface::surface::Surface;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2_topology;
use crate::topology::proto_topology::p2::EXACT_TOL_FACTOR;
use crate::topology::topology as topo;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, FaceId, VertexId};

use crate::curve::curve::p1::GlobalPointSolveOptions;

use crate::error::topology::TopologyFailure;

/// Mutable access to the curves behind handles, for the edits of an
/// [`EdgeDefinition`]'s curves (reversal, reparameterisation).
pub trait ProtoGeometry<O>: ClassGeometry<O> {
    /// The curve of a [`ClassObjectKind::Curve`] handle.
    fn curve_mut(&mut self, o: O) -> Option<&mut Curve>;
}

/// Methods of [`EdgeDefinition`] that need more than its own crate has.
pub trait EdgeDefinitionInBrep6<O: ClassObject + 'static>: Sized {
    fn reverse_orientation(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
    ) -> Result<()>;
    fn set_xsect_interval_min_max(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
        min: f64,
        max: f64,
    ) -> Result<()>;
    fn reparameterize(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
        new_domain: &Extent1d,
        reverse: bool,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> EdgeDefinitionInBrep6<O> for EdgeDefinition<O> {
    /// Reverses the parameterisation of the 3d and UV curves, each updating the
    /// interval in turn (`ReverseOrientation`).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::reverse_parameterization`] (the first failure stops);
    /// [`SolidError::InvalidInput`] for an unknown curve handle.
    fn reverse_orientation(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
    ) -> Result<()> {
        for c in [
            self.xsect_curve_3d,
            self.xsect_uv_curve1,
            self.xsect_uv_curve2,
        ]
        .into_iter()
        .flatten()
        {
            let curve = geometry
                .curve_mut(c)
                .ok_or(dangling("curve handle is unknown"))?;
            self.xsect_interval = curve.reverse_parameterization(k, &self.xsect_interval)?;
        }
        Ok(())
    }

    /// Sets the interval from two values, reversing the curves first when
    /// `min > max` (`SetXSectInterval(double, double)`; the reversal's status is
    /// ignored).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the reversal.
    fn set_xsect_interval_min_max(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
        min: f64,
        max: f64,
    ) -> Result<()> {
        // fork bcc6f01: returns the reversal's and the interval's statuses
        if min <= max {
            self.xsect_interval.set_min_max(min, max)?;
        } else {
            self.reverse_orientation(k, geometry)?;
            self.xsect_interval.set_min_max(max, min)?;
        }
        Ok(())
    }

    /// Reparameterises the curves to `new_domain`, reversing them first when asked
    /// (`Reparameterize`; the reversal's status is ignored). Nothing is edited when
    /// the domain is already the interval (to the scaled zero).
    ///
    /// # Errors
    ///
    /// Those of [`Curve::edit_parameterization`]; [`SolidError::InvalidInput`]
    /// without a 3d curve.
    fn reparameterize(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ProtoGeometry<O>,
        new_domain: &Extent1d,
        reverse: bool,
    ) -> Result<()> {
        if reverse {
            self.reverse_orientation(k, geometry)?;
        }

        if new_domain.are_same(&self.xsect_interval) {
            return Ok(());
        }

        self.xsect_interval = *new_domain;

        let c3 = self
            .xsect_curve_3d
            .and_then(|c| geometry.curve_mut(c))
            .ok_or(dangling("curve handle is null or unknown"))?;
        c3.edit_parameterization(k, new_domain)?;

        for c in [self.xsect_uv_curve1, self.xsect_uv_curve2]
            .into_iter()
            .flatten()
        {
            geometry
                .curve_mut(c)
                .ok_or(dangling("curve handle is unknown"))?
                .edit_parameterization(k, new_domain)?;
        }
        Ok(())
    }
}

/// Methods of [`ProtoTopologyManager`] that need more than its own crate has.
pub trait ProtoTopologyManagerInBrep6<O: ClassObject + 'static>: Sized {
    fn combine_proto_vertices_with_incidence(
        &mut self,
        k: &Kernel,
        geometry: &impl super::super::p2::ProtoBrep<O>,
    ) -> Result<()>;
}

impl<O: ClassObject + 'static> ProtoTopologyManagerInBrep6<O> for ProtoTopologyManager<O> {
    /// Coalesces reachable events whose native vertex/face incidences are compatible.
    fn combine_proto_vertices_with_incidence(
        &mut self,
        k: &Kernel,
        geometry: &impl super::super::p2::ProtoBrep<O>,
    ) -> Result<()> {
        self.combine_proto_vertices_if(k, |this, of, id| {
            for &def in this.pv(Some(of))?.vertex_definitions() {
                let def = this.vd(def)?;
                if this.proto_vertex_incidence_conflicts(
                    k,
                    geometry,
                    id,
                    [def.brep_point_classif(1), def.brep_point_classif(2)],
                )? {
                    return Ok(false);
                }
            }
            Ok(true)
        })
    }
}
