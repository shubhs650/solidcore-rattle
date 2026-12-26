// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::live` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::live::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::live::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::super::invalid;
use super::super::AttributeHandle;
use super::super::AttributeStore;
use super::super::Brep;
use super::super::EdgeId;
use super::super::EntityRef;
use super::super::ErrorInfo;
use super::super::FaceId;
use super::super::FilletBody;
use super::super::FilletBrep;
use super::super::FilletCorner;
use super::super::FilletObject;
use super::super::Kernel;
use super::super::Result;
use super::super::SecondBase;
use super::super::SessionObjects;
use super::super::SolidError;
use super::super::SolverObject;
use super::geometry::{InsertionBody, InsertionGeometry, InsertionNotifications, SurfaceBinding};
use super::{
    begin_face_marker, edge_attribute_users, end_face_marker, has_edge_attribute, FaceMarker,
    TargetTopologyChanges,
};
use crate::blend::fillet_executive::p3::{FilletExecutive, TopologyInsertionAccess};
use crate::blend::fillet_geom::p1::{FilletEdgeType, FilletErrorType};
use crate::blend::fillet_geom::p1::{FilletGeomId, FilletSolverId, FilletSurfaceStorage};
use crate::blend::fillet_geom::p4::{IntersectionFaceRole, IntersectionTopologyContext};
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::blend::fillet_solver::p2::SolverErrorObject;
use crate::boolean::topology_intersector::{p1::TopologyIntersector, p3::CurveOnSurfaces};
use crate::geom::{context::Context, object::ObjectRef};
use crate::topology::{brep::p3::topology_ref, edgeuse, BrepId};

pub struct LiveInsertionAccess<'a, 'target> {
    pub objects: &'a mut SessionObjects<'target>,
    pub context: &'a mut Context,
}
impl LiveInsertionAccess<'_, '_> {
    fn with_context<T>(
        &mut self,
        k: &mut Kernel,
        executive: &mut FilletExecutive<FilletObject>,
        body: impl FnOnce(&mut LiveGeometryInsertion<'_>, &mut FilletBrep, &mut Brep) -> Result<T>,
    ) -> Result<T> {
        let Some(FilletObject::Attribute(edge_attribute)) = executive.edge_attribute else {
            return Err(invalid("actual edge attribute missing"));
        };
        self.objects
            .attributes
            .get(edge_attribute)
            .ok_or_else(|| invalid("actual edge attribute not live"))?;
        let intermediate = self
            .objects
            .intermediate
            .as_mut()
            .ok_or_else(|| invalid("actual intermediate body missing"))?;
        let mut context = LiveGeometryInsertion {
            k,
            context: self.context,
            ti: &mut executive.intersector,
            intermediate,
            curves: &mut self.objects.insertion_curves,
            attributes: &mut self.objects.attributes,
            records: &mut self.objects.notification_records,
            solvers: &self.objects.solvers,
            corners: &self.objects.corners,
            solver_order: &executive.solvers,
            corner_order: &executive.corners,
            error: &mut executive.error,
            edge_attribute,
            target_serial: self.objects.target_serial,
            second_base: match self.objects.second_base.as_mut() {
                Some(SecondBase {
                    body,
                    serial,
                    intersector: Some(intersector),
                }) => Some((&mut **body, *serial, intersector)),
                _ => None,
            },
            base_label: FilletBody::Target,
        };
        body(&mut context, &mut self.objects.pseudo, self.objects.target)
    }
}
impl TopologyInsertionAccess<FilletObject> for LiveInsertionAccess<'_, '_> {
    fn insertion_solver_geoms(&self, solver: FilletObject) -> Result<Vec<FilletObject>> {
        let FilletObject::Solver(id) = solver else {
            return Err(invalid("insertion solver is not retained"));
        };
        let solver = self
            .objects
            .solvers
            .get(id.0 as usize)
            .and_then(Option::as_ref)
            .ok_or_else(|| invalid("actual insertion solver absent"))?;
        Ok(solver
            .base()
            .fillet_geoms
            .iter()
            .copied()
            .map(FilletObject::Geometry)
            .collect())
    }
    fn insertion_geom_topology(
        &mut self,
        k: &mut Kernel,
        geom: FilletObject,
        executive: &mut FilletExecutive<FilletObject>,
    ) -> Result<()> {
        let FilletObject::Geometry(g) = geom else {
            return Err(invalid("insertion geometry is not retained"));
        };
        self.with_context(k, executive, |context, pseudo, target| {
            let id = pseudo
                .geom(g)?
                .fillet_solver()
                .ok_or_else(|| invalid("actual geometry solver missing"))?;
            let solvers = context.solvers;
            let solver = solvers
                .get(id.0 as usize)
                .and_then(Option::as_ref)
                .ok_or_else(|| invalid("actual geometry solver absent"))?;
            pseudo.insert_intersection_topology_with_context(g, solver.base(), target, context)
        })
    }
    fn insertion_corner_topology(
        &mut self,
        k: &mut Kernel,
        corner: FilletObject,
        executive: &mut FilletExecutive<FilletObject>,
    ) -> Result<()> {
        let FilletObject::Corner(id) = corner else {
            return Err(invalid("insertion corner is not retained"));
        };
        self.with_context(k, executive, |context, pseudo, target| {
            context.insert_corner(pseudo, target, id)
        })
    }
}
