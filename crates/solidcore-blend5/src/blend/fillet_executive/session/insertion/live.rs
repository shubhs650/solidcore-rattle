// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::live` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend4::blend::fillet_executive::session::insertion::live::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::super::{
    invalid, AttributeHandle, AttributeStore, Brep, EdgeId, EntityRef, ErrorInfo, FaceId,
    FilletBody, FilletBrep, FilletCorner, FilletObject, FilletSession, Kernel, Result, SecondBase,
    SessionObjects, SolidError, SolverObject,
};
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
    objects: &'a mut SessionObjects<'target>,
    context: &'a mut Context,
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
impl FilletSession<'_> {
    /// Run component stages under the real native filleting flags. The Boolean
    /// flag is restored on every result; native retains the TI filleting flag.
    /// # Errors
    /// The component's original error, with its mutations retained.
    pub fn with_filleting_context<T>(
        &mut self,
        k: &mut Kernel,
        body: impl FnOnce(&mut Self, &mut Kernel) -> Result<T>,
    ) -> Result<T> {
        let prior = k.context.doing_boolean();
        k.context.set_doing_boolean(true);
        self.executive.intersector.doing_fillets = true;
        let result = body(self, k);
        k.context.set_doing_boolean(prior);
        result
    }
    /// One retained corner's `InsertIntersectionTopology` on the executive's
    /// intersector and the actual bodies, without the fillet B-rep edge map
    /// (`DoPiecewiseMerge` inserts each corner this way before relating its surfaces).
    /// # Errors
    /// Original corner insertion errors or a genuine missing live capability.
    pub(in crate::blend::fillet_executive::session) fn insert_corner_topology(
        &mut self,
        k: &mut Kernel,
        corner: FilletObject,
    ) -> Result<()> {
        Context::with_notification_context(k, |k, context| {
            LiveInsertionAccess {
                objects: &mut self.objects,
                context,
            }
            .insertion_corner_topology(k, corner, &mut self.executive)
        })?
    }
    /// One retained geometry's `InsertIntersectionTopology` on the executive's
    /// intersector and the actual bodies, without the fillet B-rep edge map
    /// (`DoSurfaceFilleting` inserts each geometry with a fillet surface this way).
    /// # Errors
    /// Original geometry insertion errors or a genuine missing live capability.
    pub(in crate::blend::fillet_executive::session) fn insert_geometry_topology(
        &mut self,
        k: &mut Kernel,
        geom: FilletObject,
    ) -> Result<()> {
        Context::with_notification_context(k, |k, context| {
            LiveInsertionAccess {
                objects: &mut self.objects,
                context,
            }
            .insertion_geom_topology(k, geom, &mut self.executive)
        })?
    }
    /// Insert all retained geometry and corner topology through the shared native
    /// order. Target editing is restored on every result.
    /// # Errors
    /// Original mapping/insertion errors or a genuine missing live capability.
    pub fn insert_fillet_intersection_topology(&mut self, k: &mut Kernel) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::session::insert_intersection_topology");
        let editing = self.objects.target.editing_enabled();
        self.objects.target.set_editing_enabled(true);
        let result = (|| {
            self.executive
                .intersector
                .set_primary_brep(Some(FilletObject::Body(FilletBody::Target)));
            self.executive
                .intersector
                .set_other_brep(Some(FilletObject::IntermediateBrep));
            self.set_fillet_brep_edge_map(k)?;
            Context::with_notification_context(k, |k, context| {
                self.executive.insert_intersection_topology(
                    k,
                    &mut LiveInsertionAccess {
                        objects: &mut self.objects,
                        context,
                    },
                )
            })?
        })();
        self.objects.target.set_editing_enabled(editing);
        result
    }
}
