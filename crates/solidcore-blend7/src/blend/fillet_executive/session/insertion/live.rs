// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::live` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::live::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::live::*;
pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::insertion::live::*;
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
