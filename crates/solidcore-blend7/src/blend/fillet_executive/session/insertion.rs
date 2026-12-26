// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::*;
pub(crate) use ::solidcore_blend6::blend::fillet_executive::session::insertion::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub(crate) mod corner {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::corner::*;
    pub(crate) use ::solidcore_blend4::blend::fillet_executive::session::insertion::corner::*;
}
pub(crate) mod geometry {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::session::insertion::geometry::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::insertion::geometry::*;
}
pub mod live;

use super::{
    invalid, Attribute, AttributeHandle, AttributeStore, Behavior, Brep, EdgeId, EntityRef,
    ErrorInfo, FaceId, FilletBody, FilletBrep, FilletCorner, FilletObject, FilletSession, Kernel,
    Result, SolverObject,
};
use crate::blend::fillet_executive::topology_changes::TopologyChangesAccess;
use crate::blend::fillet_geom::p1::{FaceDomains, SplitHints};
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::geom::attribute::ObjectKey;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;

impl FilletSession<'_> {
    /// Run an insertion component with the retained intersector and actual edit stores.
    /// The real Context lease is restored after success or failure.
    /// # Errors
    /// Missing actual insertion state or the original component error.
    pub fn with_insertion_geometry<T>(
        &mut self,
        k: &mut Kernel,
        operation: impl FnOnce(
            &mut Kernel,
            &mut TopologyIntersector<FilletObject>,
            &mut geometry::InsertionGeometry<'_>,
        ) -> Result<T>,
    ) -> Result<T> {
        let state = self.insertion_state()?;
        crate::geom::context::Context::with_notification_context(k, |k, context| {
            let mut geometry =
                geometry::InsertionGeometry::new(state.target, state.pseudo, state.intermediate)?
                    .with_notifications(
                    state.curves,
                    geometry::InsertionNotifications {
                        records: state.notification_records,
                        attributes: state.attributes,
                        context,
                    },
                )?;
            operation(k, state.intersector, &mut geometry)
        })?
    }

    /// Lend the actual stores after intermediate construction for insertion.
    /// No topology is changed and no intersector is copied or reinitialized.
    /// # Errors
    /// Missing intermediate body or actual edge-attribute lifecycle state.
    pub fn insertion_state(&mut self) -> Result<InsertionState<'_>> {
        let Some(FilletObject::Attribute(edge_attribute)) = self.executive.edge_attribute else {
            return Err(invalid("insertion edge attribute is not retained"));
        };
        self.objects
            .attributes
            .get(edge_attribute)
            .ok_or_else(|| invalid("insertion edge attribute is not live"))?;
        let intermediate = self
            .objects
            .intermediate
            .as_mut()
            .ok_or_else(|| invalid("intermediate body is not allocated"))?;
        Ok(InsertionState {
            intersector: &mut self.executive.intersector,
            curves: &mut self.objects.insertion_curves,
            edge_attribute,
            attributes: &mut self.objects.attributes,
            notification_records: &mut self.objects.notification_records,
            pseudo: &mut self.objects.pseudo,
            target: self.objects.target,
            intermediate,
            solvers: &self.objects.solvers,
            corners: &self.objects.corners,
            solver_order: &self.executive.solvers,
            corner_order: &self.executive.corners,
            error: &mut self.executive.error,
            target_serial: self.objects.target_serial,
        })
    }
}
