// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::draft::definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::offset::draft::definition::*;
pub(crate) use ::solidcore_geometry6::offset::draft::definition::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::as_b_spline;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{above, distance, unit, unit_error};
use crate::geom::tol::are_same;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::ControlPointForm;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::offset_bound;
use crate::surface::cone::Cone;
use crate::surface::implicit::{lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::{Result, SolidError};

/// Methods of [`DraftDefinition`] that need more than its own crate has.
pub trait DraftDefinitionInGeometry8: Sized {
    fn create(k: &Kernel, source: &Surface, outward: bool, draft: Draft) -> Result<Self>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
}

impl DraftDefinitionInGeometry8 for DraftDefinition {
    /// A definition on a copy of `source`.
    ///
    /// # Errors
    ///
    /// Those of copying the surface.
    fn create(k: &Kernel, source: &Surface, outward: bool, draft: Draft) -> Result<Self> {
        let mut s = source.copy(k)?;
        s.clear_definition();
        let bound = match s.kind_with_nurb(k)? {
            SurfaceKind::Plane(_) | SurfaceKind::Cone(_) => 0.0,
            _ => wall_target(k),
        };
        Ok(Self {
            source: Box::new(s),
            outward,
            draft,
            bound,
        })
    }

    /// Moves the definition with its net (`Transform`): the source surface, the neutral
    /// plane and the pull by the same motion, the angle kept.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a scale that is not uniform and positive (a draft is not kept
    /// under it); those of the source's transform.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let mut factor = 1.0;
        if let Some(sc) = scale {
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
            if !are_same(sc.x, sc.y) || !are_same(sc.x, sc.z) || !(sc.x > EFF_ZERO) {
                return Err(SolidError::invalid_input(
                    "offset::draft::DraftDefinition::transform",
                    "a draft moves rigidly or by a uniform scale",
                ));
            }
            factor = sc.x;
        }
        let draft = self.draft.moved(rotate_n_move, factor)?;
        self.source
            .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
        self.draft = draft;
        Ok(())
    }
}
