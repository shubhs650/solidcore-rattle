// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_constructor` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::topology::brep_constructor::*;
pub(crate) use ::solidcore_geometry10::topology::brep_constructor::*;
pub(crate) use ::solidcore_brep4::topology::brep_constructor::*;
use crate::methods::*;

use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::topology::{ConstructorPart, TopologyFailure};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::geom::vector2d::Point2;
use crate::heal::stitch::p1::{DefaultStitchCallback, Stitch};
use crate::heal::stitch::p2::MinGapRequest;
use crate::kernel::Kernel;
use crate::math::{Point3, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3;
use crate::topology::edge::{self, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p4 as face4;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::shell::{self, ShellType};
use crate::topology::{
    face, Brep, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse, FaceuseId,
    Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId, Vertex,
    VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

/// Methods of [`BrepConstructor`] that need more than its own crate has.
pub trait BrepConstructorInBrep6: Sized {
    fn end_shell(&mut self, k: &mut Kernel, stitch_shell: bool) -> Result<()>;
}

impl BrepConstructorInBrep6 for BrepConstructor {
    /// `EndShell`: ends the shell; with `stitch_shell` first stitches the vertices and
    /// edges of its faces (`SmStitch` at the B-rep tolerance, no region nesting,
    /// validating).
    ///
    /// # Errors
    ///
    /// `SM_ERR` without open shell or while a face is open; those of the stitching.
    fn end_shell(&mut self, k: &mut Kernel, stitch_shell: bool) -> Result<()> {
        let Some(outer) = self.outer_shell else {
            return Err(not_open("EndShell", ConstructorPart::Shell));
        };
        if self.face.is_some() {
            return Err(still_open("EndShell", ConstructorPart::Face));
        }

        if stitch_shell {
            let b = open(&mut self.brep, "EndShell: no B-rep")?;
            validate_pointers(k, b)?;
            let mut shell_edges: Vec<EdgeId> = Vec::new();
            let mut shell_vertices: Vec<VertexId> = Vec::new();
            for fu in b.shell(outer)?.get_faceuses()? {
                let f = b
                    .faceuse(fu)?
                    .face
                    .ok_or_else(|| null("face use without face"))?;
                shell_edges.extend(face4::edges(b, f, None, false, None)?);
                shell_vertices.extend(face4::vertices(b, f, None, false, None)?);
            }
            let mut callback = DefaultStitchCallback;
            let tol = b.tolerance();
            let mut stitch = Stitch::new(&mut callback, tol, false, true);
            stitch.do_stitching(
                k,
                b,
                Some(&shell_vertices),
                Some(&shell_edges),
                MinGapRequest::default(),
            )?;
        }

        self.outer_shell = None;
        self.inner_shell = None;
        Ok(())
    }
}
