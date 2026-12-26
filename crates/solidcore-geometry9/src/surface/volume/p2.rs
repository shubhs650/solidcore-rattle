// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The second half of the volume base class `SmVolume`: compound domain checks of
//! lines and boxes, bounding boxes through the orient and next maps, compound point
//! evaluation, the inverse point solvers and the polymorphic database reader.
//!
//! Upstream: `source/SMLib/src/SmVolume.cpp`, `source/SMLib/inc/SmVolume.h`.
//!
//! | Rust                                         | Upstream                                  |
//! |----------------------------------------------|-------------------------------------------|
//! | [`Volume::is_point_in_param_domain`]         | `IsPointInParamDomain`                    |
//! | [`Volume::is_line_in_in_space_domain`]       | `IsLineInInSpaceDomain`                   |
//! | [`Volume::is_box_in_param_domain`]           | `IsBoxInParamDomain`                      |
//! | [`Volume::is_pseudo_box_in_in_space_domain`] | `IsPseudoBoxInInSpaceDomain`              |
//! | [`Volume::evaluate_bounding_box`]            | `EvaluateBoundingBox`                     |
//! | [`Volume::map_pseudo_box`]                   | `MapPseudoBox`                            |
//! | [`Volume::evaluate_point`]                   | `EvaluatePoint`                           |
//! | [`Volume::evaluate_1st_derivatives`]         | `Evaluate1stDerivatives`                  |
//! | [`Volume::inv_evaluate_point`]               | `InvEvaluatePoint`                        |
//! | [`Volume::inv_map_point`]                    | `InvMapPoint`                             |
//! | [`Volume::global_point_solve`]               | `GlobalPointSolve`                        |
//! | [`Volume::has_discontinuities`]              | `HasDiscontinuities`                      |
//! | [`Volume::evaluate_bounding_box_simple`]     | `EvaluateBoundingBoxSimple` (virtual)     |
//! | [`Volume::evaluate_pseudo_box_simple`]       | `EvaluatePseudoBoxSimple`                 |
//! | [`Volume::inv_evaluate_point_simple`]        | `InvEvaluatePointSimple`                  |
//! | [`Volume::global_point_solve_simple`]        | `GlobalPointSolveSimple` (virtual)        |
//! | [`Volume::local_point_solve_simple`]         | `LocalPointSolveSimple` (virtual)         |
//! | [`Volume::read_from_db`]                     | `ReadFromDB` (static, by type)            |
//! | [`Volume::read_base_from_db`]                | `ReadFromDB(SmVolume_TYPE, ..)` (base data of an existing volume) |
//! | [`Volume::write_to_db`]                      | `WriteToDB` of the volume kinds and `SmVolume::WriteToDB` (the base data) |
//!
//! Deviations:
//! - **Out-params** become return values ([`InvPoints`], tuples) or `Option<&mut _>`
//!   outputs where upstream reads the outputs' previous state (the boxes). Upstream's
//!   copies for aliased inputs and outputs are not needed: Rust borrows cannot alias.
//!   On an error the partial outputs upstream may leave are not returned.
//! - **Ignored statuses.** Where upstream ignores a status (`EvaluatePoint` in the
//!   box samplers and gap loops, `Evaluate1stDerivatives` for the box bases, the
//!   steps of `MapPseudoBox`, the nested reads of `ReadFromDB`, ...) the port does
//!   too: the value keeps what it held (a fresh `SmPoint3d` is [`Vec3::UNDEF`]),
//!   except that a failed `EvaluatePoint` of a twist, an unbend or a bend with
//!   next maps leaves that map's own image, which its `Evaluate` override writes
//!   before compounding.
//!   [`SolidError::Unported`] always propagates.
//! - **Undefined behaviour** upstream is [`SolidError::Unsupported`] here, which no
//!   caller ignores: a transform's `EvaluateBoundingBoxSimple` reached without a
//!   parameter pseudo box, a twist's with an unbounded box and no box output (both
//!   dereference null; see their units), and in `ReadFromDB` a top-level or
//!   next-map `SmVolume_TYPE` (null volume), an unreadable map type after a "has
//!   map" flag (uninitialised type), an orient map whose read fails or that is not a
//!   transform (null or mistyped `SmTransform`).
//! - **Solution objects.** The solvers take the volume's handle `this` (any
//!   [`SolutionObject`]); the inverse point maps, which drop the solutions, use a
//!   private handle.
//! - **Recursion.** The next-map chain is walked recursively as upstream (one level
//!   per map; chains are built by the caller). `ReadFromDB` recursion is input
//!   driven and bounded by [`DatabaseReader::enter_nested`] (32 levels); past the
//!   bound the read fails with [`SolidError::InvalidInput`], which the nested reads
//!   whose statuses upstream ignores propagate rather than drop. `WriteToDB` counts
//!   the same levels: a volume or an orient map the reader would read past
//!   [`MAX_READ_NESTING`] is refused with [`SolidError::InvalidInput`].
//! - **Writing what cannot be read.** `ReadFromDB` refuses a plain `SmVolume` and a
//!   B-spline volume, so their records are refused when written, with the reader's
//!   errors: a plain volume is [`SolidError::Unsupported`], a B-spline volume `SM_ERR`.
//!   An orient map is read back as its transform alone, so it is written as a
//!   transform without maps of its own.
//! - **Contexts** and `bCalcGeometric` (unused by the ported simple maps) are dropped.
pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
pub(crate) use ::solidcore_geometry5::surface::volume::p2::*;
pub(crate) use ::solidcore_geometry8::surface::volume::p2::*;
use crate::methods::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::transform::Transform;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::surface::b_spline_volume::BSplineVolume;
use crate::surface::bend_volume::BendVolume;
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;
use crate::topology::database_io::{
    DatabaseReader, DatabaseWriter, FileType, InputStream, MAX_READ_NESTING, NESTING_LIMIT_REASON,
};

use super::p1::{
    Discontinuities3d, EvalOptions, FindPvIntersect, Volume, VolumeKind, BEND_VOLUME_TYPE,
    B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE, VOLUME_TYPE,
};

/// Methods of [`Volume`] that need more than its own crate has.
pub trait VolumeInGeometry9Part2: Sized {
    fn is_line_in_in_space_domain(
        &self,
        k: &Kernel,
        start: Point3,
        end: Point3,
        with_compounding: bool,
    ) -> Result<(bool, Point3, Point3)>;
    fn is_box_in_param_domain(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        with_compounding: bool,
    ) -> Result<bool>;
    fn is_pseudo_box_in_in_space_domain(
        &self,
        k: &Kernel,
        in_space_pseudo_box: &PseudoBox,
        with_compounding: bool,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn evaluate_bounding_box(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        param_pseudo_box: Option<&PseudoBox>,
        out_box: Option<&mut Extent3d>,
        out_pseudo_box: Option<&mut PseudoBox>,
        in_box: Option<&mut Extent3d>,
        in_pseudo_box: Option<&mut PseudoBox>,
        with_compounding: bool,
    ) -> Result<()>;
    fn map_pseudo_box(
        &self,
        k: &Kernel,
        in_space_pseudo_box: &PseudoBox,
        out_box: Option<&mut Extent3d>,
        out_pseudo_box: Option<&mut PseudoBox>,
        with_compounding: bool,
        trim_to_legal_param_space: bool,
    ) -> Result<()>;
    fn evaluate_bounding_box_simple(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        param_pseudo_box: Option<&PseudoBox>,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) -> Result<()>;
    fn inv_evaluate_point(
        &self,
        k: &Kernel,
        out_point: Point3,
        param_guess: Option<Point3>,
        param_domain: Option<&Extent3d>,
        with_compounding: bool,
    ) -> Result<InvPoints>;
    fn inv_map_point(
        &self,
        k: &Kernel,
        out_point: Point3,
        in_guess: Option<Point3>,
        in_domain: Option<&PseudoBox>,
        with_compounding: bool,
    ) -> Result<InvPoints>;
    fn global_point_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        out_point: Point3,
        param_domain: Option<&Extent3d>,
        with_compounding: bool,
        this: O,
    ) -> Result<(bool, SolutionArray<O>)>;
}

impl VolumeInGeometry9Part2 for Volume {
    /// Whether the in-space segment maps through the inverse orient map to a
    /// parameter segment in the domain (`IsLineInInSpaceDomain`), with that
    /// segment's ends.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::is_line_in_param_domain`].
    fn is_line_in_in_space_domain(
        &self,
        k: &Kernel,
        start: Point3,
        end: Point3,
        with_compounding: bool,
    ) -> Result<(bool, Point3, Point3)> {
        // Lines map to lines through the Orient and InvOrient Maps (statuses ignored)
        let (start_param, end_param) = match &self.inv_orient_map {
            Some(inv) => (
                ignored(transform_point(inv, start))?.unwrap_or(Vec3::UNDEF),
                ignored(transform_point(inv, end))?.unwrap_or(Vec3::UNDEF),
            ),
            None => (start, end),
        };
        // pass the check along
        let is_in = self.is_line_in_param_domain(k, start_param, end_param, with_compounding)?;
        Ok((is_in, start_param, end_param))
    }

    /// Whether every edge of the parameter box lies in the domain
    /// (`IsBoxInParamDomain`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::is_line_in_param_domain`].
    fn is_box_in_param_domain(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        with_compounding: bool,
    ) -> Result<bool> {
        // some volumes have internal discontinuities - don't check vertices check edges
        for e in param_box.edges().chunks_exact(2) {
            if let [a, b] = e {
                // when any ParamBoxEdge line is not completely within ParamSpace domain
                if !self.is_line_in_param_domain(k, *a, *b, with_compounding)? {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// Whether every edge of the in-space pseudo box maps into the domain
    /// (`IsPseudoBoxInInSpaceDomain`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::is_line_in_in_space_domain`].
    fn is_pseudo_box_in_in_space_domain(
        &self,
        k: &Kernel,
        in_space_pseudo_box: &PseudoBox,
        with_compounding: bool,
    ) -> Result<bool> {
        for e in in_space_pseudo_box.edges().chunks_exact(2) {
            if let [a, b] = e {
                if !self
                    .is_line_in_in_space_domain(k, *a, *b, with_compounding)?
                    .0
                {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// The in-space and out-space boxes of the parameter box (`EvaluateBoundingBox`):
    /// the requested outputs among `out_box` / `out_pseudo_box` (the last out-space
    /// with `with_compounding`, else the first) and `in_box` / `in_pseudo_box`.
    /// `param_pseudo_box` orients the output pseudo boxes. Nothing happens without an
    /// output.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the box is not in the parameter domain
    /// ([`Volume::is_box_in_param_domain`]); the failures of the simple maps' box
    /// mappings and of [`Volume::map_pseudo_box`].
    #[allow(clippy::too_many_arguments)]
    fn evaluate_bounding_box(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        param_pseudo_box: Option<&PseudoBox>,
        mut out_box: Option<&mut Extent3d>,
        out_pseudo_box: Option<&mut PseudoBox>,
        in_box: Option<&mut Extent3d>,
        in_pseudo_box: Option<&mut PseudoBox>,
        with_compounding: bool,
    ) -> Result<()> {
        // no work - no output requests
        if in_box.is_none()
            && in_pseudo_box.is_none()
            && out_box.is_none()
            && out_pseudo_box.is_none()
        {
            return Ok(());
        }

        // check input - ParamBox must be maintained within Natural ParamDomain
        if !self.is_box_in_param_domain(k, param_box, true)? {
            return Err(SolidError::surface(
                OP_BOX,
                SurfaceFailure::BoxOutsideParamDomain,
            ));
        }

        // when asked for InSpace Boxes
        if in_box.is_some() || in_pseudo_box.is_some() {
            if let Some(orient) = &self.orient_map {
                // project ParamDomain boxes to InSpace boxes through OrientMap()
                simple(orient).evaluate_bounding_box_simple(
                    k,
                    param_box,
                    param_pseudo_box,
                    in_box,
                    in_pseudo_box,
                )?;
            } else {
                // without an OrientMap, ParamSpace == InSpace
                if let Some(b) = in_box {
                    *b = *param_box;
                }
                if let Some(ipb) = in_pseudo_box {
                    Self::param_pseudo_box_in_space(param_box, param_pseudo_box, ipb);
                }
            }
        }

        // when asked for OutSpace boxes with compounding
        if out_box.is_some() || out_pseudo_box.is_some() {
            let mut this_out = PseudoBox::new();

            // project ParamDomain Boxes to ProjectSpace Boxes
            if let Some(orient) = &self.orient_map {
                let mut proj_box = Extent3d::new();
                let mut proj_pseudo_box = PseudoBox::new();
                // map from Param to Proj space
                self.evaluate_bounding_box_simple(
                    k,
                    param_box,
                    param_pseudo_box,
                    Some(&mut proj_box),
                    Some(&mut proj_pseudo_box),
                )?;
                // map from Proj to Out space
                simple(orient).evaluate_bounding_box_simple(
                    k,
                    &proj_box,
                    Some(&proj_pseudo_box),
                    out_box.as_deref_mut(),
                    Some(&mut this_out),
                )?;
            } else {
                // projSpace == OutSpace, map from Param to Out space
                self.evaluate_bounding_box_simple(
                    k,
                    param_box,
                    param_pseudo_box,
                    out_box.as_deref_mut(),
                    Some(&mut this_out),
                )?;
            }

            // when asked - Map 1st OutSpace boxes to last OutSpace
            if let (Some(next), true) = (self.next_map.as_deref(), with_compounding) {
                let first = this_out;
                next.map_pseudo_box(
                    k,
                    &first,
                    out_box,
                    Some(&mut this_out),
                    with_compounding,
                    false,
                )?;
            }

            // set output
            if let Some(o) = out_pseudo_box {
                *o = this_out;
            }
        }
        Ok(())
    }

    /// The out-space boxes of the in-space pseudo box (`MapPseudoBox`): mapped
    /// through the inverse orient map, the simple map and the orient map, then (with
    /// `with_compounding`) through the next maps. With `trim_to_legal_param_space`
    /// the parameter boxes are trimmed to the natural domain; otherwise a box not
    /// mapping inside it is an error. Upstream ignores the steps' statuses.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a box outside the domain (without trimming);
    /// [`SolidError::Unsupported`] for the undefined cases (module docs);
    /// [`SolidError::Unported`] from an unported kind.
    fn map_pseudo_box(
        &self,
        k: &Kernel,
        in_space_pseudo_box: &PseudoBox,
        mut out_box: Option<&mut Extent3d>,
        out_pseudo_box: Option<&mut PseudoBox>,
        with_compounding: bool,
        trim_to_legal_param_space: bool,
    ) -> Result<()> {
        // when asked check input - InSpacePseudoBox must map within Natural ParamDomain
        if !trim_to_legal_param_space
            && !self.is_pseudo_box_in_in_space_domain(k, in_space_pseudo_box, true)?
        {
            return Err(SolidError::surface(
                OP_MAP_BOX,
                SurfaceFailure::PseudoBoxOutsideDomain,
            ));
        }

        let next = self.next_map.as_deref().filter(|_| with_compounding);

        // when asked for compound maps - force a OutSpacePseudoBox to pass along
        let has_this = out_pseudo_box.is_some() || next.is_some();
        let mut this_out = match &out_pseudo_box {
            Some(pb) => **pb,
            None => PseudoBox::new(),
        };

        if let Some(inv) = &self.inv_orient_map {
            let orient = self.orient_map.as_ref().ok_or(SolidError::invalid_input(
                OP_MAP_BOX,
                "inverse orient map without the orient map",
            ))?;
            // intermediate ParamSpace Boxes
            let mut param_box = Extent3d::new();
            let mut param_pseudo_box = PseudoBox::new();

            // map inSpace box to ParamBoxes
            ignore_status(simple(inv).evaluate_pseudo_box_simple(
                in_space_pseudo_box,
                Some(&mut param_box),
                has_this.then_some(&mut param_pseudo_box),
            ))?;

            // when asked - trim ParamBoxes to legal space
            if trim_to_legal_param_space {
                let src = param_box;
                ignore_status(self.trim_param_bounding_box_simple(&src, &mut param_box))?;
            }

            // map ParamBoxes to ProjSpace
            let mut proj_box = Extent3d::new();
            let mut proj_pseudo_box = PseudoBox::new();
            ignore_defined(self.evaluate_bounding_box_simple(
                k,
                &param_box,
                has_this.then_some(&param_pseudo_box),
                Some(&mut proj_box),
                Some(&mut proj_pseudo_box),
            ))?;

            // map ProjBox to OutSpace
            ignore_defined(simple(orient).evaluate_bounding_box_simple(
                k,
                &proj_box,
                Some(&proj_pseudo_box),
                out_box.as_deref_mut(),
                has_this.then_some(&mut this_out),
            ))?;
        } else if trim_to_legal_param_space {
            // no orient map, DomainSpace == ParamSpace and ProjSpace == OutSpace
            let mut param_box = Extent3d::new();
            ignore_status(self.trim_param_bounding_box_simple(
                &Extent3d::from_pseudo_box(in_space_pseudo_box),
                &mut param_box,
            ))?;
            // map trimmed InBoxes to OutBoxes directly
            ignore_defined(self.evaluate_bounding_box_simple(
                k,
                &param_box,
                None,
                out_box.as_deref_mut(),
                has_this.then_some(&mut this_out),
            ))?;
        } else {
            // map InBoxes to OutBoxes directly
            ignore_status(self.evaluate_pseudo_box_simple(
                in_space_pseudo_box,
                out_box.as_deref_mut(),
                has_this.then_some(&mut this_out),
            ))?;
        }

        // when asked for compound maps - pass the call along to next mapping
        if let Some(next) = next {
            let first = this_out;
            ignore_defined(next.map_pseudo_box(
                k,
                &first,
                out_box,
                Some(&mut this_out),
                with_compounding,
                trim_to_legal_param_space,
            ))?;
        }

        if let Some(pb) = out_pseudo_box {
            *pb = this_out;
        }
        Ok(())
    }

    /// The projection-space boxes of the parameter box (`EvaluateBoundingBoxSimple`,
    /// virtual): a transform maps it exactly (sampling the compound map at the
    /// corners for an unaligned pseudo box), a B-spline volume boxes its control
    /// points, a twist sweeps its corners; the base class samples the compound map
    /// (`EvaluatePoint`) at the corners, 5 points per edge and 5 x 5 per face, and
    /// orients the pseudo box by the mapped basis at the box centre.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unsupported`] where upstream dereferences null: a transform
    /// without `param_pseudo_box`, a twist with an unbounded box and no
    /// `proj_box`. The derived classes' failures (see
    /// [`Transform::evaluate_bounding_box_simple`],
    /// [`BSplineVolume::evaluate_bounding_box_simple`],
    /// [`TwistVolume::evaluate_bounding_box_simple`],
    /// [`UnbendVolume::evaluate_bounding_box_simple`]; a bend's analytic box cannot
    /// fail), including [`SolidError::Unported`] from an unbend's edge boxes.
    fn evaluate_bounding_box_simple(
        &self,
        k: &Kernel,
        param_box: &Extent3d,
        param_pseudo_box: Option<&PseudoBox>,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) -> Result<()> {
        let has_out = proj_box.is_some() || proj_pseudo_box.is_some();
        match &self.kind {
            VolumeKind::Transform(_) if has_out && param_pseudo_box.is_none() => {
                return Err(undefined_box(
                    "transform box without a parameter pseudo box (upstream dereferences null)",
                ))
            }
            // Reached through this simple entry point, and through the compound entry
            // points for a twist without an orient map (the component constructor
            // installs one, but a twist read by ReadFromDB with orient flag 0 has
            // none), which hand it a null box output.
            VolumeKind::Twist(_) if has_out && proj_box.is_none() && !param_box.any_bounds() => {
                return Err(undefined_box(
                    "unbounded twist box without a box output (upstream dereferences null)",
                ))
            }
            _ => {}
        }
        match &self.kind {
            VolumeKind::Transform(t) => t.evaluate_bounding_box_simple(
                param_box,
                param_pseudo_box,
                proj_box,
                proj_pseudo_box,
                // `evaluate_point_written` of a transform, with its dropped error kept as
                // the cause (it retries only a twist, an unbend or a bend)
                |p| {
                    self.evaluate_point(p, true).map_err(|e| {
                        if e.is_unported_or_cancelled() {
                            e
                        } else {
                            Failure::new(OP_BOX, SurfaceFailure::CallFailed)
                                .caused_by(e)
                                .into_error()
                        }
                    })
                },
            ),
            VolumeKind::BSpline(b) => b.evaluate_bounding_box_simple(
                param_box,
                param_pseudo_box,
                proj_box,
                proj_pseudo_box,
            ),
            VolumeKind::Twist(t) => {
                t.evaluate_bounding_box_simple(param_box, proj_box, proj_pseudo_box)
            }
            VolumeKind::Unbend(u) => {
                u.evaluate_bounding_box_simple(k, self, param_box, proj_box, proj_pseudo_box)
            }
            VolumeKind::Bend(b) => {
                b.evaluate_bounding_box_simple(param_box, proj_box, proj_pseudo_box);
                Ok(())
            }
            VolumeKind::Base => {
                // no work - no output
                if proj_box.is_none() && proj_pseudo_box.is_none() {
                    return Ok(());
                }
                let mut outs = BoxOuts {
                    proj_box,
                    proj_pseudo_box,
                };
                let mut proj_point = Vec3::UNDEF;
                if let Some(b) = outs.proj_box.as_deref_mut() {
                    b.init();
                }
                if outs.proj_pseudo_box.is_some() {
                    let basis = param_pseudo_box.map(|p| *p.basis());
                    self.orient_sample_pseudo_box(
                        param_box.evaluate(0.5, 0.5, 0.5),
                        basis,
                        &mut proj_point,
                        &mut outs,
                    )?;
                }
                if param_box.is_bounded() {
                    self.sample_box(param_box.corners(), &mut proj_point, &mut outs)?;
                } else {
                    // just return an infinite box
                    outs.set_unbounded();
                }
                Ok(())
            }
        }
    }

    /// The parameter points mapping to the out-space point (`InvEvaluatePoint`):
    /// with `with_compounding` the point is first mapped back through the next maps
    /// ([`Volume::inv_map_point`], from the image of `param_guess` and inside the
    /// image of `param_domain`), then through the inverse orient map and
    /// [`Volume::inv_evaluate_point_simple`]. The gaps are the distances from the
    /// target to the points' images. `success` is `true` on return, as upstream.
    ///
    /// # Errors
    ///
    /// The failures of the inversions; [`SolidError::Unported`] from an unported
    /// kind.
    fn inv_evaluate_point(
        &self,
        k: &Kernel,
        out_point: Point3,
        param_guess: Option<Point3>,
        param_domain: Option<&Extent3d>,
        with_compounding: bool,
    ) -> Result<InvPoints> {
        let mut gaps = Vec::new();
        let mut points = Vec::new();

        // invert all compound maps from last to first with recursion
        let first_out = match self.next_map.as_deref().filter(|_| with_compounding) {
            Some(next) => {
                // map pOptParamDomain to this map outSpace to get Next InSpaceDomain
                let next_in_pseudo_box = match param_domain {
                    Some(d) => {
                        let mut b = Extent3d::new();
                        let mut pb = PseudoBox::new();
                        ignore_defined(self.evaluate_bounding_box(
                            k,
                            d,
                            None,
                            Some(&mut b),
                            Some(&mut pb),
                            None,
                            None,
                            false,
                        ))?;
                        Some(pb)
                    }
                    None => None,
                };
                // map pOptParamGuess to this map 1stOutSpace
                let next_in_guess = match param_guess {
                    Some(g) => Some(
                        self.evaluate_point_written(g, false)?
                            .unwrap_or(Vec3::UNDEF),
                    ),
                    None => None,
                };
                let r = next.inv_map_point(
                    k,
                    out_point,
                    next_in_guess,
                    next_in_pseudo_box.as_ref(),
                    true,
                )?;
                gaps = r.gaps;
                r.points
            }
            None => vec![out_point],
        };

        // map pOutSpace back to ParamSpace
        for p in first_out {
            let proj = match self.orient_inv()? {
                Some(inv) => transform_point(inv, p)?,
                None => p,
            };
            let (_, this_points, this_gaps) =
                self.inv_evaluate_point_simple(proj, param_guess, param_domain)?;
            gaps = this_gaps;
            points.extend(this_points);
        }

        // Get map found rParamPoint back to OutSpace
        let mut out_space = Vec3::UNDEF;
        gaps.resize(points.len(), 0.0);
        for (gap, p) in gaps.iter_mut().zip(&points) {
            if let Some(q) = self.evaluate_point_written(*p, with_compounding)? {
                out_space = q;
            }
            *gap = out_point.distance(out_space);
        }
        Ok(InvPoints {
            success: true,
            points,
            gaps,
        })
    }

    /// The in-space points mapping to the out-space point (`InvMapPoint`): with
    /// `with_compounding` mapped back through the next maps first, then through the
    /// inverse orient map, [`Volume::inv_evaluate_point_simple`] and the orient map.
    /// `in_guess` and `in_domain` (an in-space pseudo box) guide the search.
    /// `success` is `true` on return, as upstream.
    ///
    /// # Errors
    ///
    /// The failures of the inversions; [`SolidError::Unported`] from an unported
    /// kind.
    fn inv_map_point(
        &self,
        k: &Kernel,
        out_point: Point3,
        in_guess: Option<Point3>,
        in_domain: Option<&PseudoBox>,
        with_compounding: bool,
    ) -> Result<InvPoints> {
        let mut gaps = Vec::new();
        let mut in_points = Vec::new();

        // map crOutSpacePoint from LastOutSpace back to 1stOutSpace
        let first_out = match self.next_map.as_deref().filter(|_| with_compounding) {
            Some(next) => {
                let next_in_box = match in_domain {
                    Some(d) => {
                        let mut pb = PseudoBox::new();
                        ignore_defined(self.map_pseudo_box(
                            k,
                            d,
                            None,
                            Some(&mut pb),
                            false,
                            true,
                        ))?;
                        Some(pb)
                    }
                    None => None,
                };
                let next_in_guess = match in_guess {
                    Some(g) => Some(ignored(self.map_point(g, false))?.unwrap_or(Vec3::UNDEF)),
                    None => None,
                };
                let r =
                    next.inv_map_point(k, out_point, next_in_guess, next_in_box.as_ref(), true)?;
                gaps = r.gaps;
                r.points
            }
            None => vec![out_point],
        };

        if let Some(inv) = self.orient_inv()? {
            let orient = self.orient_map.as_ref().ok_or(SolidError::invalid_input(
                OP_INV,
                "inverse orient map without the orient map",
            ))?;
            // Map pOptInSpaceDomain to ParamSpace
            let param_box = match in_domain {
                Some(d) => {
                    let mut b = Extent3d::new();
                    ignore_status(simple(inv).evaluate_pseudo_box_simple(d, Some(&mut b), None))?;
                    let src = b;
                    ignore_status(self.trim_param_bounding_box_simple(&src, &mut b))?;
                    Some(b)
                }
                None => None,
            };
            // map pOptInPointGuess to ParamSpace (status ignored)
            let param_guess = match in_guess {
                Some(g) => Some(ignored(transform_point(inv, g))?.unwrap_or(Vec3::UNDEF)),
                None => None,
            };
            for p in first_out {
                let proj = transform_point(inv, p)?;
                let (_, this_points, this_gaps) =
                    self.inv_evaluate_point_simple(proj, param_guess, param_box.as_ref())?;
                gaps = this_gaps;
                for q in this_points {
                    in_points.push(transform_point(orient, q)?);
                }
            }
        } else {
            let param_box = match in_domain {
                Some(d) => {
                    let mut b = Extent3d::from_pseudo_box(d);
                    let src = b;
                    ignore_status(self.trim_param_bounding_box_simple(&src, &mut b))?;
                    Some(b)
                }
                None => None,
            };
            for p in first_out {
                let (_, this_points, this_gaps) =
                    self.inv_evaluate_point_simple(p, in_guess, param_box.as_ref())?;
                gaps = this_gaps;
                in_points.extend(this_points);
            }
        }

        // map found rInSpacePoints back to OutSpace to calc gaps
        let mut out = Vec3::UNDEF;
        gaps.resize(in_points.len(), 0.0);
        for (gap, p) in gaps.iter_mut().zip(&in_points) {
            if let Some(q) = ignored(self.map_point(*p, with_compounding))? {
                out = q;
            }
            *gap = out_point.distance(out);
        }
        Ok(InvPoints {
            success: true,
            points: in_points,
            gaps,
        })
    }

    /// The parameter-space solutions of the out-space point without a guess
    /// (`GlobalPointSolve`): mapped back through the next maps (inside the image of
    /// `param_domain`) and the inverse orient map, then solved by
    /// [`Volume::global_point_solve_simple`] for each first out-space point. Returns
    /// the last solve's found flag and all solutions (object `this`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the next maps cannot map the point back; the solvers' failures;
    /// [`SolidError::Unported`] from an unported kind.
    fn global_point_solve<O: SolutionObject>(
        &self,
        k: &Kernel,
        out_point: Point3,
        param_domain: Option<&Extent3d>,
        with_compounding: bool,
        this: O,
    ) -> Result<(bool, SolutionArray<O>)> {
        let mut found = false;
        let mut solutions = SolutionArray::new();

        let first_out = match self.next_map.as_deref().filter(|_| with_compounding) {
            Some(next) => {
                // map pOptParamDomain from ParamSpace to 1stOutSpace
                let next_in_pseudo_box = match param_domain {
                    Some(d) => {
                        let mut b = Extent3d::new();
                        let mut pb = PseudoBox::new();
                        ignore_defined(self.evaluate_bounding_box(
                            k,
                            d,
                            None,
                            Some(&mut b),
                            Some(&mut pb),
                            None,
                            None,
                            false,
                        ))?;
                        Some(pb)
                    }
                    None => None,
                };
                let r =
                    next.inv_map_point(k, out_point, None, next_in_pseudo_box.as_ref(), true)?;
                // upstream quits when mapping back to the 1st out-space fails;
                // `inv_map_point` returns `success` true on every `Ok` (as upstream)
                r.points
            }
            None => vec![out_point],
        };

        let mut this_solutions = SolutionArray::new();
        for p in first_out {
            let proj = match self.orient_inv()? {
                Some(inv) => transform_point(inv, p)?,
                None => p,
            };
            found =
                self.global_point_solve_simple(proj, &mut this_solutions, param_domain, this)?;
            solutions.append(&this_solutions);
        }
        Ok((found, solutions))
    }
}
