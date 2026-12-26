// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::volume::p2::*;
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

/// A simple transform volume (the orient maps are simple `SmTransform`s).
pub const fn simple(t: &Transform) -> Volume {
    Volume::new(VolumeKind::Transform(*t))
}

/// `EvaluatePointSimple` of a simple transform.
pub fn transform_point(t: &Transform, p: Point3) -> Result<Point3> {
    simple(t).evaluate_point_simple(p)
}

impl Volume {
    // ---- domains --------------------------------------------------------------------

    /// Whether the parameter point lies in the natural parameter domain and, with
    /// `with_compounding`, its image in every next map's domain
    /// (`IsPointInParamDomain`). Upstream maps the point with the compounding
    /// `EvaluatePoint` (to the last out-space) before asking the next map; kept.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    pub fn is_point_in_param_domain(
        &self,
        param_point: Point3,
        with_compounding: bool,
    ) -> Result<bool> {
        // pass the call along
        let mut is_in = self.is_point_in_param_domain_simple(param_point)?;

        // when asked - check compounded volumes as well
        if let (true, true, Some(next)) = (is_in, with_compounding, self.next_map.as_deref()) {
            // map crParamPoint to 1stOutSpace (status ignored)
            let next_in_space_point = self
                .evaluate_point_written(param_point, true)?
                .unwrap_or(Vec3::UNDEF);
            // Check the NextInSpacePoint
            is_in &= next
                .is_point_in_in_space_domain(next_in_space_point, true)?
                .0;
        }
        Ok(is_in)
    }

    /// The in-space pseudo box of `param_box` without an orient map (the branch of
    /// `EvaluateBoundingBox` building `pInSpacePseudoBox`).
    pub fn param_pseudo_box_in_space(
        param_box: &Extent3d,
        param_pseudo_box: Option<&PseudoBox>,
        ipb: &mut PseudoBox,
    ) {
        let Some(ppb) = param_pseudo_box else {
            // let pInSpacePseudoBox = crParamBox
            ipb.init_basis();
            ipb.set_intervals(
                param_box.u_interval(),
                param_box.v_interval(),
                param_box.w_interval(),
            );
            return;
        };
        // let pInSpacePseudoBox = pOptParamPseudoBox (for orientation)
        *ipb = *ppb;

        if param_box.is_bounded() {
            // add ParamDomain Corners to PseudoBox
            for (i, j, k) in [
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 1.0),
                (0.0, 1.0, 0.0),
                (0.0, 1.0, 1.0),
                (1.0, 0.0, 0.0),
                (1.0, 0.0, 1.0),
                (1.0, 1.0, 0.0),
                (1.0, 1.0, 1.0),
            ] {
                ipb.add_point(param_box.evaluate(i, j, k));
            }
            return;
        }

        // Unbounded paramDomains - set PseudoBox intervals to unbounded
        match ipb.is_axis_aligned() {
            None => ipb.set_unbounded(),
            Some(axis_map) => {
                // Set the intervals directly from the BBox intervals (allows
                // partially unbounded boxes)
                for m in axis_map {
                    let lx = (m.unsigned_abs() as usize).wrapping_sub(1);
                    let length = ipb.basis_vector(lx).map_or(0.0, Vec3::length);
                    // don't scale here because of infinite values
                    let mut ivl =
                        Extent1d::from_min_max(param_box.min_at(lx), param_box.max_at(lx));
                    ivl.scale(length);
                    // lx is in 0..3 for an aligned box
                    let _ = ipb.set_interval(lx, ivl);
                }
            }
        }
    }

    /// The projection-space boxes of the parameter pseudo box
    /// (`EvaluatePseudoBoxSimple`, not overridden): the base sampler of
    /// [`Volume::evaluate_bounding_box_simple`] over the pseudo box, its basis mapped
    /// to orient the output pseudo box.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind (the statuses of the
    /// evaluations are ignored).
    pub fn evaluate_pseudo_box_simple(
        &self,
        param_pseudo_box: &PseudoBox,
        proj_box: Option<&mut Extent3d>,
        proj_pseudo_box: Option<&mut PseudoBox>,
    ) -> Result<()> {
        // no work - no output
        if proj_box.is_none() && proj_pseudo_box.is_none() {
            return Ok(());
        }
        let mut outs = BoxOuts {
            proj_box,
            proj_pseudo_box,
        };
        let mut proj_point = Vec3::UNDEF;
        let centre = param_pseudo_box.evaluate(0.5, 0.5, 0.5);
        if let Some(b) = outs.proj_box.as_deref_mut() {
            b.init();
        }
        if outs.proj_pseudo_box.is_some() {
            self.orient_sample_pseudo_box(
                centre,
                Some(*param_pseudo_box.basis()),
                &mut proj_point,
                &mut outs,
            )?;
        }
        if param_pseudo_box.is_bounded() {
            self.sample_box(param_pseudo_box.corners(), &mut proj_point, &mut outs)?;
        } else {
            outs.set_unbounded();
        }
        Ok(())
    }

    /// Orients the output pseudo box of the samplers: the parameter `basis` (else
    /// the axes) mapped by the compound first partials at `centre`, unitized, and
    /// "inside out" intervals.
    pub fn orient_sample_pseudo_box(
        &self,
        centre: Point3,
        basis: Option<[Vec3; 3]>,
        proj_point: &mut Point3,
        outs: &mut BoxOuts<'_>,
    ) -> Result<()> {
        let [bx, by, bz] = basis.unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
        // map ParamSpace basis vectors to ProjectSpace (status ignored)
        let (mut dx, mut dy, mut dz) = (Vec3::UNDEF, Vec3::UNDEF, Vec3::UNDEF);
        if let Some([p, du, dv, dw]) =
            ignored(self.evaluate_1st_derivatives(centre, [true; 3], true, true))?
        {
            *proj_point = p;
            (dx, dy, dz) = (du, dv, dw);
        }
        // unitize the projected directions
        let proj_dx = project_basis(bx, dx, dy, dz).unitize_or_z();
        let proj_dy = project_basis(by, dx, dy, dz).unitize_or_z();
        let proj_dz = project_basis(bz, dx, dy, dz).unitize_or_z();
        if let Some(pb) = outs.proj_pseudo_box.as_deref_mut() {
            // upstream ignores the status
            let _ = pb.set_basis(proj_dx, proj_dy, proj_dz);
            pb.init();
        }
        Ok(())
    }

    /// Adds the compound images of the corners, edge samples and face samples of
    /// the box with `corners` (order `000 010 100 110 001 011 101 111` for an
    /// [`Extent3d`]) to the outputs.
    pub fn sample_box(
        &self,
        corners: [Point3; 8],
        proj_point: &mut Point3,
        outs: &mut BoxOuts<'_>,
    ) -> Result<()> {
        let inc = 1.0 / (SAMPLE_COUNT as f64 + 1.0);
        let corner = |i: usize| corners.get(i).copied().unwrap_or(Vec3::UNDEF);
        let mut add = |p: Point3, proj_point: &mut Point3| -> Result<()> {
            // map the sample to ProjectSpace (status ignored)
            if let Some(q) = self.evaluate_point_written(p, true)? {
                *proj_point = q;
            }
            outs.add(*proj_point);
            Ok(())
        };

        // corners
        for c in corners {
            add(c, proj_point)?;
        }

        // Edges
        for (i0, i1) in SAMPLE_EDGES {
            let mut a = inc;
            for _ in 0..SAMPLE_COUNT {
                add(blend(a, corner(i0), corner(i1)), proj_point)?;
                a += inc;
            }
        }

        // faces
        for [i0, i1, j0, j1] in SAMPLE_FACES {
            let mut a = inc;
            for _ in 0..SAMPLE_COUNT {
                let pi = blend(a, corner(i0), corner(i1));
                let pj = blend(a, corner(j0), corner(j1));
                let mut b = inc;
                for _ in 0..SAMPLE_COUNT {
                    add(blend(b, pi, pj), proj_point)?;
                    b += inc;
                }
                a += inc;
            }
        }
        Ok(())
    }

    // ---- compound evaluation --------------------------------------------------------

    /// The out-space image of the parameter point (`EvaluatePoint`): position only,
    /// through the next maps with `with_compounding`.
    ///
    /// # Errors
    ///
    /// Those of [`Volume::evaluate`].
    pub fn evaluate_point(&self, param_point: Point3, with_compounding: bool) -> Result<Point3> {
        let opts = EvalOptions {
            with_compounding,
            ..EvalOptions::default()
        };
        let d = self.evaluate(param_point, 0, &opts)?;
        d.first()
            .copied()
            .ok_or(SolidError::invalid_input(OP_INV, "empty evaluation"))
    }

    /// The point `EvaluatePoint` writes when its caller ignores the status: the image
    /// on success; on failure nothing (`None`), except that a twist's, an unbend's or a
    /// bend's `Evaluate` override writes its own (first out-space) image before its next map
    /// fails.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from an unported kind.
    pub fn evaluate_point_written(
        &self,
        param_point: Point3,
        with_compounding: bool,
    ) -> Result<Option<Point3>> {
        match self.evaluate_point(param_point, with_compounding) {
            Ok(q) => Ok(Some(q)),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => match self.kind {
                VolumeKind::Twist(_) | VolumeKind::Unbend(_) | VolumeKind::Bend(_)
                    if with_compounding && self.next_map.is_some() =>
                {
                    ignored(self.evaluate_point(param_point, false))
                }
                _ => Ok(None),
            },
        }
    }

    /// Out-space position and first partials `[P, Du, Dv, Dw]` of the parameter
    /// point (`Evaluate1stDerivatives`).
    ///
    /// # Errors
    ///
    /// Those of [`Volume::evaluate`].
    pub fn evaluate_1st_derivatives(
        &self,
        param_point: Point3,
        from_left: [bool; 3],
        non_zero_tangents: bool,
        with_compounding: bool,
    ) -> Result<[Vec3; 4]> {
        let opts = EvalOptions {
            from_left,
            non_zero_tangents,
            do_zero_sampling: true,
            with_compounding,
        };
        // sMat[2][2][2]
        let m = self.evaluate(param_point, 1, &opts)?;
        let at = |i: usize| {
            m.get(i)
                .copied()
                .ok_or(SolidError::invalid_input(OP_INV, "evaluation too short"))
        };
        Ok([at(0)?, at(4)?, at(2)?, at(1)?])
    }

    /// The parameter points mapping to the projection-space point
    /// (`InvEvaluatePointSimple`): [`Volume::local_point_solve_simple`] from the
    /// guess, else (or when that fails) [`Volume::global_point_solve_simple`].
    /// Returns the success flag, the points and their gaps (the solution values);
    /// a failed local solve forces the flag to `false` even when the global solve
    /// succeeds, as upstream.
    ///
    /// # Errors
    ///
    /// The global solve's failure; [`SolidError::Unported`] from an unported kind.
    pub fn inv_evaluate_point_simple(
        &self,
        proj_point: Point3,
        param_guess: Option<Point3>,
        param_domain: Option<&Extent3d>,
    ) -> Result<(bool, Vec<Point3>, Vec<f64>)> {
        let mut status_ok = true;
        let mut success = false;
        let mut solutions: SolutionArray<NoHandle> = SolutionArray::new();

        // Try LocalPointSolve if a guess was supplied
        if let Some(g) = param_guess {
            solutions.set_size(1);
            if let Some(sol) = solutions.get_mut(0) {
                match self.local_point_solve_simple(proj_point, g, sol, param_domain, NoHandle) {
                    Ok(f) => success = f,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => {
                        status_ok = false;
                        success = false;
                    }
                }
            }
        }

        // When LocalPointSolve() can't be used or fails, try GlobalPointSolve
        if !success {
            success =
                self.global_point_solve_simple(proj_point, &mut solutions, param_domain, NoHandle)?;
            if !status_ok {
                success = false;
            }
        }

        let mut points = Vec::new();
        let mut gaps = Vec::new();
        if success {
            for s in solutions.as_slice() {
                let [u, v, w, ..] = s.start.parameters;
                points.push(Vec3::new(u, v, w));
                gaps.push(s.start.solution_value);
            }
        }
        Ok((success, points, gaps))
    }

    /// The parameter-space solutions of the projection-space point without a guess
    /// (`GlobalPointSolveSimple`, virtual), written to `solutions`; returns
    /// `rbFoundAnswer`. A transform inverts its matrix, a twist its rotation; the
    /// base class runs [`Volume::local_point_solve_simple`] from every
    /// [`Volume::inv_evaluate_guess_point_simple`] guess (none when that fails).
    ///
    /// # Errors
    ///
    /// A singular transform's `SM_ERR`; the local solves' failures (a bend's
    /// solves cannot fail).
    pub fn global_point_solve_simple<O: SolutionObject>(
        &self,
        proj_point: Point3,
        solutions: &mut SolutionArray<O>,
        param_domain: Option<&Extent3d>,
        this: O,
    ) -> Result<bool> {
        match &self.kind {
            VolumeKind::Transform(t) => t
                .global_point_solve_simple(proj_point, solutions, this)
                .map(|()| true),
            VolumeKind::Twist(t) => {
                Ok(t.global_point_solve_simple(proj_point, solutions, param_domain, this))
            }
            VolumeKind::Unbend(u) => {
                u.global_point_solve_simple(self, proj_point, solutions, param_domain, this)
            }
            VolumeKind::Bend(b) => Ok(b.global_point_solve_simple(proj_point, solutions, this)),
            VolumeKind::Base | VolumeKind::BSpline(_) => {
                // init output
                let mut found = false;
                solutions.reset();
                // Get sGuessPoint (status ignored)
                let guesses =
                    ignored(self.inv_evaluate_guess_point_simple(proj_point))?.unwrap_or_default();
                let mut this_solution = Solution::new();
                for g in guesses {
                    let this_found = self.local_point_solve_simple(
                        proj_point,
                        g,
                        &mut this_solution,
                        param_domain,
                        this,
                    )?;
                    found |= this_found;
                    if this_found {
                        solutions.add(&this_solution);
                    }
                }
                Ok(found)
            }
        }
    }

    /// The parameter-space solution of the projection-space point from the guess
    /// (`LocalPointSolveSimple`, virtual), written to `solution`; returns
    /// `rbFoundAnswer`. The base class runs a Newton solve of
    /// [`FindPvIntersect`] (tolerance `SM_EFF_ZERO^2`, clamped to `param_domain` or
    /// the natural domain, three boundary hits, acceptable accuracy
    /// `100 SM_EFF_ZERO_SQRT`); its solution value is the distance from the target
    /// to the compound image of the found point.
    ///
    /// # Errors
    ///
    /// The solver's and the evaluation's failures; a singular transform's `SM_ERR`
    /// (a bend's solves cannot fail).
    pub fn local_point_solve_simple<O: SolutionObject>(
        &self,
        proj_point: Point3,
        param_guess: Point3,
        solution: &mut Solution<O>,
        param_domain: Option<&Extent3d>,
        this: O,
    ) -> Result<bool> {
        match &self.kind {
            VolumeKind::Transform(t) => {
                *solution = t.local_point_solve_simple(proj_point, this)?;
                Ok(true)
            }
            VolumeKind::Twist(t) => {
                Ok(t.local_point_solve_simple(proj_point, solution, param_domain, this))
            }
            VolumeKind::Unbend(u) => {
                u.local_point_solve_simple(self, proj_point, solution, param_domain, this)
            }
            VolumeKind::Bend(b) => {
                Ok(b.local_point_solve_simple(proj_point, param_guess, solution, this))
            }
            VolumeKind::Base | VolumeKind::BSpline(_) => self.base_local_point_solve_simple(
                proj_point,
                param_guess,
                solution,
                param_domain,
                this,
            ),
        }
    }

    /// `SmVolume::LocalPointSolveSimple`.
    fn base_local_point_solve_simple<O: SolutionObject>(
        &self,
        proj_point: Point3,
        param_guess: Point3,
        solution: &mut Solution<O>,
        param_domain: Option<&Extent3d>,
        this: O,
    ) -> Result<bool> {
        // init output
        solution.solution_type = SolutionType::Unknown;

        let domain = match param_domain {
            Some(d) => *d,
            None => self.natural_param_domain()?,
        };

        // SolveIt Interval locals (SetMinMax statuses ignored)
        let mut intervals = ExtentNd::new(3);
        for (i, (lo, hi)) in [
            (domain.u_min(), domain.u_max()),
            (domain.v_min(), domain.v_max()),
            (domain.w_min(), domain.w_max()),
        ]
        .into_iter()
        .enumerate()
        {
            if let Some(ivl) = intervals.get_mut(i) {
                let _ = ivl.set_min_max(lo, hi);
            }
        }
        // for now - don't check for periodicity in Volumes
        let periodicities = [false; 3];
        let guess = [param_guess.x, param_guess.y, param_guess.z];

        // 1. construct NR Solver
        let mut eval_fun = FindPvIntersect::new(proj_point, self, EFF_ZERO * EFF_ZERO);
        let mut ls = LocalSolveNd::new(&mut eval_fun, Some(&intervals), Some(&periodicities));
        ls.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 3);

        // 2. find answer with NR solver
        let r = ls.solve_it(&guess, EFF_ZERO_SQRT * 100.0)?;

        // 3. when SolveIt failed to converge
        if !r.found {
            return Ok(false);
        }
        let x = |i: usize| r.x.get(i).copied().unwrap_or(0.0);
        let uvw = Vec3::new(x(0), x(1), x(2));
        let pnt1 = self.evaluate_point(uvw, true)?;

        solution.solution_type = SolutionType::SingleValue;
        solution.start.solution_value = pnt1.distance(proj_point);
        solution.start.parameters[0] = x(0);
        solution.start.parameters[1] = x(1);
        solution.start.parameters[2] = x(2);
        solution.num_variables = 3;
        solution.num_objects = 1;
        solution.objects[0] = Some(this);
        Ok(true)
    }

    /// The inverse orient map when there is an orient map (upstream tests
    /// `m_pOrientMap` and uses `m_pInvOrientMap`).
    pub fn orient_inv(&self) -> Result<Option<&Transform>> {
        if self.orient_map.is_none() {
            return Ok(None);
        }
        self.inv_orient_map
            .as_ref()
            .map(Some)
            .ok_or(SolidError::invalid_input(
                OP_INV,
                "orient map without its inverse (upstream dereferences null)",
            ))
    }

    // ---- persistence ----------------------------------------------------------------

    /// Reads a volume of type `volume_type` from a database stream (`ReadFromDB`):
    /// the derived class reads its data and then the base data
    /// ([`Volume::read_base_from_db`]).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an unknown type and a B-spline volume (not readable in
    /// upstream's build); the derived readers' failures; [`SolidError::Unsupported`]
    /// for `SmVolume_TYPE` (upstream fills a null volume) and the undefined base
    /// reads; [`SolidError::InvalidInput`] past the nesting bound.
    pub fn read_from_db(volume_type: i64, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        db.enter_nested(OP_READ)?;
        let r = Self::read_dispatch(volume_type, db, version);
        db.leave_nested();
        r
    }

    /// The type switch of `ReadFromDB`.
    fn read_dispatch(volume_type: i64, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        match volume_type {
            B_SPLINE_VOLUME_TYPE => {
                BSplineVolume::read_from_db(version).map(|b| Self::new(VolumeKind::BSpline(b)))
            }
            BEND_VOLUME_TYPE => BendVolume::read_from_db(db, version),
            TRANSFORM_TYPE => Transform::read_from_db(db, version),
            UNBEND_VOLUME_TYPE => UnbendVolume::read_from_db(db, version),
            TWIST_VOLUME_TYPE => TwistVolume::read_from_db(db, version),
            VOLUME_TYPE => Err(unsupported("SmVolume_TYPE without a volume to fill")),
            _ => Err(SolidError::surface(
                OP_READ,
                SurfaceFailure::UnknownVolumeType { volume_type },
            )),
        }
    }

    /// Reads the base-class data into this (derived) volume
    /// (`ReadFromDB(SmVolume_TYPE, ..)`): the next-map flag and next map (owned,
    /// owner flag 1), then the orient-map flag and orient map (whose inverse is
    /// rebuilt). Upstream ignores the nested reads' statuses: a next map that fails
    /// to read is left out.
    ///
    /// # Errors
    ///
    /// A failed binary flag read; [`SolidError::Unsupported`] for the undefined
    /// cases (module docs); [`SolidError::Unported`] from an unported kind.
    pub fn read_base_from_db(&mut self, db: &mut DatabaseReader, version: u64) -> Result<()> {
        // check for NextMap
        let has_next = read_flag(db)?;
        self.next_map = None;
        if has_next != 0 {
            let next_type = read_map_type(db)?;
            // read NextMap - recursion gets all NextMaps in the linked list
            let next = ignore_read(Self::read_from_db(next_type, db, version))?;
            self.next_map = next.map(Box::new);
            self.next_owner_flag = 1;
        }

        // check for OrientMap
        let has_orient = read_flag(db)?;
        self.orient_map = None;
        if has_orient != 0 {
            let orient_type = read_map_type(db)?;
            let orient = ignore_read(Self::read_from_db(orient_type, db, version))?;
            match orient.map(|v| v.kind) {
                Some(VolumeKind::Transform(t)) => self.orient_map = Some(t),
                Some(_) => return Err(unsupported("orient map read as a non-transform volume")),
                None => return Err(unsupported("orient map read failed (null orient map)")),
            }
            // set the inverse orient map (cannot fail with an orient map)
            self.refresh_inv_orient_map()?;
        }
        Ok(())
    }

    /// `WriteToDB` of this volume's kind, the record [`Volume::read_from_db`] reads:
    /// the kind's own data, then the base data (the next-map flag and next map, the
    /// orient-map flag and orient map, each map with its type header), as a volume
    /// nested `depth` levels deep. No volume record depends on the database version.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unsupported`] for a plain volume and `SM_ERR` for a B-spline
    /// volume (the module docs); [`SolidError::InvalidInput`] for a volume or an
    /// orient map the reader would read past [`MAX_READ_NESTING`].
    pub fn write_to_db(&self, db: &mut DatabaseWriter, depth: usize) -> Result<()> {
        // the reader enters a level per surface, volume and map from 1 at the top, so
        // it reads this volume at level `depth + 1` and its orient map one deeper
        let level = u32::try_from(depth + 1).unwrap_or(u32::MAX);
        let deepest = if self.orient_map.is_some() {
            level.saturating_add(1)
        } else {
            level
        };
        if deepest > MAX_READ_NESTING {
            return Err(SolidError::invalid_input(
                OP_WRITE,
                "geometry nested too deeply",
            ));
        }
        match &self.kind {
            VolumeKind::Base => {
                return Err(SolidError::Unsupported {
                    operation: OP_WRITE,
                    reason: "SmVolume_TYPE, which ReadFromDB cannot fill",
                })
            }
            VolumeKind::BSpline(_) => {
                return Err(SolidError::surface(
                    OP_WRITE,
                    SurfaceFailure::BSplineVolumeUnsupported,
                ))
            }
            VolumeKind::Transform(t) => t.write_rows_to_db(db),
            VolumeKind::Bend(b) => b.write_to_db(db),
            VolumeKind::Unbend(u) => u.write_to_db(db),
            VolumeKind::Twist(t) => t.write_to_db(db),
        }

        // write base class data
        // NextMap Header
        let has_next = i32::from(self.next_map.is_some());
        write_flag(db, has_next, NEXT_MAP_LABEL);

        // when needed - output m_pNextMap
        if let Some(next) = &self.next_map {
            // recursion gets all NextMaps in the NextMap linked list
            db.write_type(next.type_code(), None);
            next.write_to_db(db, depth + 1)?;
        }

        // OrientMap Header
        let has_orient = i32::from(self.orient_map.is_some());
        write_flag(db, has_orient, ORIENT_MAP_LABEL);

        // when needed - output m_pOrientMap, a transform without maps of its own
        if let Some(orient) = &self.orient_map {
            db.write_type(TRANSFORM_TYPE, None);
            orient.write_rows_to_db(db);
            write_flag(db, 0, NEXT_MAP_LABEL);
            write_flag(db, 0, ORIENT_MAP_LABEL);
        }

        // don't write InvOrientMap - it's derived from OrientMap
        Ok(())
    }
}
