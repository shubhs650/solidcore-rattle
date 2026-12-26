// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::ellipse::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::ellipse::p1::*;

use crate::math::det;
use core::ops::Div;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CIRCLE_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::curve::{CurveFailure, JoinCheck};
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::assert_array::labels::{
    self, EDGEUSE_TYPE, EDGE_TYPE, POLAR_CONVERSION_TYPE, SURF_OF_EXTRUSION_TYPE,
    SURF_OF_REVOLUTION_TYPE,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::geom_utility::p1::circle_from_3_points;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol, is_zero_to_tol, tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, HALF_PI, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::ArcData;
use crate::nurbs::b_spline_curve::p3::DerivedOverrides;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_basic::ConicType;
use crate::nurbs::crv_common::{elliptical_arc_tol_with_work, EllipseArc, DEFAULT_ANGLE_TOL};
use crate::nurbs::index::at;
use crate::nurbs::math::gamma;
use crate::nurbs::nurbs_crv::to_euclid;
use crate::surface::surface::Surface;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};

use super::p2::{charge_query, Ellipse, EllipseOptions, PolarConversion};

// ---- the polar conversion table -------------------------------------------------------

impl PolarConversion {

    /// Whether the tables agree with `curve`, the ellipse owning them (`IsCurrent`):
    /// `false` without curve or set-up tables; else the knot count (report 0) and
    /// values (report 1, `SM_ARE_SAME`) match the curve's natural knots, the stored
    /// angles match the inverted knot points within `SM_EFF_ZERO_DEG` modulo 360
    /// (report 2) and change monotonically (report 3). Reports go to `list` (label
    /// list 1 of `SmPolarConversion`, about `key`).
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the angle table is shorter than the knot list; those of
    /// [`AssertReport::new`].
    pub fn is_current(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        list: Option<&mut AssertArray>,
        key: ObjectKey,
    ) -> Result<bool> {
        let mut list = list;

        // init return
        let mut rtn = true;

        // These were already checked in the calling function
        if !self.has_curve || !self.possible {
            return Ok(false);
        }

        // get curve knots (status ignored)
        let natural_knots = ignored(curve.base.knots(None))?
            .map(|(k, _)| k)
            .unwrap_or_default();
        let cnt = natural_knots.len();

        // for each knot - check stored knot value
        rtn &= report(
            &mut list,
            key,
            POLAR_CLASS,
            1,
            0,
            natural_knots.len() == self.natural_knots.len(),
            UNDEF_DOUBLE,
            UNDEF_DOUBLE,
        )?;

        let mut ii = 0;
        while ii < cnt && rtn {
            let a = at(&natural_knots, ii, OP_IS_CURRENT)?;
            let b = at(&self.natural_knots, ii, OP_IS_CURRENT)?;
            rtn &= report(
                &mut list,
                key,
                POLAR_CLASS,
                1,
                1,
                are_same(a, b),
                UNDEF_DOUBLE,
                UNDEF_DOUBLE,
            )?;
            ii += 1;
        }

        // build angles for circles and ellipses (the curve is always an ellipse)
        let angle_tol = EFF_ZERO_DEG;
        if rtn {
            // monotonic local
            let mut angle_dir = 0.0;

            // for each knot get a PolarParam angleDeg
            let mut ii = 0;
            while ii < cnt && rtn {
                // Get CCW angle to vec = (thisKnotPoint - Origin) (status ignored)
                let knot = at(&natural_knots, ii, OP_IS_CURRENT)?;
                let point = ignored(curve.base.evaluate_point(knot))?.unwrap_or(Vec3::UNDEF);

                // convert point to polar param (deg)
                let angle_deg = curve.step_inversion(k, point, false, 0.0).0;
                let stored = at(&self.angles, ii, OP_IS_CURRENT)?;

                // computed angles must match angles in storage
                let ok = are_same_to_tol(angle_deg, stored, angle_tol)
                    || are_same_to_tol(angle_deg, stored + 360.0, angle_tol)
                    || are_same_to_tol(angle_deg + 360.0, stored, angle_tol);
                let val = min3(
                    angle_deg - stored,
                    angle_deg - stored + 360.0,
                    angle_deg + 360.0 - stored,
                );
                rtn &= report(&mut list, key, POLAR_CLASS, 1, 2, ok, angle_tol, val)?;

                // angles must increase or decrease monotonically
                if ii == 1 {
                    let d = at(&self.angles, ii, OP_IS_CURRENT)?
                        - at(&self.angles, ii - 1, OP_IS_CURRENT)?;
                    angle_dir = if d > 0.0 { 1.0 } else { -1.0 };
                } else if ii > 1 {
                    let d = at(&self.angles, ii, OP_IS_CURRENT)?
                        - at(&self.angles, ii - 1, OP_IS_CURRENT)?;
                    let this_dir = if d > 0.0 { 1.0 } else { -1.0 };
                    rtn &= report(
                        &mut list,
                        key,
                        POLAR_CLASS,
                        1,
                        3,
                        this_dir == angle_dir,
                        UNDEF_DOUBLE,
                        UNDEF_DOUBLE,
                    )?;
                }
                ii += 1;
            }
        }

        // all done
        Ok(rtn)
    }

    /// `AssertValid`: without curve the tables must not be set up (report 0), else
    /// they must be current ([`Self::is_current`], report 1). Reports go to `list`
    /// (label list 0 of `SmPolarConversion`, about `key`).
    ///
    /// # Errors
    ///
    /// Those of [`Self::is_current`].
    pub fn assert_valid(
        &self,
        k: &Kernel,
        curve: &Ellipse,
        list: Option<&mut AssertArray>,
        key: ObjectKey,
    ) -> Result<bool> {
        let mut list = list;
        let mut rtn = true;

        if self.has_curve {
            let current = self.is_current(k, curve, list.as_deref_mut(), key)?;
            rtn &= report(
                &mut list,
                key,
                POLAR_CLASS,
                0,
                1,
                current,
                UNDEF_DOUBLE,
                UNDEF_DOUBLE,
            )?;
        } else {
            rtn &= report(
                &mut list,
                key,
                POLAR_CLASS,
                0,
                0,
                !self.possible,
                UNDEF_DOUBLE,
                UNDEF_DOUBLE,
            )?;
        }
        Ok(rtn)
    }

    /// Reads a table written by `WriteToDB` (`ReadFromDB`): the set-up flag, the
    /// knot, angle and exactness counts and the has-curve flag (one per line in ASCII
    /// files), then the three arrays (ASCII: a line break after the elements with
    /// index 5, 10, ... and after a partial last line). The table's curve is the
    /// ellipse being read (`cpCurve`, borrowed).
    ///
    /// # Errors
    ///
    /// A failed binary read; `InvalidInput` for unreadable ASCII values (upstream:
    /// uninitialised), counts larger than the stream, or a stored copy of the curve
    /// (`bHasCurve`, see the module deviations).
    pub fn read_from_db(db: &mut DatabaseReader) -> Result<Self> {
        let (pc, has_curve) = Self::read_tables(db)?;

        // containing curve
        if has_curve {
            return Err(SolidError::invalid_input(
                OP_READ_POLAR,
                "a polar converter owning a copy of its curve is not modelled",
            ));
        }
        Ok(Self::finish_back_pointer(db, pc, true))
    }

    /// `WriteToDB`: writes the set-up flag, the knot, angle and exactness counts and
    /// whether the table owns a copy of its curve (`owned_curve`; the ellipse's own
    /// table borrows it and passes `None`), then the three arrays (ASCII: a line
    /// break after the elements with index 5, 10, ... and after a partial last line),
    /// then the owned curve (`m_cpCurve`, any curve kind) with its type header, as
    /// a curve nested `depth` levels deep.
    ///
    /// # Errors
    ///
    /// Those of [`crate::topology::geometry_write::write_curve_at`] for the owned curve.
    pub fn write_to_db(
        &self,
        db: &mut DatabaseWriter,
        version: u64,
        owned_curve: Option<&Curve>,
        depth: usize,
    ) -> Result<()> {
        let ascii = db.file_type() == FileType::Ascii;
        let n_knots = self.natural_knots.len() as u64;
        let n_angles = self.angles.len() as u64;
        let n_exact = self.exact_conversion.len() as u64;
        let has_curve = i32::from(owned_curve.is_some());
        let possible = i32::from(self.possible);

        if ascii {
            db.out_i64(possible.into());
            db.out_str(
                " SmPolarConversion PolarConversionPossible - TRUE=tables are initialized \n",
            );
            db.out_u64(n_knots);
            db.out_str(" SmPolarConversion Number of Natural Knots \n");
            db.out_u64(n_angles);
            db.out_str(" SmPolarConversion Number of Angles \n");
            db.out_u64(n_exact);
            db.out_str(" SmPolarConversion Number of ExactConversion Flags \n");
            db.out_i64(has_curve.into());
            db.out_str(
                " SmPolarConversion TRUE = Has Curve for stored conversions, \
                 FALSE = back pointer \n",
            );
        } else {
            db.write_boolean(possible);
            db.write_long(n_knots as i64);
            db.write_long(n_angles as i64);
            db.write_long(n_exact as i64);
            db.write_boolean(has_curve);
        }

        // Write Arrays
        if ascii {
            let rows = |db: &mut DatabaseWriter, values: &mut dyn Iterator<Item = String>| {
                let mut n = 0usize;
                for (ii, v) in values.enumerate() {
                    db.out_str(&v).out_str(" ");
                    if ii > 0 && ii % 5 == 0 {
                        db.out_str("\n");
                    }
                    n += 1;
                }
                if n > 0 && n % 5 != 0 {
                    db.out_str("\n");
                }
            };
            let exact = &self.exact_conversion;
            let mut flags = exact.iter().map(|&b| i32::from(b).to_string());
            let knots: Vec<String> = self.natural_knots.iter().map(|&x| db.f64_text(x)).collect();
            let angles: Vec<String> = self.angles.iter().map(|&x| db.f64_text(x)).collect();
            rows(db, &mut knots.into_iter());
            rows(db, &mut angles.into_iter());
            rows(db, &mut flags);
        } else {
            if n_knots > 0 {
                db.write_doubles(&self.natural_knots);
            }
            if n_angles > 0 {
                db.write_doubles(&self.angles);
            }
            if n_exact > 0 {
                let exact = &self.exact_conversion;
                let flags: Vec<i32> = exact.iter().map(|&b| i32::from(b)).collect();
                db.write_booleans(&flags);
            }
        }

        // write out the curve the table owns (the ellipse's own table borrows it)
        if let Some(c) = owned_curve {
            if ascii {
                db.out_str(" SmPolarConversion->CurveBeingConverted \n");
            }
            db.write_type(c.type_code(), Some(c.dim()));
            crate::topology::geometry_write::write_curve_at(c, db, version, depth)?;
        } else if ascii {
            db.out_str("Has No Copy of SmPolarConversion->CurveBeingConverted \n");
        }
        Ok(())
    }

    /// The end of a read whose table has no stored curve: the back pointer
    /// (`has_back_pointer`: the ellipse being read; else null), then the ASCII line
    /// break.
    pub fn finish_back_pointer(db: &mut DatabaseReader, mut pc: Self, has_back_pointer: bool) -> Self {
        pc.has_curve = has_back_pointer;
        if db.file_type() == FileType::Ascii {
            db.go_to_next_line();
        }
        pc
    }

    /// The tables of [`PolarConversion::read_from_db`] and the has-curve flag.
    pub fn read_tables(db: &mut DatabaseReader) -> Result<(Self, bool)> {
        let bad = |reason: &'static str| SolidError::invalid_input(OP_READ_POLAR, reason);
        let ascii = db.file_type() == FileType::Ascii;

        // locals
        let (possible, n_knots, n_angles, n_exact, has_curve) = if ascii {
            let possible = db.in_stream_mut().and_then(InputStream::extract_int);
            db.go_to_next_line();
            let n_knots = db.in_stream_mut().and_then(InputStream::extract_ulong);
            db.go_to_next_line();
            let n_angles = db.in_stream_mut().and_then(InputStream::extract_ulong);
            db.go_to_next_line();
            let n_exact = db.in_stream_mut().and_then(InputStream::extract_ulong);
            db.go_to_next_line();
            let has_curve = db.in_stream_mut().and_then(InputStream::extract_int);
            db.go_to_next_line();
            (
                possible.ok_or_else(|| bad("unreadable flag"))? != 0,
                n_knots.ok_or_else(|| bad("unreadable count"))?,
                n_angles.ok_or_else(|| bad("unreadable count"))?,
                n_exact.ok_or_else(|| bad("unreadable count"))?,
                has_curve.ok_or_else(|| bad("unreadable flag"))? != 0,
            )
        } else {
            let possible = db.read_boolean()? != 0;
            let n_knots = db.read_ulong()?;
            let n_angles = db.read_ulong()?;
            let n_exact = db.read_ulong()?;
            let has_curve = db.read_boolean()? != 0;
            (possible, n_knots, n_angles, n_exact, has_curve)
        };

        // array sizes must fit in what is left of the stream
        let count = |n: u64| usize::try_from(n).map_err(|_| bad("count too large"));
        let (n_knots, n_angles, n_exact) = (count(n_knots)?, count(n_angles)?, count(n_exact)?);
        let min_bytes = if ascii { 1 } else { 8 };
        db.ensure_available(n_knots, min_bytes, OP_READ_POLAR)?;
        db.ensure_available(n_angles, min_bytes, OP_READ_POLAR)?;
        db.ensure_available(n_exact, if ascii { 1 } else { 4 }, OP_READ_POLAR)?;

        let mut pc = Self::new();
        pc.possible = possible;

        if ascii {
            let read_reals = |db: &mut DatabaseReader, n: usize| -> Result<Vec<f64>> {
                let mut v = Vec::new(); // grown as read: n comes from the file
                for ii in 0..n {
                    let x = db
                        .in_stream_mut()
                        .and_then(InputStream::extract_double)
                        .ok_or_else(|| bad("unreadable value"))?;
                    v.push(x);
                    if ii > 0 && ii % 5 == 0 {
                        db.go_to_next_line();
                    }
                }
                if n > 0 && n % 5 != 0 {
                    db.go_to_next_line();
                }
                Ok(v)
            };
            pc.natural_knots = read_reals(db, n_knots)?;
            pc.angles = read_reals(db, n_angles)?;
            let mut flags = Vec::new(); // grown as read: n_exact comes from the file
            for ii in 0..n_exact {
                let x = db
                    .in_stream_mut()
                    .and_then(InputStream::extract_int)
                    .ok_or_else(|| bad("unreadable flag"))?;
                flags.push(x != 0);
                if ii > 0 && ii % 5 == 0 {
                    db.go_to_next_line();
                }
            }
            if n_exact > 0 && n_exact % 5 != 0 {
                db.go_to_next_line();
            }
            pc.exact_conversion = flags;
        } else {
            pc.natural_knots = db.read_doubles(n_knots)?;
            pc.angles = db.read_doubles(n_angles)?;
            pc.exact_conversion = db
                .read_booleans(n_exact)?
                .into_iter()
                .map(|b| b != 0)
                .collect();
        }

        Ok((pc, has_curve))
    }
}

// ---- the ellipse and circle -----------------------------------------------------------

impl Ellipse {
    // ---- construction -----------------------------------------------------------------

    /// The empty circle that `ReadFromDB` fills (`SmCircle()`): [`Ellipse::empty`] of
    /// dimension 3 of class `SmCircle`.
    #[must_use]
    pub const fn empty_circle() -> Self {
        let mut e = Self::empty(3);
        e.circle = true;
        e
    }

    // ---- the circle class -------------------------------------------------------------

    /// Whether the object is an `SmCircle` (the class, not the geometric test
    /// [`Ellipse::is_circle`]).
    #[must_use]
    pub const fn is_circle_class(&self) -> bool {
        self.circle
    }

    /// `IsKindOf`: `SmCircle_TYPE` for a circle, then those of `SmEllipse`
    /// ([`Ellipse::is_kind_of`]).
    #[must_use]
    pub fn kind_of(&self, t: i64) -> bool {
        (self.circle && t == CIRCLE_TYPE) || Self::is_kind_of(t)
    }

    /// The radius at the 0 degree point (`SmCircle::GetRadius`).
    #[must_use]
    pub const fn radius(&self) -> f64 {
        self.radius_x
    }

    /// Sets both radii, leaving the NURB as it is (`SmCircle::SetRadius`).
    pub fn set_radius(&mut self, radius: f64) {
        self.radius_x = radius;
        self.radius_y = radius;
    }

    /// The circle's arc: placement, radius and STEP domain ends in degrees.
    pub const fn arc_data(&self) -> ArcData {
        (
            self.position,
            self.radius_x,
            self.anal_domain.min(),
            self.anal_domain.max(),
        )
    }

    /// `WriteToDB` (`SmCircle::WriteToDB` is the same): writes the placement origin
    /// and axes, the angular domain (degrees), the two radii and the inside-out flag,
    /// then the polar converter (which borrows this ellipse) and the B-spline curve
    /// part.
    ///
    /// # Errors
    ///
    /// Those of [`PolarConversion::write_to_db`]; `SM_ERR` when the B-spline part has
    /// no NURB (upstream ignores the part's status; its virtual
    /// `GetOrCreateGwNurbPointer` always has one to write).
    pub fn write_to_db(&self, db: &mut DatabaseWriter, version: u64) -> Result<()> {
        let o = self.position.origin();
        let x = self.position.x_axis();
        let y = self.position.y_axis();
        let (lo, hi) = (self.anal_domain.min(), self.anal_domain.max());
        let inside_out = i32::from(self.inside_out);
        let ascii = db.file_type() == FileType::Ascii;
        if ascii {
            db.out_reals(&[o.x, o.y, o.z]);
            db.out_str(" SmEllipse Axis Origin \n");
            db.out_reals(&[x.x, x.y, x.z]);
            db.out_str(" SmEllipse X Axis\n");
            db.out_reals(&[y.x, y.y, y.z]);
            db.out_str(" SmEllipse Y Axis\n");
            db.out_reals(&[lo, hi]);
            db.out_str(" SmEllipse angular arc domain in degrees \n");
            db.out_f64(self.radius_x);
            db.out_str(" SmEllipse X_Axis radius \n");
            db.out_f64(self.radius_y);
            db.out_str(" SmEllipse Y_Axis radius \n");
            db.out_i64(inside_out.into());
            db.out_str(" SmEllipse InsideOut Flag \n");
        } else {
            db.write_doubles(&[o.x, o.y, o.z, x.x, x.y, x.z, y.x, y.y, y.z]);
            db.write_doubles(&[lo, hi, self.radius_x, self.radius_y]);
            db.write_boolean(inside_out);
        }

        // PolarConverter
        if ascii {
            db.out_str(" SmEllipse->PolarConverter \n");
        }
        self.polar.write_to_db(db, version, None, 0)?;

        self.base.write_to_db(db, version)
    }
}
