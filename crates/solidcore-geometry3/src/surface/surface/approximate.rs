// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::approximate` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::nurbs::b_spline_curve::{ControlPointForm, KnotType};
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{insert_knot, insert_knots};
use crate::nurbs::srf_tool::p2::elevate_degree;
use crate::nurbs::srf_tool::p3::remove_all_knots;
use crate::nurbs::srf_tool::p4::remove_knots_constrained;
const OP_ELEVATE: &str = "surface::surface::approximate::degree_elevate";
const OP_INSERT: &str = "surface::surface::approximate::insert_knots";
const OP_INSERT_ONE: &str = "surface::surface::approximate::insert_one_knot";
const OP_REMOVE: &str = "surface::surface::approximate::remove_knots";

impl BSplineSurface {
    /// Raises the degree in `param`'s direction to `new_degree` (`DegreeElevate`).
    ///
    /// # Errors
    ///
    /// `NULL` pointer without NURB; `InvalidInput` for a new degree below the
    /// current one; those of the NLib elevation (the surface is then unchanged).
    pub fn degree_elevate(&mut self, param: SurfParamType, new_degree: usize) -> Result<()> {
        const OP: &str = OP_ELEVATE;
        let dir = if param == SurfParamType::V {
            Direction::V
        } else {
            Direction::U
        };
        let increm = new_degree
            .checked_sub(self.degree(param))
            .ok_or_else(|| SolidError::invalid_input(OP, "new degree below the degree"))?;
        let sur_p = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::NoNurb))?;
        let sur = elevate_degree(sur_p, increm, dir).map_err(SolidError::nurbs_routine(OP))?;

        // place output sur in a temporary and swap the NURBs
        self.nurb = Self::from_gw_nurb(&sur).nurb;
        Ok(())
    }

    /// Refines the knot vector in `param`'s direction with `new_knots`, an ascending
    /// list (`InsertKnots`, the `SmTArray<double>&` form).
    ///
    /// # Errors
    ///
    /// `NULL` pointer without NURB; those of the NLib insertion (the surface is then
    /// unchanged).
    pub fn insert_knots(&mut self, param: SurfParamType, new_knots: &[f64]) -> Result<()> {
        const OP: &str = OP_INSERT;
        let dir = if param == SurfParamType::U {
            Direction::U
        } else {
            Direction::V
        };
        let sur_p = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::NoNurb))?;

        // Make sur with the union of surP target knot vector and the new knots
        let sur = insert_knots(sur_p, new_knots, dir).map_err(SolidError::nurbs_routine(OP))?;

        // build a surface from it and swap the NURBs
        self.nurb = Self::from_gw_nurb(&sur).nurb;
        Ok(())
    }

    /// Inserts the interior knot `new_knot` `count` times in `param`'s direction (v for
    /// [`SurfParamType::V`], else u), its old and new multiplicities summing to at most
    /// the degree (`InsertOneKnot`).
    ///
    /// # Errors
    ///
    /// `NULL` pointer without NURB; those of the NLib insertion (the surface is then
    /// unchanged).
    pub fn insert_one_knot(
        &mut self,
        new_knot: f64,
        count: usize,
        param: SurfParamType,
    ) -> Result<()> {
        const OP: &str = OP_INSERT_ONE;
        let dir = if param == SurfParamType::V {
            Direction::V
        } else {
            Direction::U
        };
        let sur_p = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::NoNurb))?;
        let sur =
            insert_knot(sur_p, new_knot, count, dir).map_err(SolidError::nurbs_routine(OP))?;

        // build a surface from it and swap the NURBs
        self.nurb = Self::from_gw_nurb(&sur).nurb;
        Ok(())
    }

    /// Removes the knots whose removal keeps the surface within `approx_tol_3d`, in u
    /// and/or v (both when neither is asked for), except the knots in `kept_u_knots` /
    /// `kept_v_knots` (`RemoveKnots`).
    ///
    /// # Errors
    ///
    /// `NULL` pointer without NURB; those of the NLib removal (the surface is then
    /// unchanged).
    pub fn remove_knots(
        &mut self,
        approx_tol_3d: f64,
        remove_u_knots: bool,
        remove_v_knots: bool,
        kept_u_knots: Option<&[f64]>,
        kept_v_knots: Option<&[f64]>,
    ) -> Result<()> {
        const OP: &str = OP_REMOVE;
        let dir = if remove_u_knots && remove_v_knots {
            Direction::UV
        } else if remove_u_knots {
            Direction::U
        } else if remove_v_knots {
            Direction::V
        } else {
            Direction::UV
        };
        let sur_p = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::NoNurb))?;
        let sur = if kept_u_knots.is_some() || kept_v_knots.is_some() {
            remove_knots_constrained(sur_p, kept_u_knots, kept_v_knots, approx_tol_3d, dir)
        } else {
            remove_all_knots(sur_p, approx_tol_3d, dir)
        }
        .map_err(SolidError::nurbs_routine(OP))?;

        self.nurb = Self::from_gw_nurb(&sur).nurb;
        Ok(())
    }
}
