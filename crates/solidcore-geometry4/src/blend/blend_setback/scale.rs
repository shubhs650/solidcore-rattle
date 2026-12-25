// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_setback::scale` has in this crate, besides all that the crates below have under this name.


use super::el;
use super::smax;
use super::smin;
use super::with_attempt_stop;
use super::Edge;
use super::Face;
use super::FillStats;
use super::Probe;
use super::Refusal;
use crate::error::Result;
use crate::geom::vector3d::sqrt;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use core::cmp::Ordering;
use core::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::sync::{Arc, Mutex, PoisonError};

impl FillStats {
    /// Adds an attempt's work to the search's.
    pub fn add(&mut self, other: &FillStats) {
        self.solves = self.solves.saturating_add(other.solves);
        self.qp_rows_built = self.qp_rows_built.saturating_add(other.qp_rows_built);
        self.qp_peak_rows_held = self.qp_peak_rows_held.max(other.qp_peak_rows_held);
        self.qp_steps = self.qp_steps.saturating_add(other.qp_steps);
    }
}
