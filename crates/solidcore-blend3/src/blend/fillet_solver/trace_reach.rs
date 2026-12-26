// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! How far a fillet solver's trace extends its base surfaces' domains: the extension
//! factor's share, and the reach across the edge that SolidCraft's fork lets a trace
//! have so that a blend wider than its faces is traced as far as its rails.
//!
//! Upstream: not in SMLib at the pinned commit. SolidCraft's fork
//! (tangency-labs/smlib, rev `68fb9162`) adds `m_dTraceReach`, `m_abTraceAcross`,
//! `SetTraceReach` and `SmFilletSolver::GetDomainExtension` (`SmFilletSolver.h`,
//! `SmFilletSolver.cpp`) in commit `a9277fd` (WR-609). They are used only with the
//! opt-in `Kernel::fixes.fillet_trace_reaches_rails`: with it off the reach stays `0`
//! and [`FilletSolver::domain_extension`] is the extension factor times the domain's
//! size, as upstream's `SetupOffsetExtension` computes it.
//!
//! | Rust                               | Upstream (fork)                      |
//! |------------------------------------|--------------------------------------|
//! | [`FilletSolver::domain_extension`] | `SmFilletSolver::GetDomainExtension` |
//! | [`FilletSolver::set_trace_reach`]  | `SmFilletSolver::SetTraceReach`      |
//!
//! Not the fork's: [`FilletSolver::domain_extension`] ends the extension of a direction
//! the surface turns back on itself in where its two sides' continuations meet
//! (`closing_extension`), whatever the factor and the reach ask: past that meeting the
//! continued surface holds points twice. The fork's function is
//! `FilletSolver::reaching_extension`, unchanged.
//!
//! Deviations: the fork tells which of the solver's base surfaces `pSurf` is by its
//! address. The port's callers pass copies of the base surfaces, so a surface is taken
//! for a solver's base surface when it is that object or shares its cache slot, or
//! else when the base surface has the same natural domain and gives bit-identical
//! points at the five parameter points the extension evaluates (the four ends and
//! the middle of the domain's middle lines); as in the fork, the last of the two that
//! matches wins. A failed evaluation gives the factor's extension, as the fork's does,
//! except that [`SolidError::Unported`](crate::error::SolidError::Unported) propagates. There is no recursion.
pub(crate) use ::solidcore_blend1::blend::fillet_solver::trace_reach::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::FilletSolver;
use crate::error::Result;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;

impl FilletSolver {
    /// `SetTraceReach(dReach, crabAcross)` (fork, WR-609): how far (3D) the trace's base
    /// surface domains reach past their own at least, across the edge (`0` = by the
    /// extension factor alone), and which parameter directions of each base surface
    /// (`[surface][u, v]`) run across the edge.
    pub fn set_trace_reach(&mut self, reach: f64, across: [[bool; 2]; 2]) {
        self.trace_reach = reach;
        self.trace_across = across;
    }

    /// How far (3D) the trace's base surface domains reach past their own at least along
    /// the filleted edge (`0` = by the extension factor alone), and which parameter
    /// directions of each base surface (`[surface][u, v]`) run along the edge.
    pub fn set_trace_reach_along(&mut self, reach: f64, along: [[bool; 2]; 2]) {
        self.trace_reach_along = reach;
        self.trace_along = along;
    }

    /// How far the trace extends a base surface's domain past `domain`, in each parameter
    /// direction: the fork's `GetDomainExtension` (`FilletSolver::reaching_extension`),
    /// and in a direction the surface turns back on itself in, no further than where its
    /// two sides' continuations meet (`closing_extension`, on the domain's middle line).
    ///
    /// Not the fork's: the factor and the reach are lengths chosen without regard to
    /// where the surface's other side is. An arc most of the way round its axis, grown
    /// by either, is carried across the turn it leaves open and on over itself: the
    /// B-spline's own continuation names points the surface already holds by a second
    /// parameter pair, and the offset's tangent extension is a second sheet over them. A
    /// section seeded there is solved on that sheet, not on the face. Up to the meeting,
    /// the continued line is still one line, each of its points held once. (A surface
    /// whose offset continues as itself closes its turn there, and wraps:
    /// `surface::offset_surface::closed_turn`.) A closed direction is periodic
    /// and keeps its extension; so does a `None` surface, which has no line to measure.
    ///
    /// # Errors
    ///
    /// Those of `FilletSolver::reaching_extension` and of the surface's evaluation at
    /// the ends of the domain's middle lines.
    pub fn domain_extension(
        &self,
        k: &Kernel,
        surface: Option<&Surface>,
        domain: &Extent2d,
    ) -> Result<Vec2> {
        let mut size = self.reaching_extension(k, surface, domain)?;
        let Some(surface) = surface else {
            return Ok(size);
        };
        let [closing_u, closing_v] = closing_extensions(k, surface, domain)?;
        if let Some(closing) = closing_u {
            size.x = smos_min(size.x, closing);
        }
        if let Some(closing) = closing_v {
            size.y = smos_min(size.y, closing);
        }
        Ok(size)
    }

    /// `GetDomainExtension(pSurf, crDomain)` (fork, WR-609): how far the trace extends
    /// a base surface's domain past `domain`, in each parameter direction, by its factor
    /// and its reach.
    ///
    /// The extension factor times the domain's size (upstream), and in the directions
    /// that run across the edge ([`FilletSolver::set_trace_reach`]) at least as far as
    /// the trace's reach in 3D: the size in parameters scaled by the domain's length in
    /// 3D along that direction, through its middle. Along the edge it keeps the
    /// factor's. A direction of no length in 3D keeps the factor's. `surface` (`None`
    /// for the fork's `NULL`) need not be one of the solver's base surfaces; one that
    /// is not takes the reach in both directions.
    ///
    /// # Errors
    ///
    /// [`crate::error::SolidError::Unported`] from the evaluations; other failures give
    /// the factor's extension, as the fork's does.
    pub fn reaching_extension(
        &self,
        k: &Kernel,
        surface: Option<&Surface>,
        domain: &Extent2d,
    ) -> Result<Vec2> {
        let mut size: Vec2 = self.surface_extension_factor * domain.size();
        let Some(surface) = surface else {
            return Ok(size);
        };
        // `!( m_dTraceReach > 0.0 )`: a NaN reach returns too
        let across_reaches = self.trace_reach > 0.0;
        let along_reaches = self.trace_reach_along > 0.0;
        if !across_reaches && !along_reaches {
            return Ok(size);
        }
        let Some(ends) = domain_ends(k, surface, domain)? else {
            return Ok(size);
        };
        // which of the solver's base surfaces this is: its directions across / along the edge
        let mut which = None;
        for (index, slot) in self.surfaces.iter().enumerate() {
            if let Some(slot) = slot {
                if is_same_surface(k, slot.surface.base_surface(), surface, domain, &ends)? {
                    which = Some(index);
                }
            }
        }
        let uv_size = domain.size();
        let [u_min, u_max, v_min, v_max] = ends;
        let d3d_u = u_min.distance(u_max);
        let d3d_v = v_min.distance(v_max);
        if across_reaches {
            let [across_u, across_v] = which
                .and_then(|index| self.trace_across.get(index))
                .copied()
                .unwrap_or([true, true]);
            if across_u && d3d_u > EFF_ZERO_SQRT {
                size.x = smos_max(size.x, self.trace_reach * uv_size.x / d3d_u);
            }
            if across_v && d3d_v > EFF_ZERO_SQRT {
                size.y = smos_max(size.y, self.trace_reach * uv_size.y / d3d_v);
            }
        }
        if along_reaches {
            let [along_u, along_v] = which
                .and_then(|index| self.trace_along.get(index))
                .copied()
                .unwrap_or([true, true]);
            if along_u && d3d_u > EFF_ZERO_SQRT {
                size.x = smos_max(size.x, self.trace_reach_along * uv_size.x / d3d_u);
            }
            if along_v && d3d_v > EFF_ZERO_SQRT {
                size.y = smos_max(size.y, self.trace_reach_along * uv_size.y / d3d_v);
            }
        }
        Ok(size)
    }
}
