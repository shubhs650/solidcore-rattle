// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::AxisMap;
use crate::surface::procedural_blend::convert::{surface_of, surface_record};
use crate::surface::procedural_blend::record::{OffsetDefinitionRecord, ParameterMapRecord};
use crate::surface::procedural_blend::{Proof, UNCERTIFIED_CEILING};
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::p2::{Surface, SurfaceKind};

/// An offset sheet's definition: the base `S`, the distance `d` along its NURB normal, and
/// the certified bound of the net from `S + d n` (module docs).
#[derive(Debug, Clone)]
pub struct OffsetDefinition {
    /// The surface the offset is of (the sub-net the sheet was certified on).
    pub base: Surface,
    /// The signed distance along the base's NURB normal.
    pub distance: f64,
    /// The certified bound of the net from the definition at the same parameters.
    pub bound: f64,
    /// How the net's parameters reach the base's.
    pub map: OffsetMap,
    /// Not in the record: the net was built with "Certify geometry" off, and `bound` is its
    /// sampled estimate, not proved ([`OffsetDefinition::prove_in_place`] proves it).
    pub uncertified: bool,
}

/// Not upstream (check-once): the content digest ([`crate::geom::content`]) of everything an
/// offset sheet's definition evaluates and states: its base, distance, bound and parameter map,
/// and whether the bound was proved. So the faces of a shell are tested once by the body check,
/// and a later feature that leaves them as they were finds them clean.
impl crate::geom::content::Content for OffsetDefinition {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            base,
            distance,
            bound,
            map: OffsetMap { a, b, swapped },
            uncertified,
        } = self;
        d.tag(0x0FFD);
        base.content(d)?;
        d.f64(*distance);
        d.f64(*bound);
        d.f64s(a);
        d.f64s(b);
        d.bool(*swapped);
        d.bool(*uncertified);
        Some(())
    }
}

impl OffsetDefinition {
    /// The offset of `base` by `distance`, its net certified within `bound`, at the base's
    /// own parameters.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a distance not finite or a bound not finite and non-negative.
    pub fn new(base: Surface, distance: f64, bound: f64) -> Result<Self> {
        if !distance.is_finite() {
            return Err(SolidError::invalid_input(OP, "the distance is finite"));
        }
        if !(bound.is_finite() && bound >= 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the bound is finite and non-negative",
            ));
        }
        Ok(Self {
            base,
            distance,
            bound,
            map: OffsetMap::default(),
            uncertified: false,
        })
    }

    /// Whether the net was built with "Certify geometry" off: its bound is a sampled
    /// estimate, not proved ([`OffsetDefinition::prove_in_place`] proves it).
    #[must_use]
    pub const fn is_uncertified(&self) -> bool {
        self.uncertified
    }

    /// The base.
    #[must_use]
    pub const fn base(&self) -> &Surface {
        &self.base
    }

    /// The signed distance along the base's NURB normal.
    #[must_use]
    pub const fn distance(&self) -> f64 {
        self.distance
    }

    /// The net's certified distance from the definition.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        self.bound
    }

    /// Whether the definition follows a motion of its net by `scale`: under a rigid motion
    /// and a uniform positive scale only, the rule a sweep's follows
    /// ([`ProceduralSweep::follows`]).
    #[must_use]
    pub fn follows(scale: Option<Vec3>) -> bool {
        ProceduralSweep::follows(scale)
    }

    /// Adds the rounding of moving the net `net` (already moved) to the bound, as a moved
    /// sweep's ([`ProceduralSweep::add_motion_rounding`]).
    ///
    /// # Errors
    ///
    /// Those of reading the net.
    pub fn add_motion_rounding(&mut self, net: &BSplineSurface) -> Result<()> {
        self.bound = round_up(self.bound + transform_rounding(net)?);
        Ok(())
    }

    /// The definition a record holds, exactly: the base as its stored numbers, the distance,
    /// the bound and the map. Not checked against a net: [`OffsetDefinition::recertify`]
    /// does that.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a record its structural check refuses
    /// ([`OffsetDefinitionRecord::validate`]) or a map that is singular; those of the base's
    /// NURBS and of [`OffsetDefinition::new`].
    pub fn from_record(_k: &Kernel, rec: &OffsetDefinitionRecord) -> Result<Self> {
        rec.validate()
            .map_err(|e| SolidError::invalid_input(OP, e.reason))?;
        if rec.distance == 0.0 {
            return Err(SolidError::invalid_input(
                OP,
                "an offset by zero is its base",
            ));
        }
        if rec.map.b.contains(&0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "an offset's map is not singular",
            ));
        }
        let base = Surface::from(surface_of(&rec.base)?);
        let mut def = Self::new(base, rec.distance, rec.bound)?;
        def.map = OffsetMap {
            a: rec.map.a,
            b: rec.map.b,
            swapped: rec.map.swapped,
        };
        Ok(def)
    }

    /// The net's parameter in `u` (or v) became `w'` with `w = alpha + beta w'` (a reversal
    /// or reparametrisation of the net): the map follows.
    pub(crate) fn reparametrize_map(&mut self, u: bool, alpha: f64, beta: f64) {
        // the net's u reaches the base's first parameter unless swapped
        let idx = usize::from(u == self.map.swapped);
        if let (Some(a), Some(&b)) = (self.map.a.get_mut(idx), self.map.b.get(idx)) {
            *a += b * alpha;
        }
        if let Some(b) = self.map.b.get_mut(idx) {
            *b *= beta;
        }
    }

    /// The net's u and v swapped: the map follows.
    pub(crate) fn swap_map(&mut self) {
        self.map.swapped = !self.map.swapped;
    }
}

/// A certificate's bound of a net from the offset of a base, under a map.
pub type NetBound = fn(&Kernel, &Nurb, &Nurb, [AxisMap; 2], f64) -> Result<f64>;

/// The surface of a certified sheet: `net` (the bicubic `G` over `base`'s parameters), its
/// definition the offset of `base` by `distance` within `bound` kept
/// ([`crate::surface::surface::p2::Surface::offset_definition`]).
///
/// # Errors
///
/// Those of [`OffsetDefinition::new`].
pub fn certified_sheet_surface(
    net: Nurb,
    base: Surface,
    distance: f64,
    bound: f64,
) -> Result<Surface> {
    let definition = OffsetDefinition::new(base, distance, bound)?;
    let mut surface = Surface::from(BSplineSurface::from_nurb(net, false));
    surface.set_offset_definition(definition);
    Ok(surface)
}

/// [`certified_sheet_surface`] for a sheet built with "Certify geometry" off
/// ([`crate::offset::construction::sheets::sampled_offset`]): `bound` is its sampled
/// estimate, and the definition is marked so ([`OffsetDefinition::is_uncertified`]).
///
/// # Errors
///
/// Those of [`OffsetDefinition::new`].
pub fn sampled_sheet_surface(
    net: Nurb,
    base: Surface,
    distance: f64,
    bound: f64,
) -> Result<Surface> {
    let mut definition = OffsetDefinition::new(base, distance, bound)?;
    definition.uncertified = true;
    let mut surface = Surface::from(BSplineSurface::from_nurb(net, false));
    surface.set_offset_definition(definition);
    Ok(surface)
}

/// Marks `definition` as built with "Certify geometry" off: its stated bound taken as it is,
/// not proved (a record's face the caller names so, `adopt_unchecked_definitions`).
pub fn mark_uncertified(definition: &mut OffsetDefinition) {
    definition.uncertified = true;
}
