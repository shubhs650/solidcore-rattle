// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::record` has in this crate, besides all that the crates below have under this name.


use super::{Motion, NormalOffsetSource, ProceduralSweep, RadialLaw, ScrewMotion, SweepMap};
use crate::error::{Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::Point2;
use crate::surface::procedural_blend::convert::{curve_of, curve_record};
use crate::surface::procedural_blend::record::NurbsCurveRecord;
use crate::topology::FaceId;

const OP_ADOPT: &str = "surface::procedural_sweep::record::adopt_sweeps";

/// A radial law's numbers.
#[derive(Debug, Clone, PartialEq)]
pub struct LawRecord {
    /// The unit direction, square to the axis.
    pub direction: [f64; 3],
    /// The angles, radians of turn, strictly ascending.
    pub angles: Vec<f64>,
    /// The offset at each angle.
    pub offsets: Vec<f64>,
}

/// A screw-swept wall's definition: [`ProceduralSweep`] with a screw motion, field for field.
#[derive(Debug, Clone, PartialEq)]
pub struct SweepRecord {
    /// The profile, as stored.
    pub profile: NurbsCurveRecord,
    /// A point of the axis.
    pub origin: [f64; 3],
    /// The unit axis.
    pub axis: [f64; 3],
    /// The rise per turn, signed (positive is right-handed about the axis).
    pub pitch: f64,
    /// The radial law, if any.
    pub law: Option<LawRecord>,
    /// The net's stations across the turns, radians.
    pub stations: Vec<f64>,
    /// Each span's half angle.
    pub halves: Vec<f64>,
    /// The map's terms `(a, b, swapped)` ([`ProceduralSweep::definition_map`]).
    pub map: ([f64; 2], [f64; 2], bool),
    /// The bound the kernel held.
    pub bound: f64,
    /// The analytic affine source, when the stored profile fits its normal offset.
    pub normal_offset: Option<NormalOffsetSource>,
}

pub fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The definition a record holds, rebuilt as a wall's label ([`ProceduralSweep::is_label`]): the
/// same checks as [`ProceduralSweep::create`]'s, its bound the record's (a label's is never read
/// as one, so it is not proved again).
///
/// # Errors
///
/// `InvalidInput` for a map whose terms are not finite or whose scales are nought, or a bound
/// that is not finite and nonnegative; those of rebuilding the profile, the motion and the law,
/// and of [`ProceduralSweep::create`]'s checks.
pub fn sweep_of(r: &SweepRecord) -> Result<ProceduralSweep> {
    let law = match &r.law {
        Some(l) => Some(RadialLaw::new(
            Vec3::new(l.direction[0], l.direction[1], l.direction[2]),
            l.angles.clone(),
            l.offsets.clone(),
        )?),
        None => None,
    };
    let motion = ScrewMotion::new(
        Point3::new(r.origin[0], r.origin[1], r.origin[2]),
        Vec3::new(r.axis[0], r.axis[1], r.axis[2]),
        r.pitch,
        law,
    )?;
    let (a, b, swapped) = r.map;
    let finite = a.iter().chain(&b).all(|x| x.is_finite()) && b.iter().all(|&x| x != 0.0);
    if !finite {
        return Err(SolidError::invalid_input(
            OP_ADOPT,
            "a sweep's map has finite terms and non-zero scales",
        ));
    }
    if !(r.bound.is_finite() && r.bound >= 0.0) {
        return Err(SolidError::invalid_input(
            OP_ADOPT,
            "a sweep's bound is finite and nonnegative",
        ));
    }
    let profile = curve_of(&r.profile)?;
    let mut sweep = match r.normal_offset {
        Some(source) => {
            ProceduralSweep::create_normal_offset(&profile, motion, &r.stations, &r.halves, source)?
        }
        None => ProceduralSweep::checked(&profile, motion, &r.stations, &r.halves)?,
    };
    sweep.map = SweepMap { a, b, swapped };
    sweep.bound = r.bound.max(sweep.bound);
    sweep.label = true;
    Ok(sweep)
}
