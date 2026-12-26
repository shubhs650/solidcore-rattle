// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry5::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry6::curve::crv_in_volume::*;
pub(crate) use ::solidcore_geometry8::curve::crv_in_volume::*;
use crate::methods::*;

use crate::curve::curve::p2::{
    at, evaluate_continuity, is_kind_of as curve_is_kind_of, Curve, CurveEvaluate, KnotsWithStatus,
    BSPLINE_CURVE_TYPE, CRV_IN_VOLUME_TYPE,
};
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::p8::volume_discontinuity_intervals;
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE, BOUNDED_INFINITE_PARAM, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::srf_in_volume::transform_axis2_placement;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::volume::p1::{
    lift_first_derivative, lift_second_derivative, lift_third_derivative,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, FileType};

// ---- exact B-spline images ------------------------------------------------------------

/// `MakeExactBSpline1stOutCurve(eInputSpace, rInputCurve, rpNewCurve)` of one map (no
/// compounding), from in-space when `in_space` (`SM_VS_IN_SPACE`), else from parameter
/// space: `None` when the map cannot produce an exact B-spline.
///
/// `SmVolume` and `SmBSplineVolume` never can (header bodies); `SmTransform` copies a
/// B-spline-derived curve and transforms it by its placement when the matrix is a
/// right-handed unit orthonormal one (upstream asserts the orient map is NULL for a
/// parameter-space input and uses the same mapping either way); the bend, unbend and
/// twist overrides are [`BendVolume::make_exact_b_spline_1st_out_curve`](crate::surface::bend_volume::BendVolume::make_exact_b_spline_1st_out_curve)
/// and its unbend and twist counterparts.
fn make_exact_b_spline_1st_out_curve(
    k: &Kernel,
    map: &Volume,
    in_space: bool,
    curve: &Curve,
) -> Result<Option<Curve>> {
    match map.kind() {
        VolumeKind::Base | VolumeKind::BSpline(_) => Ok(None),
        VolumeKind::Transform(t) => {
            // for geometry derived from SmBSpline
            if curve.is_kind_of(BSPLINE_CURVE_TYPE) {
                // for Transforms which can be represented by SmAxis2Placement mappings
                if let Some(placement) = transform_axis2_placement(t) {
                    // copy and transform the curve (statuses ignored)
                    let mut new_curve = curve.copy(k)?;
                    ignored(new_curve.transform(k, &placement, None))?;
                    return Ok(Some(new_curve));
                }
            }
            Ok(None)
        }
        VolumeKind::Bend(b) => b.make_exact_b_spline_1st_out_curve(k, map, in_space, curve),
        VolumeKind::Unbend(u) => u.make_exact_b_spline_1st_out_curve(k, map, in_space, curve),
        VolumeKind::Twist(t) => t.make_exact_b_spline_1st_out_curve(k, map, in_space, curve),
    }
}

/// `SmVolume::MakeExactBSplineOutCurveFromInSpace`: `curve` projected exactly through
/// every compounded map, or `None` when one cannot.
fn make_exact_b_spline_out_curve_from_in_space(
    k: &Kernel,
    volume: &Volume,
    in_space_curve: &Curve,
) -> Result<Option<Curve>> {
    // init output and locals
    let mut this_map = Some(volume);
    let mut this_in_space: Option<Curve> = None;

    // for every compounding map
    let mut depth = 0;
    while let Some(map) = this_map {
        depth += 1;
        if depth > MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                OP_EXACT,
                "volume chain deeper than MAX_GEOMETRY_NESTING",
            ));
        }
        // see if the current InSpaceCurve can project exactly to the Next OutSpace
        let input = this_in_space.as_ref().unwrap_or(in_space_curve);
        let Some(new_curve) = make_exact_b_spline_1st_out_curve(k, map, true, input)? else {
            // return NULL when an exact projection was not possible
            return Ok(None);
        };

        // set up for the next iteration
        this_in_space = Some(new_curve);
        this_map = map.next_map();
    }
    Ok(this_in_space)
}

/// `SmVolume::MakeExactBSplineOutCurveFromParamSpace`: the first map from parameter
/// space, then every compounded map from in-space; `None` when one cannot.
fn make_exact_b_spline_out_curve_from_param_space(
    k: &Kernel,
    volume: &Volume,
    param_space_curve: &Curve,
) -> Result<Option<Curve>> {
    // for 1st volume mapping - Get 1stOutSpace project if possible
    let Some(mut new_curve) =
        make_exact_b_spline_1st_out_curve(k, volume, false, param_space_curve)?
    else {
        // return NULL when an exact projection was not possible
        return Ok(None);
    };

    // for every subsequent compounding map
    let mut this_map = volume.next_map();
    let mut depth = 1;
    while let Some(map) = this_map {
        depth += 1;
        if depth > MAX_GEOMETRY_NESTING {
            return Err(SolidError::invalid_input(
                OP_EXACT,
                "volume chain deeper than MAX_GEOMETRY_NESTING",
            ));
        }
        // see if the current InSpaceCurve can project exactly to the Next OutSpace
        let Some(next) = make_exact_b_spline_1st_out_curve(k, map, true, &new_curve)? else {
            // return NULL when an exact projection was not possible
            return Ok(None);
        };
        new_curve = next;
        this_map = map.next_map();
    }
    Ok(Some(new_curve))
}

/// Methods of [`CrvInVolume`] that need more than its own crate has.
pub trait CrvInVolumeInGeometry9: Sized {
    fn make_exact_b_spline_if_possible_with(&self, k: &Kernel) -> Result<Option<Curve>>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl CrvInVolumeInGeometry9 for CrvInVolume {
    /// `MakeExactBSplineIfPossible`: the exact B-spline equivalent (upstream an
    /// `SmBSplineCurve` or a derived kind) of the base curve mapped through every
    /// compounded map of the volume to its final out-space; `None` (upstream `NULL`
    /// with `SM_SUCCESS`) when a map cannot produce one.
    ///
    /// # Errors
    ///
    /// Those of the curve copies (a twist copies any input curve; upstream then
    /// dereferences the `NULL` a failed `Copy` leaves); [`SolidError::Unported`] from
    /// the curve and volume services; `InvalidInput` for a volume chain deeper than
    /// `MAX_GEOMETRY_NESTING`.
    fn make_exact_b_spline_if_possible_with(&self, k: &Kernel) -> Result<Option<Curve>> {
        // Ask Volume to make exact BSpline if Possible
        if self.in_param_space {
            make_exact_b_spline_out_curve_from_param_space(k, &self.volume, &self.curve)
        } else {
            make_exact_b_spline_out_curve_from_in_space(k, &self.volume, &self.curve)
        }
    }

    /// Reads a curve in volume from `db` (database version `version`) (`ReadFromDB`):
    /// the cache flag, the base curve (type header and data), the parameter-space
    /// flag, the volume (type header and data) and, when cached, the breaks and
    /// their continuities. The new object owns both parts (owner flag 3).
    ///
    /// # Errors
    ///
    /// Those of the reads and of the base curve's reader; [`SolidError::Unported`]
    /// from the volume reader; [`SolidError::InvalidInput`] for an unreadable type
    /// header, a count larger than the input or an unknown continuity code.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let ascii = db.file_type() == FileType::Ascii;
        let no_stream = || SolidError::invalid_input(OP_READ, "no input stream");

        // cache flag
        let need_knots = if ascii {
            let v = db
                .in_stream_mut()
                .ok_or_else(no_stream)?
                .extract_int()
                .ok_or_else(|| SolidError::invalid_input(OP_READ, "cache flag not read"))?;
            db.go_to_next_line();
            v != 0
        } else {
            db.read_boolean()? != 0
        };

        // nested curve
        if ascii {
            db.go_to_next_line();
        }
        let header = db.read_type(true)?;
        let curve_type = header
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "curve type not read"))?;
        let curve_dim = header
            .dim
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "curve dimension not read"))?;
        let curve = Curve::read_from_db(k, curve_type, db, curve_dim, version)?;

        // bInParamSpace value (extracted as text in either file type; the empty
        // object's TRUE stays when the extraction is skipped)
        let in_param_space = db
            .in_stream_mut()
            .ok_or_else(no_stream)?
            .extract_int()
            .is_none_or(|v| v != 0);
        db.go_to_next_line();

        // compounding volume
        if ascii {
            db.go_to_next_line();
        }
        let volume_type = db
            .read_type(false)?
            .type_code
            .ok_or_else(|| SolidError::invalid_input(OP_READ, "volume type not read"))?;
        let volume = volume_read_from_db(volume_type, db, version)?;

        // when appropriate - knots
        let mut breaks = Vec::new();
        let mut conts = Vec::new();
        if !need_knots {
            let count = if ascii {
                let n = db
                    .in_stream_mut()
                    .ok_or_else(no_stream)?
                    .extract_ulong()
                    .ok_or_else(|| SolidError::invalid_input(OP_READ, "break count not read"))?;
                db.go_to_next_line();
                n
            } else {
                db.read_ulong()?
            };
            let count = usize::try_from(count)
                .map_err(|_| SolidError::invalid_input(OP_READ, "break count too large"))?;
            db.ensure_available(count, if ascii { 1 } else { 8 }, OP_READ)?;

            // read every knot
            if ascii {
                let s = db.in_stream_mut().ok_or_else(no_stream)?;
                for _ in 0..count {
                    breaks.push(s.extract_double().unwrap_or(0.0));
                }
                if count > 0 {
                    db.go_to_next_line();
                }
            } else {
                breaks = db.read_doubles(count)?;
            }

            // read every Continuity
            let mut codes = Vec::new(); // grown as read: count comes from the file
            if ascii {
                let s = db.in_stream_mut().ok_or_else(no_stream)?;
                for _ in 0..count {
                    codes.push(s.extract_ulong().unwrap_or(0) as i64);
                }
                if count > 0 {
                    db.go_to_next_line();
                }
            } else {
                for _ in 0..count {
                    codes.push(db.read_ulong()? as i64);
                }
            }
            for c in codes {
                conts.push(continuity_from_code(c).ok_or_else(|| {
                    SolidError::invalid_input(OP_READ, "unknown continuity code")
                })?);
            }
        }

        // load obj
        Ok(Self {
            curve,
            in_param_space,
            volume,
            need_breaks: need_knots,
            breaks,
            conts,
            owner_flag: 3,
            // no SetOwner after the read
            owner_links: 0,
        })
    }
}
