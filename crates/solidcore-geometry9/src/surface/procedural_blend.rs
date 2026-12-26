// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::*;
use crate::methods::*;

pub(crate) mod bead {
    pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
}
pub(crate) mod convert {
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
}
pub mod corner;
pub mod exact;
pub(crate) mod offset {
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::offset::*;
}

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// `sm_ReadCurve`: a curve of a definition (its type header with its dimension, then its
/// record), which must be a B-spline; it evaluates past its ends.
fn read_curve(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<BSplineCurve> {
    let header = db.read_type(true)?;
    let ty = header
        .type_code
        .ok_or_else(|| SolidError::invalid_input(OP_READ, "curve type not read"))?;
    let curve = Curve::read_from_db(k, ty, db, header.dim.unwrap_or(0), version)?;
    match curve.into_kind() {
        CurveKind::BSpline(mut b) => {
            b.set_out_of_bounds_enabled(true);
            Ok(b)
        }
        // "a curve of its definition is not a B-spline"
        _ => Err(SolidError::surface(
            OP_READ,
            SurfaceFailure::BlendCurveNotBSpline,
        )),
    }
}

/// Methods of [`ProceduralBlend`] that need more than its own crate has.
pub trait ProceduralBlendInGeometry9: Sized {
    fn create(
        k: &Kernel,
        net: &BSplineSurface,
        input: &BlendDefinitionInput<'_>,
        thumbweight_is_valid: impl Fn(u32, f64) -> bool,
    ) -> Result<Self>;
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self>;
}

impl ProceduralBlendInGeometry9 for ProceduralBlend {
    /// `SmProceduralBlend::Create`: a blend by its definition on the net `net`, every
    /// input copied.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`, named) for an order out of
    /// 0 to 4, inconsistent chamfer sizes or reference offsets, n >= 2 with a law or
    /// an invalid thumbweight, sides other than +-1, a constant round's offsets or
    /// the bound not finite and positive, a circle's offsets that differ, and supports
    /// nested deeper than [`BLEND_MAX_DEPTH`]; those of copying a support.
    fn create(
        k: &Kernel,
        net: &BSplineSurface,
        input: &BlendDefinitionInput<'_>,
        thumbweight_is_valid: impl Fn(u32, f64) -> bool,
    ) -> Result<Self> {
        let order = input.order;
        if order > MAX_ORDER {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a section's order is 0 to 4",
            ));
        }
        // The chord's sizes and reference wedge must agree with its offsets.
        let chamfer_held = match (&input.chamfer, order, input.law) {
            (Some(c), 0, None) => {
                c.validate()?;
                c.holds_signed(input.offsets)
            }
            (None, 1..=MAX_ORDER, _) => true,
            _ => false,
        };
        if !chamfer_held {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a chord is a chamfer of two offsets its sizes give, and only a chord is",
            ));
        }
        if order >= 2 && (input.law.is_some() || !thumbweight_is_valid(order, input.thumbweight)) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "a G^n section needs a ball of one radius and a thumbweight below 1 or the equal area rule",
            ));
        }
        for side in input.sides {
            if side != 1.0 && side != -1.0 {
                return Err(SolidError::invalid_input(
                    OP_CREATE,
                    "a support's side is +1 or -1",
                ));
            }
        }
        let lengths = if order == 0 {
            input.offsets.map(f64::abs)
        } else {
            input.offsets
        };
        // The chamfer's signed offsets were already checked against its setbacks.
        if order != 0 && input.law.is_none() {
            for offset in lengths {
                if !(offset.is_finite() && offset > 0.0) {
                    return Err(SolidError::invalid_input(
                        OP_CREATE,
                        "the ball's radius is finite and positive",
                    ));
                }
            }
            if order == 1 && input.offsets[0] != input.offsets[1] {
                return Err(SolidError::invalid_input(
                    OP_CREATE,
                    "a circle's ball has one radius",
                ));
            }
        }
        if !(input.bound.is_finite() && input.bound > 0.0) {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "the net's bound is finite and positive",
            ));
        }
        let mut depth = 1;
        for support in input.supports {
            let inner = support_depth(support);
            if inner > 0 {
                depth = depth.max(inner + 1);
            }
        }
        if depth > BLEND_MAX_DEPTH {
            return Err(SolidError::invalid_input(
                OP_CREATE,
                "blends nest at most 3 definitions deep",
            ));
        }
        let [s0, s1] = input.supports;
        let supports = [Box::new(s0.copy(k)?), Box::new(s1.copy(k)?)];
        let [seed0, seed1] = input.seeds;
        let shared = shared_profile_of(
            k,
            input.supports,
            input.sides,
            input.seeds,
            order == 1 && input.law.is_none(),
            input.bound,
        )?;
        let def = BlendDefinition {
            supports,
            sides: input.sides,
            offsets: if input.law.is_none() {
                lengths
            } else {
                [0.0, 0.0]
            },
            law: input.law.map(copy_curve),
            order,
            thumbweight: if order >= 2 { input.thumbweight } else { 0.0 },
            leader: copy_curve(input.leader),
            seeds: [copy_curve(seed0), copy_curve(seed1)],
            bound: input.bound,
            chamfer: input.chamfer,
            map_a: [0.0, 0.0],
            map_b: [1.0, 1.0],
            swapped: false,
            identity: new_identity(),
            uncertified: false,
            shared,
        };
        Ok(Self {
            net: net.copy(),
            def,
        })
    }

    /// `ReadFromDB`: a blend's definition and net, as [`crate::topology::geometry_write`]
    /// writes them (the fork's `SmProceduralBlend::WriteToDB`). A hostile record (an order
    /// out of range, a side other than +-1, a radius or bound not positive, a number not
    /// finite, a singular map, a depth past the cap) is refused as `Create` refuses it.
    /// The supports are read through [`Surface::read_from_db`], which bounds the nesting
    /// ([`DatabaseReader::enter_nested`]); nothing is allocated from a count in the file.
    ///
    /// # Errors
    ///
    /// `SM_ERR` where the ASCII record cannot be read or a curve of the definition is not
    /// a B-spline; `SM_ERR_INVALID_INPUT` for a negative order, a number not finite, a
    /// singular map and those of [`ProceduralBlend::create`]; those of the readers.
    fn read_from_db(k: &Kernel, db: &mut DatabaseReader, version: u64) -> Result<Self> {
        let ascii = db.file_type() == FileType::Ascii;
        let (order, swapped, has_law, values) = if ascii {
            let st = db
                .in_stream_mut()
                .ok_or_else(|| SolidError::surface(OP_READ, SurfaceFailure::NoInputStream))?;
            let order = st.extract_ulong();
            let swapped = st.extract_int();
            let has_law = st.extract_int();
            db.go_to_next_line();
            let mut values = [0.0_f64; 10];
            let st = db
                .in_stream_mut()
                .ok_or_else(|| SolidError::surface(OP_READ, SurfaceFailure::NoInputStream))?;
            let mut read = true;
            for v in &mut values {
                match st.extract_double() {
                    Some(x) => *v = x,
                    None => read = false,
                }
            }
            db.go_to_next_line();
            let failed = db.in_stream().is_none_or(InputStream::fail);
            match (order, swapped, has_law) {
                (Some(o), Some(s), Some(h)) if read && !failed => (o, s != 0, h != 0, values),
                // "its definition could not be read"
                _ => {
                    return Err(SolidError::surface(
                        OP_READ,
                        SurfaceFailure::BlendDefinitionUnreadable,
                    ))
                }
            }
        } else {
            let order = db.read_long()?;
            if order < 0 {
                return Err(SolidError::invalid_input(
                    OP_READ,
                    "a section's order is 1 to 4",
                ));
            }
            let swapped = db.read_boolean()? != 0;
            let has_law = db.read_boolean()? != 0;
            let v = db.read_doubles(10)?;
            let mut values = [0.0_f64; 10];
            for (x, &y) in values.iter_mut().zip(&v) {
                *x = y;
            }
            (order as u64, swapped, has_law, values)
        };
        // a chord's sizes (order 0, not the fork's, #2486): its kind, two sizes and wedge
        let chamfer = if order == 0 {
            let (kind, sizes) = if ascii {
                let st = db
                    .in_stream_mut()
                    .ok_or_else(|| SolidError::surface(OP_READ, SurfaceFailure::NoInputStream))?;
                let kind = st.extract_int();
                let mut sizes = [0.0_f64; 3];
                let mut read = true;
                for v in &mut sizes {
                    match st.extract_double() {
                        Some(x) => *v = x,
                        None => read = false,
                    }
                }
                db.go_to_next_line();
                let failed = db.in_stream().is_none_or(InputStream::fail);
                match kind {
                    Some(kd) if read && !failed => (i64::from(kd), sizes),
                    // "its definition could not be read"
                    _ => {
                        return Err(SolidError::surface(
                            OP_READ,
                            SurfaceFailure::BlendDefinitionUnreadable,
                        ))
                    }
                }
            } else {
                let kind = db.read_long()?;
                let v = db.read_doubles(3)?;
                let mut sizes = [0.0_f64; 3];
                for (x, &y) in sizes.iter_mut().zip(&v) {
                    *x = y;
                }
                (kind, sizes)
            };
            Some(chamfer_of_db(kind, sizes)?)
        } else {
            None
        };
        // the two supports, then the leader and the two seeds, in the file's order
        let read_support = |db: &mut DatabaseReader| -> Result<Surface> {
            if ascii {
                db.go_to_next_line();
            }
            let ty = db
                .read_type(false)?
                .type_code
                .ok_or_else(|| SolidError::invalid_input(OP_READ, "surface type not read"))?;
            Surface::read_from_db(k, ty, db, version)
        };
        let s0 = read_support(db)?;
        let s1 = read_support(db)?;
        if ascii {
            db.go_to_next_line();
        }
        let leader = read_curve(k, db, version)?;
        let read_seed = |db: &mut DatabaseReader| -> Result<BSplineCurve> {
            if ascii {
                db.go_to_next_line();
            }
            read_curve(k, db, version)
        };
        let seed0 = read_seed(db)?;
        let seed1 = read_seed(db)?;
        let law = if has_law {
            if ascii {
                db.go_to_next_line();
            }
            Some(read_curve(k, db, version)?)
        } else {
            None
        };
        let net = BSplineSurface::read_from_db(db, version)?;
        if values.iter().any(|v| !v.is_finite()) {
            return Err(SolidError::invalid_input(
                OP_READ,
                "its definition holds a number that is not finite",
            ));
        }
        let [side0, side1, r0, r1, thumbweight, bound, a0, b0, a1, b1] = values;
        if !(b0 != 0.0 && b1 != 0.0) {
            return Err(SolidError::invalid_input(
                OP_READ,
                "its parametrization is singular",
            ));
        }
        let input = BlendDefinitionInput {
            supports: [&s0, &s1],
            sides: [side0, side1],
            offsets: [r0, r1],
            law: law.as_ref(),
            // (a ULONG past u32 is no order: Create refuses it)
            order: u32::try_from(order).unwrap_or(u32::MAX),
            thumbweight,
            leader: &leader,
            seeds: [&seed0, &seed1],
            bound,
            chamfer,
        };
        let mut blend = Self::create(k, &net, &input, |n, w| {
            GnSectionFsg::is_valid(n as usize, w)
        })?;
        blend.def.map_a = [a0, a1];
        blend.def.map_b = [b0, b1];
        blend.def.swapped = swapped;
        Ok(blend)
    }
}
