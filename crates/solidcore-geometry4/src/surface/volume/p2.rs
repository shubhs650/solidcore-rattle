// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p2` has in this crate, besides all that the crates below have under this name.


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
use crate::topology::database_io::{
    DatabaseReader, DatabaseWriter, FileType, InputStream, MAX_READ_NESTING, NESTING_LIMIT_REASON,
};

use super::p1::Discontinuities3d;
use super::p1::EvalOptions;
use super::p1::BEND_VOLUME_TYPE;
use super::p1::B_SPLINE_VOLUME_TYPE;
use super::p1::TRANSFORM_TYPE;
use super::p1::TWIST_VOLUME_TYPE;
use super::p1::UNBEND_VOLUME_TYPE;
use super::p1::VOLUME_TYPE;

pub const OP_BOX: &str = "surface::volume::p2::Volume::evaluate_bounding_box";
pub const OP_MAP_BOX: &str = "surface::volume::p2::Volume::map_pseudo_box";
pub const OP_INV: &str = "surface::volume::p2::Volume::inv_evaluate_point";
pub const OP_READ: &str = "surface::volume::p2::Volume::read_from_db";
pub const OP_WRITE: &str = "surface::volume::p2::Volume::write_to_db";

/// The ASCII label after the next-map flag (`SmVolume::WriteToDB`).
pub const NEXT_MAP_LABEL: &str = " : 1 = with NextMap, 0 = without \n";
/// The ASCII label after the orient-map flag (`SmVolume::WriteToDB`).
pub const ORIENT_MAP_LABEL: &str = " : 1 = with OrientMap, 0 = without \n";

/// Samples per box edge and per face iso line of the box samplers (`lSmpCnt`).
pub const SAMPLE_COUNT: usize = 5;

/// The edges of the box samplers as corner index pairs, over the corner order
/// `000 010 100 110 001 011 101 111`.
pub const SAMPLE_EDGES: [(usize, usize); 12] = [
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 0),
    (4, 5),
    (5, 6),
    (6, 7),
    (7, 4),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// The faces of the box samplers as two corner index pairs (`i0 i1`, `j0 j1`).
pub const SAMPLE_FACES: [[usize; 4]; 6] = [
    [0, 1, 2, 3],
    [4, 5, 6, 7],
    [0, 4, 1, 5],
    [2, 6, 3, 7],
    [0, 4, 2, 6],
    [1, 5, 3, 7],
];

/// The result of an inverse point map (`InvEvaluatePoint`, `InvMapPoint`): the
/// success flag, the found points and their gaps (the distance from the target to
/// each point's image).
#[derive(Debug, Clone, PartialEq)]
pub struct InvPoints {
    /// `rbSuccess`.
    pub success: bool,
    /// The parameter-space (`InvEvaluatePoint`) or in-space (`InvMapPoint`) points.
    pub points: Vec<Point3>,
    /// `rdGaps`, one per point.
    pub gaps: Vec<f64>,
}

/// The solution handle of the inverse point maps, whose solutions never leave them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoHandle;

impl SolutionObject for NoHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Volume
    }
}

/// `a * p + (1 - a) * q` as upstream writes it.
pub fn blend(a: f64, p: Point3, q: Point3) -> Point3 {
    a * p + (1.0 - a) * q
}

/// `b.x * dx + b.y * dy + b.z * dz` (a basis vector mapped by the first partials).
pub fn project_basis(b: Vec3, dx: Vec3, dy: Vec3, dz: Vec3) -> Vec3 {
    b.x * dx + b.y * dy + b.z * dz
}

/// Optional box outputs of the samplers.
pub struct BoxOuts<'a> {
    pub proj_box: Option<&'a mut Extent3d>,
    pub proj_pseudo_box: Option<&'a mut PseudoBox>,
}

impl BoxOuts<'_> {
    pub fn add(&mut self, p: Point3) {
        if let Some(b) = self.proj_box.as_deref_mut() {
            b.add_point(p);
        }
        if let Some(pb) = self.proj_pseudo_box.as_deref_mut() {
            pb.add_point(p);
        }
    }

    pub fn set_unbounded(&mut self) {
        if let Some(b) = self.proj_box.as_deref_mut() {
            b.set_unbounded();
        }
        if let Some(pb) = self.proj_pseudo_box.as_deref_mut() {
            pb.set_unbounded();
        }
    }
}

/// [`SolidError::Unsupported`] marking undefined behaviour upstream in the reader.
pub const fn unsupported(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP_READ,
        reason,
    }
}

/// The result of a read whose status upstream ignores: `None` on failure, but
/// [`SolidError::Unported`], the undefined cases ([`SolidError::Unsupported`]) and
/// the nesting bound of [`DatabaseReader::enter_nested`] (not upstream: swallowing
/// it would return a shorter chain instead of an error) propagate.
pub fn ignore_read<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::Unsupported { .. }),
        ) => Err(e),
        Err(e)
            if matches!(
                &e,
                SolidError::InvalidInput { reason, .. } | SolidError::PortInvariant { reason, .. }
                    if *reason == NESTING_LIMIT_REASON
            ) =>
        {
            Err(e)
        }
        Err(_) => Ok(None),
    }
}

/// The status of a call upstream ignores, except that [`SolidError::Unported`] and
/// the undefined cases ([`SolidError::Unsupported`]) propagate.
pub fn ignore_defined(r: Result<()>) -> Result<()> {
    ignore_read(r).map(|_| ())
}

/// [`SolidError::Unsupported`] for a box mapping upstream reaches through a null
/// pointer.
pub const fn undefined_box(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP_BOX,
        reason,
    }
}

/// A `SmBoolean` flag: `>>` then `GoToNextLine` in ASCII (an extraction that cannot
/// start leaves `FALSE`), `ReadBoolean` in binary.
pub fn read_flag(db: &mut DatabaseReader) -> Result<i32> {
    if db.file_type() == FileType::Ascii {
        let v = db
            .in_stream_mut()
            .and_then(InputStream::extract_int)
            .unwrap_or(0);
        db.go_to_next_line();
        Ok(v)
    } else {
        db.read_boolean()
    }
}

/// A `SmBoolean` flag with its ASCII label (`<< flag << label`), `WriteBoolean` in
/// binary: the write side of [`read_flag`].
pub fn write_flag(db: &mut DatabaseWriter, flag: i32, label: &str) {
    if db.file_type() == FileType::Ascii {
        db.out_i64(flag.into());
        db.out_str(label);
    } else {
        db.write_boolean(flag);
    }
}

/// A map type after a "has map" flag (`ReadType`, status ignored); a type that is
/// never assigned is undefined upstream.
pub fn read_map_type(db: &mut DatabaseReader) -> Result<i64> {
    match db.read_type(false) {
        Ok(h) => h
            .type_code
            .ok_or_else(|| unsupported("map type not read (uninitialised type upstream)")),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Err(unsupported(
            "map type not read (uninitialised type upstream)",
        )),
    }
}
