// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::transform` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::transform::*;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::inverse_3x3;
use crate::geom::geom_utility::p2::{inverse_4x4, mult_4x4};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::INFINITE_PARAMETER;
use crate::surface::volume::p1::{
    is_kind_of as volume_is_kind_of, Discontinuities3d, Volume, VolumeKind,
};
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// Methods of [`Transform`] that need more than its own crate has.
pub trait TransformInGeometry: Sized {
    fn has_discontinuities_simple(&self, disconts: Option<&mut Discontinuities3d>) -> bool;
    fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Volume>;
}

impl TransformInGeometry for Transform {
    /// A transform has no internal discontinuities (`HasDiscontinuitiesSimple`);
    /// `disconts` (upstream's optional `pOptDisconts`) is reset.
    fn has_discontinuities_simple(&self, disconts: Option<&mut Discontinuities3d>) -> bool {
        if let Some(d) = disconts {
            d.init();
        }
        false
    }

    /// Reads a transform volume from a database stream: the four matrix rows, then
    /// the volume base data (`ReadFromDB`), whose status upstream ignores.
    ///
    /// # Errors
    ///
    /// A failed binary matrix read; the base read's undefined cases
    /// ([`SolidError::Unsupported`]) and [`SolidError::Unported`].
    fn read_from_db(db: &mut DatabaseReader, version: u64) -> Result<Volume> {
        let mut t = Self::IDENTITY;
        if db.file_type() == FileType::Ascii {
            for r in 0..4 {
                if let Some(stream) = db.in_stream_mut() {
                    for c in 0..4 {
                        if let Some(v) = stream.extract_double() {
                            if let Some(cell) = t.m.get_mut(r).and_then(|row| row.get_mut(c)) {
                                *cell = v;
                            }
                        }
                    }
                }
                db.go_to_next_line();
            }
        } else {
            for r in 0..4 {
                for c in 0..4 {
                    let v = db.read_double()?;
                    if let Some(cell) = t.m.get_mut(r).and_then(|row| row.get_mut(c)) {
                        *cell = v;
                    }
                }
            }
        }
        let mut volume = Volume::new(VolumeKind::Transform(t));
        // read base class data (status ignored)
        ignore_read(volume.read_base_from_db(db, version))?;
        Ok(volume)
    }
}
