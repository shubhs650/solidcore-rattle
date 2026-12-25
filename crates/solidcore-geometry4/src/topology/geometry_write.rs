// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::geometry_write` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::topology::database_io::{DatabaseWriter, FileType};

pub const OP_WRITE: &str = "topology::geometry_write::write_surface";
const NOT_IN_PLAN: &str = "(not in plan)";

/// `sm_WriteCurve`: a curve of a definition, its type header with its dimension, then
/// its record.
pub fn write_definition_curve(c: &BSplineCurve, db: &mut DatabaseWriter, version: u64) -> Result<()> {
    db.write_type(c.type_code(), Some(c.dim()));
    c.write_to_db(db, version)
}

pub fn unported(symbol: &'static str) -> SolidError {
    SolidError::unported(symbol, NOT_IN_PLAN)
}

pub fn check_depth(depth: usize) -> Result<()> {
    if depth > MAX_GEOMETRY_NESTING {
        return Err(SolidError::invalid_input(
            OP_WRITE,
            "geometry nested too deeply",
        ));
    }
    Ok(())
}

pub fn is_ascii(db: &DatabaseWriter) -> bool {
    db.file_type() == FileType::Ascii
}
