// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::geometry_write` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::geometry_write::*;

use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::ball_patch::BallPatch;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::topology::database_io::{DatabaseWriter, FileType};

/// `SmBallPatch::WriteToDB` (the fork's f8e6709): the centre and the radius, then the
/// net's `SmBSplineSurface` record.
pub fn write_ball_patch(bp: &BallPatch, db: &mut DatabaseWriter, version: u64) -> Result<()> {
    let c = bp.centre();
    let values = [c.x, c.y, c.z, bp.radius()];
    if is_ascii(db) {
        for &v in &values {
            db.out_f64(v);
            db.out_str(" ");
        }
        db.out_str(" SmBallPatch centre, radius\n");
    } else {
        db.write_doubles(&values);
    }
    bp.net().write_to_db(db, version)
}
