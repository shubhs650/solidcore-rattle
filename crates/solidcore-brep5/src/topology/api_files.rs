// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::api_files` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::tol::USE_DEFAULT;
use crate::kernel::Kernel;
use crate::topology::brep::p10::MakeTopologyOptions;
use crate::topology::brep::p10::TopologyEnv;
use crate::topology::brep::{p2, p3, p5, p7};
use crate::topology::brep_data::BrepData;
use crate::topology::brep_data_write::{self, FromBrepEnv};
use crate::topology::database_io::FileType;
use crate::topology::loopuse::{entity_of_notify_key, notify_ref};
use crate::topology::part_file::{self, Part, PartEnv};
use crate::topology::topology::NotifyRecords;
use crate::topology::{Brep, NamingScheme};

pub const OP_READ_BREP: &str = "topology::api_files::read_brep_from_file";
pub const OP_READ_PART: &str = "topology::api_files::read_part_from_file";
pub const OP_TURN: &str = "topology::api_files::turn_to_nurbs";
const OP_WRITE_BREP: &str = "topology::api_files::write_brep_to_file";
const OP_SLOTS: &str = "topology::api_files::add_curve_output_slots";

/// `SM_BIG_ULONG` (`SmMath.h`): the size no `SmTArray` reaches.
pub const BIG_ULONG: u64 = 99_999_999;

/// `bAscii ? SM_ASCII : SM_BINARY`.
pub const fn file_type(ascii: bool) -> FileType {
    if ascii {
        FileType::Ascii
    } else {
        FileType::Binary
    }
}

/// `SmApiWriteBrepToFile`: `brep` as an SMLib B-rep file, ASCII (`ascii`) or binary, in
/// native formats (`SmBrep::WriteToFile(name, type, TRUE, FALSE, 0.0)`,
/// [`brep_data_write::write_brep_to_file`]); returns the file's contents.
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for no B-rep; those of
/// [`brep_data_write::write_brep_to_file`].
pub fn write_brep_to_file(
    k: &Kernel,
    brep: Option<&Brep>,
    env: &FromBrepEnv<'_>,
    ascii: bool,
) -> Result<Vec<u8>> {
    let Some(brep) = brep else {
        return Err(SolidError::topology(
            OP_WRITE_BREP,
            TopologyFailure::NoBrepGiven,
        ));
    };
    brep_data_write::write_brep_to_file(k, brep, env, file_type(ascii))
}

/// `SmApiAddCurveOutputSlots`: appends `additional` empty (`None`) slots to `curves`
/// after its existing outputs. Nothing changes for `0`.
///
/// # Errors
///
/// `SM_ERR_OUT_OF_MEMORY` when the new size would reach [`BIG_ULONG`] or the slots
/// cannot be allocated; `curves` is then unchanged.
pub fn add_curve_output_slots<T>(curves: &mut Vec<Option<T>>, additional: u64) -> Result<()> {
    let old_size = curves.len() as u64;
    if additional == 0 {
        return Ok(());
    }
    // a size past SM_BIG_ULONG, or past what the platform can index, is too many
    let too_many = || {
        let fits_below = BIG_ULONG.wrapping_sub(old_size).min(usize::MAX as u64);
        SolidError::topology(
            OP_SLOTS,
            TopologyFailure::TooManyOutputSlots {
                asked: additional,
                fits_below,
            },
        )
    };
    if additional >= BIG_ULONG.wrapping_sub(old_size) {
        return Err(too_many());
    }
    let n = usize::try_from(additional).map_err(|_| too_many())?;
    curves
        .try_reserve_exact(n)
        .map_err(|_| SolidError::topology(OP_SLOTS, TopologyFailure::AllocationFailed))?;
    curves.resize_with(curves.len() + n, || None);
    Ok(())
}
