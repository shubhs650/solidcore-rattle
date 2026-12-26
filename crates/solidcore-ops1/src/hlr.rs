// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `hlr` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::hlr as k;
use solidcore_convert::{record_seg2, record_vec3, vec3};
use solidcore_record::brep::{Brep, Curve, Loop, Surface};
use solidcore_record::{Seg2, Vec3};

pub(crate) use k::{
    EdgeKind, HlrError, Options, PrepareReport, Prepared, Serial, Source, Stats, Unsupported,
    Visibility, Workers, MAX_COORDINATE, MAX_ITEMS, MAX_THREADS, MAX_TRIM_SAMPLES,
};

/// How exactly a drawn curve stands for its source: the record's data type
/// ([`solidcore_record::CurveAccuracy`]).
pub use solidcore_record::CurveAccuracy;
