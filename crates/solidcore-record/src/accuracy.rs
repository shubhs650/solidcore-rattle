// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! How exactly a drawn curve stands for its source ([`CurveAccuracy`]): [`cad_values`]'
//! (kernel-neutral), re-exported under the record's path. Scaling it with a view is ops'
//! (`solidcore_ops::hlr::scaled`).
pub use cad_values::accuracy::CurveAccuracy;
