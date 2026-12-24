// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! B-rep healing and stitching: closing gaps, merging coincident topology and
//! repairing tolerances of imported models.
//!
//! Upstream: `SmHealData`, `SmHealProbArray`, `SmStitch`, `SmGap` in `source/SMLib`, and
//! `SM_API/SmApiHeal`.

pub mod face_props;
