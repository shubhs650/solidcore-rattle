// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `check` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;
use std::fmt::Write as _;

use solidcore::geom::assert_array::{obj_type_string, AssertArray, AssertReport, ObjectKey};
use solidcore::geom::tol::ANG_TOL_DEG;
use solidcore::topology::brep::validation::{
    check_brep_local, check_brep_scoped, edge_of_report_key, BrepCheck,
    CheckLevel as KernelCheckLevel,
};

/// What a check holds the tolerance pass to: [`ValidityScope::Stitched`] for a body a stitch produced.
pub(crate) use solidcore::topology::brep::validation::ValidityScope;
use solidcore::topology::edgeuse::p1::blend_gap_samples;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::topology::Brep;
use solidcore::topology::NamingScheme;
use solidcore::topology::{EdgeId, FaceId};
use solidcore::EntityRef;
use solidcore::SolidError;
use crate::order::Order;
use crate::{Error, Result};
