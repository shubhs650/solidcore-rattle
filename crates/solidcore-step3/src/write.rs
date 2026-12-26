// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `write` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_step1::write::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::HashMap;
use std::collections::hash_map::Entry;
use std::fmt::Write as _;
use std::hash::{BuildHasherDefault, Hasher};

use crate::geom::{
    Associated, Axis1, BSplineCurve, BSplineSurface, Curve, CurveForm, KnotSpec, Logical, P3, Placement, PreferredRep, Surface, SurfaceCurveKind,
    SurfaceForm, Trim, TrimPreference,
};
use crate::p21::Param;

pub mod product;
