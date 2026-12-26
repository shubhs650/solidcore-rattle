// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::topology::brep::validation::assert_valid::*;

pub mod tangent_sections;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::object_info;
use super::Object;
use super::PointerCheck;
use super::UV_TRIM_SPACE;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::{
    obj_type_string, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::UNDEF_DOUBLE;
use crate::topology::{Brep, BrepId, FaceId, NamingScheme};
