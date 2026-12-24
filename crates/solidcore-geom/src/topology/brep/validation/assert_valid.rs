// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid` has in this crate, besides all that the crates below have under this name.



use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::assert_array::{
    obj_type_string, AssertArray, AssertReport, ObjectKey, ReportSpec,
};
use crate::geom::object::ObjectRef;
use crate::math::UNDEF_DOUBLE;
use crate::topology::BrepId;
use crate::topology::FaceId;

/// The class codes of the methods running the tests (`GetClassType()`).
pub mod class {

    pub use crate::geom::assert_array::labels::{
        BREP_TYPE as BREP, EDGEUSE_TYPE as EDGEUSE, EDGE_TYPE as EDGE, FACEUSE_TYPE as FACEUSE,
        FACE_TYPE as FACE, LOOPUSE_TYPE as LOOPUSE, LOOP_TYPE as LOOP,
        OWNING_TOPOLOGY_TYPE as OWNING_TOPOLOGY, SHELL_TYPE as SHELL, TOPOLOGY_TYPE as TOPOLOGY,
        VERTEXUSE_TYPE as VERTEXUSE, VERTEX_TYPE as VERTEX,
    };
}
