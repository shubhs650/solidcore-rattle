// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mesh_edit` has in this crate, besides all that the crates below have under this name.


use solidcore::{geom::mesh_edit, Transform};
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::Vec3;

pub(crate) use mesh_edit::{crossing, mirror, snap_to_plane};
