// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `network` has in this crate, besides all that the crates below have under this name.


pub use solidcore::nurbs::network::sources::SourceRefusal;
pub use solidcore::nurbs::network::{
    Continuity, CurveId, Family, Fitted, NetworkSides, NetworkSurfaceRefusal, MAX_STRENGTH,
    MIN_STRENGTH,
};

use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::gordon::{gordon as kernel_gordon, NetworkRefusal, MAX_CURVES, MIN_CURVES};
use solidcore::nurbs::network::{self as net, sources};
use solidcore::surface::face_surface::spline_record;
use solidcore_convert::record_surface;
use solidcore_record::brep::{Brep as Record, Curve, Surface};

use crate::session::run;
use crate::surface::{record, sheet, splines, Out};
use crate::{Error, Result};
