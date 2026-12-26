// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset_wall` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_ops2::offset_wall::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::query::offset_wall::{
    read_wall, sheet_offset_bound, wall_candidates, wall_holds as kernel_wall_holds,
    wall_mid_revolution, SideReading, WallLimits as KernelLimits, WallReading,
};
use solidcore::surface::offset_wall::{Profile, Relation};
use solidcore::{FaceId, Point3};

use crate::body::Body;
use crate::order::{self, Order};
use crate::session::{run_on, with_body, Answer};
use crate::{Error, Result};

/// The whole surface halfway through the analytic wall `thickness` thick whose face `face` of
/// `body` holds (near) `inside` ([`solidcore::query::offset_wall::wall_mid_revolution`]: the
/// concentric sphere, the coaxial cone of the same half-angle, or the torus of the same ring, a
/// cone's over the faces `span` and one thickness past them), made by turning its profile once
/// about its axis ([`crate::sweep::revolve`], no caps): a new surface body, with the point halfway
/// across from `inside`. `None` for a face that is not a sphere, cone or torus, or one the kernel
/// cannot read there.
///
/// # Errors
/// [`Error::Argument`] for an index past the faces; the kernel's refusal of the thickness, the
/// point and the faces, and of the revolve; its cancellation.
pub fn mid_surface(
    body: &Body,
    order: &Order,
    face: usize,
    span: &[usize],
    inside: [f64; 3],
    thickness: f64,
) -> Result<Option<(Body, [f64; 3])>> {
    let f = order::face(order, face)?;
    let span = span
        .iter()
        .map(|&g| order::face(order, g))
        .collect::<Result<Vec<FaceId>>>()?;
    let [x, y, z] = inside;
    let plan = with_body("offset_wall::mid_surface", body, |k, b| {
        wall_mid_revolution(k, b, f, &span, Point3::new(x, y, z), thickness)
    })?;
    let Some((turned, mid)) = plan else {
        return Ok(None);
    };
    let profile = match turned.profile {
        Profile::Line { start, end } => crate::sweep::Curve::Line {
            start: start.to_array(),
            end: end.to_array(),
        },
        Profile::Arc {
            centre,
            normal,
            reference,
            radius,
            start,
            end,
        } => crate::sweep::Curve::Arc {
            center: centre.to_array(),
            axis: normal.to_array(),
            reference: reference.to_array(),
            radius,
            start,
            end,
        },
    };
    let sheet = crate::sweep::revolve(
        &[profile],
        turned.origin.to_array(),
        turned.axis.to_array(),
        std::f64::consts::TAU,
        false,
    )?;
    Ok(Some((sheet, mid.to_array())))
}
