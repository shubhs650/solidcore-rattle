// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `eval.form`: how many quarters of its frame's grid a round face spans, and
//! the NURBS form the STEP reader gives it. SolidCraft's own code, no upstream port.
//! Rust: `solidcore::eval::form::{turn_quarters, surface_within}`.
//!
//! A case is a cylinder, cone, sphere or torus face over a box `[u, v]` and the tolerance its
//! boundary lies within. The angle range is given in degrees and a sliver in radians added to
//! each end (`u_deg`, `u_off`), so an end a sliver off a quarter line is written exactly.
//! Every case reports `quarters` (`turn_quarters`: five means the reader turns the face's frame
//! about its axis before it gives the face a form; -1 for no count) and the form's domain
//! `form_domain` (`surface_within`, `[u0, u1, v0, v1]` in the form's parameters: a quarter is
//! one unit of u), or `form` = 0 when there is none.
//!
//! The fixtures are the cases of issue 29256 (a face short of a turn on four quarters, whose
//! end lies within the tolerance's reach of its form's seam and not on it) and the cases
//! beside them that keep their frames.


use solidcore::eval::form;
use solidcore::eval::{Frame, Surface};

use crate::{Case, HarnessError, Output, UnitDiff};

/// `eval.form` runner.
pub struct Runner;

#[derive(Debug, Clone)]
struct Inputs {
    /// `cylinder`, `cone`, `sphere` or `torus`.
    surface: String,
    /// The radius; a cone's at v = 0; a torus's ring.
    radius: f64,
    /// A torus's tube radius.
    minor_radius: f64,
    /// A cone's half angle (radians).
    half_angle: f64,
    /// The angle range in degrees.
    u_deg: [f64; 2],
    /// A sliver added to each end of the angle range (radians).
    u_off: [f64; 2],
    /// The other direction's range.
    v: [f64; 2],
    /// The tolerance the face's boundary lies within (mm).
    tolerance: f64,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 8)?;
        __state.serialize_field("surface", &self.surface)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("minor_radius", &self.minor_radius)?;
        __state.serialize_field("half_angle", &self.half_angle)?;
        __state.serialize_field("u_deg", &self.u_deg)?;
        __state.serialize_field("u_off", &self.u_off)?;
        __state.serialize_field("v", &self.v)?;
        __state.serialize_field("tolerance", &self.tolerance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["surface", "radius", "minor_radius", "half_angle", "u_deg", "u_off", "v", "tolerance"];
        let mut surface = None;
        let mut radius = None;
        let mut minor_radius = None;
        let mut half_angle = None;
        let mut u_deg = None;
        let mut u_off = None;
        let mut v = None;
        let mut tolerance = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "minor_radius" => ::serde::de::set(&mut minor_radius, "minor_radius", __value)?,
                "half_angle" => ::serde::de::set(&mut half_angle, "half_angle", __value)?,
                "u_deg" => ::serde::de::set(&mut u_deg, "u_deg", __value)?,
                "u_off" => ::serde::de::set(&mut u_off, "u_off", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            surface: ::serde::de::required(surface, "surface")?,
            radius: ::serde::de::required(radius, "radius")?,
            minor_radius: minor_radius.unwrap_or_default(),
            half_angle: half_angle.unwrap_or_default(),
            u_deg: ::serde::de::required(u_deg, "u_deg")?,
            u_off: u_off.unwrap_or_default(),
            v: ::serde::de::required(v, "v")?,
            tolerance: ::serde::de::required(tolerance, "tolerance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["surface", "radius", "minor_radius", "half_angle", "u_deg", "u_off", "v", "tolerance"]))
    }
}

fn surface(i: &Inputs) -> Result<Surface, HarnessError> {
    let frame = Frame {
        origin: [0.0; 3],
        x_axis: [1.0, 0.0, 0.0],
        y_axis: [0.0, 1.0, 0.0],
    };
    Ok(match i.surface.as_str() {
        "cylinder" => Surface::Cylinder {
            frame,
            radius: i.radius,
        },
        "cone" => Surface::Cone {
            frame,
            radius_at_origin: i.radius,
            half_angle: i.half_angle,
        },
        "sphere" => Surface::Sphere {
            frame,
            radius: i.radius,
        },
        "torus" => Surface::Torus {
            frame,
            major_radius: i.radius,
            minor_radius: i.minor_radius,
            tube_start: 0.0,
        },
        other => return Err(HarnessError::new(format!("unknown surface {other}"))),
    })
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "eval.form"
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let i: Inputs = case.parse()?;
        let s = surface(&i)?;
        let u = [
            i.u_deg[0].to_radians() + i.u_off[0],
            i.u_deg[1].to_radians() + i.u_off[1],
        ];
        let quarters = form::turn_quarters(&s, [u, i.v], i.tolerance)
            .and_then(|n| i64::try_from(n).ok())
            .unwrap_or(-1);
        let out = Output::new().int("quarters", quarters);
        Ok(match form::surface_within(&s, [u, i.v], i.tolerance) {
            Some((_, [fu, fv])) => out.values("form_domain", vec![fu[0], fu[1], fv[0], fv[1]]),
            None => out.int("form", 0),
        })
    }
}
