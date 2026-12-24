// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A family of parallel lines with a repeating dash sequence, as data: lengths in millimetres,
//! angles in radians. The kernel clips families to a region (`solidcore_ops::profile`) into
//! [`Mark`]s; a named pattern of families is the application's.
//!
//! A family's origin is in the region's XY frame. With tangent `u` at its angle and
//! left normal `n`, member `k` passes through `origin + k * (delta_x * u + delta_y * n)`.
//! The signed deltas preserve both the spacing and the dash phase between members.
//!
//! Empty dashes mean a continuous line. Otherwise positive lengths draw, negative
//! lengths leave gaps, and zero places a dot without advancing. The sequence repeats
//! after the sum of its absolute lengths. A negative-only sequence is valid and draws
//! nothing; an all-zero sequence is invalid because it cannot advance.
//!
//! Validate after deserialization and before use: these records are mutable, and serde
//! does not call the validator. The limits bound the stored values, not numerical
//! accuracy or the number of marks a region needs. Readers must also bound encoded bytes
//! and allocations before constructing the records.

use serde::{Deserialize, Serialize};

use crate::Vec2;

/// The most entries in one family's repeating dash sequence.
pub const MAX_DASHES: usize = 6;
/// The largest stored coordinate, delta or dash magnitude, in millimetres.
pub const MAX_LENGTH_MM: f64 = 1e5;
/// The largest stored angle magnitude, in radians.
pub const MAX_ANGLE_RAD: f64 = 1e6;

/// One family of parallel lines and its repeating dash sequence.
#[derive(Clone, Debug, PartialEq)]
pub struct LineFamily {
    /// Counterclockwise direction of each line, in radians.
    pub angle: f64,
    /// A point on member zero, in the region's XY frame, in millimetres.
    pub origin: Vec2,
    /// Signed shift along the line from one member to the next, in millimetres.
    pub delta_x: f64,
    /// Signed perpendicular spacing from one member to the next, in millimetres.
    pub delta_y: f64,
    /// Signed draw/gap lengths and zero dots; empty means continuous.
    pub dashes: Vec<f64>,
}

impl ::serde::Serialize for LineFamily {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("LineFamily", 5)?;
        __state.serialize_field("angle", &self.angle)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("delta_x", &self.delta_x)?;
        __state.serialize_field("delta_y", &self.delta_y)?;
        __state.serialize_field("dashes", &self.dashes)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for LineFamily {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["angle", "origin", "delta_x", "delta_y", "dashes"];
        let mut angle = None;
        let mut origin = None;
        let mut delta_x = None;
        let mut delta_y = None;
        let mut dashes = None;
        for __entry in ::serde::de::fields(__content, "struct LineFamily", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "delta_x" => ::serde::de::set(&mut delta_x, "delta_x", __value)?,
                "delta_y" => ::serde::de::set(&mut delta_y, "delta_y", __value)?,
                "dashes" => ::serde::de::set(&mut dashes, "dashes", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(LineFamily {
            angle: ::serde::de::required(angle, "angle")?,
            origin: ::serde::de::required(origin, "origin")?,
            delta_x: ::serde::de::required(delta_x, "delta_x")?,
            delta_y: ::serde::de::required(delta_y, "delta_y")?,
            dashes: ::serde::de::required(dashes, "dashes")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["angle", "origin", "delta_x", "delta_y", "dashes"]))
    }
}

/// One complete mark in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mark {
    /// A stroke between its clipped endpoints.
    Line {
        /// First clipped endpoint in millimetres.
        a: Vec2,
        /// Last clipped endpoint in millimetres.
        b: Vec2,
    },
    /// A dot at its centre.
    Dot {
        /// Centre in millimetres.
        at: Vec2,
    },
}

impl ::serde::Serialize for Mark {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Mark::Line { a, b } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Mark", 0, "line", 2)?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Mark::Dot { at } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Mark", 1, "dot", 1)?;
                __state.serialize_field("at", at)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Mark {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["line", "dot"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "line" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Mark::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Mark::Line {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "dot" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["at"];
                let mut at = None;
                for __entry in ::serde::de::fields(__content, "struct variant Mark::Dot", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "at" => ::serde::de::set(&mut at, "at", __value)?,
                        _ => {}
                    }
                }
                Ok(Mark::Dot {
                    at: ::serde::de::required(at, "at")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Invalid(pub &'static str);

impl std::fmt::Display for Invalid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "line family: {}", self.0)
    }
}

impl std::error::Error for Invalid {}

type Result<T> = std::result::Result<T, Invalid>;

fn require(condition: bool, message: &'static str) -> Result<()> {
    if condition {
        Ok(())
    } else {
        Err(Invalid(message))
    }
}

fn length(value: f64) -> bool {
    value.is_finite() && value.abs() <= MAX_LENGTH_MM
}

impl LineFamily {
    /// Check stored values without normalizing angles, changing signs or discarding dots.
    /// Nonzero spacing has no lower cutoff here; clipping bounds its resulting work.
    pub fn validate(&self) -> Result<()> {
        require(self.dashes.len() <= MAX_DASHES, "more than 6 dash entries")?;
        require(
            self.angle.is_finite() && self.angle.abs() <= MAX_ANGLE_RAD,
            "angle must be finite and within +/-1000000 radians",
        )?;
        require(
            length(self.origin.x) && length(self.origin.y),
            "origin must be finite and within +/-100000 mm",
        )?;
        require(
            length(self.delta_x) && length(self.delta_y),
            "deltas must be finite and within +/-100000 mm",
        )?;
        require(self.delta_y != 0.0, "perpendicular spacing must be nonzero")?;
        require(
            self.dashes.iter().copied().all(length),
            "dash lengths must be finite and within +/-100000 mm",
        )?;
        if !self.dashes.is_empty() {
            let period: f64 = self.dashes.iter().map(|d| d.abs()).sum();
            require(
                period.is_finite() && period > 0.0,
                "a nonempty dash sequence must have a positive finite period",
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "line_family_tests.rs"]
mod tests;
