// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A sketch plane as data: an origin and two in-plane axes. Making one from directions and
//! mapping points to and from it are the kernel's.

use crate::vec::Vec3;

/// A sketch plane: an origin and two orthonormal in-plane axes. The normal is `x × y`.
///
/// World point of sketch point `(u, v)` = `origin + u·x + v·y`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    /// The sketch origin.
    pub origin: Vec3,
    /// Sketch x, a unit vector.
    pub x: Vec3,
    /// Sketch y, a unit vector perpendicular to `x`.
    pub y: Vec3,
}

impl ::serde::Serialize for Plane {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Plane", 3)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_dir", &self.x)?;
        __state.serialize_field("y_dir", &self.y)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Plane {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_dir", "y_dir"];
        let mut origin = None;
        let mut x = None;
        let mut y = None;
        for __entry in ::serde::de::fields(__content, "struct Plane", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_dir" => ::serde::de::set(&mut x, "x_dir", __value)?,
                "y_dir" => ::serde::de::set(&mut y, "y_dir", __value)?,
                _ => {}
            }
        }
        Ok(Plane {
            origin: ::serde::de::required(origin, "origin")?,
            x: ::serde::de::required(x, "x_dir")?,
            y: ::serde::de::required(y, "y_dir")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_dir", "y_dir"]))
    }
}

impl Plane {
    /// Top: sketch x = +X, y = +Y, normal +Z.
    pub const XY: Plane = Plane {
        origin: Vec3::ZERO,
        x: Vec3::X,
        y: Vec3::Y,
    };
    /// Front: sketch x = +X, y = −Z, normal +Y.
    pub const XZ: Plane = Plane {
        origin: Vec3::ZERO,
        x: Vec3::X,
        y: Vec3::new(0.0, 0.0, -1.0),
    };
    /// Right: sketch x = +Y, y = +Z, normal +X.
    pub const YZ: Plane = Plane {
        origin: Vec3::ZERO,
        x: Vec3::Y,
        y: Vec3::Z,
    };

    /// Named origin plane: `XY`, `XZ`, `YZ` (case-insensitive).
    pub fn named(name: &str) -> Option<Plane> {
        match name.to_ascii_uppercase().as_str() {
            "XY" | "TOP" => Some(Plane::XY),
            "XZ" | "FRONT" => Some(Plane::XZ),
            "YZ" | "RIGHT" => Some(Plane::YZ),
            _ => None,
        }
    }
}
