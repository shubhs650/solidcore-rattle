// SPDX-License-Identifier: Apache-2.0
//! A JSON number: an integer that fits in 64 bits, or a finite float.

use serde::de::{Content, ContentError, Deserialize, float_text};
use serde::{Serialize, Serializer};
use std::fmt::{self, Display};

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Unsigned(u64),
    /// Always below zero.
    Signed(i64),
    /// Always finite.
    Float(f64),
}

/// A JSON number.
#[derive(Clone, PartialEq)]
pub struct Number {
    kind: Kind,
}

impl Eq for Number {}

impl std::hash::Hash for Number {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        match self.kind {
            Kind::Unsigned(n) => n.hash(state),
            Kind::Signed(n) => n.hash(state),
            // The two zeros are equal, so they have to hash alike.
            Kind::Float(x) if x == 0.0 => 0u64.hash(state),
            Kind::Float(x) => x.to_bits().hash(state),
        }
    }
}

impl Number {
    /// The number `x`, or `None` if it isn't finite.
    pub fn from_f64(x: f64) -> Option<Number> {
        if x.is_finite() { Some(Number { kind: Kind::Float(x) }) } else { None }
    }

    pub fn is_i64(&self) -> bool {
        self.as_i64().is_some()
    }

    pub fn is_u64(&self) -> bool {
        self.as_u64().is_some()
    }

    pub fn is_f64(&self) -> bool {
        matches!(self.kind, Kind::Float(_))
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self.kind {
            Kind::Unsigned(n) => i64::try_from(n).ok(),
            Kind::Signed(n) => Some(n),
            Kind::Float(_) => None,
        }
    }

    pub fn as_u64(&self) -> Option<u64> {
        match self.kind {
            Kind::Unsigned(n) => Some(n),
            Kind::Signed(_) | Kind::Float(_) => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self.kind {
            Kind::Unsigned(n) => Some(n as f64),
            Kind::Signed(n) => Some(n as f64),
            Kind::Float(x) => Some(x),
        }
    }

    pub(crate) fn into_content(self) -> Content {
        match self.kind {
            Kind::Unsigned(n) => Content::Unsigned(n),
            Kind::Signed(n) => Content::Signed(n),
            Kind::Float(x) => Content::Float(x),
        }
    }
}

impl From<u64> for Number {
    fn from(n: u64) -> Number {
        Number { kind: Kind::Unsigned(n) }
    }
}

impl From<i64> for Number {
    fn from(n: i64) -> Number {
        if n < 0 { Number { kind: Kind::Signed(n) } } else { Number::from(n as u64) }
    }
}

macro_rules! from_smaller {
    ($($ty:ident as $wide:ident,)*) => {$(
        impl From<$ty> for Number {
            fn from(n: $ty) -> Number {
                Number::from(n as $wide)
            }
        }
    )*};
}

from_smaller! {
    u8 as u64,
    u16 as u64,
    u32 as u64,
    usize as u64,
    i8 as i64,
    i16 as i64,
    i32 as i64,
    isize as i64,
}

impl Display for Number {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.kind {
            Kind::Unsigned(n) => f.write_str(&n.to_string()),
            Kind::Signed(n) => f.write_str(&n.to_string()),
            Kind::Float(x) => f.write_str(&float_text(x)),
        }
    }
}

impl fmt::Debug for Number {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Number({self})")
    }
}

impl Serialize for Number {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self.kind {
            Kind::Unsigned(n) => serializer.serialize_u64(n),
            Kind::Signed(n) => serializer.serialize_i64(n),
            Kind::Float(x) => serializer.serialize_f64(x),
        }
    }
}

impl<'de> Deserialize<'de> for Number {
    fn from_content(content: Content) -> Result<Number, ContentError> {
        match content {
            Content::Unsigned(n) | Content::Index(n) => Ok(Number::from(n)),
            Content::Signed(n) => Ok(Number::from(n)),
            Content::Float(x) | Content::Uneven { double: x, .. } if x.is_finite() => Ok(Number { kind: Kind::Float(x) }),
            other => Err(other.invalid_type("a JSON number")),
        }
    }
}
