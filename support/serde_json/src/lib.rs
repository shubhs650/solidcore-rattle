// SPDX-License-Identifier: Apache-2.0
//! JSON for the solidcore port: the part of serde_json's API that solidcore uses, writing the same
//! bytes, over this repository's own `serde`.
//!
//! Numbers behave as in serde_json with its `float_roundtrip` feature. An object is a sorted map,
//! as it is there without `preserve_order`.

mod error;
mod macros;
mod map;
mod number;
mod parse;
mod value;

#[path = "ser.rs"]
mod writer;

#[path = "to_value.rs"]
mod tree;

pub use error::{Category, Error};
pub use map::Map;
pub use number::Number;
pub use value::{Index, Value};

use serde::de::{Cause, Content, DeserializeOwned};
use serde::{Deserialize, Serialize};

/// Serde's name for a result with this crate's error.
pub type Result<T> = std::result::Result<T, Error>;

/// Reads a value from JSON text.
pub fn from_str<T: DeserializeOwned>(text: &str) -> Result<T> {
    from_slice(text.as_bytes())
}

/// Reads a value from the bytes of JSON text.
pub fn from_slice<T: DeserializeOwned>(bytes: &[u8]) -> Result<T> {
    let (content, failure) = parse::document(bytes);
    let value = match T::from_content(content) {
        Ok(value) => value,
        Err(error) => {
            return Err(match (error.cause(), failure) {
                (Cause::Broken, Some(failure)) => failure,
                (Cause::NotEnded, Some(failure)) if failure.is_at_list_end() => failure,
                (Cause::NotEnded | Cause::Excess { .. }, _) => {
                    Error::at(Category::Syntax, "trailing characters", 0, 0)
                }
                (Cause::BrokenVariant { optional }, Some(failure)) if !failure.is_no_variant(optional) => {
                    failure
                },
                (Cause::VariantNotEnded, Some(failure)) if failure.is_at_object_end() => failure,
                (Cause::NotVariant | Cause::BrokenVariant { .. } | Cause::VariantNotEnded, _) => {
                    Error::at(Category::Syntax, "expected value", 0, 0)
                }
                _ => <Error as serde::de::Error>::from_content(error),
            });
        }
    };
    // Such as for text after the value
    match failure {
        Some(failure) => Err(failure),
        None => Ok(value),
    }
}

/// Reads a value from a tree.
pub fn from_value<T: DeserializeOwned>(value: Value) -> Result<T> {
    T::from_content(value.into_content()).map_err(<Error as serde::de::Error>::from_content)
}

/// Writes a value as compact JSON.
pub fn to_string<T: ?Sized + Serialize>(value: &T) -> Result<String> {
    let mut writer = writer::Writer::compact();
    value.to_sink(&mut writer)?;
    Ok(writer.finish())
}

/// Writes a value as JSON that is indented by two spaces.
pub fn to_string_pretty<T: ?Sized + Serialize>(value: &T) -> Result<String> {
    let mut writer = writer::Writer::pretty();
    value.to_sink(&mut writer)?;
    Ok(writer.finish())
}

/// The bytes of [`to_string`].
pub fn to_vec<T: ?Sized + Serialize>(value: &T) -> Result<Vec<u8>> {
    Ok(to_string(value)?.into_bytes())
}

/// The bytes of [`to_string_pretty`].
pub fn to_vec_pretty<T: ?Sized + Serialize>(value: &T) -> Result<Vec<u8>> {
    Ok(to_string_pretty(value)?.into_bytes())
}

/// Turns a value into a tree.
pub fn to_value<T: Serialize>(value: T) -> Result<Value> {
    let mut builder = tree::Builder::new();
    value.to_sink(&mut builder)?;
    Ok(builder.finish())
}

impl<'de> Deserialize<'de> for Value {
    fn from_content(content: Content) -> std::result::Result<Value, serde::de::ContentError> {
        Ok(Value::from_content_tree(content.whole()?))
    }
}

impl<'de> Deserialize<'de> for Map<String, Value> {
    fn from_content(
        content: Content,
    ) -> std::result::Result<Map<String, Value>, serde::de::ContentError> {
        let Content::Map(_) = content else {
            return Err(content.invalid_type("a map"));
        };
        match Value::from_content_tree(content.whole()?) {
            Value::Object(map) => Ok(map),
            other => Err(other.into_content().invalid_type("a map")),
        }
    }
}
