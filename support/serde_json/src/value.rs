// SPDX-License-Identifier: Apache-2.0
//! Any JSON value.

use crate::map::Map;
use crate::number::Number;
use serde::de::Content;
use serde::{Serialize, Serializer};
use std::borrow::Cow;
use std::fmt::{self, Display};
use std::ops;

/// Any JSON value.
#[derive(Clone, PartialEq, Eq, Hash, Default)]
pub enum Value {
    #[default]
    Null,
    Bool(bool),
    Number(Number),
    String(String),
    Array(Vec<Value>),
    Object(Map<String, Value>),
}

static NULL: Value = Value::Null;

impl Value {
    /// The value at an index of an array, or under a key of an object.
    pub fn get<I: Index>(&self, index: I) -> Option<&Value> {
        index.find(self)
    }

    pub fn get_mut<I: Index>(&mut self, index: I) -> Option<&mut Value> {
        index.find_mut(self)
    }

    pub fn is_object(&self) -> bool {
        self.as_object().is_some()
    }

    pub fn as_object(&self) -> Option<&Map<String, Value>> {
        match self {
            Value::Object(map) => Some(map),
            _ => None,
        }
    }

    pub fn as_object_mut(&mut self) -> Option<&mut Map<String, Value>> {
        match self {
            Value::Object(map) => Some(map),
            _ => None,
        }
    }

    pub fn is_array(&self) -> bool {
        self.as_array().is_some()
    }

    pub fn as_array(&self) -> Option<&Vec<Value>> {
        match self {
            Value::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn as_array_mut(&mut self) -> Option<&mut Vec<Value>> {
        match self {
            Value::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn is_string(&self) -> bool {
        self.as_str().is_some()
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::String(text) => Some(text),
            _ => None,
        }
    }

    pub fn is_number(&self) -> bool {
        self.as_number().is_some()
    }

    pub fn as_number(&self) -> Option<&Number> {
        match self {
            Value::Number(number) => Some(number),
            _ => None,
        }
    }

    pub fn is_i64(&self) -> bool {
        self.as_i64().is_some()
    }

    pub fn is_u64(&self) -> bool {
        self.as_u64().is_some()
    }

    pub fn is_f64(&self) -> bool {
        self.as_number().is_some_and(Number::is_f64)
    }

    pub fn as_i64(&self) -> Option<i64> {
        self.as_number()?.as_i64()
    }

    pub fn as_u64(&self) -> Option<u64> {
        self.as_number()?.as_u64()
    }

    pub fn as_f64(&self) -> Option<f64> {
        self.as_number()?.as_f64()
    }

    pub fn is_boolean(&self) -> bool {
        self.as_bool().is_some()
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn is_null(&self) -> bool {
        matches!(self, Value::Null)
    }

    /// Sorts the keys of every object in this value. Objects here are always sorted.
    pub fn sort_all_objects(&mut self) {}

    /// The value that a JSON Pointer (RFC 6901) names.
    pub fn pointer(&self, pointer: &str) -> Option<&Value> {
        let mut target = self;
        for token in tokens(pointer)? {
            target = match target {
                Value::Object(map) => map.get(&token)?,
                Value::Array(items) => items.get(array_index(&token)?)?,
                _ => return None,
            };
        }
        Some(target)
    }

    /// [`Value::pointer`], to change the value.
    pub fn pointer_mut(&mut self, pointer: &str) -> Option<&mut Value> {
        let mut target = self;
        for token in tokens(pointer)? {
            target = match target {
                Value::Object(map) => map.get_mut(&token)?,
                Value::Array(items) => items.get_mut(array_index(&token)?)?,
                _ => return None,
            };
        }
        Some(target)
    }

    /// Takes the value, and leaves `Null`.
    pub fn take(&mut self) -> Value {
        std::mem::replace(self, Value::Null)
    }

    pub(crate) fn into_content(self) -> Content {
        match self {
            Value::Null => Content::Unit,
            Value::Bool(b) => Content::Bool(b),
            Value::Number(number) => number.into_content(),
            Value::String(text) => Content::Str(text),
            Value::Array(items) => {
                Content::Seq(items.into_iter().map(Value::into_content).collect())
            }
            Value::Object(map) => Content::Map(
                map.into_iter().map(|(key, value)| (key, value.into_content())).collect(),
            ),
        }
    }

    /// The tree of a text that isn't broken.
    pub(crate) fn from_content_tree(content: Content) -> Value {
        match content {
            Content::Unit | Content::Broken => Value::Null,
            Content::Bool(b) => Value::Bool(b),
            Content::Unsigned(n) | Content::Index(n) => Value::Number(Number::from(n)),
            Content::Signed(n) => Value::Number(Number::from(n)),
            Content::Float(x) | Content::Uneven { double: x, .. } => Number::from_f64(x).map_or(Value::Null, Value::Number),
            Content::Str(text) => Value::String(text),
            Content::Seq(items) => {
                Value::Array(items.into_iter().map(Value::from_content_tree).collect())
            }
            Content::Map(entries) => Value::Object(
                entries
                    .into_iter()
                    .map(|(key, value)| (key, Value::from_content_tree(value)))
                    .collect(),
            ),
        }
    }
}

/// The parts of a JSON Pointer.
fn tokens(pointer: &str) -> Option<Vec<String>> {
    if pointer.is_empty() {
        return Some(Vec::new());
    }
    let path = pointer.strip_prefix('/')?;
    Some(path.split('/').map(|token| token.replace("~1", "/").replace("~0", "~")).collect())
}

fn array_index(token: &str) -> Option<usize> {
    if token.starts_with('+') || (token.starts_with('0') && token.len() != 1) {
        return None;
    }
    token.parse().ok()
}

/// What can index a [`Value`]: a `usize`, or a key.
pub trait Index {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value>;
    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value>;
    /// Finds the place, and makes it in an object that lacks it.
    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value;
}

fn kind_of(value: &Value) -> &'static str {
    match value {
        Value::Null => "null",
        Value::Bool(_) => "boolean",
        Value::Number(_) => "number",
        Value::String(_) => "string",
        Value::Array(_) => "array",
        Value::Object(_) => "object",
    }
}

impl Index for usize {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value> {
        value.as_array()?.get(*self)
    }

    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value> {
        value.as_array_mut()?.get_mut(*self)
    }

    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value {
        match value {
            Value::Array(items) => {
                let length = items.len();
                match items.get_mut(*self) {
                    Some(item) => item,
                    None => panic!(
                        "cannot access index {} of JSON array of length {length}",
                        *self
                    ),
                }
            }
            other => panic!("cannot access index {} of JSON {}", *self, kind_of(other)),
        }
    }
}

fn find_key<'v>(key: &str, value: &'v Value) -> Option<&'v Value> {
    value.as_object()?.get(key)
}

fn find_key_mut<'v>(key: &str, value: &'v mut Value) -> Option<&'v mut Value> {
    value.as_object_mut()?.get_mut(key)
}

fn find_or_insert_key<'v>(key: &str, value: &'v mut Value) -> &'v mut Value {
    if value.is_null() {
        *value = Value::Object(Map::new());
    }
    match value {
        Value::Object(map) => map.entry(String::from(key)).or_insert(Value::Null),
        other => panic!("cannot access key {key:?} in JSON {}", kind_of(other)),
    }
}

impl Index for &str {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value> {
        find_key(self, value)
    }

    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value> {
        find_key_mut(self, value)
    }

    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value {
        find_or_insert_key(self, value)
    }
}

impl Index for String {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value> {
        find_key(self, value)
    }

    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value> {
        find_key_mut(self, value)
    }

    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value {
        find_or_insert_key(self, value)
    }
}

impl Index for &String {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value> {
        find_key(self, value)
    }

    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value> {
        find_key_mut(self, value)
    }

    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value {
        find_or_insert_key(self, value)
    }
}

impl Index for &&str {
    fn find<'v>(&self, value: &'v Value) -> Option<&'v Value> {
        find_key(self, value)
    }

    fn find_mut<'v>(&self, value: &'v mut Value) -> Option<&'v mut Value> {
        find_key_mut(self, value)
    }

    fn find_or_insert<'v>(&self, value: &'v mut Value) -> &'v mut Value {
        find_or_insert_key(self, value)
    }
}

impl<I: Index> ops::Index<I> for Value {
    type Output = Value;

    /// The value there, or `Null`.
    fn index(&self, index: I) -> &Value {
        match index.find(self) {
            Some(value) => value,
            None => &NULL,
        }
    }
}

impl<I: Index> ops::IndexMut<I> for Value {
    fn index_mut(&mut self, index: I) -> &mut Value {
        index.find_or_insert(self)
    }
}

/// Compact JSON, or indented JSON for `{:#}`.
impl Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text =
            if f.alternate() { crate::to_string_pretty(self) } else { crate::to_string(self) };
        match text {
            Ok(text) => f.write_str(&text),
            Err(_) => Err(fmt::Error),
        }
    }
}

impl fmt::Debug for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Value::Null => f.write_str("Null"),
            Value::Bool(b) => write!(f, "Bool({b})"),
            Value::Number(number) => fmt::Debug::fmt(number, f),
            Value::String(text) => write!(f, "String({text:?})"),
            Value::Array(items) => {
                f.write_str("Array ")?;
                fmt::Debug::fmt(items, f)
            }
            Value::Object(map) => {
                f.write_str("Object ")?;
                fmt::Debug::fmt(map, f)
            }
        }
    }
}

impl Serialize for Value {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Value::Null => serializer.serialize_unit(),
            Value::Bool(b) => serializer.serialize_bool(*b),
            Value::Number(number) => number.serialize(serializer),
            Value::String(text) => serializer.serialize_str(text),
            Value::Array(items) => items.serialize(serializer),
            Value::Object(map) => map.serialize(serializer),
        }
    }
}

macro_rules! from_numbers {
    ($($ty:ident)*) => {$(
        impl From<$ty> for Value {
            fn from(n: $ty) -> Value {
                Value::Number(Number::from(n))
            }
        }
    )*};
}

from_numbers! { u8 u16 u32 u64 usize i8 i16 i32 i64 isize }

/// A number that isn't finite becomes `Null`.
impl From<f64> for Value {
    fn from(x: f64) -> Value {
        Number::from_f64(x).map_or(Value::Null, Value::Number)
    }
}

impl From<f32> for Value {
    fn from(x: f32) -> Value {
        Value::from(f64::from(x))
    }
}

impl From<bool> for Value {
    fn from(b: bool) -> Value {
        Value::Bool(b)
    }
}

impl From<String> for Value {
    fn from(text: String) -> Value {
        Value::String(text)
    }
}

impl From<&str> for Value {
    fn from(text: &str) -> Value {
        Value::String(String::from(text))
    }
}

impl From<Cow<'_, str>> for Value {
    fn from(text: Cow<'_, str>) -> Value {
        Value::String(text.into_owned())
    }
}

impl From<Number> for Value {
    fn from(number: Number) -> Value {
        Value::Number(number)
    }
}

impl From<Map<String, Value>> for Value {
    fn from(map: Map<String, Value>) -> Value {
        Value::Object(map)
    }
}

impl<T: Into<Value>> From<Vec<T>> for Value {
    fn from(items: Vec<T>) -> Value {
        Value::Array(items.into_iter().map(Into::into).collect())
    }
}

impl<T: Into<Value>, const N: usize> From<[T; N]> for Value {
    fn from(items: [T; N]) -> Value {
        Value::Array(items.into_iter().map(Into::into).collect())
    }
}

impl<T: Into<Value>> From<Option<T>> for Value {
    fn from(value: Option<T>) -> Value {
        value.map_or(Value::Null, Into::into)
    }
}

impl From<()> for Value {
    fn from((): ()) -> Value {
        Value::Null
    }
}

impl FromIterator<Value> for Value {
    fn from_iter<I: IntoIterator<Item = Value>>(items: I) -> Value {
        Value::Array(items.into_iter().collect())
    }
}

impl PartialEq<&str> for Value {
    fn eq(&self, other: &&str) -> bool {
        self.as_str() == Some(*other)
    }
}

impl PartialEq<Value> for &str {
    fn eq(&self, other: &Value) -> bool {
        other.as_str() == Some(*self)
    }
}

impl PartialEq<String> for Value {
    fn eq(&self, other: &String) -> bool {
        self.as_str() == Some(other.as_str())
    }
}

impl PartialEq<Value> for String {
    fn eq(&self, other: &Value) -> bool {
        other.as_str() == Some(self.as_str())
    }
}

macro_rules! equal_to {
    ($($method:ident as $wide:ident: $($ty:ident)*;)*) => {$($(
        impl PartialEq<$ty> for Value {
            fn eq(&self, other: &$ty) -> bool {
                self.$method() == Some(*other as $wide)
            }
        }

        impl PartialEq<Value> for $ty {
            fn eq(&self, other: &Value) -> bool {
                other.$method() == Some(*self as $wide)
            }
        }

        impl PartialEq<$ty> for &Value {
            fn eq(&self, other: &$ty) -> bool {
                self.$method() == Some(*other as $wide)
            }
        }
    )*)*};
}

equal_to! {
    as_i64 as i64: i8 i16 i32 i64 isize;
    as_u64 as u64: u8 u16 u32 u64 usize;
    as_f64 as f64: f64;
    as_bool as bool: bool;
}

impl<'de> serde::Deserializer<'de> for Value {
    type Error = crate::Error;

    fn into_content(self) -> Result<Content, crate::Error> {
        Ok(Value::into_content(self))
    }
}
