// SPDX-License-Identifier: Apache-2.0
//! `Deserialize` for the standard library's types that solidcore reads.

use super::{Content, ContentError, Deserialize, Deserializer};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::hash::Hash;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;

macro_rules! integer_impls {
    ($($ty:ident $name:literal;)*) => {$(
        impl<'de> Deserialize<'de> for $ty {
            fn from_content(content: Content) -> Result<$ty, ContentError> {
                let value = match &content {
                    Content::Unsigned(n) => $ty::try_from(*n).ok(),
                    Content::Signed(n) => $ty::try_from(*n).ok(),
                    other => return Err(other.invalid_type($name)),
                };
                match value {
                    Some(value) => Ok(value),
                    None => Err(content.invalid_value($name)),
                }
            }

            fn from_key(key: String) -> Result<$ty, ContentError> {
                match key.parse::<$ty>() {
                    Ok(value) => Ok(value),
                    Err(_) => Err(Content::Str(key).invalid_type($name)),
                }
            }
        }
    )*};
}

integer_impls! {
    i8 "i8";
    i16 "i16";
    i32 "i32";
    i64 "i64";
    i128 "i128";
    isize "isize";
    u8 "u8";
    u16 "u16";
    u32 "u32";
    u64 "u64";
    u128 "u128";
    usize "usize";
}

impl<'de> Deserialize<'de> for f64 {
    fn from_content(content: Content) -> Result<f64, ContentError> {
        match content {
            Content::Float(x) => Ok(x),
            Content::Unsigned(n) => Ok(n as f64),
            Content::Signed(n) => Ok(n as f64),
            other => Err(other.invalid_type("f64")),
        }
    }
}

impl<'de> Deserialize<'de> for f32 {
    fn from_content(content: Content) -> Result<f32, ContentError> {
        match content {
            Content::Float(x) => Ok(x as f32),
            Content::Unsigned(n) => Ok(n as f32),
            Content::Signed(n) => Ok(n as f32),
            other => Err(other.invalid_type("f32")),
        }
    }
}

impl<'de> Deserialize<'de> for bool {
    fn from_content(content: Content) -> Result<bool, ContentError> {
        match content {
            Content::Bool(b) => Ok(b),
            other => Err(other.invalid_type("a boolean")),
        }
    }

    fn from_key(key: String) -> Result<bool, ContentError> {
        match key.as_str() {
            "true" => Ok(true),
            "false" => Ok(false),
            _ => Err(Content::Str(key).invalid_type("a boolean")),
        }
    }
}

impl<'de> Deserialize<'de> for char {
    fn from_content(content: Content) -> Result<char, ContentError> {
        let only = match &content {
            Content::Str(text) => {
                let mut chars = text.chars();
                match (chars.next(), chars.next()) {
                    (Some(only), None) => Some(only),
                    _ => None,
                }
            }
            other => return Err(other.invalid_type("a character")),
        };
        match only {
            Some(only) => Ok(only),
            None => Err(content.invalid_value("a character")),
        }
    }
}

impl<'de> Deserialize<'de> for String {
    fn from_content(content: Content) -> Result<String, ContentError> {
        match content {
            Content::Str(text) => Ok(text),
            other => Err(other.invalid_type("a string")),
        }
    }
}

impl<'de> Deserialize<'de> for Cow<'_, str> {
    fn from_content(content: Content) -> Result<Self, ContentError> {
        Ok(Cow::Owned(String::from_content(content)?))
    }
}

impl<'de> Deserialize<'de> for PathBuf {
    fn from_content(content: Content) -> Result<PathBuf, ContentError> {
        match content {
            Content::Str(text) => Ok(PathBuf::from(text)),
            other => Err(other.invalid_type("path string")),
        }
    }
}

impl<'de> Deserialize<'de> for () {
    fn from_content(content: Content) -> Result<(), ContentError> {
        match content {
            Content::Unit => Ok(()),
            other => Err(other.invalid_type("unit")),
        }
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Option<T> {
    fn from_content(content: Content) -> Result<Option<T>, ContentError> {
        match content {
            Content::Unit => Ok(None),
            other => Ok(Some(T::from_content(other)?)),
        }
    }

    fn from_key(key: String) -> Result<Option<T>, ContentError> {
        Ok(Some(T::from_key(key)?))
    }

    fn from_missing(_: &'static str) -> Result<Option<T>, ContentError> {
        Ok(None)
    }

    fn from_flat(entries: &mut Vec<(String, Content)>) -> Result<Option<T>, ContentError> {
        Ok(T::from_flat(entries).ok())
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Box<T> {
    fn from_content(content: Content) -> Result<Box<T>, ContentError> {
        Ok(Box::new(T::from_content(content)?))
    }

    fn from_flat(entries: &mut Vec<(String, Content)>) -> Result<Box<T>, ContentError> {
        Ok(Box::new(T::from_flat(entries)?))
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Rc<T> {
    fn from_content(content: Content) -> Result<Rc<T>, ContentError> {
        Ok(Rc::new(T::from_content(content)?))
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Arc<T> {
    fn from_content(content: Content) -> Result<Arc<T>, ContentError> {
        Ok(Arc::new(T::from_content(content)?))
    }
}

fn sequence(content: Content) -> Result<Vec<Content>, ContentError> {
    match content {
        Content::Seq(items) => Ok(items),
        other => Err(other.invalid_type("a sequence")),
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Vec<T> {
    fn from_content(content: Content) -> Result<Vec<T>, ContentError> {
        let items = sequence(content)?;
        let mut values = Vec::with_capacity(items.len());
        for item in items {
            values.push(T::from_content(item)?);
        }
        Ok(values)
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for VecDeque<T> {
    fn from_content(content: Content) -> Result<VecDeque<T>, ContentError> {
        let mut values = VecDeque::new();
        for item in sequence(content)? {
            values.push_back(T::from_content(item)?);
        }
        Ok(values)
    }
}

impl<'de, T: Deserialize<'de> + Ord> Deserialize<'de> for BTreeSet<T> {
    fn from_content(content: Content) -> Result<BTreeSet<T>, ContentError> {
        let mut values = BTreeSet::new();
        for item in sequence(content)? {
            values.insert(T::from_content(item)?);
        }
        Ok(values)
    }
}

impl<'de, T: Deserialize<'de> + Eq + Hash> Deserialize<'de> for HashSet<T> {
    fn from_content(content: Content) -> Result<HashSet<T>, ContentError> {
        let mut values = HashSet::new();
        for item in sequence(content)? {
            values.insert(T::from_content(item)?);
        }
        Ok(values)
    }
}

fn entries(content: Content) -> Result<Vec<(String, Content)>, ContentError> {
    match content {
        Content::Map(entries) => Ok(entries),
        other => Err(other.invalid_type("a map")),
    }
}

impl<'de, K: Deserialize<'de> + Ord, V: Deserialize<'de>> Deserialize<'de> for BTreeMap<K, V> {
    fn from_content(content: Content) -> Result<BTreeMap<K, V>, ContentError> {
        let mut values = BTreeMap::new();
        for (key, value) in entries(content)? {
            values.insert(K::from_key(key)?, V::from_content(value)?);
        }
        Ok(values)
    }
}

impl<'de, K: Deserialize<'de> + Eq + Hash, V: Deserialize<'de>> Deserialize<'de> for HashMap<K, V> {
    fn from_content(content: Content) -> Result<HashMap<K, V>, ContentError> {
        let mut values = HashMap::new();
        for (key, value) in entries(content)? {
            values.insert(K::from_key(key)?, V::from_content(value)?);
        }
        Ok(values)
    }
}

impl<'de, T: Deserialize<'de>, const N: usize> Deserialize<'de> for [T; N] {
    fn from_content(content: Content) -> Result<[T; N], ContentError> {
        let name = format!("an array of length {N}");
        let items = match content {
            Content::Seq(items) => items,
            other => return Err(other.invalid_type(&name)),
        };
        let length = items.len();
        if length > N {
            return Err(super::invalid_length(length, "fewer elements in array"));
        }
        let mut values = Vec::with_capacity(N);
        for item in items {
            values.push(T::from_content(item)?);
        }
        match <[T; N]>::try_from(values) {
            Ok(array) => Ok(array),
            Err(_) => Err(super::invalid_length(length, &name)),
        }
    }
}

macro_rules! tuple_impls {
    ($($len:literal => ($($name:ident)+))+) => {$(
        impl<'de, $($name: Deserialize<'de>),+> Deserialize<'de> for ($($name,)+) {
            fn from_content(content: Content) -> Result<($($name,)+), ContentError> {
                let name = concat!("a tuple of size ", $len);
                let items = match content {
                    Content::Seq(items) => items,
                    other => return Err(other.invalid_type(name)),
                };
                let length = items.len();
                if length < $len {
                    return Err(super::invalid_length(length, name));
                }
                if length > $len {
                    return Err(super::invalid_length(length, "fewer elements in array"));
                }
                let mut items = items.into_iter();
                Ok(($(super::item::<$name>(&mut items)?,)+))
            }
        }
    )+};
}

tuple_impls! {
    1 => (T0)
    2 => (T0 T1)
    3 => (T0 T1 T2)
    4 => (T0 T1 T2 T3)
    5 => (T0 T1 T2 T3 T4)
    6 => (T0 T1 T2 T3 T4 T5)
    7 => (T0 T1 T2 T3 T4 T5 T6)
    8 => (T0 T1 T2 T3 T4 T5 T6 T7)
}

impl<'de> Deserialize<'de> for Content {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Content, D::Error> {
        deserializer.into_content()
    }

    fn from_content(content: Content) -> Result<Content, ContentError> {
        Ok(content)
    }
}
