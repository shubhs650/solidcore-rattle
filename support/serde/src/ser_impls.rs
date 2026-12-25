// SPDX-License-Identifier: Apache-2.0
//! `Serialize` for the standard library's types that solidcore writes.
//!
//! `str` and `[T]` aren't types in Rattle, so their impls are for the references to them.

use super::{Serialize, Sink, SinkError, Written, element};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;

macro_rules! scalar_impls {
    ($($ty:ident $method:ident $wide:ident;)*) => {$(
        impl Serialize for $ty {
            fn to_sink(&self, sink: &mut dyn Sink) -> Written {
                sink.$method(*self as $wide)
            }
        }
    )*};
}

scalar_impls! {
    bool put_bool bool;
    i8 put_signed i64;
    i16 put_signed i64;
    i32 put_signed i64;
    i64 put_signed i64;
    isize put_signed i64;
    i128 put_i128 i128;
    u8 put_unsigned u64;
    u16 put_unsigned u64;
    u32 put_unsigned u64;
    u64 put_unsigned u64;
    usize put_unsigned u64;
    u128 put_u128 u128;
    f32 put_f32 f32;
    f64 put_f64 f64;
}

impl Serialize for char {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.put_text(&self.to_string())
    }
}

impl Serialize for &str {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.put_text(self)
    }
}

impl Serialize for String {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.put_text(self)
    }
}

impl Serialize for Cow<'_, str> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.put_text(self)
    }
}

impl Serialize for PathBuf {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        match self.to_str() {
            Some(text) => sink.put_text(text),
            None => Err(SinkError::new("path contains invalid UTF-8 characters")),
        }
    }
}

impl<T: Serialize> Serialize for Option<T> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        match self {
            Some(value) => {
                sink.some()?;
                value.to_sink(sink)
            }
            None => sink.put_none(),
        }
    }
}

impl Serialize for () {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        sink.put_unit()
    }
}

macro_rules! pointer_impls {
    ($($pointer:ty,)*) => {$(
        impl<T: Serialize> Serialize for $pointer {
            fn to_sink(&self, sink: &mut dyn Sink) -> Written {
                T::to_sink(&**self, sink)
            }
        }
    )*};
}

pointer_impls! {
    &T,
    &mut T,
    Box<T>,
    Rc<T>,
    Arc<T>,
}

fn array<'t, T: Serialize + 't>(sink: &mut dyn Sink, items: impl Iterator<Item = &'t T>) -> Written {
    sink.open_array()?;
    for item in items {
        element(sink, item)?;
    }
    sink.close_array()
}

fn map<'t, K: Serialize + 't, V: Serialize + 't>(
    sink: &mut dyn Sink,
    entries: impl Iterator<Item = (&'t K, &'t V)>,
) -> Written {
    sink.open_object()?;
    for (key, value) in entries {
        sink.map_key(key)?;
        value.to_sink(sink)?;
    }
    sink.close_object()
}

impl<T: Serialize> Serialize for &[T] {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<T: Serialize, const N: usize> Serialize for [T; N] {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<T: Serialize> Serialize for Vec<T> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<T: Serialize> Serialize for VecDeque<T> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<T: Serialize + Ord> Serialize for BTreeSet<T> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<T: Serialize + Eq + std::hash::Hash> Serialize for HashSet<T> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        array(sink, self.iter())
    }
}

impl<K: Serialize + Ord, V: Serialize> Serialize for BTreeMap<K, V> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        map(sink, self.iter())
    }
}

impl<K: Serialize + Eq + std::hash::Hash, V: Serialize> Serialize for HashMap<K, V> {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written {
        map(sink, self.iter())
    }
}

macro_rules! tuple_impls {
    ($(($($name:ident $index:tt)+))+) => {$(
        impl<$($name: Serialize),+> Serialize for ($($name,)+) {
            fn to_sink(&self, sink: &mut dyn Sink) -> Written {
                sink.open_array()?;
                $(element(sink, &self.$index)?;)+
                sink.close_array()
            }
        }
    )+};
}

tuple_impls! {
    (T0 0)
    (T0 0 T1 1)
    (T0 0 T1 1 T2 2)
    (T0 0 T1 1 T2 2 T3 3)
    (T0 0 T1 1 T2 2 T3 3 T4 4)
    (T0 0 T1 1 T2 2 T3 3 T4 4 T5 5)
    (T0 0 T1 1 T2 2 T3 3 T4 4 T5 5 T6 6)
    (T0 0 T1 1 T2 2 T3 3 T4 4 T5 5 T6 6 T7 7)
}
