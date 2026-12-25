// SPDX-License-Identifier: Apache-2.0
//! Writing values.
//!
//! serde's `Serialize::serialize<S>` is generic over the format, and a format's methods over the values. No proof can be
//! generated of two generic methods that lead to each other, and each pair of them is compiled anew. So here a value writes
//! itself to a `&mut dyn` [`Sink`], one call for each part, and a format is one [`Sink`].
//!
//! What a value puts is one of: a scalar, an array, an object or a variant with one value. An array is `open_array`, for each
//! element `item` and the element, and `close_array`. An object is `open_object`, for each entry `key` or `map_key` and the
//! value, and `close_object`. A variant that holds something is `open_variant`, the value and `close_variant`.

use std::fmt::{self, Display};

#[path = "ser_impls.rs"]
mod impls;

/// Why a value couldn't be written.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SinkError {
    message: String,
}

impl SinkError {
    pub fn new(message: &str) -> SinkError {
        SinkError { message: String::from(message) }
    }

    pub fn into_message(self) -> String {
        self.message
    }
}

impl Display for SinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for SinkError {}

impl Error for SinkError {
    fn custom<T: Display>(msg: T) -> SinkError {
        SinkError { message: msg.to_string() }
    }
}

pub type Written = Result<(), SinkError>;

/// A format, or a part of one, that is being written.
pub trait Sink {
    fn put_bool(&mut self, v: bool) -> Written;

    fn put_signed(&mut self, v: i64) -> Written;

    fn put_unsigned(&mut self, v: u64) -> Written;

    fn put_i128(&mut self, v: i128) -> Written;

    fn put_u128(&mut self, v: u128) -> Written;

    fn put_f32(&mut self, v: f32) -> Written;

    fn put_f64(&mut self, v: f64) -> Written;

    fn put_text(&mut self, v: &str) -> Written;

    fn put_none(&mut self) -> Written;

    /// Goes before the value of an option that has one.
    fn some(&mut self) -> Written {
        Ok(())
    }

    fn put_unit(&mut self) -> Written;

    /// Puts an enum's variant that holds nothing.
    fn put_variant(&mut self, variant: &'static str) -> Written;

    fn open_variant(&mut self, variant: &'static str) -> Written;

    fn close_variant(&mut self) -> Written;

    fn open_array(&mut self) -> Written;

    fn item(&mut self) -> Written;

    fn close_array(&mut self) -> Written;

    fn open_object(&mut self) -> Written;

    fn key(&mut self, key: &str) -> Written;

    /// Puts a key that may be something else than text.
    fn map_key(&mut self, key: &dyn Serialize) -> Written;

    fn close_object(&mut self) -> Written;
}

pub trait Serialize {
    fn to_sink(&self, sink: &mut dyn Sink) -> Written;

    /// serde's own form, for the few functions that are written by hand over a [`Serializer`].
    fn serialize<S: Serializer>(&self, mut serializer: S) -> Result<S::Ok, S::Error>
    where
        Self: Sized,
    {
        let written = self.to_sink(serializer.sink());
        serializer.finish(written)
    }
}

/// Puts one entry of an object.
pub fn entry<T: Serialize>(sink: &mut dyn Sink, key: &str, value: &T) -> Written {
    sink.key(key)?;
    value.to_sink(sink)
}

/// Puts one element of an array.
pub fn element<T: Serialize>(sink: &mut dyn Sink, value: &T) -> Written {
    sink.item()?;
    value.to_sink(sink)
}

/// Puts a variant that holds one value.
pub fn variant<T: Serialize>(sink: &mut dyn Sink, variant: &'static str, value: &T) -> Written {
    sink.open_variant(variant)?;
    value.to_sink(sink)?;
    sink.close_variant()
}

/// The error of a [`Serializer`].
pub trait Error: Sized + std::error::Error {
    fn custom<T: Display>(msg: T) -> Self;
}

/// The part of serde's `Serializer` that hand-written functions such as `fn serialize<S: Serializer>(value: &f64, s: S)` call.
pub trait Serializer: Sized {
    type Ok;

    type Error: Error;

    fn sink(&mut self) -> &mut dyn Sink;

    fn finish(self, written: Written) -> Result<Self::Ok, Self::Error>;

    fn serialize_f64(mut self, v: f64) -> Result<Self::Ok, Self::Error> {
        let written = self.sink().put_f64(v);
        self.finish(written)
    }

    fn serialize_str(mut self, v: &str) -> Result<Self::Ok, Self::Error> {
        let written = self.sink().put_text(v);
        self.finish(written)
    }

    fn serialize_tuple(mut self, _: usize) -> Result<Tuple<Self>, Self::Error> {
        let written = self.sink().open_array();
        Ok(Tuple { serializer: self, written })
    }
}

/// The [`Serializer`] of a [`Sink`].
pub struct To<'s>(pub &'s mut dyn Sink);

impl Serializer for To<'_> {
    type Ok = ();
    type Error = SinkError;

    fn sink(&mut self) -> &mut dyn Sink {
        &mut *self.0
    }

    fn finish(self, written: Written) -> Written {
        written
    }
}

/// A tuple that is being written. The first failure stays until its end.
pub struct Tuple<S> {
    serializer: S,
    written: Written,
}

pub trait SerializeTuple {
    type Ok;

    type Error: Error;

    fn serialize_element<T: Serialize>(&mut self, value: &T) -> Result<(), Self::Error>;

    fn end(self) -> Result<Self::Ok, Self::Error>;
}

impl<S: Serializer> SerializeTuple for Tuple<S> {
    type Ok = S::Ok;
    type Error = S::Error;

    fn serialize_element<T: Serialize>(&mut self, value: &T) -> Result<(), S::Error> {
        if self.written.is_ok() {
            self.written = element(self.serializer.sink(), value);
        }
        Ok(())
    }

    fn end(mut self) -> Result<S::Ok, S::Error> {
        let written = match self.written {
            Ok(()) => self.serializer.sink().close_array(),
            Err(error) => Err(error),
        };
        self.serializer.finish(written)
    }
}
