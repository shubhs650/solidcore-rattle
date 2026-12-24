// SPDX-License-Identifier: Apache-2.0
//! Writes JSON text.

use crate::error::Error;
use serde::ser::{self, Impossible, Serialize, Serializer};

/// JSON text that is being written.
pub(crate) struct Writer {
    text: String,
    is_pretty: bool,
    depth: usize,
}

impl Writer {
    pub(crate) fn compact() -> Writer {
        Writer { text: String::new(), is_pretty: false, depth: 0 }
    }

    pub(crate) fn pretty() -> Writer {
        Writer { text: String::new(), is_pretty: true, depth: 0 }
    }

    pub(crate) fn finish(self) -> String {
        self.text
    }

    fn new_line(&mut self) {
        self.text.push('\n');
        for _ in 0..self.depth {
            self.text.push_str("  ");
        }
    }

    fn open(&mut self, bracket: char) {
        self.text.push(bracket);
        self.depth += 1;
    }

    /// Goes before an item or a key.
    fn separate(&mut self, is_first: bool) {
        if !is_first {
            self.text.push(',');
        }
        if self.is_pretty {
            self.new_line();
        }
    }

    fn close(&mut self, is_empty: bool, bracket: char) {
        self.depth -= 1;
        if self.is_pretty && !is_empty {
            self.new_line();
        }
        self.text.push(bracket);
    }

    fn colon(&mut self) {
        self.text.push_str(if self.is_pretty { ": " } else { ":" });
    }

    /// Opens the object that holds a variant's value.
    fn open_variant(&mut self, variant: &str) {
        self.open('{');
        self.separate(true);
        self.string(variant);
        self.colon();
    }

    fn string(&mut self, value: &str) {
        self.text.push('"');
        for c in value.chars() {
            match c {
                '"' => self.text.push_str("\\\""),
                '\\' => self.text.push_str("\\\\"),
                '\u{8}' => self.text.push_str("\\b"),
                '\u{c}' => self.text.push_str("\\f"),
                '\n' => self.text.push_str("\\n"),
                '\r' => self.text.push_str("\\r"),
                '\t' => self.text.push_str("\\t"),
                '\u{0}'..='\u{1f}' => {
                    self.text.push_str("\\u00");
                    let code = c as u32;
                    self.text.push(if code >= 0x10 { '1' } else { '0' });
                    self.text.push(char::from_digit(code % 16, 16).unwrap_or('0'));
                }
                _ => self.text.push(c),
            }
        }
        self.text.push('"');
    }
}

/// A list, a tuple, an object or a struct that is being written.
pub(crate) struct Compound<'w> {
    writer: &'w mut Writer,
    is_empty: bool,
    bracket: char,
    /// Whether it is the value of a variant, whose object has to be closed after it.
    in_variant: bool,
}

impl<'w> Compound<'w> {
    fn open(writer: &'w mut Writer, brackets: (char, char), in_variant: bool) -> Compound<'w> {
        writer.open(brackets.0);
        Compound { writer, is_empty: true, bracket: brackets.1, in_variant }
    }

    fn item<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.writer.separate(self.is_empty);
        self.is_empty = false;
        value.serialize(&mut *self.writer)
    }

    fn field<T: ?Sized + Serialize>(&mut self, key: &str, value: &T) -> Result<(), Error> {
        self.writer.separate(self.is_empty);
        self.is_empty = false;
        self.writer.string(key);
        self.writer.colon();
        value.serialize(&mut *self.writer)
    }

    fn close(self) -> Result<(), Error> {
        self.writer.close(self.is_empty, self.bracket);
        if self.in_variant {
            self.writer.close(false, '}');
        }
        Ok(())
    }
}

const LIST: (char, char) = ('[', ']');
const OBJECT: (char, char) = ('{', '}');

macro_rules! write_integers {
    ($($method:ident $ty:ident,)*) => {$(
        fn $method(self, v: $ty) -> Result<(), Error> {
            self.text.push_str(&v.to_string());
            Ok(())
        }
    )*};
}

impl<'w> Serializer for &'w mut Writer {
    type Ok = ();
    type Error = Error;
    type SerializeSeq = Compound<'w>;
    type SerializeTuple = Compound<'w>;
    type SerializeTupleStruct = Compound<'w>;
    type SerializeTupleVariant = Compound<'w>;
    type SerializeMap = Compound<'w>;
    type SerializeStruct = Compound<'w>;
    type SerializeStructVariant = Compound<'w>;

    write_integers! {
        serialize_i8 i8,
        serialize_i16 i16,
        serialize_i32 i32,
        serialize_i64 i64,
        serialize_i128 i128,
        serialize_u8 u8,
        serialize_u16 u16,
        serialize_u32 u32,
        serialize_u64 u64,
        serialize_u128 u128,
    }

    fn serialize_bool(self, v: bool) -> Result<(), Error> {
        self.text.push_str(if v { "true" } else { "false" });
        Ok(())
    }

    fn serialize_f32(self, v: f32) -> Result<(), Error> {
        if v.is_finite() {
            self.text.push_str(&serde::de::float32_text(v));
        } else {
            self.text.push_str("null");
        }
        Ok(())
    }

    fn serialize_f64(self, v: f64) -> Result<(), Error> {
        if v.is_finite() {
            self.text.push_str(&serde::de::float_text(v));
        } else {
            self.text.push_str("null");
        }
        Ok(())
    }

    fn serialize_char(self, v: char) -> Result<(), Error> {
        self.string(&v.to_string());
        Ok(())
    }

    fn serialize_str(self, v: &str) -> Result<(), Error> {
        self.string(v);
        Ok(())
    }

    fn serialize_bytes(self, v: &[u8]) -> Result<(), Error> {
        let mut list = Compound::open(self, LIST, false);
        for byte in v {
            list.item(byte)?;
        }
        list.close()
    }

    fn serialize_none(self) -> Result<(), Error> {
        self.serialize_unit()
    }

    fn serialize_some<T: ?Sized + Serialize>(self, value: &T) -> Result<(), Error> {
        value.serialize(self)
    }

    fn serialize_unit(self) -> Result<(), Error> {
        self.text.push_str("null");
        Ok(())
    }

    fn serialize_unit_struct(self, _: &'static str) -> Result<(), Error> {
        self.serialize_unit()
    }

    fn serialize_unit_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
    ) -> Result<(), Error> {
        self.string(variant);
        Ok(())
    }

    fn serialize_newtype_struct<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        self.open_variant(variant);
        value.serialize(&mut *self)?;
        self.close(false, '}');
        Ok(())
    }

    fn serialize_seq(self, _: Option<usize>) -> Result<Compound<'w>, Error> {
        Ok(Compound::open(self, LIST, false))
    }

    fn serialize_tuple(self, _: usize) -> Result<Compound<'w>, Error> {
        Ok(Compound::open(self, LIST, false))
    }

    fn serialize_tuple_struct(self, _: &'static str, _: usize) -> Result<Compound<'w>, Error> {
        Ok(Compound::open(self, LIST, false))
    }

    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        _: usize,
    ) -> Result<Compound<'w>, Error> {
        self.open_variant(variant);
        Ok(Compound::open(self, LIST, true))
    }

    fn serialize_map(self, _: Option<usize>) -> Result<Compound<'w>, Error> {
        Ok(Compound::open(self, OBJECT, false))
    }

    fn serialize_struct(self, _: &'static str, _: usize) -> Result<Compound<'w>, Error> {
        Ok(Compound::open(self, OBJECT, false))
    }

    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
        _: usize,
    ) -> Result<Compound<'w>, Error> {
        self.open_variant(variant);
        Ok(Compound::open(self, OBJECT, true))
    }
}

impl ser::SerializeSeq for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_element<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.item(value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeTuple for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_element<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.item(value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeTupleStruct for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.item(value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeTupleVariant for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.item(value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeMap for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_key<T: ?Sized + Serialize>(&mut self, key: &T) -> Result<(), Error> {
        let key = key.serialize(KeySerializer)?;
        self.writer.separate(self.is_empty);
        self.is_empty = false;
        self.writer.string(&key);
        Ok(())
    }

    fn serialize_value<T: ?Sized + Serialize>(&mut self, value: &T) -> Result<(), Error> {
        self.writer.colon();
        value.serialize(&mut *self.writer)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeStruct for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(
        &mut self,
        key: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        self.field(key, value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

impl ser::SerializeStructVariant for Compound<'_> {
    type Ok = ();
    type Error = Error;

    fn serialize_field<T: ?Sized + Serialize>(
        &mut self,
        key: &'static str,
        value: &T,
    ) -> Result<(), Error> {
        self.field(key, value)
    }

    fn end(self) -> Result<(), Error> {
        self.close()
    }
}

/// Turns a map's key into text, or refuses it.
pub(crate) struct KeySerializer;

fn not_a_key<T>() -> Result<T, Error> {
    Err(Error::data(String::from("key must be a string")))
}

fn float_key(x: f64, text: String) -> Result<String, Error> {
    if x.is_finite() {
        Ok(text)
    } else {
        Err(Error::data(String::from("float key must be finite (got NaN or +/-inf)")))
    }
}

macro_rules! key_texts {
    ($($method:ident $ty:ident,)*) => {$(
        fn $method(self, v: $ty) -> Result<String, Error> {
            Ok(v.to_string())
        }
    )*};
}

impl Serializer for KeySerializer {
    type Ok = String;
    type Error = Error;
    type SerializeSeq = Impossible<String, Error>;
    type SerializeTuple = Impossible<String, Error>;
    type SerializeTupleStruct = Impossible<String, Error>;
    type SerializeTupleVariant = Impossible<String, Error>;
    type SerializeMap = Impossible<String, Error>;
    type SerializeStruct = Impossible<String, Error>;
    type SerializeStructVariant = Impossible<String, Error>;

    key_texts! {
        serialize_bool bool,
        serialize_i8 i8,
        serialize_i16 i16,
        serialize_i32 i32,
        serialize_i64 i64,
        serialize_i128 i128,
        serialize_u8 u8,
        serialize_u16 u16,
        serialize_u32 u32,
        serialize_u64 u64,
        serialize_u128 u128,
        serialize_char char,
    }

    fn serialize_f32(self, v: f32) -> Result<String, Error> {
        float_key(f64::from(v), serde::de::float32_text(v))
    }

    fn serialize_f64(self, v: f64) -> Result<String, Error> {
        float_key(v, serde::de::float_text(v))
    }

    fn serialize_str(self, v: &str) -> Result<String, Error> {
        Ok(String::from(v))
    }

    fn serialize_bytes(self, _: &[u8]) -> Result<String, Error> {
        not_a_key()
    }

    fn serialize_none(self) -> Result<String, Error> {
        not_a_key()
    }

    fn serialize_some<T: ?Sized + Serialize>(self, value: &T) -> Result<String, Error> {
        value.serialize(self)
    }

    fn serialize_unit(self) -> Result<String, Error> {
        not_a_key()
    }

    fn serialize_unit_struct(self, _: &'static str) -> Result<String, Error> {
        not_a_key()
    }

    fn serialize_unit_variant(
        self,
        _: &'static str,
        _: u32,
        variant: &'static str,
    ) -> Result<String, Error> {
        Ok(String::from(variant))
    }

    fn serialize_newtype_struct<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        value: &T,
    ) -> Result<String, Error> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: &T,
    ) -> Result<String, Error> {
        not_a_key()
    }

    fn serialize_seq(self, _: Option<usize>) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_tuple(self, _: usize) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_tuple_struct(
        self,
        _: &'static str,
        _: usize,
    ) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_map(self, _: Option<usize>) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_struct(
        self,
        _: &'static str,
        _: usize,
    ) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }

    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Impossible<String, Error>, Error> {
        not_a_key()
    }
}
