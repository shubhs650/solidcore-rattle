// SPDX-License-Identifier: Apache-2.0
//! What the generated impls call, and no one else.
//!
//! `TaggedSerializer` follows serde 1.0.230 (MIT OR Apache-2.0, David Tolnay and Erick Tryzelaar).

use crate::ser::{Error, Impossible, Serialize, SerializeMap, SerializeStruct, Serializer};

/// Writes an enum's variant that holds one value and names itself beside that value's fields.
pub fn serialize_tagged_newtype<S: Serializer, T: Serialize>(
    serializer: S,
    type_name: &'static str,
    variant_name: &'static str,
    tag: &'static str,
    variant: &'static str,
    value: &T,
) -> Result<S::Ok, S::Error> {
    value.serialize(TaggedSerializer { type_name, variant_name, tag, variant, inner: serializer })
}

struct TaggedSerializer<S> {
    type_name: &'static str,
    variant_name: &'static str,
    tag: &'static str,
    variant: &'static str,
    inner: S,
}

impl<S: Serializer> TaggedSerializer<S> {
    fn refuse(self, what: &str) -> S::Error {
        <S::Error as Error>::custom(format!(
            "cannot serialize tagged newtype variant {}::{} containing {what}",
            self.type_name, self.variant_name
        ))
    }

    fn only_tag(self) -> Result<S::Ok, S::Error> {
        let mut map = self.inner.serialize_map(Some(1))?;
        map.serialize_entry(&self.tag, &self.variant)?;
        map.end()
    }
}

impl<S: Serializer> Serializer for TaggedSerializer<S> {
    type Ok = S::Ok;
    type Error = S::Error;
    type SerializeSeq = Impossible<S::Ok, S::Error>;
    type SerializeTuple = Impossible<S::Ok, S::Error>;
    type SerializeTupleStruct = Impossible<S::Ok, S::Error>;
    type SerializeTupleVariant = Impossible<S::Ok, S::Error>;
    type SerializeMap = S::SerializeMap;
    type SerializeStruct = S::SerializeStruct;
    type SerializeStructVariant = Impossible<S::Ok, S::Error>;

    fn serialize_bool(self, _: bool) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a boolean"))
    }

    fn serialize_i8(self, _: i8) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_i16(self, _: i16) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_i32(self, _: i32) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_i64(self, _: i64) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_u8(self, _: u8) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_u16(self, _: u16) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_u32(self, _: u32) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_u64(self, _: u64) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an integer"))
    }

    fn serialize_f32(self, _: f32) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a float"))
    }

    fn serialize_f64(self, _: f64) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a float"))
    }

    fn serialize_char(self, _: char) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a char"))
    }

    fn serialize_str(self, _: &str) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a string"))
    }

    fn serialize_bytes(self, _: &[u8]) -> Result<S::Ok, S::Error> {
        Err(self.refuse("a byte array"))
    }

    fn serialize_none(self) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an optional"))
    }

    fn serialize_some<T: ?Sized + Serialize>(self, _: &T) -> Result<S::Ok, S::Error> {
        Err(self.refuse("an optional"))
    }

    fn serialize_unit(self) -> Result<S::Ok, S::Error> {
        self.only_tag()
    }

    fn serialize_unit_struct(self, _: &'static str) -> Result<S::Ok, S::Error> {
        self.only_tag()
    }

    fn serialize_unit_variant(
        self,
        _: &'static str,
        _: u32,
        inner: &'static str,
    ) -> Result<S::Ok, S::Error> {
        let mut map = self.inner.serialize_map(Some(2))?;
        map.serialize_entry(&self.tag, &self.variant)?;
        map.serialize_entry(&inner, &())?;
        map.end()
    }

    fn serialize_newtype_struct<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        value: &T,
    ) -> Result<S::Ok, S::Error> {
        value.serialize(self)
    }

    fn serialize_newtype_variant<T: ?Sized + Serialize>(
        self,
        _: &'static str,
        _: u32,
        inner: &'static str,
        value: &T,
    ) -> Result<S::Ok, S::Error> {
        let mut map = self.inner.serialize_map(Some(2))?;
        map.serialize_entry(&self.tag, &self.variant)?;
        map.serialize_entry(&inner, value)?;
        map.end()
    }

    fn serialize_seq(self, _: Option<usize>) -> Result<Self::SerializeSeq, S::Error> {
        Err(self.refuse("a sequence"))
    }

    fn serialize_tuple(self, _: usize) -> Result<Self::SerializeTuple, S::Error> {
        Err(self.refuse("a tuple"))
    }

    fn serialize_tuple_struct(
        self,
        _: &'static str,
        _: usize,
    ) -> Result<Self::SerializeTupleStruct, S::Error> {
        Err(self.refuse("a tuple struct"))
    }

    fn serialize_tuple_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Self::SerializeTupleVariant, S::Error> {
        Err(self.refuse("a tuple variant (not ported)"))
    }

    fn serialize_map(self, length: Option<usize>) -> Result<S::SerializeMap, S::Error> {
        let mut map = self.inner.serialize_map(length.map(|length| length + 1))?;
        map.serialize_entry(&self.tag, &self.variant)?;
        Ok(map)
    }

    fn serialize_struct(
        self,
        name: &'static str,
        length: usize,
    ) -> Result<S::SerializeStruct, S::Error> {
        let mut state = self.inner.serialize_struct(name, length + 1)?;
        state.serialize_field(self.tag, &self.variant)?;
        Ok(state)
    }

    fn serialize_struct_variant(
        self,
        _: &'static str,
        _: u32,
        _: &'static str,
        _: usize,
    ) -> Result<Self::SerializeStructVariant, S::Error> {
        Err(self.refuse("a struct variant (not ported)"))
    }
}
