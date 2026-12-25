// SPDX-License-Identifier: Apache-2.0
//! What the generated impls call, and no one else.
//!
//! The messages of `Tagged` and `Flat` follow serde 1.0.230 (MIT OR Apache-2.0, David Tolnay and Erick Tryzelaar).

use crate::ser::{Serialize, Sink, SinkError, Written};

/// Writes an enum's variant that holds one value and names itself beside that value's fields.
pub fn tagged<T: Serialize>(
    sink: &mut dyn Sink,
    type_name: &'static str,
    variant_name: &'static str,
    tag: &'static str,
    variant: &'static str,
    value: &T,
) -> Written {
    let tag = Tag { type_name, variant_name, tag, variant };
    value.to_sink(&mut Tagged { inner: sink, tag: Some(tag), depth: 0, is_variant: false })
}

/// Writes a flattened field: its entries go into the object that is open.
pub fn flat<T: Serialize>(sink: &mut dyn Sink, value: &T) -> Written {
    value.to_sink(&mut Flat { inner: sink, depth: 0 })
}

#[derive(Clone, Copy)]
struct Tag {
    type_name: &'static str,
    variant_name: &'static str,
    tag: &'static str,
    variant: &'static str,
}

/// Puts a tag before the first entry of the object that is written through it, and passes the rest on.
struct Tagged<'s> {
    inner: &'s mut dyn Sink,
    /// The tag, until it is written.
    tag: Option<Tag>,
    /// How many arrays, objects and variants are open.
    depth: usize,
    /// Whether the outermost of them came as a variant, which goes on as an entry beside the tag.
    is_variant: bool,
}

impl Tagged<'_> {
    /// Refuses a value that can't hold the tag.
    fn no_tag_in(&self, what: &str) -> Written {
        match self.tag {
            None => Ok(()),
            Some(it) => Err(SinkError::new(&format!(
                "cannot serialize tagged newtype variant {}::{} containing {what}",
                it.type_name, it.variant_name
            ))),
        }
    }

    /// Opens the object that holds the tag, unless the tag is written already.
    fn open_with_tag(&mut self) -> Result<bool, SinkError> {
        let Some(it) = self.tag.take() else {
            return Ok(false);
        };
        self.inner.open_object()?;
        self.inner.key(it.tag)?;
        self.inner.put_text(it.variant)?;
        Ok(true)
    }
}

impl Sink for Tagged<'_> {
    fn put_bool(&mut self, v: bool) -> Written {
        self.no_tag_in("a boolean")?;
        self.inner.put_bool(v)
    }

    fn put_signed(&mut self, v: i64) -> Written {
        self.no_tag_in("an integer")?;
        self.inner.put_signed(v)
    }

    fn put_unsigned(&mut self, v: u64) -> Written {
        self.no_tag_in("an integer")?;
        self.inner.put_unsigned(v)
    }

    fn put_i128(&mut self, v: i128) -> Written {
        self.no_tag_in("an integer")?;
        self.inner.put_i128(v)
    }

    fn put_u128(&mut self, v: u128) -> Written {
        self.no_tag_in("an integer")?;
        self.inner.put_u128(v)
    }

    fn put_f32(&mut self, v: f32) -> Written {
        self.no_tag_in("a float")?;
        self.inner.put_f32(v)
    }

    fn put_f64(&mut self, v: f64) -> Written {
        self.no_tag_in("a float")?;
        self.inner.put_f64(v)
    }

    fn put_text(&mut self, v: &str) -> Written {
        self.no_tag_in("a string")?;
        self.inner.put_text(v)
    }

    fn put_none(&mut self) -> Written {
        self.no_tag_in("an optional")?;
        self.inner.put_none()
    }

    fn some(&mut self) -> Written {
        self.no_tag_in("an optional")?;
        self.inner.some()
    }

    fn put_unit(&mut self) -> Written {
        if self.open_with_tag()? { self.inner.close_object() } else { self.inner.put_unit() }
    }

    fn put_variant(&mut self, variant: &'static str) -> Written {
        if self.open_with_tag()? {
            self.inner.key(variant)?;
            self.inner.put_unit()?;
            self.inner.close_object()
        } else {
            self.inner.put_variant(variant)
        }
    }

    fn open_variant(&mut self, variant: &'static str) -> Written {
        self.depth += 1;
        if self.open_with_tag()? {
            self.is_variant = true;
            self.inner.key(variant)
        } else {
            self.inner.open_variant(variant)
        }
    }

    fn close_variant(&mut self) -> Written {
        self.depth -= 1;
        if self.depth == 0 && self.is_variant { self.inner.close_object() } else { self.inner.close_variant() }
    }

    fn open_array(&mut self) -> Written {
        self.no_tag_in("a sequence")?;
        self.depth += 1;
        self.inner.open_array()
    }

    fn item(&mut self) -> Written {
        self.inner.item()
    }

    fn close_array(&mut self) -> Written {
        self.depth -= 1;
        self.inner.close_array()
    }

    fn open_object(&mut self) -> Written {
        self.depth += 1;
        if self.open_with_tag()? { Ok(()) } else { self.inner.open_object() }
    }

    fn key(&mut self, key: &str) -> Written {
        self.inner.key(key)
    }

    fn map_key(&mut self, key: &dyn Serialize) -> Written {
        self.inner.map_key(key)
    }

    fn close_object(&mut self) -> Written {
        self.depth -= 1;
        self.inner.close_object()
    }
}

/// Leaves out the outermost object, or a variant's, so that its entries join those of the object that is open already.
struct Flat<'s> {
    inner: &'s mut dyn Sink,
    /// How many arrays, objects and variants are open.
    depth: usize,
}

impl Flat<'_> {
    /// Refuses a value that has no entries.
    fn no_entries_in(&self, what: &str) -> Written {
        if self.depth > 0 {
            return Ok(());
        }
        Err(SinkError::new(&format!("can only flatten structs and maps (got {what})")))
    }
}

impl Sink for Flat<'_> {
    fn put_bool(&mut self, v: bool) -> Written {
        self.no_entries_in("a boolean")?;
        self.inner.put_bool(v)
    }

    fn put_signed(&mut self, v: i64) -> Written {
        self.no_entries_in("an integer")?;
        self.inner.put_signed(v)
    }

    fn put_unsigned(&mut self, v: u64) -> Written {
        self.no_entries_in("an integer")?;
        self.inner.put_unsigned(v)
    }

    fn put_i128(&mut self, v: i128) -> Written {
        self.no_entries_in("an integer")?;
        self.inner.put_i128(v)
    }

    fn put_u128(&mut self, v: u128) -> Written {
        self.no_entries_in("an integer")?;
        self.inner.put_u128(v)
    }

    fn put_f32(&mut self, v: f32) -> Written {
        self.no_entries_in("a float")?;
        self.inner.put_f32(v)
    }

    fn put_f64(&mut self, v: f64) -> Written {
        self.no_entries_in("a float")?;
        self.inner.put_f64(v)
    }

    fn put_text(&mut self, v: &str) -> Written {
        self.no_entries_in("a string")?;
        self.inner.put_text(v)
    }

    fn put_none(&mut self) -> Written {
        if self.depth == 0 { Ok(()) } else { self.inner.put_none() }
    }

    fn some(&mut self) -> Written {
        if self.depth == 0 { Ok(()) } else { self.inner.some() }
    }

    fn put_unit(&mut self) -> Written {
        if self.depth == 0 { Ok(()) } else { self.inner.put_unit() }
    }

    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.no_entries_in("an enum")?;
        self.inner.put_variant(variant)
    }

    fn open_variant(&mut self, variant: &'static str) -> Written {
        self.depth += 1;
        if self.depth == 1 { self.inner.key(variant) } else { self.inner.open_variant(variant) }
    }

    fn close_variant(&mut self) -> Written {
        self.depth -= 1;
        if self.depth == 0 { Ok(()) } else { self.inner.close_variant() }
    }

    fn open_array(&mut self) -> Written {
        self.no_entries_in("a sequence")?;
        self.depth += 1;
        self.inner.open_array()
    }

    fn item(&mut self) -> Written {
        self.inner.item()
    }

    fn close_array(&mut self) -> Written {
        self.depth -= 1;
        self.inner.close_array()
    }

    fn open_object(&mut self) -> Written {
        self.depth += 1;
        if self.depth == 1 { Ok(()) } else { self.inner.open_object() }
    }

    fn key(&mut self, key: &str) -> Written {
        self.inner.key(key)
    }

    fn map_key(&mut self, key: &dyn Serialize) -> Written {
        self.inner.map_key(key)
    }

    fn close_object(&mut self) -> Written {
        self.depth -= 1;
        if self.depth == 0 { Ok(()) } else { self.inner.close_object() }
    }
}
