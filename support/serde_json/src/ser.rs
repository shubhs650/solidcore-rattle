// SPDX-License-Identifier: Apache-2.0
//! Writes JSON text.

use crate::error::Error;
use serde::ser::{Serialize, Sink, SinkError, Written};

/// JSON text that is being written.
pub(crate) struct Writer {
    text: String,
    is_pretty: bool,
    depth: usize,
    /// Whether the innermost list or object is empty so far.
    is_empty: bool,
}

impl Writer {
    pub(crate) fn compact() -> Writer {
        Writer { text: String::new(), is_pretty: false, depth: 0, is_empty: true }
    }

    pub(crate) fn pretty() -> Writer {
        Writer { is_pretty: true, ..Writer::compact() }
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

    fn open(&mut self, bracket: char) -> Written {
        self.text.push(bracket);
        self.depth += 1;
        self.is_empty = true;
        Ok(())
    }

    /// Goes before an item or a key.
    fn separate(&mut self) {
        if !self.is_empty {
            self.text.push(',');
        }
        if self.is_pretty {
            self.new_line();
        }
        self.is_empty = false;
    }

    fn close(&mut self, bracket: char) -> Written {
        self.depth -= 1;
        if self.is_pretty && !self.is_empty {
            self.new_line();
        }
        self.text.push(bracket);
        self.is_empty = false;
        Ok(())
    }

    fn plain(&mut self, text: &str) -> Written {
        self.text.push_str(text);
        Ok(())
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

impl Sink for Writer {
    fn put_bool(&mut self, v: bool) -> Written {
        self.plain(if v { "true" } else { "false" })
    }

    fn put_signed(&mut self, v: i64) -> Written {
        self.plain(&v.to_string())
    }

    fn put_unsigned(&mut self, v: u64) -> Written {
        self.plain(&v.to_string())
    }

    fn put_i128(&mut self, v: i128) -> Written {
        self.plain(&v.to_string())
    }

    fn put_u128(&mut self, v: u128) -> Written {
        self.plain(&v.to_string())
    }

    fn put_f32(&mut self, v: f32) -> Written {
        if v.is_finite() { self.plain(&serde::de::float32_text(v)) } else { self.put_unit() }
    }

    fn put_f64(&mut self, v: f64) -> Written {
        if v.is_finite() { self.plain(&serde::de::float_text(v)) } else { self.put_unit() }
    }

    fn put_text(&mut self, v: &str) -> Written {
        self.string(v);
        Ok(())
    }

    fn put_none(&mut self) -> Written {
        self.put_unit()
    }

    fn put_unit(&mut self) -> Written {
        self.plain("null")
    }

    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.put_text(variant)
    }

    fn open_variant(&mut self, variant: &'static str) -> Written {
        self.open_object()?;
        self.key(variant)
    }

    fn close_variant(&mut self) -> Written {
        self.close_object()
    }

    fn open_array(&mut self) -> Written {
        self.open('[')
    }

    fn item(&mut self) -> Written {
        self.separate();
        Ok(())
    }

    fn close_array(&mut self) -> Written {
        self.close(']')
    }

    fn open_object(&mut self) -> Written {
        self.open('{')
    }

    fn key(&mut self, key: &str) -> Written {
        self.separate();
        self.string(key);
        self.plain(if self.is_pretty { ": " } else { ":" })
    }

    fn map_key(&mut self, key: &dyn Serialize) -> Written {
        self.key(&key_text(key)?)
    }

    fn close_object(&mut self) -> Written {
        self.close('}')
    }
}

/// A map's key as JSON writes it: a string.
pub(crate) fn key_text(key: &dyn Serialize) -> Result<String, SinkError> {
    let mut text = Key(String::new());
    key.to_sink(&mut text)?;
    Ok(text.0)
}

/// Takes a map's key as text, or refuses it.
struct Key(String);

impl Key {
    fn take(&mut self, text: String) -> Written {
        self.0 = text;
        Ok(())
    }

    fn float(&mut self, x: f64, text: String) -> Written {
        if x.is_finite() { self.take(text) } else { Err(SinkError::new("float key must be finite (got NaN or +/-inf)")) }
    }
}

fn not_a_key() -> Written {
    Err(SinkError::new("key must be a string"))
}

impl Sink for Key {
    fn put_bool(&mut self, v: bool) -> Written {
        self.take(v.to_string())
    }

    fn put_signed(&mut self, v: i64) -> Written {
        self.take(v.to_string())
    }

    fn put_unsigned(&mut self, v: u64) -> Written {
        self.take(v.to_string())
    }

    fn put_i128(&mut self, v: i128) -> Written {
        self.take(v.to_string())
    }

    fn put_u128(&mut self, v: u128) -> Written {
        self.take(v.to_string())
    }

    fn put_f32(&mut self, v: f32) -> Written {
        self.float(f64::from(v), serde::de::float32_text(v))
    }

    fn put_f64(&mut self, v: f64) -> Written {
        self.float(v, serde::de::float_text(v))
    }

    fn put_text(&mut self, v: &str) -> Written {
        self.take(String::from(v))
    }

    fn put_none(&mut self) -> Written {
        not_a_key()
    }

    fn put_unit(&mut self) -> Written {
        not_a_key()
    }

    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.take(String::from(variant))
    }

    fn open_variant(&mut self, _: &'static str) -> Written {
        not_a_key()
    }

    fn close_variant(&mut self) -> Written {
        not_a_key()
    }

    fn open_array(&mut self) -> Written {
        not_a_key()
    }

    fn item(&mut self) -> Written {
        not_a_key()
    }

    fn close_array(&mut self) -> Written {
        not_a_key()
    }

    fn open_object(&mut self) -> Written {
        not_a_key()
    }

    fn key(&mut self, _: &str) -> Written {
        not_a_key()
    }

    fn map_key(&mut self, _: &dyn Serialize) -> Written {
        not_a_key()
    }

    fn close_object(&mut self) -> Written {
        not_a_key()
    }
}

impl From<SinkError> for Error {
    fn from(error: SinkError) -> Error {
        Error::data(error.into_message())
    }
}
