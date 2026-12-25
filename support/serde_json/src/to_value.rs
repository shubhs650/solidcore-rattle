// SPDX-License-Identifier: Apache-2.0
//! Turns values into a [`Value`].

use crate::map::Map;
use crate::number::Number;
use crate::value::Value;
use crate::writer::key_text;
use serde::ser::{Serialize, Sink, SinkError, Written};

/// A list or an object that is being built.
enum Part {
    List(Vec<Value>),
    /// With the key whose value comes next.
    Object(Map<String, Value>, String),
}

/// Builds a [`Value`].
pub(crate) struct Builder {
    /// What is open, the innermost last.
    open: Vec<Part>,
    /// The whole value, once it is complete.
    whole: Value,
}

impl Builder {
    pub(crate) fn new() -> Builder {
        Builder { open: Vec::new(), whole: Value::Null }
    }

    pub(crate) fn finish(self) -> Value {
        self.whole
    }

    /// Puts a complete value where it belongs.
    fn put(&mut self, value: Value) -> Written {
        match self.open.last_mut() {
            None => self.whole = value,
            Some(Part::List(items)) => items.push(value),
            Some(Part::Object(map, key)) => {
                map.insert(std::mem::take(key), value);
            }
        }
        Ok(())
    }

    fn close(&mut self) -> Written {
        match self.open.pop() {
            Some(Part::List(items)) => self.put(Value::Array(items)),
            Some(Part::Object(map, _)) => self.put(Value::Object(map)),
            None => Err(SinkError::new("nothing is open")),
        }
    }
}

fn out_of_range() -> Written {
    Err(SinkError::new("number out of range"))
}

impl Sink for Builder {
    fn put_bool(&mut self, v: bool) -> Written {
        self.put(Value::Bool(v))
    }

    fn put_signed(&mut self, v: i64) -> Written {
        self.put(Value::Number(Number::from(v)))
    }

    fn put_unsigned(&mut self, v: u64) -> Written {
        self.put(Value::Number(Number::from(v)))
    }

    fn put_i128(&mut self, v: i128) -> Written {
        if let Ok(v) = u64::try_from(v) {
            return self.put_unsigned(v);
        }
        match i64::try_from(v) {
            Ok(v) => self.put_signed(v),
            Err(_) => out_of_range(),
        }
    }

    fn put_u128(&mut self, v: u128) -> Written {
        match u64::try_from(v) {
            Ok(v) => self.put_unsigned(v),
            Err(_) => out_of_range(),
        }
    }

    fn put_f32(&mut self, v: f32) -> Written {
        self.put(Value::from(v))
    }

    fn put_f64(&mut self, v: f64) -> Written {
        self.put(Value::from(v))
    }

    fn put_text(&mut self, v: &str) -> Written {
        self.put(Value::String(String::from(v)))
    }

    fn put_none(&mut self) -> Written {
        self.put(Value::Null)
    }

    fn put_unit(&mut self) -> Written {
        self.put(Value::Null)
    }

    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.put_text(variant)
    }

    fn open_variant(&mut self, variant: &'static str) -> Written {
        self.open_object()?;
        self.key(variant)
    }

    fn close_variant(&mut self) -> Written {
        self.close()
    }

    fn open_array(&mut self) -> Written {
        self.open.push(Part::List(Vec::new()));
        Ok(())
    }

    fn item(&mut self) -> Written {
        Ok(())
    }

    fn close_array(&mut self) -> Written {
        self.close()
    }

    fn open_object(&mut self) -> Written {
        self.open.push(Part::Object(Map::new(), String::new()));
        Ok(())
    }

    fn key(&mut self, key: &str) -> Written {
        match self.open.last_mut() {
            Some(Part::Object(_, next)) => {
                *next = String::from(key);
                Ok(())
            }
            _ => Err(SinkError::new("a key outside of an object")),
        }
    }

    fn map_key(&mut self, key: &dyn Serialize) -> Written {
        self.key(&key_text(key)?)
    }

    fn close_object(&mut self) -> Written {
        self.close()
    }
}
