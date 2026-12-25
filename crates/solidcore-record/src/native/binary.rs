// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Bounded tagged binary values: integer and f64 bits stay exact, no base64/text numbers.
use serde::ser::{Sink, SinkError};

use super::{MAX_BYTES, MAX_ITEMS, MAX_VALUES, Map, Number, Result, Serialize, Value, invalid};
fn bytes<'a>(input: &mut &'a [u8], n: usize) -> Result<&'a [u8]> {
    let head = input.get(..n).ok_or_else(|| invalid("truncated value"))?;
    *input = input.get(n..).ok_or_else(|| invalid("truncated value"))?;
    Ok(head)
}
fn length(input: &mut &[u8]) -> Result<usize> {
    let raw: [u8; 4] = bytes(input, 4)?.try_into().map_err(invalid)?;
    usize::try_from(u32::from_le_bytes(raw)).map_err(invalid)
}
fn string(input: &mut &[u8]) -> Result<String> {
    let n = length(input)?;
    if n > 1 << 20 {
        return Err(invalid("string budget"));
    }
    Ok(std::str::from_utf8(bytes(input, n)?)
        .map_err(invalid)?
        .to_owned())
}
pub(super) fn read(input: &mut &[u8], depth: usize, budget: &mut usize) -> Result<Value> {
    if depth > 48 || *budget == 0 {
        return Err(invalid("value budget/depth"));
    }
    *budget -= 1;
    let tag = *bytes(input, 1)?.first().ok_or_else(|| invalid("tag"))?;
    Ok(match tag {
        0 => Value::Null,
        1 => Value::Bool(false),
        2 => Value::Bool(true),
        3..=5 => {
            let raw: [u8; 8] = bytes(input, 8)?.try_into().map_err(invalid)?;
            Value::Number(match tag {
                3 => Number::from(i64::from_le_bytes(raw)),
                4 => Number::from(u64::from_le_bytes(raw)),
                _ => Number::from_f64(f64::from_le_bytes(raw))
                    .ok_or_else(|| invalid("non-finite number"))?,
            })
        }
        6 => Value::String(string(input)?),
        7 | 8 => {
            let n = length(input)?;
            if n > MAX_ITEMS || n > input.len() || n > *budget {
                return Err(invalid("collection budget"));
            }
            if tag == 7 {
                let mut a = Vec::new();
                for _ in 0..n {
                    a.push(read(input, depth + 1, budget)?);
                }
                Value::Array(a)
            } else {
                let mut map = Map::new();
                for _ in 0..n {
                    let key = string(input)?;
                    if map.contains_key(&key) {
                        return Err(invalid("duplicate key"));
                    }
                    map.insert(key, read(input, depth + 1, budget)?);
                }
                Value::Object(map)
            }
        }
        _ => return Err(invalid("unknown binary tag")),
    })
}
fn count(n: usize, out: &mut Vec<u8>) -> Result<()> {
    out.extend_from_slice(&u32::try_from(n).map_err(invalid)?.to_le_bytes());
    Ok(())
}
fn text(s: &str, out: &mut Vec<u8>) -> Result<()> {
    count(s.len(), out)?;
    out.extend_from_slice(s.as_bytes());
    Ok(())
}
/// `value` appended to `out`. The encoder writes a body as it serializes
/// ([`write_serialized`]); this writes a value already built, as tests build hostile ones.
pub(super) fn write(value: &Value, out: &mut Vec<u8>, depth: usize) -> Result<()> {
    if depth > 48 || out.len() > MAX_BYTES {
        return Err(invalid("encoding budget"));
    }
    match value {
        Value::Null => out.push(0),
        Value::Bool(b) => out.push(if *b { 2 } else { 1 }),
        Value::Number(n) => {
            if n.is_f64() {
                out.push(5);
                out.extend_from_slice(&n.as_f64().ok_or_else(|| invalid("number"))?.to_le_bytes());
            } else if let Some(n) = n.as_u64() {
                out.push(4);
                out.extend_from_slice(&n.to_le_bytes());
            } else {
                out.push(3);
                out.extend_from_slice(&n.as_i64().ok_or_else(|| invalid("integer"))?.to_le_bytes());
            }
        }
        Value::String(s) => {
            out.push(6);
            text(s, out)?;
        }
        Value::Array(a) => {
            out.push(7);
            count(a.len(), out)?;
            for v in a {
                write(v, out, depth + 1)?;
            }
        }
        Value::Object(map) => {
            out.push(8);
            count(map.len(), out)?;
            for (k, v) in map {
                text(k, out)?;
                write(v, out, depth + 1)?;
            }
        }
    }
    if out.len() > MAX_BYTES {
        return Err(invalid("encoding size"));
    }
    Ok(())
}

fn refuse(what: &str) -> SinkError {
    SinkError::new(what)
}

type Written<T = ()> = std::result::Result<T, SinkError>;

/// `value` appended to `out` as the tagged binary value it is as JSON: the bytes [`write`] gives
/// for `serde_json::to_value(value)`, refused where that, the checks on its result
/// (`validate_value`, the [`MAX_VALUES`] budget) or [`write`] refuse. Written as it is
/// serialized, with no JSON value in between: a body's record is millions of values, and building
/// them all first was most of the cost of encoding it.
///
/// As JSON: a struct or a map is an object of its entries in key order (a JSON object's), its
/// keys strings (a map's keys may be strings, characters, booleans or integers, written as JSON
/// writes such keys); an enum variant without data its name, one with data an object of its name
/// and the data; an option its value or null; bytes an array of numbers. A number is an integer
/// (unsigned from 0 up, signed below) or a finite float; a float that is not finite is null.
///
/// Refused: nesting past 48, a string over 1 MiB, an array of more than [`MAX_ITEMS`], a float
/// over 1e12 in size, more than [`MAX_VALUES`] values, more than [`MAX_BYTES`] in `out`.
pub(super) fn write_serialized<T: Serialize + ?Sized>(value: &T, out: &mut Vec<u8>) -> Result<()> {
    let mut w = Writer { out, values: 0 };
    value
        .to_sink(&mut Ser {
            w: &mut w,
            open: Vec::new(),
        })
        .map_err(invalid)
}

struct Writer<'a> {
    out: &'a mut Vec<u8>,
    values: usize,
}

impl Writer<'_> {
    /// Count a value at `depth` and write its tag.
    fn start(&mut self, depth: usize, tag: u8) -> Written {
        if depth > 48 {
            return Err(refuse("nesting"));
        }
        self.values = self.values.saturating_add(1);
        if self.values > MAX_VALUES {
            return Err(refuse("value budget"));
        }
        self.out.push(tag);
        self.fits()
    }
    fn fits(&self) -> Written {
        if self.out.len() > MAX_BYTES {
            Err(refuse("encoding size"))
        } else {
            Ok(())
        }
    }
    fn number(&mut self, depth: usize, tag: u8, bits: [u8; 8]) -> Written {
        self.start(depth, tag)?;
        self.out.extend_from_slice(&bits);
        self.fits()
    }
    fn unsigned(&mut self, depth: usize, v: u64) -> Written {
        self.number(depth, 4, v.to_le_bytes())
    }
    fn signed(&mut self, depth: usize, v: i64) -> Written {
        match u64::try_from(v) {
            Ok(u) => self.unsigned(depth, u),
            Err(_) => self.number(depth, 3, v.to_le_bytes()),
        }
    }
    fn float(&mut self, depth: usize, v: f64) -> Written {
        if !v.is_finite() {
            return self.start(depth, 0);
        }
        if v.abs() > 1e12 {
            return Err(refuse("non-finite metadata"));
        }
        self.number(depth, 5, v.to_le_bytes())
    }
    fn length(&mut self, n: usize) -> Written {
        self.out.extend_from_slice(
            &u32::try_from(n)
                .map_err(|_| refuse("length"))?
                .to_le_bytes(),
        );
        self.fits()
    }
    fn text(&mut self, s: &str) -> Written {
        if s.len() > 1 << 20 {
            return Err(refuse("string budget"));
        }
        self.length(s.len())?;
        self.out.extend_from_slice(s.as_bytes());
        self.fits()
    }
    fn string(&mut self, depth: usize, s: &str) -> Written {
        if s.len() > 1 << 20 {
            return Err(refuse("string budget"));
        }
        self.start(depth, 6)?;
        self.text(s)
    }
    /// Open a collection at `depth`: its tag and room for its count, which goes at the place
    /// returned.
    fn open(&mut self, depth: usize, tag: u8) -> Written<usize> {
        self.start(depth, tag)?;
        let at = self.out.len();
        self.out.extend_from_slice(&[0; 4]);
        self.fits()?;
        Ok(at)
    }
    fn count_at(&mut self, at: usize, n: usize) -> Written {
        let n = u32::try_from(n)
            .map_err(|_| refuse("length"))?
            .to_le_bytes();
        self.out
            .get_mut(at..at + 4)
            .ok_or_else(|| refuse("count"))?
            .copy_from_slice(&n);
        Ok(())
    }
}

/// The value being written, and the arrays and objects it is in.
//
// Upstream has a `serde::Serializer` for each value, which holds the depth, and one type each for an open array and an
// open object. In this port a value writes itself to one `serde::ser::Sink`, which holds all that is open.
struct Ser<'w, 'a> {
    w: &'w mut Writer<'a>,
    /// The innermost last.
    open: Vec<Open>,
}

/// An array or an object being written.
enum Open {
    Array(Array),
    Object(Object),
}

/// An array being written: where its count goes, and how many items it has.
struct Array {
    at: usize,
    items: usize,
}

/// An object being written: where its count goes, and each entry's key and where it ends. The
/// entries are written as they come and put in key order when it closes.
struct Object {
    at: usize,
    entries: Vec<(String, usize)>,
    /// The key of the entry whose value comes next.
    key: Option<String>,
}

impl Object {
    /// Note the entry whose value ends at `end`, if one was open.
    fn close_entry(&mut self, end: usize) {
        if let Some(key) = self.key.take() {
            self.entries.push((key, end));
        }
    }
    fn close(self, w: &mut Writer<'_>) -> Written {
        let Object { at, entries, .. } = self;
        let first = at + 4;
        if !entries.windows(2).all(|p| matches!(p, [a, b] if a.0 < b.0)) {
            // In key order, as a JSON object (a map by key) holds them. A key twice would keep
            // only its last value there; no record repeats one.
            let mut spans: Vec<(&str, usize, usize)> = Vec::with_capacity(entries.len());
            let mut start = first;
            for (key, end) in &entries {
                spans.push((key.as_str(), start, *end));
                start = *end;
            }
            spans.sort_by(|a, b| a.0.cmp(b.0));
            if spans.windows(2).any(|p| matches!(p, [a, b] if a.0 == b.0)) {
                return Err(refuse("duplicate key"));
            }
            let written = w.out.split_off(first);
            for (_, start, end) in spans {
                w.out.extend_from_slice(
                    written
                        .get(start - first..end - first)
                        .ok_or_else(|| refuse("object"))?,
                );
            }
        }
        w.count_at(at, entries.len())
    }
}

impl Ser<'_, '_> {
    fn object(&mut self) -> Written<&mut Object> {
        match self.open.last_mut() {
            Some(Open::Object(object)) => Ok(object),
            _ => Err(refuse("an object")),
        }
    }
}

impl Sink for Ser<'_, '_> {
    fn put_bool(&mut self, v: bool) -> Written {
        self.w.start(self.open.len(), if v { 2 } else { 1 })
    }
    fn put_signed(&mut self, v: i64) -> Written {
        self.w.signed(self.open.len(), v)
    }
    fn put_unsigned(&mut self, v: u64) -> Written {
        self.w.unsigned(self.open.len(), v)
    }
    fn put_i128(&mut self, v: i128) -> Written {
        match (u64::try_from(v), i64::try_from(v)) {
            (Ok(u), _) => self.put_unsigned(u),
            (_, Ok(i)) => self.put_signed(i),
            _ => Err(refuse("number out of range")),
        }
    }
    fn put_u128(&mut self, v: u128) -> Written {
        self.put_unsigned(u64::try_from(v).map_err(|_| refuse("number out of range"))?)
    }
    fn put_f32(&mut self, v: f32) -> Written {
        self.put_f64(v.into())
    }
    fn put_f64(&mut self, v: f64) -> Written {
        self.w.float(self.open.len(), v)
    }
    fn put_text(&mut self, v: &str) -> Written {
        self.w.string(self.open.len(), v)
    }
    fn put_none(&mut self) -> Written {
        self.put_unit()
    }
    fn put_unit(&mut self) -> Written {
        self.w.start(self.open.len(), 0)
    }
    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.put_text(variant)
    }
    /// An object of one entry, named `variant`, whose value comes next.
    fn open_variant(&mut self, variant: &'static str) -> Written {
        self.open_object()?;
        self.key(variant)
    }
    fn close_variant(&mut self) -> Written {
        self.close_object()
    }
    fn open_array(&mut self) -> Written {
        let at = self.w.open(self.open.len(), 7)?;
        self.open.push(Open::Array(Array { at, items: 0 }));
        Ok(())
    }
    fn item(&mut self) -> Written {
        let Some(Open::Array(array)) = self.open.last_mut() else {
            return Err(refuse("an array"));
        };
        array.items += 1;
        if array.items > MAX_ITEMS {
            return Err(refuse("array budget"));
        }
        Ok(())
    }
    fn close_array(&mut self) -> Written {
        match self.open.pop() {
            Some(Open::Array(array)) => self.w.count_at(array.at, array.items),
            _ => Err(refuse("an array")),
        }
    }
    fn open_object(&mut self) -> Written {
        let at = self.w.open(self.open.len(), 8)?;
        self.open.push(Open::Object(Object {
            at,
            entries: Vec::new(),
            key: None,
        }));
        Ok(())
    }
    fn key(&mut self, key: &str) -> Written {
        let end = self.w.out.len();
        let object = self.object()?;
        object.close_entry(end);
        if object.entries.len() >= MAX_ITEMS {
            return Err(refuse("object budget"));
        }
        object.key = Some(key.to_owned());
        self.w.text(key)
    }
    fn map_key(&mut self, key: &dyn Serialize) -> Written {
        let mut text = Key(String::new());
        key.to_sink(&mut text)?;
        self.key(&text.0)
    }
    fn close_object(&mut self) -> Written {
        match self.open.pop() {
            Some(Open::Object(mut object)) => {
                object.close_entry(self.w.out.len());
                object.close(self.w)
            }
            _ => Err(refuse("an object")),
        }
    }
}

/// A map key as JSON writes it: a string.
struct Key(String);

impl Sink for Key {
    fn put_bool(&mut self, v: bool) -> Written {
        self.put_text(&v.to_string())
    }
    fn put_signed(&mut self, v: i64) -> Written {
        self.put_text(&v.to_string())
    }
    fn put_unsigned(&mut self, v: u64) -> Written {
        self.put_text(&v.to_string())
    }
    fn put_i128(&mut self, v: i128) -> Written {
        self.put_text(&v.to_string())
    }
    fn put_u128(&mut self, v: u128) -> Written {
        self.put_text(&v.to_string())
    }
    fn put_f32(&mut self, _: f32) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn put_f64(&mut self, _: f64) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn put_text(&mut self, v: &str) -> Written {
        self.0 = v.to_owned();
        Ok(())
    }
    fn put_none(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn some(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn put_unit(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn put_variant(&mut self, variant: &'static str) -> Written {
        self.put_text(variant)
    }
    fn open_variant(&mut self, _: &'static str) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn close_variant(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn open_array(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn item(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn close_array(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn open_object(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn key(&mut self, _: &str) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn map_key(&mut self, _: &dyn Serialize) -> Written {
        Err(refuse("a map key must be a string"))
    }
    fn close_object(&mut self) -> Written {
        Err(refuse("a map key must be a string"))
    }
}
