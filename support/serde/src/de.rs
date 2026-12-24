// SPDX-License-Identifier: Apache-2.0
//! Reading values. This is not serde's design: a format parses its input into a [`Content`]
//! tree, and each type is built from that tree by a plain function, [`Deserialize::from_content`].
//!
//! Hand-written code can still use serde's shape, `fn deserialize<D: Deserializer<'de>>(d: D)`.
//! The two methods of [`Deserialize`] are defined by each other, so an impl gives one of them.
//!
//! The messages are those of serde and serde_json. The one difference is that a value of the
//! wrong type or range doesn't name its line and column; a syntax error does.

use std::fmt::{self, Display};

#[path = "de_impls.rs"]
mod impls;

/// How deeply a value may nest, as in serde_json.
pub const DEPTH_LIMIT: usize = 128;

/// A value that has been parsed, and not yet given a type.
#[derive(Clone, Debug, PartialEq)]
pub enum Content {
    Unit,
    Bool(bool),
    /// An integer that isn't negative.
    Unsigned(u64),
    /// A negative integer.
    Signed(i64),
    Float(f64),
    Str(String),
    Seq(Vec<Content>),
    /// The entries as they were written, so a repeated key is still there.
    Map(Vec<(String, Content)>),
}

impl Content {
    /// What it is, as an error message says it.
    fn unexpected(&self) -> String {
        match self {
            Content::Unit => String::from("null"),
            Content::Bool(b) => format!("boolean `{b}`"),
            Content::Unsigned(n) => format!("integer `{n}`"),
            Content::Signed(n) => format!("integer `{n}`"),
            Content::Float(x) => format!("floating point `{}`", float_text(*x)),
            Content::Str(s) => format!("string {s:?}"),
            Content::Seq(_) => String::from("sequence"),
            Content::Map(_) => String::from("map"),
        }
    }

    /// The error for a value of another type than the one that was asked for.
    pub fn invalid_type(&self, expected: &str) -> ContentError {
        ContentError::new(format!("invalid type: {}, expected {expected}", self.unexpected()))
    }

    /// The error for a value of the right type that is out of range.
    pub fn invalid_value(&self, expected: &str) -> ContentError {
        ContentError::new(format!("invalid value: {}, expected {expected}", self.unexpected()))
    }
}

/// The shortest decimal that reads back as `x`, laid out as serde_json lays it out.
/// `x` is finite.
pub fn float_text(x: f64) -> String {
    let size = x.abs();
    let mut text = format!("{size:e}");
    if ends_oddly(&text) && (size * 1024.0).fract() == 0.0 {
        let digits = digit_count(&text);
        text = settle_tie(text, &format!("{size:.*e}", digits), &format!("{size:.*e}", digits + 30));
    }
    layout(x.is_sign_negative(), &text, 16, -5)
}

/// [`float_text`] for an `f32`.
pub fn float32_text(x: f32) -> String {
    let size = x.abs();
    let mut text = format!("{size:e}");
    if ends_oddly(&text) && (size * 1024.0).fract() == 0.0 {
        let digits = digit_count(&text);
        text = settle_tie(text, &format!("{size:.*e}", digits), &format!("{size:.*e}", digits + 30));
    }
    layout(x.is_sign_negative(), &text, 13, -6)
}

fn mantissa(scientific: &str) -> &str {
    scientific.split_once('e').map_or(scientific, |(mantissa, _)| mantissa)
}

fn digit_count(scientific: &str) -> usize {
    mantissa(scientific).bytes().filter(u8::is_ascii_digit).count()
}

fn ends_oddly(scientific: &str) -> bool {
    mantissa(scientific).bytes().last().is_some_and(|digit| digit % 2 == 1)
}

/// If a number is halfway between two shortest decimals, serde_json writes the one that ends in
/// an even digit, and `{:e}` the larger one. `next` has one digit more than `text`, and `exact`
/// many more. No carry can arise, since the last digit is odd.
fn settle_tie(text: String, next: &str, exact: &str) -> String {
    let exact = mantissa(exact);
    let next = mantissa(next);
    let is_tie = next.ends_with('5')
        && exact.starts_with(next)
        && exact[next.len()..].bytes().all(|digit| digit == b'0');
    if !is_tie {
        return text;
    }
    let Some((digits, exponent)) = text.split_once('e') else {
        return text;
    };
    let (kept, last) = digits.split_at(digits.len() - 1);
    let last = last.bytes().next().map_or('0', |digit| char::from(digit - 1));
    format!("{kept}{last}e{exponent}")
}

/// Lays out digits that came as `d.ddde±x`: as a plain decimal if the point then falls within or
/// near the digits, and with an exponent if not.
fn layout(negative: bool, scientific: &str, most_whole_digits: i32, least_point: i32) -> String {
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((scientific, "0"));
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let count = digits.len() as i32;
    // The number of digits before the decimal point.
    let point = exponent + 1;

    let mut text = String::new();
    if negative {
        text.push('-');
    }
    if digits == "0" {
        text.push_str("0.0");
    } else if count <= point && point <= most_whole_digits {
        text.push_str(&digits);
        for _ in count..point {
            text.push('0');
        }
        text.push_str(".0");
    } else if 0 < point && point <= most_whole_digits {
        let (whole, fraction) = digits.split_at(point as usize);
        text.push_str(whole);
        text.push('.');
        text.push_str(fraction);
    } else if least_point < point && point <= 0 {
        text.push_str("0.");
        for _ in point..0 {
            text.push('0');
        }
        text.push_str(&digits);
    } else {
        let (first, rest) = digits.split_at(1);
        text.push_str(first);
        if !rest.is_empty() {
            text.push('.');
            text.push_str(rest);
        }
        text.push('e');
        if exponent > 0 {
            text.push('+');
        }
        text.push_str(&exponent.to_string());
    }
    text
}

/// An error of a [`Deserializer`].
pub trait Error: Sized + std::error::Error {
    fn custom<T>(msg: T) -> Self
    where
        T: Display;
}

/// Why a [`Content`] isn't a value of the type that was asked for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContentError {
    message: String,
}

impl ContentError {
    pub fn new(message: String) -> ContentError {
        ContentError { message }
    }
}

impl Display for ContentError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for ContentError {}

impl Error for ContentError {
    fn custom<T: Display>(msg: T) -> ContentError {
        ContentError::new(msg.to_string())
    }
}

/// A format's input.
pub trait Deserializer<'de>: Sized {
    type Error: Error;

    /// Reads the whole value.
    fn into_content(self) -> Result<Content, Self::Error>;
}

/// A type that can be built from a [`Content`]. An impl gives `from_content` or `deserialize`.
pub trait Deserialize<'de>: Sized {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let content = deserializer.into_content()?;
        match Self::from_content(content) {
            Ok(value) => Ok(value),
            Err(error) => Err(<D::Error as Error>::custom(error)),
        }
    }

    fn from_content(content: Content) -> Result<Self, ContentError> {
        Self::deserialize(ContentDeserializer { content })
    }

    /// Builds the value from a map's key.
    fn from_key(key: String) -> Result<Self, ContentError> {
        Self::from_content(Content::Str(key))
    }

    /// The value of a field that isn't there. Only an `Option` has one.
    fn from_missing(field: &'static str) -> Result<Self, ContentError> {
        Err(missing_field(field))
    }

    /// Builds the value from the entries that are left of the struct that flattens it. A struct
    /// takes its own fields out of them.
    fn from_flat(entries: &mut Vec<(String, Content)>) -> Result<Self, ContentError> {
        Self::from_content(Content::Map(entries.clone()))
    }
}

/// A type that borrows nothing from its input.
pub trait DeserializeOwned: for<'de> Deserialize<'de> {}

impl<T: for<'de> Deserialize<'de>> DeserializeOwned for T {}

/// A [`Content`] as a [`Deserializer`], for a hand-written `deserialize`.
pub struct ContentDeserializer {
    content: Content,
}

impl ContentDeserializer {
    pub fn new(content: Content) -> ContentDeserializer {
        ContentDeserializer { content }
    }
}

impl<'de> Deserializer<'de> for ContentDeserializer {
    type Error = ContentError;

    fn into_content(self) -> Result<Content, ContentError> {
        Ok(self.content)
    }
}

pub fn missing_field(field: &str) -> ContentError {
    ContentError::new(format!("missing field `{field}`"))
}

fn one_of(names: &[&str]) -> String {
    match names {
        [] => String::new(),
        [only] => format!("`{only}`"),
        [first, second] => format!("`{first}` or `{second}`"),
        _ => {
            let mut text = String::from("one of ");
            for (i, name) in names.iter().enumerate() {
                if i > 0 {
                    text.push_str(", ");
                }
                text.push('`');
                text.push_str(name);
                text.push('`');
            }
            text
        }
    }
}

pub fn unknown_field(field: &str, expected: &[&str]) -> ContentError {
    if expected.is_empty() {
        return ContentError::new(format!("unknown field `{field}`, there are no fields"));
    }
    ContentError::new(format!("unknown field `{field}`, expected {}", one_of(expected)))
}

pub fn unknown_variant(variant: &str, expected: &[&str]) -> ContentError {
    if expected.is_empty() {
        return ContentError::new(format!("unknown variant `{variant}`, there are no variants"));
    }
    ContentError::new(format!("unknown variant `{variant}`, expected {}", one_of(expected)))
}

pub fn no_variant_matched(name: &str) -> ContentError {
    ContentError::new(format!("data did not match any variant of untagged enum {name}"))
}

fn invalid_length(length: usize, expected: &str) -> ContentError {
    ContentError::new(format!("invalid length {length}, expected {expected}"))
}

/// The entries of a struct. A list is read as the fields in their order, as serde does.
pub fn fields(
    content: Content,
    name: &str,
    names: &[&str],
) -> Result<Vec<(String, Content)>, ContentError> {
    match content {
        Content::Map(entries) => Ok(entries),
        Content::Seq(items) => {
            let count = items.len();
            if count != names.len() {
                let plural = if names.len() == 1 { "" } else { "s" };
                let expected = format!("{name} with {} element{plural}", names.len());
                return Err(invalid_length(count, &expected));
            }
            let named = names.iter().map(|name| String::from(*name));
            Ok(named.zip(items).collect())
        }
        other => Err(other.invalid_type(name)),
    }
}

/// Fills a field's slot, which has to be empty.
pub fn set<'de, T: Deserialize<'de>>(
    slot: &mut Option<T>,
    field: &'static str,
    content: Content,
) -> Result<(), ContentError> {
    if slot.is_some() {
        return Err(duplicate_field(field));
    }
    *slot = Some(T::from_content(content)?);
    Ok(())
}

/// [`set`] for a field that has its own reader.
pub fn set_with<T, F>(
    slot: &mut Option<T>,
    field: &'static str,
    content: Content,
    read: F,
) -> Result<(), ContentError>
where
    F: FnOnce(ContentDeserializer) -> Result<T, ContentError>,
{
    if slot.is_some() {
        return Err(duplicate_field(field));
    }
    *slot = Some(read(ContentDeserializer { content })?);
    Ok(())
}

fn duplicate_field(field: &str) -> ContentError {
    ContentError::new(format!("duplicate field `{field}`"))
}

/// The value of a field that has no default.
pub fn required<'de, T: Deserialize<'de>>(
    slot: Option<T>,
    field: &'static str,
) -> Result<T, ContentError> {
    match slot {
        Some(value) => Ok(value),
        None => T::from_missing(field),
    }
}

/// Takes the entries that have one of these names, for a struct that is flattened into another.
pub fn take_named(entries: &mut Vec<(String, Content)>, names: &[&str]) -> Content {
    let mut taken = Vec::new();
    let mut left = Vec::new();
    for (key, value) in std::mem::take(entries) {
        if names.contains(&key.as_str()) {
            taken.push((key, value));
        } else {
            left.push((key, value));
        }
    }
    *entries = left;
    Content::Map(taken)
}

/// Splits an enum's value into its variant's name and what the variant holds.
pub fn variant(content: Content, name: &str) -> Result<(String, Option<Content>), ContentError> {
    match content {
        Content::Str(variant) => Ok((variant, None)),
        Content::Map(mut entries) => match (entries.pop(), entries.is_empty()) {
            (Some((variant, value)), true) => Ok((variant, Some(value))),
            _ => Err(ContentError::new(String::from(
                "invalid value: map, expected map with a single key",
            ))),
        },
        other => Err(other.invalid_type(name)),
    }
}

/// Checks that a variant with no fields came with none.
pub fn unit_variant(payload: Option<Content>) -> Result<(), ContentError> {
    match payload {
        None | Some(Content::Unit) => Ok(()),
        Some(other) => Err(other.invalid_type("unit")),
    }
}

/// What a variant with fields holds. `form` is what serde calls such a variant.
pub fn payload(payload: Option<Content>, form: &str) -> Result<Content, ContentError> {
    match payload {
        Some(content) => Ok(content),
        None => Err(ContentError::new(format!("invalid type: unit variant, expected {form}"))),
    }
}

/// The items of a tuple, of which there have to be `length`.
pub fn items(
    content: Content,
    name: &str,
    length: usize,
) -> Result<std::vec::IntoIter<Content>, ContentError> {
    match content {
        Content::Seq(items) => {
            if items.len() < length {
                let plural = if length == 1 { "" } else { "s" };
                let expected = format!("{name} with {length} element{plural}");
                return Err(invalid_length(items.len(), &expected));
            }
            if items.len() > length {
                return Err(invalid_length(items.len(), "fewer elements in array"));
            }
            Ok(items.into_iter())
        }
        other => Err(other.invalid_type(name)),
    }
}

/// The next of a tuple's items.
pub fn item<'de, T: Deserialize<'de>>(
    items: &mut std::vec::IntoIter<Content>,
) -> Result<T, ContentError> {
    match items.next() {
        Some(content) => T::from_content(content),
        None => Err(ContentError::new(String::from("a tuple ended early"))),
    }
}

/// Takes the tag out of the entries of an enum that names its variant beside its fields.
pub fn tagged(
    content: Content,
    tag: &'static str,
    name: &str,
) -> Result<(String, Content), ContentError> {
    match content {
        Content::Map(entries) => {
            let mut variant: Option<String> = None;
            let mut rest = Vec::with_capacity(entries.len());
            for (key, value) in entries {
                if key != tag {
                    rest.push((key, value));
                    continue;
                }
                if variant.is_some() {
                    return Err(duplicate_field(tag));
                }
                match value {
                    Content::Str(text) => variant = Some(text),
                    other => return Err(other.invalid_type("variant identifier")),
                }
            }
            match variant {
                Some(variant) => Ok((variant, Content::Map(rest))),
                None => Err(missing_field(tag)),
            }
        }
        Content::Seq(items) => {
            let mut items = items.into_iter();
            match items.next() {
                Some(Content::Str(variant)) => Ok((variant, Content::Seq(items.collect()))),
                Some(other) => Err(other.invalid_type("variant identifier")),
                None => Err(missing_field(tag)),
            }
        }
        other => Err(other.invalid_type(name)),
    }
}
