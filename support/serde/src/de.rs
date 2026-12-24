// SPDX-License-Identifier: Apache-2.0
//! Reading values. This is not serde's design: a format parses its input into a [`Content`]
//! tree, and each type is built from that tree by a plain function, [`Deserialize::from_content`].
//!
//! Hand-written code can still use serde's shape, `fn deserialize<D: Deserializer<'de>>(d: D)`.
//! The two methods of [`Deserialize`] are defined by each other, so an impl gives one of them.
//!
//! The messages are those of serde and serde_json. The one difference is that a value of the
//! wrong type or range doesn't name its line and column; a syntax error does.
//!
//! serde reads a text as it goes, so of several errors in a text the first one counts. A tree
//! keeps that order: where a text stops making sense, the parser ends the tree with
//! [`Content::Broken`], as the last item of each list and map that is open there. What comes before
//! it is still read, and any error in that is the one to report.

use std::borrow::Cow;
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
    /// [`Content::Unsigned`] in a value that serde has to buffer ([`Content::hold`]).
    Index(u64),
    /// A negative integer.
    Signed(i64),
    Float(f64),
    /// A number in a text whose nearest `f32` is not the one that `double` rounds to. `single` is
    /// infinite if the number is out of the range of `f32`.
    Uneven { double: f64, single: f32 },
    Str(String),
    Seq(Vec<Content>),
    /// The entries as they were written, so a repeated key is still there.
    Map(Vec<(String, Content)>),
    /// The text can't be parsed from here on. In a map, the key beside it is empty.
    Broken,
}

impl Content {
    /// What it is, as an error message says it.
    fn unexpected(&self) -> String {
        match self {
            Content::Unit => String::from("null"),
            Content::Bool(b) => format!("boolean `{b}`"),
            Content::Unsigned(n) | Content::Index(n) => format!("integer `{n}`"),
            Content::Signed(n) => format!("integer `{n}`"),
            Content::Float(x) | Content::Uneven { double: x, .. } => format!("floating point `{}`", float_text(*x)),
            Content::Str(s) => format!("string {s:?}"),
            Content::Seq(_) => String::from("sequence"),
            Content::Map(_) => String::from("map"),
            Content::Broken => String::from("broken text"),
        }
    }

    /// Whether the text of this value ends in a syntax error.
    fn is_broken(&self) -> bool {
        match self {
            Content::Broken => true,
            Content::Seq(items) => matches!(items.last(), Some(Content::Broken)),
            Content::Map(entries) => matches!(entries.last(), Some((_, Content::Broken))),
            _ => false,
        }
    }

    /// The whole value, for a reader that looks at all of it before it decides.
    pub fn whole(self) -> Result<Content, ContentError> {
        if self.is_broken() { Err(ContentError::broken()) } else { Ok(self) }
    }

    /// serde buffers what belongs to a tagged or untagged enum, or to a flattened field, before it gives it a
    /// type. That shows in two ways, which this keeps: there an enum's tag may be the number of its variant,
    /// and an `f32` is rounded from an `f64`.
    pub fn hold(&mut self) {
        match self {
            Content::Unsigned(n) => *self = Content::Index(*n),
            Content::Uneven { double, .. } => *self = Content::Float(*double),
            Content::Seq(items) => items.iter_mut().for_each(Content::hold),
            Content::Map(entries) => entries.iter_mut().for_each(|(_, value)| value.hold()),
            _ => {}
        }
    }

    /// The value after [`Content::hold`].
    pub fn held(mut self) -> Content {
        self.hold();
        self
    }

    /// The error for a value of another type than the one that was asked for.
    pub fn invalid_type(&self, expected: &str) -> ContentError {
        if let Content::Broken = self {
            return ContentError::broken();
        }
        ContentError::new(format!("invalid type: {}, expected {expected}", self.unexpected()))
    }

    /// The error for a value of the right type that is out of range.
    pub fn invalid_value(&self, expected: &str) -> ContentError {
        ContentError::new(format!("invalid value: {}, expected {expected}", self.unexpected()))
    }
}

/// A number that is halfway between two decimals of at most 17 digits has at most 18 digits itself.
/// So it is a whole number of 2^-25, since a number that needs more binary places has more digits.
const TIES: f64 = 33_554_432.0;

/// The shortest decimal that reads back as `x`, laid out as serde_json lays it out.
/// `x` is finite.
pub fn float_text(x: f64) -> String {
    let size = x.abs();
    let mut text = format!("{size:e}");
    if ends_oddly(&text) && (size * TIES).fract() == 0.0 {
        let digits = digit_count(&text);
        let even = settle_tie(&text, &format!("{size:.*e}", digits), &format!("{size:.*e}", digits + 30));
        // Below a power of two the numbers are closer, so the lower decimal can be another number's.
        if let Some(even) = even.filter(|even| even.parse() == Ok(size)) {
            text = even;
        }
    }
    layout(x.is_sign_negative(), &text, 16, -5)
}

/// [`float_text`] for an `f32`.
pub fn float32_text(x: f32) -> String {
    let size = x.abs();
    let mut text = format!("{size:e}");
    if ends_oddly(&text) && (f64::from(size) * TIES).fract() == 0.0 {
        let digits = digit_count(&text);
        let even = settle_tie(&text, &format!("{size:.*e}", digits), &format!("{size:.*e}", digits + 30));
        if let Some(even) = even.filter(|even| even.parse() == Ok(size)) {
            text = even;
        }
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
/// an even digit, and `{:e}` the larger one. This gives the even one. `next` has one digit more than
/// `text`, and `exact` many more. No carry can arise, since the last digit is odd.
fn settle_tie(text: &str, next: &str, exact: &str) -> Option<String> {
    let exact = mantissa(exact);
    let next = mantissa(next);
    let is_tie = next.ends_with('5')
        && exact.starts_with(next)
        && exact[next.len()..].bytes().all(|digit| digit == b'0');
    if !is_tie {
        return None;
    }
    let (digits, exponent) = text.split_once('e')?;
    let (kept, last) = digits.split_at(digits.len() - 1);
    let last = last.bytes().next().map_or('0', |digit| char::from(digit - 1));
    Some(format!("{kept}{last}e{exponent}"))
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

    /// Passes on why a value couldn't be built.
    fn from_content(error: ContentError) -> Self {
        Self::custom(error)
    }
}

/// Why a [`Content`] isn't a value of the type that was asked for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContentError {
    message: String,
    cause: Cause,
}

/// What a format makes of a [`ContentError`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    /// The text is well formed, and doesn't fit the type.
    Data,
    /// The reader came to [`Content::Broken`], so the parser's own error is the one to report.
    Broken,
    /// The text breaks right where the list should have ended.
    NotEnded,
    /// There are `count` items or more, for a type of `length`.
    Excess { count: usize, length: usize },
    /// An enum is neither a string nor a map with one key.
    NotVariant,
    /// The text breaks where an enum should start, which could be left out for `null` if `optional`.
    BrokenVariant { optional: bool },
    /// The text breaks right where an enum's map should have ended.
    VariantNotEnded,
}

impl ContentError {
    pub fn new(message: String) -> ContentError {
        ContentError { message, cause: Cause::Data }
    }

    fn broken() -> ContentError {
        ContentError { message: String::from("the text is broken"), cause: Cause::Broken }
    }

    pub fn cause(&self) -> Cause {
        self.cause
    }

    /// The error for an [`Option`] of the value.
    fn optional(self) -> ContentError {
        match self.cause {
            Cause::BrokenVariant { .. } => {
                ContentError { cause: Cause::BrokenVariant { optional: true }, ..self }
            }
            _ => self,
        }
    }

    /// The error as serde words it if it had to buffer the value first, as it does for an enum
    /// that is tagged and for what a struct flattens.
    pub fn buffered(self) -> ContentError {
        match self.cause {
            Cause::Excess { count, length } => {
                invalid_length(count, &format!("{} in sequence", elements(length)))
            }
            Cause::NotVariant => ContentError::new(self.message),
            _ => self,
        }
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

    fn from_content(error: ContentError) -> ContentError {
        error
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
            Err(error) => Err(<D::Error as Error>::from_content(error)),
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

/// Checks that nothing is left of a list that has given `taken` items.
fn end(items: &mut std::vec::IntoIter<Content>, taken: usize) -> Result<(), ContentError> {
    match items.next() {
        None => Ok(()),
        Some(Content::Broken) if items.len() == 0 => {
            Err(ContentError { cause: Cause::NotEnded, ..ContentError::broken() })
        }
        Some(_) => {
            let count = taken + 1 + items.len();
            let error = invalid_length(count, "fewer elements in array");
            Err(ContentError { cause: Cause::Excess { count, length: taken }, ..error })
        }
    }
}

/// The entries of a struct, as [`fields`] gives them.
pub struct Fields<'n> {
    entries: Entries<'n>,
}

enum Entries<'n> {
    Map(std::vec::IntoIter<(String, Content)>),
    /// A list, with the names of all fields and how many items were read.
    Seq { items: std::vec::IntoIter<Content>, name: &'n str, names: &'n [&'n str], taken: usize },
}

impl Iterator for Fields<'_> {
    type Item = Result<(String, Content), ContentError>;

    fn next(&mut self) -> Option<Result<(String, Content), ContentError>> {
        match &mut self.entries {
            Entries::Map(entries) => match entries.next()? {
                (_, Content::Broken) if entries.len() == 0 => Some(Err(ContentError::broken())),
                entry => Some(Ok(entry)),
            },
            Entries::Seq { items, name, names, taken } => {
                let Some(field) = names.get(*taken) else {
                    return end(items, *taken).err().map(Err);
                };
                Some(match items.next() {
                    Some(item) => {
                        *taken += 1;
                        Ok((String::from(*field), item))
                    }
                    None => Err(invalid_length(*taken, &with_elements(name, names.len()))),
                })
            }
        }
    }
}

fn elements(count: usize) -> String {
    if count == 1 { String::from("1 element") } else { format!("{count} elements") }
}

fn with_elements(name: &str, count: usize) -> String {
    format!("{name} with {}", elements(count))
}

/// The entries of a struct. A list is read as the fields in their order, as serde does.
pub fn fields<'n>(
    content: Content,
    name: &'n str,
    names: &'n [&'n str],
) -> Result<Fields<'n>, ContentError> {
    let entries = match content {
        Content::Map(entries) => Entries::Map(entries.into_iter()),
        Content::Seq(items) => Entries::Seq { items: items.into_iter(), name, names, taken: 0 },
        other => return Err(other.invalid_type(name)),
    };
    Ok(Fields { entries })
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

/// Splits an enum's value into its variant's name and what the variant holds. The third part is an
/// error that only counts if those two have none.
pub fn variant(
    content: Content,
) -> Result<(String, Option<Content>, Result<(), ContentError>), ContentError> {
    let entries = match content {
        Content::Str(variant) => return Ok((variant, None, Ok(()))),
        Content::Map(entries) => entries,
        Content::Broken => {
            return Err(ContentError { cause: Cause::BrokenVariant { optional: false }, ..ContentError::broken() });
        }
        other => {
            let error = other.invalid_type("string or map");
            return Err(ContentError { cause: Cause::NotVariant, ..error });
        }
    };
    let mut entries = entries.into_iter();
    let not_one = || {
        let message = "invalid value: map, expected map with a single key";
        ContentError { message: String::from(message), cause: Cause::NotVariant }
    };
    match (entries.next(), entries.next()) {
        (Some((_, Content::Broken)), None) => Err(ContentError::broken()),
        (Some((variant, value)), None) => Ok((variant, Some(value), Ok(()))),
        (Some((variant, value)), Some((_, Content::Broken))) if entries.len() == 0 => {
            let error = ContentError { cause: Cause::VariantNotEnded, ..ContentError::broken() };
            Ok((variant, Some(value), Err(error)))
        }
        (Some((variant, value)), Some(_)) => Ok((variant, Some(value), Err(not_one()))),
        (None, _) => Err(not_one()),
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

/// The items of a tuple, as [`items`] gives them.
pub struct Items<'n> {
    items: std::vec::IntoIter<Content>,
    /// What to say was expected if there are too few.
    expected: Cow<'n, str>,
    length: usize,
    taken: usize,
}

/// The items of a tuple, of which there have to be `length`.
pub fn items<'n>(content: Content, name: &'n str, length: usize) -> Result<Items<'n>, ContentError> {
    match content {
        Content::Seq(items) => {
            let expected = Cow::Owned(with_elements(name, length));
            Ok(Items { items: items.into_iter(), expected, length, taken: 0 })
        }
        other => Err(other.invalid_type(name)),
    }
}

/// [`items`] for a type without a name of its own, which says itself how long it is.
fn unnamed_items<'n>(
    content: Content,
    expected: &'n str,
    length: usize,
) -> Result<Items<'n>, ContentError> {
    match content {
        Content::Seq(items) => {
            let expected = Cow::Borrowed(expected);
            Ok(Items { items: items.into_iter(), expected, length, taken: 0 })
        }
        other => Err(other.invalid_type(expected)),
    }
}

/// The next of a tuple's items. The last one checks that the list ends there.
pub fn item<'de, T: Deserialize<'de>>(items: &mut Items<'_>) -> Result<T, ContentError> {
    let Some(content) = items.items.next() else {
        return Err(invalid_length(items.taken, &items.expected));
    };
    let value = T::from_content(content)?;
    items.taken += 1;
    if items.taken == items.length {
        end(&mut items.items, items.taken)?;
    }
    Ok(value)
}

/// The name of the variant that a tag stands for.
fn tag_of(value: Content, variants: &[&str]) -> Result<String, ContentError> {
    match value {
        Content::Str(text) if variants.contains(&text.as_str()) => Ok(text),
        Content::Str(text) => Err(unknown_variant(&text, variants)),
        Content::Index(n) => match usize::try_from(n).ok().and_then(|at| variants.get(at)) {
            Some(variant) => Ok(String::from(*variant)),
            None => Err(value.invalid_value(&format!("variant index 0 <= i < {}", variants.len()))),
        },
        other => Err(other.invalid_type("variant identifier")),
    }
}

/// Reads the name of an enum's variant and what it holds, from a map with a field for each.
pub fn adjacent(
    content: Content,
    tag: &'static str,
    held: &'static str,
    name: &str,
    variants: &[&str],
    refuses_others: bool,
) -> Result<(String, Option<Content>), ContentError> {
    let Content::Map(entries) = content else { return Err(content.invalid_type(name)) };
    let (mut variant, mut value) = (None, None);
    for (key, content) in entries {
        if let Content::Broken = content {
            return Err(ContentError::broken());
        }
        if key == tag {
            if variant.is_some() {
                return Err(duplicate_field(tag));
            }
            variant = Some(tag_of(content, variants)?);
        } else if key == held {
            if value.is_some() {
                return Err(duplicate_field(held));
            }
            value = Some(content);
        } else if refuses_others {
            return Err(ContentError::new(format!("invalid value: string \"{key}\", expected \"{tag}\" or \"{held}\"")));
        }
    }
    variant.map(|variant| (variant, value)).ok_or_else(|| missing_field(tag))
}

/// Takes the tag out of the entries of an enum that names its variant beside its fields.
pub fn tagged(
    content: Content,
    tag: &'static str,
    name: &str,
    variants: &[&str],
) -> Result<(String, Content), ContentError> {
    // serde looks at the variant as soon as it has read it, and at the rest once it has it all.
    match content {
        Content::Map(entries) => {
            let mut variant: Option<String> = None;
            let mut rest = Vec::with_capacity(entries.len());
            for (key, value) in entries {
                if let Content::Broken = value {
                    return Err(ContentError::broken());
                }
                if key != tag {
                    rest.push((key, value.held()));
                    continue;
                }
                if variant.is_some() {
                    return Err(duplicate_field(tag));
                }
                variant = Some(tag_of(value, variants)?);
            }
            match variant {
                Some(variant) => Ok((variant, Content::Map(rest))),
                None => Err(missing_field(tag)),
            }
        }
        Content::Seq(items) => {
            let mut items = items.into_iter();
            match items.next() {
                Some(value) => Ok((tag_of(value, variants)?, Content::Seq(items.collect()).whole()?.held())),
                None => Err(missing_field(tag)),
            }
        }
        other => Err(other.invalid_type(name)),
    }
}
