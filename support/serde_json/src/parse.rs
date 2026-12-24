// SPDX-License-Identifier: Apache-2.0
//! Reads JSON text into a [`Content`]. It accepts what serde_json accepts, and names the same
//! place in its errors.

use crate::error::{Category, Error};
use serde::de::{Content, DEPTH_LIMIT};

const EOF_IN_VALUE: &str = "EOF while parsing a value";
const EOF_IN_LIST: &str = "EOF while parsing a list";
const EOF_IN_OBJECT: &str = "EOF while parsing an object";
const EOF_IN_STRING: &str = "EOF while parsing a string";
const EXPECTED_VALUE: &str = "expected value";
const INVALID_NUMBER: &str = "invalid number";
const INVALID_ESCAPE: &str = "invalid escape";

type Parsed<T> = Result<T, Error>;

/// Reads a text that holds one value. If there is a syntax error, the tree ends where that is.
pub(crate) fn document(bytes: &[u8]) -> (Content, Option<Error>) {
    let mut parser = Parser { bytes, index: 0, failure: None };
    let value = parser.value(DEPTH_LIMIT);
    if parser.failure.is_none() && parser.skip_whitespace().is_some() {
        parser.failure = Some(parser.error_ahead("trailing characters"));
    }
    (value, parser.failure)
}

struct Parser<'a> {
    bytes: &'a [u8],
    index: usize,
    failure: Option<Error>,
}

impl Parser<'_> {
    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.index).copied()
    }

    fn next(&mut self) -> Option<u8> {
        let byte = self.peek()?;
        self.index += 1;
        Some(byte)
    }

    /// An error at the last byte that was read.
    fn error(&self, message: &str) -> Error {
        self.error_at(message, self.index)
    }

    /// An error at the next byte.
    fn error_ahead(&self, message: &str) -> Error {
        self.error_at(message, (self.index + 1).min(self.bytes.len()))
    }

    fn error_at(&self, message: &str, index: usize) -> Error {
        let before = &self.bytes[..index];
        let line_start = before.iter().rposition(|byte| *byte == b'\n').map_or(0, |at| at + 1);
        let line = 1 + before[..line_start].iter().filter(|byte| **byte == b'\n').count();
        let category =
            if message.starts_with("EOF") { Category::Eof } else { Category::Syntax };
        Error::at(category, message, line, index - line_start)
    }

    fn skip_whitespace(&mut self) -> Option<u8> {
        loop {
            match self.peek() {
                Some(b' ' | b'\n' | b'\t' | b'\r') => self.index += 1,
                other => return other,
            }
        }
    }

    fn value(&mut self, depth: usize) -> Content {
        let read = match self.skip_whitespace() {
            Some(open @ (b'[' | b'{')) => match self.enter(depth) {
                Ok(depth) if open == b'[' => return self.list(depth),
                Ok(depth) => return self.object(depth),
                Err(error) => Err(error),
            },
            first => self.scalar().map_err(|error| error.of_value(first)),
        };
        read.unwrap_or_else(|error| {
            self.failure = Some(error);
            Content::Broken
        })
    }

    /// Reads a value that holds no others.
    fn scalar(&mut self) -> Parsed<Content> {
        match self.peek() {
            None => Err(self.error_ahead(EOF_IN_VALUE)),
            Some(b'n') => {
                self.word(b"null")?;
                Ok(Content::Unit)
            }
            Some(b't') => {
                self.word(b"true")?;
                Ok(Content::Bool(true))
            }
            Some(b'f') => {
                self.word(b"false")?;
                Ok(Content::Bool(false))
            }
            Some(b'-' | b'0'..=b'9') => self.number(),
            Some(b'"') => {
                self.index += 1;
                Ok(Content::Str(self.string()?))
            }
            Some(_) => Err(self.error_ahead(EXPECTED_VALUE)),
        }
    }

    /// Steps past an opening bracket.
    fn enter(&mut self, depth: usize) -> Parsed<usize> {
        if depth <= 1 {
            return Err(self.error_ahead("recursion limit exceeded"));
        }
        self.index += 1;
        Ok(depth - 1)
    }

    fn word(&mut self, word: &[u8]) -> Parsed<()> {
        self.index += 1;
        for expected in &word[1..] {
            match self.next() {
                None => return Err(self.error(EOF_IN_VALUE)),
                Some(byte) if byte != *expected => return Err(self.error("expected ident")),
                Some(_) => {}
            }
        }
        Ok(())
    }

    fn list(&mut self, depth: usize) -> Content {
        let mut items = Vec::new();
        loop {
            match self.has_another(items.is_empty(), b']') {
                Ok(true) => items.push(self.value(depth)),
                Ok(false) => return Content::Seq(items),
                Err(error) => self.failure = Some(error),
            }
            if self.failure.is_some() {
                items.push(Content::Broken);
                return Content::Seq(items);
            }
        }
    }

    fn object(&mut self, depth: usize) -> Content {
        let mut entries = Vec::new();
        loop {
            match self.has_another(entries.is_empty(), b'}') {
                Ok(true) => match self.key() {
                    Ok(key) => {
                        let value = match self.colon() {
                            Ok(()) => self.value(depth),
                            Err(error) => {
                                self.failure = Some(error);
                                Content::Broken
                            }
                        };
                        entries.push((key, value));
                    }
                    Err(error) => self.failure = Some(error),
                },
                Ok(false) => return Content::Map(entries),
                Err(error) => self.failure = Some(error),
            }
            if self.failure.is_some() {
                entries.push((String::new(), Content::Broken));
                return Content::Map(entries);
            }
        }
    }

    /// Reads up to a list's or map's next item, or past its end.
    fn has_another(&mut self, is_first: bool, close: u8) -> Parsed<bool> {
        let is_list = close == b']';
        match self.skip_whitespace() {
            Some(byte) if byte == close => {
                self.index += 1;
                Ok(false)
            }
            Some(b',') if !is_first => {
                self.index += 1;
                match self.skip_whitespace() {
                    Some(byte) if byte == close => Err(self.error_ahead("trailing comma")),
                    Some(_) => Ok(true),
                    None => Err(self.error_ahead(EOF_IN_VALUE)),
                }
            }
            Some(_) if is_first => Ok(true),
            Some(_) if is_list => Err(self.error_ahead("expected `,` or `]`")),
            Some(_) => Err(self.error_ahead("expected `,` or `}`")),
            None if is_list => Err(self.error_ahead(EOF_IN_LIST)),
            None => Err(self.error_ahead(EOF_IN_OBJECT)),
        }
    }

    /// Reads a map's key.
    fn key(&mut self) -> Parsed<String> {
        if self.peek() != Some(b'"') {
            return Err(self.error_ahead("key must be a string"));
        }
        self.index += 1;
        self.string()
    }

    fn colon(&mut self) -> Parsed<()> {
        match self.skip_whitespace() {
            Some(b':') => {
                self.index += 1;
                Ok(())
            }
            Some(_) => Err(self.error_ahead("expected `:`")),
            None => Err(self.error_ahead(EOF_IN_OBJECT)),
        }
    }

    fn digits(&mut self) -> usize {
        let start = self.index;
        while let Some(b'0'..=b'9') = self.peek() {
            self.index += 1;
        }
        self.index - start
    }

    fn number(&mut self) -> Parsed<Content> {
        let start = self.index;
        let is_negative = self.peek() == Some(b'-');
        if is_negative {
            self.index += 1;
        }
        let whole = self.index;
        match self.next() {
            None => return Err(self.error(EOF_IN_VALUE)),
            Some(b'0') => {
                if let Some(b'0'..=b'9') = self.peek() {
                    return Err(self.error_ahead(INVALID_NUMBER));
                }
            }
            Some(b'1'..=b'9') => {
                self.digits();
            }
            Some(_) => return Err(self.error(INVALID_NUMBER)),
        }
        let whole_end = self.index;

        let mut is_float = false;
        if self.peek() == Some(b'.') {
            is_float = true;
            self.index += 1;
            if self.digits() == 0 {
                return Err(match self.peek() {
                    Some(_) => self.error_ahead(INVALID_NUMBER),
                    None => self.error_ahead(EOF_IN_VALUE),
                });
            }
        }
        if let Some(b'e' | b'E') = self.peek() {
            is_float = true;
            self.index += 1;
            if let Some(b'+' | b'-') = self.peek() {
                self.index += 1;
            }
            match self.next() {
                None => return Err(self.error(EOF_IN_VALUE)),
                Some(b'0'..=b'9') => {
                    self.digits();
                }
                Some(_) => return Err(self.error(INVALID_NUMBER)),
            }
        }

        if !is_float {
            let mut value = Some(0u64);
            for digit in &self.bytes[whole..whole_end] {
                value = value
                    .and_then(|value| value.checked_mul(10))
                    .and_then(|value| value.checked_add(u64::from(*digit - b'0')));
            }
            match value {
                Some(value) if !is_negative => return Ok(Content::Unsigned(value)),
                // From -1 to -2^63. The others, -0 among them, are floats.
                Some(value) if value != 0 && value <= 1 << 63 => {
                    return Ok(Content::Signed((value as i64).wrapping_neg()));
                }
                _ => {}
            }
        }

        let text = match std::str::from_utf8(&self.bytes[start..self.index]) {
            Ok(text) => text,
            Err(_) => return Err(self.error(INVALID_NUMBER)),
        };
        match text.parse::<f64>() {
            Ok(value) if value.is_finite() => Ok(float(value, text)),
            Ok(_) => Err(self.error("number out of range")),
            Err(_) => Err(self.error(INVALID_NUMBER)),
        }
    }

    /// Reads the rest of a string, whose opening quote has been read.
    fn string(&mut self) -> Parsed<String> {
        let mut text = Vec::new();
        loop {
            let start = self.index;
            while let Some(byte) = self.peek() {
                if byte == b'"' || byte == b'\\' || byte < 0x20 {
                    break;
                }
                self.index += 1;
            }
            text.extend_from_slice(&self.bytes[start..self.index]);
            match self.peek() {
                None => return Err(self.error(EOF_IN_STRING)),
                Some(b'"') => {
                    self.index += 1;
                    return String::from_utf8(text)
                        .map_err(|_| self.error("invalid unicode code point"));
                }
                Some(b'\\') => {
                    self.index += 1;
                    self.escape(&mut text)?;
                }
                Some(_) => {
                    self.index += 1;
                    return Err(self.error(
                        "control character (\\u0000-\\u001F) found while parsing a string",
                    ));
                }
            }
        }
    }

    fn escape(&mut self, text: &mut Vec<u8>) -> Parsed<()> {
        let byte = match self.next() {
            None => return Err(self.error(EOF_IN_STRING)),
            Some(byte) => byte,
        };
        text.push(match byte {
            b'"' | b'\\' | b'/' => byte,
            b'b' => 0x08,
            b'f' => 0x0c,
            b'n' => b'\n',
            b'r' => b'\r',
            b't' => b'\t',
            b'u' => return self.unicode_escape(text),
            _ => return Err(self.error(INVALID_ESCAPE)),
        });
        Ok(())
    }

    fn unicode_escape(&mut self, text: &mut Vec<u8>) -> Parsed<()> {
        const LONE: &str = "lone leading surrogate in hex escape";
        let first = self.hex()?;
        let code = match first {
            0xDC00..=0xDFFF => return Err(self.error(LONE)),
            0xD800..=0xDBFF => {
                for expected in [b'\\', b'u'] {
                    match self.peek() {
                        Some(byte) if byte == expected => self.index += 1,
                        Some(_) => {
                            self.index += 1;
                            return Err(self.error("unexpected end of hex escape"));
                        }
                        None => return Err(self.error(EOF_IN_STRING)),
                    }
                }
                let second = self.hex()?;
                if !(0xDC00..=0xDFFF).contains(&second) {
                    return Err(self.error(LONE));
                }
                0x1_0000 + ((first - 0xD800) << 10) + (second - 0xDC00)
            }
            _ => first,
        };
        match char::from_u32(code) {
            Some(c) => {
                let mut buffer = [0; 4];
                text.extend_from_slice(c.encode_utf8(&mut buffer).as_bytes());
                Ok(())
            }
            None => Err(self.error("invalid unicode code point")),
        }
    }

    fn hex(&mut self) -> Parsed<u32> {
        if self.bytes.len() - self.index < 4 {
            self.index = self.bytes.len();
            return Err(self.error(EOF_IN_STRING));
        }
        let mut value = 0;
        let mut is_valid = true;
        for _ in 0..4 {
            match self.next().and_then(|byte| char::from(byte).to_digit(16)) {
                Some(digit) => value = value * 16 + digit,
                None => is_valid = false,
            }
        }
        if is_valid { Ok(value) } else { Err(self.error(INVALID_ESCAPE)) }
    }
}

/// The number `text`, which is `value` as an `f64`. serde_json reads an `f32` from the text itself. That is
/// `value` rounded again, unless `value` is about halfway between two `f32`s, or out of their usual range.
fn float(value: f64, text: &str) -> Content {
    const HALFWAY: u64 = 1 << 28;
    let below = value.to_bits() & (2 * HALFWAY - 1);
    let size = value.abs();
    let is_usual = size == 0.0 || (size >= f64::from(f32::MIN_POSITIVE) && size <= f64::from(f32::MAX));
    if is_usual && below.abs_diff(HALFWAY) > 1 {
        return Content::Float(value);
    }
    match text.parse::<f32>() {
        Ok(single) if single.is_infinite() || single.to_bits() != (value as f32).to_bits() => {
            Content::Uneven { double: value, single }
        }
        _ => Content::Float(value),
    }
}
