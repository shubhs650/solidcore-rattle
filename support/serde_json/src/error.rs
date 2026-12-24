// SPDX-License-Identifier: Apache-2.0
//! Why JSON couldn't be read or written. The messages are serde_json's.

use serde::de::ContentError;
use std::fmt::{self, Display};

/// What kind of failure an [`Error`] is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Category {
    Io,
    Syntax,
    Data,
    Eof,
}

/// A failure to read or write JSON.
pub struct Error {
    message: String,
    category: Category,
    /// From 1, or 0 if there is no place in a text to name.
    line: usize,
    column: usize,
    /// The first byte of the value that breaks, if a value does.
    broken: Option<u8>,
}

impl Error {
    pub(crate) fn at(category: Category, message: &str, line: usize, column: usize) -> Error {
        Error { message: String::from(message), category, line, column, broken: None }
    }

    pub(crate) fn data(message: String) -> Error {
        Error { message, category: Category::Data, line: 0, column: 0, broken: None }
    }


    /// Whether a reader that expects a list to end finds this wrong too.
    pub(crate) fn is_at_list_end(&self) -> bool {
        ["trailing comma", "EOF while parsing a list"].contains(&self.message.as_str())
    }

    /// Whether a reader that expects an object to end finds this wrong too.
    pub(crate) fn is_at_object_end(&self) -> bool {
        self.message == "EOF while parsing an object"
    }

    /// Whether the text breaks in a value of another type than an enum's.
    pub(crate) fn is_no_variant(&self, optional: bool) -> bool {
        match self.broken {
            None | Some(b'"') => false,
            Some(first) => !(optional && first == b'n'),
        }
    }

    /// Notes what the value that breaks starts with.
    pub(crate) fn of_value(self, first: Option<u8>) -> Error {
        Error { broken: first, ..self }
    }

    pub fn line(&self) -> usize {
        self.line
    }

    pub fn column(&self) -> usize {
        self.column
    }

    pub fn classify(&self) -> Category {
        self.category
    }

    pub fn is_io(&self) -> bool {
        self.category == Category::Io
    }

    pub fn is_syntax(&self) -> bool {
        self.category == Category::Syntax
    }

    pub fn is_data(&self) -> bool {
        self.category == Category::Data
    }

    pub fn is_eof(&self) -> bool {
        self.category == Category::Eof
    }
}

impl Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.line == 0 {
            f.write_str(&self.message)
        } else {
            write!(f, "{} at line {} column {}", self.message, self.line, self.column)
        }
    }
}

impl fmt::Debug for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Error({:?}, line: {}, column: {})", self.message, self.line, self.column)
    }
}

impl std::error::Error for Error {}

impl serde::ser::Error for Error {
    fn custom<T: Display>(msg: T) -> Error {
        Error::data(msg.to_string())
    }
}

impl serde::de::Error for Error {
    fn custom<T: Display>(msg: T) -> Error {
        Error::data(msg.to_string())
    }

    fn from_content(error: ContentError) -> Error {
        Error::data(error.to_string())
    }
}
