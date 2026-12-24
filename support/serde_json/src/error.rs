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
}

impl Error {
    pub(crate) fn at(category: Category, message: &str, line: usize, column: usize) -> Error {
        Error { message: String::from(message), category, line, column }
    }

    pub(crate) fn data(message: String) -> Error {
        Error { message, category: Category::Data, line: 0, column: 0 }
    }

    pub(crate) fn from_content(error: ContentError) -> Error {
        Error::data(error.to_string())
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
}
