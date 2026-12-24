// SPDX-License-Identifier: Apache-2.0
//! Edits to a source text by byte range, so that all that a rule doesn't touch stays as it was.

use std::ops::Range;

pub struct Edits {
    edits: Vec<(Range<usize>, String)>,
}

impl Edits {
    pub fn new() -> Edits {
        Edits { edits: Vec::new() }
    }

    pub fn replace(&mut self, range: Range<usize>, text: String) {
        self.edits.push((range, text));
    }

    pub fn insert(&mut self, at: usize, text: String) {
        self.edits.push((at..at, text));
    }

    /// Removes a range, with its line if nothing else is on that.
    pub fn remove_line(&mut self, source: &str, range: Range<usize>) {
        let start = line_start(source, range.start);
        let end = source[range.end..].find('\n').map_or(source.len(), |at| range.end + at + 1);
        let alone = source[start..range.start].trim().is_empty()
            && source[range.end..end].trim().is_empty();
        self.replace(if alone { start..end } else { range }, String::new());
    }

    pub fn apply(mut self, source: &str) -> Result<String, String> {
        self.edits.sort_by_key(|(range, _)| (range.start, range.end));
        let mut text = String::with_capacity(source.len());
        let mut at = 0;
        for (range, new) in &self.edits {
            if range.start < at {
                return Err(format!("two rules edit the bytes at {}", range.start));
            }
            text.push_str(&source[at..range.start]);
            text.push_str(new);
            at = range.end;
        }
        text.push_str(&source[at..]);
        Ok(text)
    }
}

pub fn line_start(source: &str, at: usize) -> usize {
    source[..at].rfind('\n').map_or(0, |newline| newline + 1)
}

/// The spaces that the line at `at` starts with.
pub fn indentation(source: &str, at: usize) -> &str {
    let line = &source[line_start(source, at)..];
    &line[..line.len() - line.trim_start_matches(' ').len()]
}

pub fn text_of<'s>(source: &'s str, node: &impl quote::ToTokens) -> &'s str {
    &source[range_of(node)]
}

pub fn range_of(node: &impl quote::ToTokens) -> Range<usize> {
    let mut start = usize::MAX;
    let mut end = 0;
    for token in node.to_token_stream() {
        let range = token.span().byte_range();
        start = start.min(range.start);
        end = end.max(range.end);
    }
    start.min(end)..end
}
