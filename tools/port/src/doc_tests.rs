// SPDX-License-Identifier: Apache-2.0
//! Turns the examples in doc comments into ordinary tests, since Rattle doesn't run them.

use std::fmt::Write;

/// The examples of one file that rustdoc would run, each as a `#[test]` function.
///
/// `module` is the file's path in names, as `values`.
pub fn tests(source: &str, module: &str) -> Vec<String> {
    let mut tests = Vec::new();
    let mut lines = source.lines().enumerate();
    while let Some((at, line)) = lines.next() {
        let Some(comment) = doc_text(line) else { continue };
        let Some(info) = comment.trim_start().strip_prefix("```") else { continue };
        let mut body = Vec::new();
        for (_, line) in lines.by_ref() {
            match doc_text(line) {
                Some(text) if text.trim() == "```" => break,
                Some(text) => body.push(text),
                None => break,
            }
        }
        let words: Vec<&str> =
            info.split([',', ' ']).map(str::trim).filter(|word| !word.is_empty()).collect();
        let is_rust = words.iter().all(|word| {
            ["rust", "should_panic", "no_run"].contains(word) || word.starts_with("edition")
        });
        if !is_rust || words.contains(&"no_run") {
            continue;
        }

        let mut test = String::from("#[test]\n");
        if words.contains(&"should_panic") {
            test.push_str("#[should_panic]\n");
        }
        let _ = writeln!(test, "fn {}_line_{}() {{", module.replace("::", "_"), at + 1);
        // As rustdoc does, an example that ends with a result can fail.
        let last = body.iter().rev().map(|line| line.trim().trim_start_matches("# ")).find(|line| !line.is_empty());
        let can_fail = last.is_some_and(|line| line.ends_with("(())"));
        if can_fail {
            test.push_str("    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {\n");
        }
        let has_main = body.iter().any(|line| line.contains("fn main()"));
        for line in &body {
            // A leading `#` hides a line from the reader, and not from the compiler.
            let line = match line.trim_start() {
                "#" => "",
                hidden if hidden.starts_with("# ") => &hidden[2..],
                _ => line,
            };
            if !line.trim().is_empty() {
                let _ = writeln!(test, "    {line}");
            }
        }
        if has_main {
            test.push_str("    main();\n");
        }
        if can_fail {
            test.push_str("    }\n    example().unwrap();\n");
        }
        test.push_str("}\n");
        tests.push(test);
    }
    tests
}

/// The text of a line that is a doc comment.
fn doc_text(line: &str) -> Option<&str> {
    let line = line.trim_start();
    let text = line.strip_prefix("///").or_else(|| line.strip_prefix("//!"))?;
    Some(text.strip_prefix(' ').unwrap_or(text))
}
