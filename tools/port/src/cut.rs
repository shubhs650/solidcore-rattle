// SPDX-License-Identifier: Apache-2.0
//! Cuts a crate into several, each of which uses only those below it, as a file in `tools/port/cuts` says.
//!
//! Every crate has the same tree of modules, as far as it has code for them. A module starts by re-exporting what the
//! crate below has under its name. So `crate::curve::line::Line` names the same type in each crate that can see it, and
//! no path in the code changes.
//!
//! A method has to be in the crate of its type. One that uses a higher crate becomes a method of a trait
//! there. `methods` in each crate has all of these traits, for its own modules and for its users.
//!
//! If a trait that the type implements has a method of the same name, a call could mean either. That method only
//! passes on to the type's own, so the latter gets another name, and `methods` has the type's trait too.

use crate::{Outcome, in_parallel};
use crate::cut_units::{self, Kind, Unit};
use crate::edit::{Edits, range_of, text_of};
use crate::rewrite::NOTICE;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;
use std::ops::Range;

/// Test code that stays below the tests is there with this feature.
pub const TESTS_FEATURE: &str = "test-support";

#[derive(Default)]
struct Module {
    /// Where its parts go that have no line of their own.
    main: usize,
    crates: BTreeSet<usize>,
    at: BTreeMap<String, usize>,
    from: BTreeMap<String, usize>,
    public: BTreeSet<String>,
    fields: BTreeMap<String, BTreeSet<String>>,
    above: BTreeSet<String>,
    through: BTreeSet<String>,
    forward: BTreeMap<String, Forward>,
    methods: BTreeSet<usize>,
}

/// An impl of a trait whose methods of these names pass on to methods that are in a trait of their own now.
#[derive(Default)]
struct Forward {
    module: String,
    name: String,
    methods: BTreeSet<String>,
}

/// A crate that the cut makes.
pub struct Made {
    pub name: String,
    /// What it is for, as the first line of its documentation.
    pub about: String,
}

pub struct Plan {
    /// From the lowest. The last one keeps the name of the whole: it has the tests, and re-exports the rest.
    pub crates: Vec<Made>,
    modules: BTreeMap<String, Module>,
}

impl Plan {
    pub fn read(text: &str) -> Outcome<Plan> {
        let lines = || text.lines().filter(|line| !line.is_empty() && !line.starts_with('#'));
        let crates: Vec<Made> = lines()
            .filter_map(|line| line.strip_prefix("crate ")?.split_once(": "))
            .map(|(name, about)| Made { name: format!("solidcore-{name}"), about: about.to_owned() })
            .collect();
        let number = |name: &str| {
            let is_it = |full: &Made| full.name.strip_prefix("solidcore-") == Some(name);
            crates.iter().position(is_it).ok_or(format!("the cut: there is no crate {name}"))
        };
        let mut modules: BTreeMap<String, Module> = BTreeMap::new();
        let mut here = String::new();
        for line in lines() {
            let (word, rest) = line.split_once(' ').ok_or(format!("the cut: {line}"))?;
            if word == "crate" {
                continue;
            }
            if word == "module" {
                let mut words = rest.split(' ');
                here = words.next().unwrap_or_default().to_owned();
                if here == "crate" {
                    here.clear();
                }
                let crates = words.map(number).collect::<Outcome<Vec<_>>>()?;
                let main = *crates.first().ok_or(format!("the cut: {line}"))?;
                modules.insert(here.clone(), Module { main, crates: crates.into_iter().collect(), ..Module::default() });
                continue;
            }
            let module = modules.get_mut(&here).ok_or("the cut starts without a module")?;
            match word {
                "from" => {
                    let (name, key) = rest.split_once(' ').ok_or(format!("the cut: {line}"))?;
                    module.from.insert(key.to_owned(), number(name)?);
                }
                "pub" => match rest.split_once(" : ") {
                    Some((key, fields)) => {
                        module.fields.insert(key.to_owned(), fields.split(' ').map(str::to_owned).collect());
                    }
                    None => {
                        module.public.insert(rest.to_owned());
                    }
                },
                "above" => {
                    module.above.insert(rest.to_owned());
                }
                "through" => {
                    module.through.insert(rest.to_owned());
                }
                "forward" => {
                    let (key, rest) = rest.split_once(" : ").ok_or(format!("the cut: {line}"))?;
                    let mut words = rest.split(' ');
                    let path = words.next().unwrap_or_default();
                    let (of, name) = path.rsplit_once("::").unwrap_or(("", path));
                    let methods = words.map(str::to_owned).collect();
                    module.forward.insert(key.to_owned(), Forward { module: of.to_owned(), name: name.to_owned(), methods });
                }
                "methods" => module.methods = rest.split(' ').map(number).collect::<Outcome<_>>()?,
                _ => {
                    module.at.insert(rest.to_owned(), number(word)?);
                }
            }
        }
        Ok(Plan { crates, modules })
    }

    /// The methods that are above their type now, each with the type's name.
    pub fn moved(&self) -> Vec<(String, String)> {
        let mut found = Vec::new();
        for key in self.modules.values().flat_map(|it| &it.above).filter_map(|key| key.strip_prefix("impl ")) {
            let (ty, method) = key.rsplit_once("::").unwrap_or_default();
            let ty = ty.split('<').next().unwrap_or_default();
            found.push((ty.to_owned(), method.split('#').next().unwrap_or_default().to_owned()));
        }
        found
    }

    /// The crate that has the tests.
    fn last(&self) -> usize {
        self.crates.len() - 1
    }

    /// The name of a crate, as code writes it.
    fn code_name(&self, number: usize) -> String {
        self.crates[number].name.replace('-', "_")
    }

    /// The planner sees modules by their parts. One without any only concerns the last crate.
    fn add_empty(&mut self, name: &str, units: &[Unit]) {
        if units.is_empty() {
            let last = self.last();
            let last = || Module { main: last, crates: BTreeSet::from([last]), ..Module::default() };
            self.modules.entry(name.to_owned()).or_insert_with(last);
        }
        for unit in units {
            if let Kind::Inline(child, parts, _) = &unit.kind {
                self.add_empty(&inside(name, child), parts);
            }
        }
    }

    fn module(&self, name: &str) -> Outcome<&Module> {
        self.modules.get(name).ok_or_else(|| format!("the cut has no module {name}: run tools/cut/plan"))
    }
}

/// In a crate below the tests, what `cfg(test)` guards is for the tests of another crate.
fn without_test(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = ["cfg(", "cfg!(", "cfg_attr("].iter().filter_map(|word| Some((rest.find(word)?, word.len()))).min() {
        let start = at.0 + at.1;
        let is_word = !rest[..at.0].ends_with(|it: char| it.is_alphanumeric() || it == '_');
        let is_comment = rest[..at.0].rfind('\n').map_or(rest, |newline| &rest[newline + 1..]).trim_start().starts_with("//");
        out.push_str(&rest[..start]);
        rest = &rest[start..];
        if !is_word || is_comment {
            continue;
        }
        let mut depth = 0;
        let mut quoted = false;
        let mut end = rest.len();
        for (at, byte) in rest.bytes().enumerate() {
            match byte {
                b'"' => quoted = !quoted,
                b'(' if !quoted => depth += 1,
                b')' if !quoted && depth > 0 => depth -= 1,
                b')' | b',' if !quoted && depth == 0 => {
                    end = at;
                    break;
                }
                _ => {}
            }
        }
        for (number, part) in rest[..end].split('"').enumerate() {
            if number > 0 {
                out.push('"');
            }
            if number % 2 == 1 {
                out.push_str(part);
                continue;
            }
            let mut word = String::new();
            for char in part.chars().chain(['\0']) {
                if char.is_alphanumeric() || char == '_' {
                    word.push(char);
                    continue;
                }
                out.push_str(if word == "test" { "feature = \"test-support\"" } else { &word });
                word.clear();
                if char != '\0' {
                    out.push(char);
                }
            }
        }
        rest = &rest[end..];
    }
    out.push_str(rest);
    out
}

/// The new name of a method that a method of a trait passes on to.
fn itself(name: &str) -> String {
    format!("{name}_itself")
}

/// A method of an impl under its new name.
fn renamed(text: &str) -> Outcome<String> {
    let item: syn::ImplItem = syn::parse_str(text).map_err(|error| error.to_string())?;
    let syn::ImplItem::Fn(method) = &item else { return Err("only a method can have a new name".to_owned()) };
    let mut edits = Edits::new();
    edits.replace(range_of(&method.sig.ident), itself(&method.sig.ident.to_string()));
    edits.apply(text)
}

/// The impl of a trait, with these methods calling those that have a new name.
fn forwarded(text: &str, methods: &BTreeSet<String>) -> Outcome<String> {
    let block: syn::ItemImpl = syn::parse_str(text).map_err(|error| error.to_string())?;
    let mut edits = Edits::new();
    let mut left = methods.clone();
    let ty = text_of(text, &block.self_ty);
    for item in &block.items {
        let syn::ImplItem::Fn(method) = item else { continue };
        let name = method.sig.ident.to_string();
        if !left.remove(&name) {
            continue;
        }
        let wrong = || format!("{name} does more than to pass on to Self::{name}: it needs another name in the kernel");
        let [syn::Stmt::Expr(syn::Expr::Call(call), None)] = &method.block.stmts[..] else { return Err(wrong()) };
        let syn::Expr::Path(path) = &*call.func else { return Err(wrong()) };
        let words: Vec<_> = path.path.segments.iter().map(|it| &it.ident).collect();
        match words[..] {
            [of, called] if (of == "Self" || of == ty) && *called == name => edits.replace(range_of(called), itself(&name)),
            _ => return Err(wrong()),
        }
    }
    match left.first() {
        Some(name) => Err(format!("the impl has no {name}, so the type's own needs another name in the kernel")),
        None => edits.apply(text),
    }
}

/// A trait that a crate gives to a type of a lower one.
#[derive(PartialEq)]
struct Given {
    module: String,
    name: String,
}

struct Cut<'c> {
    plan: &'c Plan,
    /// The crate that is written now.
    now: usize,
    source: &'c str,
    given: &'c mut Vec<Given>,
    /// The modules with a file of their own that this crate has so far.
    declared: &'c mut BTreeSet<String>,
    names: &'c mut BTreeMap<String, usize>,
}

/// One piece of a module's new text.
enum Piece {
    Text(String),
    /// A macro and its text, which is only needed if something names it.
    Rules(String, String),
}

fn below(module: &Module, now: usize) -> Option<usize> {
    module.crates.range(..now).next_back().copied()
}

impl Cut<'_> {
    fn is_last(&self) -> bool {
        self.now == self.plan.last()
    }

    fn start(&self, name: &str, module: &Module) -> String {
        let mut text = String::new();
        if let Some(lower) = below(module, self.now) {
            let _ = writeln!(text, "pub use ::{}{}::*;", self.plan.code_name(lower), path_to(name));
        }
        if module.methods.contains(&self.now) {
            text.push_str("use crate::methods::*;\n");
        }
        text
    }

    /// The parts of a module that are in this crate, and what is between them.
    fn parts(&mut self, name: &str, units: &[Unit], region: Range<usize>) -> Outcome<String> {
        let plan = self.plan;
        let module = plan.module(name)?;
        let mut pieces = Vec::new();
        let mut at = region.start;
        for unit in units {
            let gap = &self.source[at..unit.range.start];
            at = unit.range.end;
            let text = match &unit.kind {
                Kind::Rules(name) => {
                    // What a macro makes for its crate may now be used in another.
                    let whole = format!("{gap}{}", &self.source[unit.range.clone()]).replace("pub(crate) ", "pub ").replace("pub(super) ", "pub ");
                    let is_made = |key: &String| key.split_once('!').is_some_and(|(before, _)| before == name.as_str());
                    let whole = match module.fields.iter().find(|(key, _)| is_made(key)) {
                        Some((_, fields)) if fields.contains("0") => with_public_first_field(&whole),
                        _ => whole,
                    };
                    if whole.contains("#[macro_export]") {
                        (module.main == self.now).then_some(whole)
                    } else {
                        pieces.push(Piece::Rules(name.clone(), whole));
                        None
                    }
                }
                _ => self.unit(name, module, unit)?.map(|text| format!("{gap}{text}")),
            };
            pieces.extend(text.map(Piece::Text));
        }
        let rest = &self.source[at..region.end];
        if module.main == self.now || rest.trim().is_empty() {
            pieces.push(Piece::Text(rest.to_owned()));
        }
        // Rules may name rules, so those that are named are found from the last on.
        let mut text = String::new();
        for piece in pieces.into_iter().rev() {
            match piece {
                Piece::Text(piece) => text.insert_str(0, &piece),
                Piece::Rules(name, piece) if names(&text, &name) => text.insert_str(0, &piece),
                Piece::Rules(..) => {}
            }
        }
        Ok(text)
    }

    fn unit(&mut self, name: &str, module: &Module, unit: &Unit) -> Outcome<Option<String>> {
        let whole = &self.source[unit.range.clone()];
        let inner = |child: &str| inside(name, child);
        let public = |text: &str| {
            let (start, end) = (unit.visibility.start - unit.range.start, unit.visibility.end - unit.range.start);
            let space = if start == end { " " } else { "" };
            format!("{}pub{space}{}", &text[..start], &text[end..])
        };
        let place = |key: &str| module.at.get(key).copied().unwrap_or(module.main);
        let text = match &unit.kind {
            Kind::Rules(_) => None,
            Kind::Use(leaves) => {
                let lowest = module.crates.first().copied().unwrap_or(0);
                let here = |path: &str| module.from.get(path).copied().unwrap_or(lowest) <= self.now;
                let kept: Vec<_> = leaves.iter().filter(|leaf| here(&leaf.path)).collect();
                // Nothing is above the last crate, so its imports stay as they are.
                let is_private = unit.visibility.is_empty() || self.is_last();
                let written = &whole[unit.visibility.start - unit.range.start..unit.visibility.end - unit.range.start];
                if kept.is_empty() {
                    None
                } else if kept.len() == leaves.len() {
                    Some(if is_private { whole.to_owned() } else { public(whole) })
                } else {
                    let attrs = &whole[..unit.visibility.start - unit.range.start];
                    let vis = if !is_private { "pub " } else if written.is_empty() { "" } else { &format!("{written} ") };
                    let line = |path: &str| {
                        let path = path.strip_suffix("::self").map_or_else(|| path.replace("::self as ", " as "), str::to_owned);
                        format!("{attrs}{vis}use {path};")
                    };
                    Some(kept.iter().map(|leaf| line(&leaf.path)).collect::<Vec<_>>().join("\n"))
                }
            }
            Kind::File(child) => {
                // The plan names a module after its file.
                let file = unit_attr(whole, "#[path = \"").and_then(|path| path.strip_suffix(".rs"));
                let beside = name.rsplit_once("::").map_or(String::new(), |(folder, _)| format!("{folder}::"));
                // In a file that a `path` names, the next ones are beside it.
                let is_beside = !self.plan.modules.contains_key(&inner(child));
                let path = match file {
                    Some(file) => format!("{beside}{}", file.replace('/', "::")),
                    None if is_beside => format!("{beside}{child}"),
                    None => inner(child),
                };
                let own = inner(child);
                let child = plan_of(self.plan, &path)?;
                if path != own && child.crates.len() > 1 {
                    return Err(format!("{path} is in several crates, and its file has another name"));
                }
                let is_here = child.crates.contains(&self.now);
                if is_here {
                    self.declared.insert(path);
                }
                is_here.then(|| {
                    // Without tests, the last crate only passes on what the others have.
                    let gate = if self.is_last() && name.is_empty() { "#[cfg(any(test, feature = \"test-support\"))]\n" } else { "" };
                    format!("{gate}{}", public(whole))
                })
            }
            Kind::Inline(child, parts, region) => {
                let path = inner(child);
                let child = plan_of(self.plan, &path)?;
                if !child.crates.contains(&self.now) {
                    return Ok(None);
                }
                let head = public(&self.source[unit.range.start..region.start]);
                let head = if self.is_last() { head } else { without_test(&head) };
                let start = self.start(&path, child);
                let inside = self.parts(&path, parts, region.clone())?;
                let (attrs, inside) = inside.split_at(inner_attributes(&inside));
                Some(format!("{head}{attrs}\n{start}{inside}{}", &self.source[region.end..unit.range.end]))
            }
            Kind::Inherent(parts, region) => self.methods(name, module, unit, parts, region)?,
            Kind::Other if place(&unit.key) != self.now => None,
            Kind::Other => {
                if let Some(it) = module.forward.get(&unit.key) {
                    let given = Given { module: it.module.clone(), name: it.name.clone() };
                    if !self.given.contains(&given) {
                        self.given.push(given);
                    }
                }
                let mut text = match module.fields.get(&unit.key) {
                    Some(_) if unit.key.starts_with("struct ") => {
                        let whole = if module.public.contains(&unit.key) { public(whole) } else { whole.to_owned() };
                        public_fields(&whole)?
                    }
                    _ if module.public.contains(&unit.key) && unit.key.contains('!') => public_statics(whole),
                    _ if module.public.contains(&unit.key) => public(whole),
                    _ => match module.forward.get(&unit.key) {
                        Some(it) => forwarded(whole, &it.methods).map_err(|error| format!("{}: {error}", unit.key))?,
                        None => whole.to_owned(),
                    },
                };
                if !self.is_last() {
                    // The crates of the cut are one: each may make and match all of a type.
                    text = without_test(&text).replace("#[non_exhaustive]\n", "");
                }
                return Ok(Some(text));
            }
        };
        Ok(text.map(|text| {
            let is_done = self.is_last() || matches!(unit.kind, Kind::Inline(..) | Kind::Inherent(..));
            if is_done { text } else { without_test(&text) }
        }))
    }

    /// The methods of one `impl TYPE { … }` that are in this crate, in an impl of the type or of a trait.
    fn methods(&mut self, name: &str, module: &Module, unit: &Unit, parts: &[Unit], region: &Range<usize>) -> Outcome<Option<String>> {
        let place = |key: &str| module.at.get(key).copied().unwrap_or(module.main);
        let mut own = String::new();
        let mut given: Vec<&Unit> = Vec::new();
        let mut at = region.start;
        let mut all = true;
        for part in parts {
            let gap = &self.source[at..part.range.start];
            at = part.range.end;
            if place(&part.key) != self.now {
                all = false;
            } else if module.above.contains(&part.key) {
                all = false;
                given.push(part);
            } else {
                let whole = &self.source[part.range.clone()];
                own.push_str(gap);
                if module.public.contains(&part.key) {
                    let (start, end) = (part.visibility.start - part.range.start, part.visibility.end - part.range.start);
                    let space = if start == end { " " } else { "" };
                    let _ = write!(own, "{}pub{space}{}", &whole[..start], &whole[end..]);
                } else {
                    own.push_str(whole);
                }
            }
        }
        let fit = |text: String| if self.is_last() { text } else { without_test(&text) };
        let head = &self.source[unit.range.start..region.start];
        let end = &self.source[region.end..unit.range.end];
        let mut out = Vec::new();
        if !own.is_empty() {
            let rest = if all { &self.source[at..region.end] } else { "\n" };
            out.push(fit(format!("{head}{own}{rest}{end}")));
        }
        if !given.is_empty() {
            let text = self.trait_of(name, module, unit, &given)?;
            out.push(if self.is_last() { text } else { without_test(&text) });
        }
        Ok((!out.is_empty()).then(|| out.join("\n\n")))
    }

    fn trait_of(&mut self, name: &str, module: &Module, unit: &Unit, given: &[&Unit]) -> Outcome<String> {
        let whole = &self.source[unit.range.clone()];
        let block: syn::ItemImpl = syn::parse_str(whole).map_err(|error| format!("{}: {error}", unit.key))?;
        let ty = text_of(whole, &block.self_ty);
        let syn::Type::Path(path) = &*block.self_ty else { return Err(format!("{} has no name for its trait", unit.key)) };
        let ident = &path.path.segments.last().ok_or("a type without a name")?.ident;
        let start = self.plan.crates[self.now].name.trim_start_matches("solidcore-");
        let start = format!("{}{}", start[..1].to_uppercase(), &start[1..]);
        let count = self.names.entry(format!("{ident}In{start}")).or_default();
        *count += 1;
        let new = if *count == 1 { format!("{ident}In{start}") } else { format!("{ident}In{start}Part{count}") };
        self.given.push(Given { module: name.to_owned(), name: new.clone() });

        let generics = &block.generics;
        let params = if generics.params.is_empty() { String::new() } else { format!("<{}>", text_of(whole, &generics.params)) };
        let condition = generics.where_clause.as_ref().map_or(String::new(), |it| format!(" {}", text_of(whole, it)));
        let names: Vec<String> = generics
            .params
            .iter()
            .map(|it| match it {
                syn::GenericParam::Lifetime(it) => it.lifetime.to_string(),
                syn::GenericParam::Type(it) => it.ident.to_string(),
                syn::GenericParam::Const(it) => it.ident.to_string(),
            })
            .collect();
        let names = if names.is_empty() { String::new() } else { format!("<{}>", names.join(", ")) };
        let attrs: String = block.attrs.iter().filter(|it| !it.path().is_ident("doc")).map(|it| format!("{}\n", text_of(whole, it))).collect();
        let mut asked = String::new();
        let mut done = String::new();
        for part in given {
            let text = &self.source[part.range.clone()];
            let named = |error| format!("{}: {error}", part.key);
            let text = if module.through.contains(&part.key) { renamed(text).map_err(named)? } else { text.to_owned() };
            let (sign, body) = signature(&text).map_err(|error| format!("{}: {error}", part.key))?;
            let _ = write!(asked, "    {sign}\n");
            let _ = write!(done, "    {body}\n\n");
        }
        Ok(format!(
            "/// Methods of [`{ident}`] that need more than its own crate has.\n{attrs}pub trait {new}{params}: Sized{condition} {{\n{asked}}}\n\n{attrs}impl{params} {new}{names} for {ty}{condition} {{\n{}}}",
            done.trim_end_matches('\n').to_owned() + "\n",
        ))
    }
}

/// Whether the text has this word.
fn names(text: &str, word: &str) -> bool {
    let is_part = |it: Option<char>| it.is_some_and(|it| it.is_alphanumeric() || it == '_');
    text.match_indices(word).any(|(at, _)| !is_part(text[..at].chars().next_back()) && !is_part(text[at + word.len()..].chars().next()))
}

/// How much of a module's text its inner attributes and its documentation are.
fn inner_attributes(text: &str) -> usize {
    let line_end = |at: usize| text[at..].find('\n').map_or(text.len(), |end| at + end + 1);
    let mut end = 0;
    loop {
        let start = text.len() - text[end..].trim_start().len();
        if text[start..].starts_with("//!") {
            end = line_end(start);
        } else if text[start..].starts_with("#![") {
            // It may take several lines, and a comment may follow it.
            let (mut depth, mut quoted) = (0, false);
            let is_last = |(_, byte): &(usize, u8)| {
                match byte {
                    b'"' => quoted = !quoted,
                    b'[' if !quoted => depth += 1,
                    b']' if !quoted => depth -= 1,
                    _ => {}
                }
                *byte == b']' && depth == 0 && !quoted
            };
            let Some((length, _)) = text.bytes().skip(start).enumerate().find(is_last) else { return end };
            end = start + length + 1;
            let rest = &text[end..line_end(end)];
            if rest.trim().is_empty() || rest.trim_start().starts_with("//") {
                end = line_end(end);
            }
        } else {
            return end;
        }
    }
}

/// What the plan calls a module in `name`.
fn inside(name: &str, child: &str) -> String {
    let child = child.trim_start_matches("r#");
    if name.is_empty() { child.to_owned() } else { format!("{name}::{child}") }
}

/// The path to a module from its crate, which starts with `::`; empty for the crate itself.
fn path_to(module: &str) -> String {
    let words = module.split("::").filter(|word| !word.is_empty());
    words.map(|word| format!("::{}{word}", if syn::parse_str::<syn::Ident>(word).is_ok() { "" } else { "r#" })).collect()
}

/// What stands in an attribute of the text, up to its next quote.
fn unit_attr<'t>(text: &'t str, start: &str) -> Option<&'t str> {
    text.split_once(start)?.1.split('"').next()
}

fn plan_of<'p>(plan: &'p Plan, name: &str) -> Outcome<&'p Module> {
    plan.module(name)
}

/// A method as a trait asks for it, and as an impl of the trait gives it.
fn signature(text: &str) -> Outcome<(String, String)> {
    let item: syn::ImplItem = syn::parse_str(text).map_err(|error| error.to_string())?;
    let mut body = Edits::new();
    let drop = |edits: &mut Edits, range: Range<usize>| {
        if !range.is_empty() {
            let spaces = text[range.end..].len() - text[range.end..].trim_start().len();
            edits.replace(range.start..range.end + spaces, String::new());
        }
    };
    let kept = |attrs: &[syn::Attribute]| -> String {
        let is_kept = |it: &&syn::Attribute| ["cfg", "must_use", "allow", "track_caller"].iter().any(|name| it.path().is_ident(name));
        attrs.iter().filter(is_kept).map(|it| format!("{}\n    ", text_of(text, it))).collect()
    };
    match &item {
        syn::ImplItem::Fn(method) => {
            drop(&mut body, range_of(&method.vis));
            let sig = &method.sig;
            if let Some(word) = &sig.constness {
                drop(&mut body, range_of(word));
            }
            let mut asked = Edits::new();
            if let Some(word) = &sig.constness {
                drop(&mut asked, range_of(word));
            }
            for (number, input) in sig.inputs.iter().enumerate() {
                match input {
                    syn::FnArg::Receiver(it) if it.reference.is_none() => {
                        if let Some(word) = &it.mutability {
                            drop(&mut asked, range_of(word));
                        }
                    }
                    syn::FnArg::Receiver(_) => {}
                    syn::FnArg::Typed(it) => match &*it.pat {
                        syn::Pat::Ident(name) if name.subpat.is_none() && name.by_ref.is_none() => {
                            if let Some(word) = &name.mutability {
                                drop(&mut asked, range_of(word));
                            }
                        }
                        pat => asked.replace(range_of(pat), format!("given{number}")),
                    },
                }
            }
            let whole = asked.apply(text)?;
            // The edits before the signature and in it keep the length of what follows.
            let after = text.len() - range_of(&method.block).start;
            let before = range_of(sig).start.min(sig.constness.as_ref().map_or(usize::MAX, |it| range_of(it).start));
            let sign = whole[before..whole.len() - after].trim_end();
            Ok((format!("{}{sign};", kept(&method.attrs)), body.apply(text)?))
        }
        syn::ImplItem::Const(it) => {
            drop(&mut body, range_of(&it.vis));
            Ok((format!("{}const {}: {};", kept(&it.attrs), it.ident, text_of(text, &it.ty)), body.apply(text)?))
        }
        _ => Err("the cut has no rule for this part of an impl".to_owned()),
    }
}

/// Makes the fields of a struct public. All of them, even if other crates name only one: Rattle lets nobody
/// move a field out of a struct that has fields which are private to another crate.
fn public_fields(text: &str) -> Outcome<String> {
    let item: syn::ItemStruct = syn::parse_str(text).map_err(|error| error.to_string())?;
    let mut edits = Edits::new();
    for field in item.fields.iter().filter(|field| !matches!(field.vis, syn::Visibility::Public(_))) {
        let written = range_of(&field.vis);
        if written.is_empty() {
            let start = field.ident.as_ref().map_or_else(|| range_of(&field.ty).start, |ident| range_of(ident).start);
            edits.insert(start, "pub ".to_owned());
        } else {
            edits.replace(written, "pub".to_owned());
        }
    }
    edits.apply(text)
}

/// Makes the field public in each `struct $name(TYPE)` of a macro's text.
fn with_public_first_field(text: &str) -> String {
    let mut parts = text.split("struct $");
    let mut out = parts.next().unwrap_or_default().to_owned();
    for part in parts {
        let name = part.find(|it: char| !it.is_alphanumeric() && it != '_').unwrap_or(part.len());
        out.push_str("struct $");
        out.push_str(&part[..name]);
        let is_private = part[name..].starts_with('(') && !part[name..].starts_with("(pub ");
        out.push_str(&part[name..].replacen('(', "(pub ", usize::from(is_private)));
    }
    out
}

/// Makes the statics within `thread_local! { … }` public.
fn public_statics(text: &str) -> String {
    let mut out = String::new();
    for line in text.split_inclusive('\n') {
        let word = line.trim_start();
        let space = &line[..line.len() - word.len()];
        let inside = word.strip_prefix("pub(crate) ").or(word.strip_prefix("pub(super) ")).unwrap_or(word);
        let is_static = inside.starts_with("static ");
        // The whole may stand on one line.
        match (is_static, word.find("{ static ")) {
            (true, _) => out.push_str(&format!("{space}pub {inside}")),
            (false, Some(at)) => out.push_str(&format!("{space}{}{{ pub static {}", &word[..at], &word[at + 9..])),
            (false, None) => out.push_str(line),
        }
    }
    out
}

/// The files of `src/` in each crate, from those of the uncut crate.
pub fn cut(mut plan: Plan, files: &BTreeMap<String, String>) -> Outcome<Vec<BTreeMap<String, String>>> {
    let files: Vec<_> = files.iter().collect();
    let parsed = in_parallel(&files, |&(file, text)| -> Outcome<_> {
        let tree = syn::parse_file(text).map_err(|error| format!("{file}: {error}"))?;
        let units = cut_units::units(text, &tree.items).map_err(|error| format!("{file}: {error}"))?;
        let docs = tree.attrs.iter().map(|it| range_of(it).end).max();
        let inner: String = tree
            .attrs
            .iter()
            .filter(|it| !it.path().is_ident("doc"))
            .map(|it| format!("{}\n", text_of(text, it)))
            .collect();
        // The documentation, or else the comment that the file starts with.
        let head = docs.unwrap_or_else(|| text.find("\n\n").unwrap_or(0).min(units.first().map_or(text.len(), |it| it.range.start)));
        let head = text[head..].find('\n').map_or(head, |at| if text[head..head + at].trim().is_empty() { head + at + 1 } else { head });
        Ok((file, text, units, head, inner))
    });
    let parsed = parsed.into_iter().collect::<Outcome<Vec<_>>>()?;
    for (file, _, units, ..) in &parsed {
        plan.add_empty(&cut_units::module_of(file), units);
    }
    let plan = &plan;
    let crates = in_parallel(&(0..plan.crates.len()).collect::<Vec<_>>(), |&now| {
        let mut out = BTreeMap::new();
        let mut given = Vec::new();
        let mut names = BTreeMap::new();
        let mut declared = BTreeSet::from([String::new()]);
        for (file, text, units, head, inner) in &parsed {
            let name = cut_units::module_of(file);
            let module = plan.module(&name)?;
            if !module.crates.contains(&now) {
                continue;
            }
            let mut cut = Cut { plan, now, source: text, given: &mut given, declared: &mut declared, names: &mut names };
            let start = cut.start(&name, module);
            let body = cut.parts(&name, units, *head..text.len())?;
            let top = if name.is_empty() {
                String::new()
            } else if module.main == now {
                text[..*head].to_owned()
            } else {
                format!("{NOTICE}//! What `{name}` has in this crate, besides all that the crates below have under this name.\n{inner}\n")
            };
            out.insert((*file).clone(), format!("{top}{start}{body}"));
        }
        // rustc says nothing of a file that no module names, and its tests wouldn't run.
        let is_empty = |file: &String| parsed.iter().any(|it| it.0 == file && it.2.is_empty());
        out.retain(|file, _| declared.contains(&cut_units::module_of(file)) || !is_empty(file));
        if let Some(file) = out.keys().find(|file| !declared.contains(&cut_units::module_of(file))) {
            return Err(format!("{} has {file}, which no module there names: run tools/cut/plan", plan.crates[now].name));
        }
        let root = out.get_mut("src/lib.rs").ok_or("the whole has no src/lib.rs")?;
        let mut top = String::new();
        if now == plan.last() {
            let (_, text, _, head, _) = parsed.iter().find(|it| it.0 == "src/lib.rs").ok_or("the whole has no src/lib.rs")?;
            top.push_str(&text[..*head]);
            top.push_str("#![allow(unused_imports)]\n\n");
        } else {
            let _ = write!(
                top,
                "{NOTICE}//! {}\n//!\n//! A part of `{}`, which `tools/port` cut into crates: see docs/PORTING-RULES.md.\n#![forbid(unsafe_code)]\n#![allow(unused_imports)]\n\n",
                plan.crates[now].about,
                plan.crates[plan.last()].name
            );
        }
        root.insert_str(0, &top);
        root.push_str("\n/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.\npub mod methods {\n");
        if now > 0 {
            let _ = writeln!(root, "    pub use ::{}::methods::*;", plan.code_name(now - 1));
        }
        for it in &given {
            let _ = writeln!(root, "    pub use crate{}::{};", path_to(&it.module), it.name);
        }
        root.push_str("}\n");
        Ok(out)
    });
    crates.into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_code_below_the_tests_asks_for_the_feature() {
        assert_eq!(without_test("#[cfg(test)]\nfn f() {}"), "#[cfg(feature = \"test-support\")]\nfn f() {}");
        assert_eq!(
            without_test("#[cfg_attr(not(test), allow(test))] let a = cfg!(any(test, feature = \"test-x\"));"),
            "#[cfg_attr(not(feature = \"test-support\"), allow(test))] let a = cfg!(any(feature = \"test-support\", feature = \"test-x\"));"
        );
        assert_eq!(without_test("/// Not in `cfg(test)`.\n"), "/// Not in `cfg(test)`.\n");
    }

    #[test]
    fn inner_attributes_stay_first() {
        let inside = "\n    //! Docs.\n    #![allow(\n        a, // \"why\"\n    )] // so\n\n    #![b = \"]\"]\n";
        assert_eq!(inner_attributes(&format!("{inside}    #[c]\n    fn f() {{}}\n")), inside.len());
        assert_eq!(inner_attributes("\n    // No.\n    #![a]\n"), 0);
        assert_eq!(inner_attributes("#![a] fn f() {}"), 5);
    }

    #[test]
    fn a_method_above_its_type_becomes_a_traits() {
        let text = "pub mod a {\n    /// A type.\n    pub struct A<T>(T);\n    impl<T: Clone> A<T> {\n        fn low(&self) {}\n        /// Up.\n        pub(crate) const fn up(mut self, (a, b): (u8, u8)) -> u8 { a + b }\n    }\n}\n";
        const PLAN: &str = "crate base: The base.\ncrate geom: Tools.\ncrate kernel: All.\nmodule crate base geom\nmodule a base geom\ngeom impl A<T>::up\nabove impl A<T>::up\npub struct A : 0\n";
        let plan = Plan::read(PLAN).unwrap();
        let files = BTreeMap::from([("src/lib.rs".to_owned(), text.to_owned())]);
        let crates = cut(Plan::read(PLAN).unwrap(), &files);
        // The other crates have no part of the root here.
        assert!(crates.is_err());
        let mut given = Vec::new();
        let tree = syn::parse_file(text).unwrap();
        let units = cut_units::units(text, &tree.items).unwrap();
        let mut one = |now| {
            Cut { plan: &plan, now, source: text, given: &mut given, declared: &mut BTreeSet::new(), names: &mut BTreeMap::new() }.parts("", &units, 0..text.len()).unwrap()
        };
        assert!(one(0).contains("pub struct A<T>(pub T);\n    impl<T: Clone> A<T> {\n        fn low(&self) {}\n}"), "{}", one(0));
        let up = one(1);
        assert!(up.contains("pub trait AInGeom<T: Clone>: Sized {\n    fn up(self, given1: (u8, u8)) -> u8;\n}"), "{up}");
        assert!(up.contains("impl<T: Clone> AInGeom<T> for A<T> {\n    /// Up.\n        fn up(mut self, (a, b): (u8, u8)) -> u8 { a + b }\n}"), "{up}");
        assert!(up.contains("pub use ::solidcore_base::a::*;"), "{up}");
    }

    #[test]
    fn a_name_that_the_types_trait_has_too_goes_through_that() {
        let text = "pub struct A;\npub trait Eval { fn at(&self, t: f64) -> f64; }\nimpl A {\n    pub fn at(&self, t: f64) -> f64 { t }\n}\nimpl Eval for A {\n    fn at(&self, t: f64) -> f64 {\n        // Its own.\n        A::at(self, t)\n    }\n}\n";
        const PLAN: &str = "crate base: The base.\ncrate geom: Tools.\nmodule crate base geom\ngeom impl A::at\nabove impl A::at\nthrough impl A::at\ngeom impl Eval for A\nforward impl Eval for A : Eval at\n";
        let files = |text: &str| BTreeMap::from([("src/lib.rs".to_owned(), text.to_owned())]);
        let crates = cut(Plan::read(PLAN).unwrap(), &files(text)).unwrap();
        let top = &crates[1]["src/lib.rs"];
        assert!(top.contains("    fn at_itself(&self, t: f64) -> f64;\n"), "{top}");
        assert!(top.contains("        A::at_itself(self, t)\n"), "{top}");
        assert!(top.contains("    pub use crate::Eval;\n"), "{top}");
        let error = cut(Plan::read(PLAN).unwrap(), &files(&text.replace("A::at(self, t)", "A::at(self, t) + 1.0"))).unwrap_err();
        assert!(error.contains("at does more than to pass on"), "{error}");
    }
}
