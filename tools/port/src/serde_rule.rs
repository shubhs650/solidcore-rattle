// SPDX-License-Identifier: Apache-2.0
//! Writes out what `#[derive(Serialize, Deserialize)]` stands for, over `support/serde`.
//!
//! An attribute that it doesn't know is an error, so nothing about the wire format is lost silently.

use crate::Outcome;
use crate::edit::text_of;
use std::fmt::Write;
use syn::{Attribute, Data, DeriveInput, Fields, GenericParam, LitStr};

#[derive(Clone, Copy, PartialEq)]
enum Case {
    Lower,
    Upper,
    Pascal,
    Camel,
    Snake,
    ScreamingSnake,
    Kebab,
}

impl Case {
    fn parse(name: &str) -> Outcome<Case> {
        Ok(match name {
            "lowercase" => Case::Lower,
            "UPPERCASE" => Case::Upper,
            "PascalCase" => Case::Pascal,
            "camelCase" => Case::Camel,
            "snake_case" => Case::Snake,
            "SCREAMING_SNAKE_CASE" => Case::ScreamingSnake,
            "kebab-case" => Case::Kebab,
            _ => return Err(format!("serde's rename_all = {name:?} has no rule")),
        })
    }

    /// Renames a variant, which is written in `PascalCase`.
    fn variant(self, name: &str) -> String {
        match self {
            Case::Pascal => name.to_owned(),
            Case::Lower => name.to_ascii_lowercase(),
            Case::Upper => name.to_ascii_uppercase(),
            Case::Camel => name[..1].to_ascii_lowercase() + &name[1..],
            Case::Snake => {
                let mut snake = String::new();
                for (i, c) in name.char_indices() {
                    if i > 0 && c.is_uppercase() {
                        snake.push('_');
                    }
                    snake.push(c.to_ascii_lowercase());
                }
                snake
            }
            Case::ScreamingSnake => Case::Snake.variant(name).to_ascii_uppercase(),
            Case::Kebab => Case::Snake.variant(name).replace('_', "-"),
        }
    }

    /// Renames a field, which is written in `snake_case`.
    fn field(self, name: &str) -> String {
        match self {
            Case::Lower | Case::Snake => name.to_owned(),
            Case::Upper | Case::ScreamingSnake => name.to_ascii_uppercase(),
            Case::Pascal => {
                name.split('_').map(|word| word[..1.min(word.len())].to_ascii_uppercase() + &word[1.min(word.len())..]).collect()
            }
            Case::Camel => {
                let pascal = Case::Pascal.field(name);
                pascal[..1].to_ascii_lowercase() + &pascal[1..]
            }
            Case::Kebab => name.replace('_', "-"),
        }
    }
}

#[derive(Default)]
struct ContainerAttrs {
    rename_all: Option<Case>,
    tag: Option<String>,
    /// The field for what a variant holds, beside the tag's.
    content: Option<String>,
    untagged: bool,
    deny_unknown_fields: bool,
    default: bool,
    from: Option<String>,
    try_from: Option<String>,
    into: Option<String>,
}

#[derive(Clone, PartialEq)]
enum Default_ {
    Required,
    Standard,
    Path(String),
}

struct Field {
    /// Its name, or its position in a tuple.
    member: String,
    key: String,
    ty: String,
    default: Default_,
    skip_if: Option<String>,
    with: Option<String>,
    skip: bool,
    flatten: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Form {
    Unit,
    Newtype,
    Tuple,
    Struct,
}

struct Shape {
    form: Form,
    fields: Vec<Field>,
}

struct Variant {
    name: String,
    key: String,
    shape: Shape,
}

enum Body {
    Struct(Shape),
    Enum(Vec<Variant>),
}

pub struct Container {
    name: String,
    /// Its generic parameters as declared, without defaults.
    params: Vec<(String, bool)>,
    arguments: Vec<String>,
    where_clause: Vec<String>,
    attrs: ContainerAttrs,
    body: Body,
}

/// Calls `visit` with the name and the text of each argument of the `#[serde(..)]`s.
fn each_argument(
    attrs: &[Attribute],
    mut visit: impl FnMut(&str, Option<String>) -> Outcome<()>,
) -> Outcome<()> {
    for attr in attrs.iter().filter(|attr| attr.path().is_ident("serde")) {
        let mut failure = None;
        attr.parse_nested_meta(|meta| {
            let name = meta.path.get_ident().map(ToString::to_string).unwrap_or_default();
            let value = if meta.input.peek(syn::Token![=]) {
                Some(meta.value()?.parse::<LitStr>()?.value())
            } else {
                None
            };
            if let Err(message) = visit(&name, value) {
                failure.get_or_insert(message);
            }
            Ok(())
        })
        .map_err(|error| error.to_string())?;
        if let Some(message) = failure {
            return Err(message);
        }
    }
    Ok(())
}

fn refuse(place: &str, name: &str) -> Outcome<()> {
    Err(format!("serde's {name} on a {place} has no rule"))
}

fn container_attrs(attrs: &[Attribute]) -> Outcome<ContainerAttrs> {
    let mut found = ContainerAttrs::default();
    each_argument(attrs, |name, value| {
        match (name, value) {
            ("rename_all", Some(value)) => found.rename_all = Some(Case::parse(&value)?),
            ("tag", Some(value)) => found.tag = Some(value),
            ("content", Some(value)) => found.content = Some(value),
            ("untagged", None) => found.untagged = true,
            ("deny_unknown_fields", None) => found.deny_unknown_fields = true,
            ("default", None) => found.default = true,
            ("from", Some(value)) => found.from = Some(value),
            ("try_from", Some(value)) => found.try_from = Some(value),
            ("into", Some(value)) => found.into = Some(value),
            _ => return refuse("container", name),
        }
        Ok(())
    })?;
    Ok(found)
}

fn shape(source: &str, fields: &Fields, rename_all: Option<Case>) -> Outcome<Shape> {
    let form = match fields {
        Fields::Unit => Form::Unit,
        Fields::Named(_) => Form::Struct,
        Fields::Unnamed(fields) if fields.unnamed.len() == 1 => Form::Newtype,
        Fields::Unnamed(_) => Form::Tuple,
    };
    let mut found = Vec::new();
    for (position, field) in fields.iter().enumerate() {
        let member = match &field.ident {
            Some(ident) => ident.to_string(),
            None => position.to_string(),
        };
        let plain = member.trim_start_matches("r#");
        let mut it = Field {
            key: rename_all.map_or_else(|| plain.to_owned(), |case| case.field(plain)),
            member,
            ty: text_of(source, &field.ty).to_owned(),
            default: Default_::Required,
            skip_if: None,
            with: None,
            skip: false,
            flatten: false,
        };
        each_argument(&field.attrs, |name, value| {
            match (name, value) {
                ("rename", Some(value)) => it.key = value,
                ("default", None) => it.default = Default_::Standard,
                ("default", Some(path)) => it.default = Default_::Path(path),
                ("skip_serializing_if", Some(path)) => it.skip_if = Some(path),
                ("with", Some(path)) => it.with = Some(path),
                ("skip", None) => it.skip = true,
                ("flatten", None) => it.flatten = true,
                _ => return refuse("field", name),
            }
            Ok(())
        })?;
        if form != Form::Struct && (it.skip || it.flatten || it.skip_if.is_some()) {
            return Err("serde's skip and flatten in a tuple have no rule".to_owned());
        }
        found.push(it);
    }
    Ok(Shape { form, fields: found })
}

impl Container {
    pub fn read(source: &str, input: &DeriveInput) -> Outcome<Container> {
        let attrs = container_attrs(&input.attrs)?;
        let body = match &input.data {
            Data::Struct(data) => Body::Struct(shape(source, &data.fields, attrs.rename_all)?),
            Data::Enum(data) => {
                let mut variants = Vec::new();
                for variant in &data.variants {
                    let name = variant.ident.to_string();
                    let mut key =
                        attrs.rename_all.map_or_else(|| name.clone(), |case| case.variant(&name));
                    each_argument(&variant.attrs, |name, value| match (name, value) {
                        ("rename", Some(value)) => {
                            key = value;
                            Ok(())
                        }
                        _ => refuse("variant", name),
                    })?;
                    variants.push(Variant { name, key, shape: shape(source, &variant.fields, None)? });
                }
                Body::Enum(variants)
            }
            Data::Union(_) => return Err("serde has no unions".to_owned()),
        };
        if attrs.tag.is_some() && matches!(body, Body::Struct(_)) {
            return Err("serde's tag on a struct has no rule".to_owned());
        }

        let mut params = Vec::new();
        let mut arguments = Vec::new();
        for param in &input.generics.params {
            match param {
                GenericParam::Lifetime(it) => {
                    params.push((text_of(source, it).to_owned(), false));
                    arguments.push(it.lifetime.to_string());
                }
                GenericParam::Type(it) => {
                    let mut bare = it.clone();
                    bare.eq_token = None;
                    bare.default = None;
                    params.push((text_of(source, &bare).to_owned(), true));
                    arguments.push(it.ident.to_string());
                }
                GenericParam::Const(it) => {
                    params.push((format!("const {}: {}", it.ident, text_of(source, &it.ty)), false));
                    arguments.push(it.ident.to_string());
                }
            }
        }
        let where_clause = input.generics.where_clause.as_ref().map_or_else(Vec::new, |clause| {
            clause.predicates.iter().map(|it| text_of(source, it).to_owned()).collect()
        });
        Ok(Container { name: input.ident.to_string(), params, arguments, where_clause, attrs, body })
    }

    /// `impl<..> TRAIT for NAME<..> where .. {`.
    fn header(&self, lifetime: Option<&str>, of: &str) -> String {
        let mut params: Vec<String> = lifetime.iter().map(|it| (*it).to_owned()).collect();
        for (param, is_type) in &self.params {
            params.push(match (is_type, param.contains(':')) {
                (false, _) => param.clone(),
                (true, false) => format!("{param}: {of}"),
                (true, true) => format!("{param} + {of}"),
            });
        }
        let params =
            if params.is_empty() { String::new() } else { format!("<{}>", params.join(", ")) };
        let clause = if self.where_clause.is_empty() {
            String::new()
        } else {
            format!("where {} ", self.where_clause.join(", "))
        };
        format!("impl{params} {of} for {} {clause}{{", self.own_type())
    }

    fn own_type(&self) -> String {
        if self.arguments.is_empty() {
            self.name.clone()
        } else {
            format!("{}<{}>", self.name, self.arguments.join(", "))
        }
    }

    pub fn serialize(&self) -> Outcome<String> {
        let mut out = Code::new();
        out.open(&self.header(None, "::serde::Serialize"));
        out.open(
            "fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {",
        );
        if let Some(into) = &self.attrs.into {
            out.line(&format!("let value: {into} = ::std::convert::Into::into(self.clone());"));
            out.line("::serde::Serialize::serialize(&value, __serializer)");
        } else {
            match &self.body {
                Body::Struct(shape) => self.serialize_struct(&mut out, shape)?,
                Body::Enum(variants) => self.serialize_enum(&mut out, variants)?,
            }
        }
        out.close("}");
        out.close("}");
        Ok(out.text)
    }

    fn serialize_struct(&self, out: &mut Code, shape: &Shape) -> Outcome<()> {
        let name = &self.name;
        match shape.form {
            Form::Unit => out.line(&format!("__serializer.serialize_unit_struct({name:?})")),
            Form::Newtype => {
                out.line(&format!("__serializer.serialize_newtype_struct({name:?}, &self.0)"));
            }
            Form::Tuple => {
                let count = shape.fields.len();
                out.line("use ::serde::ser::SerializeTupleStruct as _;");
                out.line(&format!(
                    "let mut __state = __serializer.serialize_tuple_struct({name:?}, {count})?;"
                ));
                for field in &shape.fields {
                    out.line(&format!("__state.serialize_field(&self.{})?;", field.member));
                }
                out.line("__state.end()");
            }
            Form::Struct if shape.fields.iter().any(|field| field.flatten) => {
                out.line("use ::serde::ser::SerializeMap as _;");
                out.line("let mut __state = __serializer.serialize_map(None)?;");
                self.write_fields(out, &shape.fields, "serialize_entry", |field| format!("&self.{}", field.member))?;
                out.line("__state.end()");
            }
            Form::Struct => {
                out.line("use ::serde::ser::SerializeStruct as _;");
                let length = length(&shape.fields, 0, |field| format!("&self.{}", field.member));
                out.line(&format!(
                    "let mut __state = __serializer.serialize_struct({name:?}, {length})?;"
                ));
                self.write_fields(out, &shape.fields, "serialize_field", |field| format!("&self.{}", field.member))?;
                out.line("__state.end()");
            }
        }
        Ok(())
    }

    fn write_fields(
        &self,
        out: &mut Code,
        fields: &[Field],
        method: &str,
        place: impl Fn(&Field) -> String,
    ) -> Outcome<()> {
        for field in fields.iter().filter(|field| !field.skip) {
            let place = place(field);
            if field.flatten {
                if method != "serialize_entry" || field.with.is_some() {
                    return Err("this flattened field has no rule".to_owned());
                }
                let condition = field.skip_if.as_ref().map_or(String::new(), |skip| format!("if !{skip}({place}) "));
                out.open(&format!("{condition}{{"));
                out.line(&format!(
                    "::serde::Serialize::serialize({place}, ::serde::__private::FlatSerializer(&mut __state))?;"
                ));
                out.close("}");
                continue;
            }
            let key = &field.key;
            let mut value = place.clone();
            if let Some(skip) = &field.skip_if {
                out.open(&format!("if !{skip}({place}) {{"));
            }
            if let Some(with) = &field.with {
                if !self.params.is_empty() {
                    return Err("serde's with in a generic type has no rule".to_owned());
                }
                out.open("{");
                out.line(&format!("struct __With<'a>(&'a {});", field.ty));
                out.open("impl ::serde::Serialize for __With<'_> {");
                out.open(
                    "fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {",
                );
                out.line(&format!("{with}::serialize(self.0, __serializer)"));
                out.close("}");
                out.close("}");
                value = format!("&__With({place})");
            }
            let key = if method == "serialize_entry" { format!("&{key:?}") } else { format!("{key:?}") };
            out.line(&format!("__state.{method}({key}, {value})?;"));
            if field.with.is_some() {
                out.close("}");
            }
            if field.skip_if.is_some() {
                out.close("}");
            }
        }
        Ok(())
    }

    fn serialize_enum(&self, out: &mut Code, variants: &[Variant]) -> Outcome<()> {
        let name = &self.name;
        if variants.is_empty() {
            out.line("match *self {}");
            return Ok(());
        }
        out.open("match self {");
        for (index, variant) in variants.iter().enumerate() {
            let Variant { name: variant_name, key, shape } = variant;
            let bound: Vec<String> = match shape.form {
                Form::Struct => shape.fields.iter().map(|field| field.member.clone()).collect(),
                _ => shape.fields.iter().map(|field| format!("__field{}", field.member)).collect(),
            };
            let pattern = match shape.form {
                Form::Unit => String::new(),
                Form::Struct if shape.fields.is_empty() => " {}".to_owned(),
                Form::Struct => {
                    let names: Vec<String> = shape
                        .fields
                        .iter()
                        .map(|field| {
                            if field.skip { format!("{}: _", field.member) } else { field.member.clone() }
                        })
                        .collect();
                    format!(" {{ {} }}", names.join(", "))
                }
                _ => format!("({})", bound.join(", ")),
            };
            let arm = format!("{name}::{variant_name}{pattern} =>");
            let place = |field: &Field| field.member.clone();

            if let (Some(tag), Some(content)) = (&self.attrs.tag, &self.attrs.content) {
                let length = match shape.form {
                    Form::Unit => 1,
                    Form::Newtype => 2,
                    _ => return Err("a tuple or a struct beside a tag and a content has no rule".to_owned()),
                };
                out.open(&format!("{arm} {{"));
                out.line("use ::serde::ser::SerializeStruct as _;");
                out.line(&format!("let mut __state = __serializer.serialize_struct({name:?}, {length})?;"));
                out.line(&format!("__state.serialize_field({tag:?}, &{key:?})?;"));
                if shape.form == Form::Newtype {
                    out.line(&format!("__state.serialize_field({content:?}, __field0)?;"));
                }
                out.line("__state.end()");
                out.close("}");
                continue;
            }
            if let Some(tag) = &self.attrs.tag {
                match shape.form {
                    Form::Struct if shape.fields.iter().any(|field| field.flatten) => {
                        out.open(&format!("{arm} {{"));
                        out.line("use ::serde::ser::SerializeMap as _;");
                        out.line("let mut __state = __serializer.serialize_map(None)?;");
                        out.line(&format!("__state.serialize_entry(&{tag:?}, &{key:?})?;"));
                        self.write_fields(out, &shape.fields, "serialize_entry", place)?;
                        out.line("__state.end()");
                        out.close("}");
                    }
                    Form::Unit | Form::Struct => {
                        out.open(&format!("{arm} {{"));
                        out.line("use ::serde::ser::SerializeStruct as _;");
                        let length = length(&shape.fields, 1, place);
                        out.line(&format!(
                            "let mut __state = __serializer.serialize_struct({name:?}, {length})?;"
                        ));
                        out.line(&format!("__state.serialize_field({tag:?}, &{key:?})?;"));
                        self.write_fields(out, &shape.fields, "serialize_field", place)?;
                        out.line("__state.end()");
                        out.close("}");
                    }
                    Form::Newtype => out.line(&format!(
                        "{arm} ::serde::__private::serialize_tagged_newtype(__serializer, {name:?}, {variant_name:?}, {tag:?}, {key:?}, __field0),"
                    )),
                    Form::Tuple => {
                        return Err("serde refuses a tuple variant beside a tag".to_owned());
                    }
                }
                continue;
            }

            if self.attrs.untagged {
                match shape.form {
                    Form::Unit => out.line(&format!("{arm} __serializer.serialize_unit(),")),
                    Form::Newtype => {
                        out.line(&format!("{arm} ::serde::Serialize::serialize(__field0, __serializer),"));
                    }
                    Form::Tuple => {
                        out.open(&format!("{arm} {{"));
                        out.line("use ::serde::ser::SerializeTuple as _;");
                        out.line(&format!(
                            "let mut __state = __serializer.serialize_tuple({})?;",
                            bound.len()
                        ));
                        for field in &bound {
                            out.line(&format!("__state.serialize_element({field})?;"));
                        }
                        out.line("__state.end()");
                        out.close("}");
                    }
                    Form::Struct if shape.fields.iter().any(|field| field.flatten) => {
                        out.open(&format!("{arm} {{"));
                        out.line("use ::serde::ser::SerializeMap as _;");
                        out.line("let mut __state = __serializer.serialize_map(None)?;");
                        self.write_fields(out, &shape.fields, "serialize_entry", place)?;
                        out.line("__state.end()");
                        out.close("}");
                    }
                    Form::Struct => {
                        out.open(&format!("{arm} {{"));
                        out.line("use ::serde::ser::SerializeStruct as _;");
                        let length = length(&shape.fields, 0, place);
                        out.line(&format!(
                            "let mut __state = __serializer.serialize_struct({name:?}, {length})?;"
                        ));
                        self.write_fields(out, &shape.fields, "serialize_field", place)?;
                        out.line("__state.end()");
                        out.close("}");
                    }
                }
                continue;
            }

            match shape.form {
                Form::Unit => out.line(&format!(
                    "{arm} __serializer.serialize_unit_variant({name:?}, {index}, {key:?}),"
                )),
                Form::Newtype => out.line(&format!(
                    "{arm} __serializer.serialize_newtype_variant({name:?}, {index}, {key:?}, __field0),"
                )),
                Form::Tuple => {
                    out.open(&format!("{arm} {{"));
                    out.line("use ::serde::ser::SerializeTupleVariant as _;");
                    out.line(&format!(
                        "let mut __state = __serializer.serialize_tuple_variant({name:?}, {index}, {key:?}, {})?;",
                        bound.len()
                    ));
                    for field in &bound {
                        out.line(&format!("__state.serialize_field({field})?;"));
                    }
                    out.line("__state.end()");
                    out.close("}");
                }
                Form::Struct => {
                    out.open(&format!("{arm} {{"));
                    out.line("use ::serde::ser::SerializeStructVariant as _;");
                    let length = length(&shape.fields, 0, place);
                    out.line(&format!(
                        "let mut __state = __serializer.serialize_struct_variant({name:?}, {index}, {key:?}, {length})?;"
                    ));
                    self.write_fields(out, &shape.fields, "serialize_field", place)?;
                    out.line("__state.end()");
                    out.close("}");
                }
            }
        }
        out.close("}");
        Ok(())
    }

    pub fn deserialize(&self) -> Outcome<String> {
        let mut out = Code::new();
        out.open(&self.header(Some("'de"), "::serde::Deserialize<'de>"));
        out.open(
            "fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {",
        );
        let name = &self.name;
        let is_newtype = matches!(&self.body, Body::Struct(shape) if shape.form == Form::Newtype);
        if let Some(from) = &self.attrs.from {
            out.line(&format!(
                "let value = <{from} as ::serde::Deserialize>::from_content(__content)?;"
            ));
            out.line("Ok(::std::convert::From::from(value))");
        } else if let Some(from) = &self.attrs.try_from {
            out.line(&format!(
                "let value = <{from} as ::serde::Deserialize>::from_content(__content)?;"
            ));
            out.line("::std::convert::TryFrom::try_from(value).map_err(<::serde::de::ContentError as ::serde::de::Error>::custom)");
        } else {
            match &self.body {
                Body::Struct(shape) => {
                    let what = match shape.form {
                        Form::Unit => "unit struct",
                        Form::Struct => "struct",
                        Form::Newtype | Form::Tuple => "tuple struct",
                    };
                    if shape.form == Form::Newtype {
                        out.line(&format!(
                            "Ok({name}(::serde::Deserialize::from_content(__content)?))"
                        ));
                    } else {
                        self.read_shape(&mut out, shape, name, &format!("{what} {name}"), self.attrs.default)?;
                    }
                }
                Body::Enum(variants) if self.attrs.untagged => self.read_untagged(&mut out, variants)?,
                Body::Enum(variants) if self.attrs.content.is_some() => self.read_adjacent(&mut out, variants)?,
                Body::Enum(variants) => self.read_enum(&mut out, variants)?,
            }
        }
        out.close("}");

        let is_converted = self.attrs.from.is_some() || self.attrs.try_from.is_some();
        if is_newtype && !is_converted {
            out.blank();
            out.open("fn from_key(__key: String) -> ::std::result::Result<Self, ::serde::de::ContentError> {");
            out.line(&format!("Ok({name}(::serde::Deserialize::from_key(__key)?))"));
            out.close("}");
        }
        if let Body::Struct(shape) = &self.body
            && shape.form == Form::Struct
            && !is_converted
            && !shape.fields.iter().any(|field| field.flatten)
        {
            out.blank();
            out.open("fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {");
            out.line(&format!(
                "Self::from_content(::serde::de::take_named(__entries, &[{}]))",
                keys(&shape.fields)
            ));
            out.close("}");
        }
        out.close("}");
        Ok(out.text)
    }

    /// Reads `__content` as a unit, a tuple or a struct, and ends in a `Result`.
    fn read_shape(
        &self,
        out: &mut Code,
        shape: &Shape,
        path: &str,
        what: &str,
        has_default: bool,
    ) -> Outcome<()> {
        match shape.form {
            Form::Unit => {
                out.open("match __content {");
                out.line(&format!("::serde::de::Content::Unit => Ok({path}),"));
                out.line(&format!("__other => Err(__other.invalid_type({what:?})),"));
                out.close("}");
            }
            Form::Newtype => {
                out.line(&format!("Ok({path}(::serde::Deserialize::from_content(__content)?))"));
            }
            Form::Tuple => {
                let count = shape.fields.len();
                out.line(&format!(
                    "let mut __items = ::serde::de::items(__content, {what:?}, {count})?;"
                ));
                let items = vec!["::serde::de::item(&mut __items)?"; count].join(", ");
                out.line(&format!("Ok({path}({items}))"));
            }
            Form::Struct => self.read_fields(out, &shape.fields, path, what, has_default)?,
        }
        Ok(())
    }

    fn read_fields(
        &self,
        out: &mut Code,
        fields: &[Field],
        path: &str,
        what: &str,
        has_default: bool,
    ) -> Outcome<()> {
        let read: Vec<&Field> = fields.iter().filter(|field| !field.skip && !field.flatten).collect();
        let flat: Vec<&Field> = fields.iter().filter(|field| field.flatten).collect();
        out.line(&format!("const __FIELDS: &[&str] = &[{}];", keys(fields)));
        for field in &read {
            out.line(&format!("let mut {} = None;", field.member));
        }
        if !flat.is_empty() {
            out.line("let mut __rest: Vec<(String, ::serde::de::Content)> = Vec::new();");
        }
        let is_plain = read.is_empty() && flat.is_empty() && !self.attrs.deny_unknown_fields;
        let entry = if read.is_empty() && flat.is_empty() { "(__key, _)" } else { "(__key, __value)" };
        out.open(&format!("for __entry in ::serde::de::fields(__content, {what:?}, __FIELDS)? {{"));
        if is_plain {
            out.line("__entry?;");
            out.close("}");
        } else {
            out.line(&format!("let {entry} = __entry?;"));
            out.open("match __key.as_str() {");
            for Field { member, key, with, .. } in &read {
                match with {
                    None => out.line(&format!(
                        "{key:?} => ::serde::de::set(&mut {member}, {key:?}, __value)?,"
                    )),
                    Some(with) => out.line(&format!(
                        "{key:?} => ::serde::de::set_with(&mut {member}, {key:?}, __value, |it| {with}::deserialize(it))?,"
                    )),
                }
            }
            if !flat.is_empty() {
                out.line("_ => __rest.push((__key, __value.held())),");
            } else if self.attrs.deny_unknown_fields {
                out.line("_ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),");
            } else {
                out.line("_ => {}");
            }
            out.close("}");
            out.close("}");
        }
        if has_default {
            out.line(&format!("let __default: {} = ::std::default::Default::default();", self.own_type()));
        }
        for Field { member, .. } in &flat {
            out.line(&format!("let {member} = ::serde::Deserialize::from_flat(&mut __rest).map_err(::serde::de::ContentError::buffered)?;"));
        }
        if !flat.is_empty() && self.attrs.deny_unknown_fields {
            out.open("if let Some((__key, _)) = __rest.first() {");
            out.line("return Err(::serde::de::ContentError::new(format!(\"unknown field `{__key}`\")));");
            out.close("}");
        }
        if fields.is_empty() {
            out.line(&format!("Ok({path} {{}})"));
            return Ok(());
        }
        out.open(&format!("Ok({path} {{"));
        for field in fields {
            let Field { member, key, .. } = field;
            if field.flatten {
                out.line(&format!("{member},"));
                continue;
            }
            let value = match (&field.default, field.skip) {
                (Default_::Required, true) if has_default => format!("__default.{member}"),
                (Default_::Required | Default_::Standard, true) => {
                    "::std::default::Default::default()".to_owned()
                }
                (Default_::Path(path), true) => format!("{path}()"),
                (Default_::Standard, false) => format!("{member}.unwrap_or_default()"),
                // a variable named as the function would hide it
                (Default_::Path(path), false) if fields.iter().any(|it| it.member == *path) => {
                    format!("{member}.unwrap_or_else(self::{path})")
                }
                (Default_::Path(path), false) => format!("{member}.unwrap_or_else({path})"),
                (Default_::Required, false) if has_default => {
                    format!("{member}.unwrap_or(__default.{member})")
                }
                (Default_::Required, false) if field.with.is_some() => format!(
                    "{member}.ok_or_else(|| ::serde::de::missing_field({key:?}))?"
                ),
                (Default_::Required, false) => {
                    format!("::serde::de::required({member}, {key:?})?")
                }
            };
            out.line(&format!("{member}: {value},"));
        }
        out.close("})");
        Ok(())
    }

    fn read_enum(&self, out: &mut Code, variants: &[Variant]) -> Outcome<()> {
        let name = &self.name;
        let keys: Vec<String> = variants.iter().map(|it| format!("{:?}", it.key)).collect();
        out.line(&format!("const __VARIANTS: &[&str] = &[{}];", keys.join(", ")));
        let is_payload_used = variants.iter().any(|it| it.shape.form != Form::Unit);
        match &self.attrs.tag {
            Some(tag) => {
                let content = if is_payload_used { "__content" } else { "_" };
                out.line(&format!(
                    "let (__variant, {content}) = ::serde::de::tagged(__content, {tag:?}, \"internally tagged enum {name}\", __VARIANTS)?;"
                ));
            }
            None if variants.is_empty() => {
                out.line("let (__variant, ..) = ::serde::de::variant(__content)?;");
            }
            None => {
                out.line("let (__variant, __payload, __end) = ::serde::de::variant(__content)?;");
            }
        }
        // What follows the variant only counts once the variant itself is right.
        let is_tagged = self.attrs.tag.is_some();
        let has_value = !variants.is_empty();
        if has_value {
            out.open("let __value = (move || match __variant.as_str() {");
        } else {
            out.open("match __variant.as_str() {");
        }
        for Variant { name: variant, key, shape } in variants {
            let path = format!("{name}::{variant}");
            match (shape.form, &self.attrs.tag) {
                (Form::Unit, Some(_)) => out.line(&format!("{key:?} => Ok({path}),")),
                (Form::Unit, None) => {
                    out.open(&format!("{key:?} => {{"));
                    out.line("::serde::de::unit_variant(__payload)?;");
                    out.line(&format!("Ok({path})"));
                    out.close("}");
                }
                (form, tag) => {
                    let what = match form {
                        Form::Newtype => "newtype variant",
                        Form::Tuple => "tuple variant",
                        _ => "struct variant",
                    };
                    out.open(&format!("{key:?} => {{"));
                    if tag.is_none() {
                        out.line(&format!("let __content = ::serde::de::payload(__payload, {what:?})?;"));
                    }
                    self.read_shape(out, shape, &path, &format!("{what} {path}"), false)?;
                    out.close("}");
                }
            }
        }
        out.line("_ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),");
        if !has_value {
            out.close("}");
        } else if is_tagged {
            out.close("})();");
            out.line("__value.map_err(::serde::de::ContentError::buffered)");
        } else {
            out.close("})();");
            out.line("let __value = __value?;");
            out.line("__end?;");
            out.line("Ok(__value)");
        }
        Ok(())
    }

    /// Reads a map with one field for the variant's name and one for what it holds.
    fn read_adjacent(&self, out: &mut Code, variants: &[Variant]) -> Outcome<()> {
        let name = &self.name;
        let (Some(tag), Some(content)) = (&self.attrs.tag, &self.attrs.content) else {
            return Err("serde refuses a content without a tag".to_owned());
        };
        let keys: Vec<String> = variants.iter().map(|it| format!("{:?}", it.key)).collect();
        out.line(&format!("const __VARIANTS: &[&str] = &[{}];", keys.join(", ")));
        out.line(&format!(
            "let (__variant, __content) = ::serde::de::adjacent(__content, {tag:?}, {content:?}, \"adjacently tagged enum {name}\", __VARIANTS, {})?;",
            self.attrs.deny_unknown_fields
        ));
        out.open("match (__variant.as_str(), __content) {");
        for Variant { name: variant, key, shape } in variants {
            let path = format!("{name}::{variant}");
            match shape.form {
                Form::Unit => {
                    out.line(&format!("({key:?}, None | Some(::serde::de::Content::Unit)) => Ok({path}),"));
                    out.line(&format!("({key:?}, Some(__other)) => Err(__other.invalid_type(\"unit variant {path}\")),"));
                }
                Form::Newtype => {
                    out.line(&format!(
                        "({key:?}, Some(__content)) => Ok({path}(::serde::Deserialize::from_content(__content)?)),"
                    ));
                    out.line(&format!("({key:?}, None) => Err(::serde::de::missing_field({content:?})),"));
                }
                _ => return Err("a tuple or a struct beside a tag and a content has no rule".to_owned()),
            }
        }
        out.line("_ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),");
        out.close("}");
        Ok(())
    }

    /// Tries each variant in turn.
    fn read_untagged(&self, out: &mut Code, variants: &[Variant]) -> Outcome<()> {
        let name = &self.name;
        out.line("let __content = __content.whole()?.held();");
        for Variant { name: variant, shape, .. } in variants {
            let path = format!("{name}::{variant}");
            let function = format!("__{}", Case::Snake.variant(variant));
            let what = match shape.form {
                Form::Unit => "unit variant",
                Form::Newtype => "newtype variant",
                Form::Tuple => "tuple variant",
                Form::Struct => "struct variant",
            };
            if !self.params.is_empty() {
                return Err("an untagged enum with parameters has no rule".to_owned());
            }
            out.open(&format!(
                "fn {function}(__content: ::serde::de::Content) -> ::std::result::Result<{name}, ::serde::de::ContentError> {{"
            ));
            self.read_shape(out, shape, &path, &format!("{what} {path}"), false)?;
            out.close("}");
            out.open(&format!("if let Ok(__value) = {function}(__content.clone()) {{"));
            out.line("return Ok(__value);");
            out.close("}");
        }
        out.line(&format!("Err(::serde::de::no_variant_matched({name:?}))"));
        Ok(())
    }
}

fn keys(fields: &[Field]) -> String {
    let keys: Vec<String> = fields
        .iter()
        .filter(|field| !field.skip && !field.flatten)
        .map(|field| format!("{:?}", field.key))
        .collect();
    keys.join(", ")
}

/// How many fields will be written, as an expression.
fn length(fields: &[Field], more: usize, place: impl Fn(&Field) -> String) -> String {
    let always =
        more + fields.iter().filter(|field| !field.skip && field.skip_if.is_none()).count();
    let mut text = always.to_string();
    for field in fields.iter().filter(|field| !field.skip) {
        if let Some(skip) = &field.skip_if {
            let _ = write!(text, " + usize::from(!{skip}({}))", place(field));
        }
    }
    text
}

/// Code that is being written, with its indentation.
struct Code {
    text: String,
    depth: usize,
}

impl Code {
    fn new() -> Code {
        Code { text: String::new(), depth: 0 }
    }

    fn line(&mut self, line: &str) {
        for _ in 0..self.depth {
            self.text.push_str("    ");
        }
        self.text.push_str(line);
        self.text.push('\n');
    }

    fn blank(&mut self) {
        self.text.push('\n');
    }

    fn open(&mut self, line: &str) {
        self.line(line);
        self.depth += 1;
    }

    fn close(&mut self, line: &str) {
        self.depth -= 1;
        self.line(line);
    }
}

/// Takes `Serialize` and `Deserialize` out of a file's imports if only the derives used them.
pub fn drop_unused_imports(text: &str) -> Outcome<String> {
    use crate::edit::{Edits, range_of};
    use proc_macro2::{TokenStream, TokenTree};
    use syn::visit::Visit;

    /// The imports of serde's traits in one module, and the module's other tokens.
    struct Imports<'t> {
        text: &'t str,
        edits: Edits,
    }

    /// Whether the tokens call one of the trait's methods, which needs the trait in scope.
    fn calls(tokens: TokenStream, name: &str) -> bool {
        let method = if name == "Serialize" { "serialize" } else { "deserialize" };
        let mut before = ' ';
        let mut is_path = false;
        for token in tokens {
            match token {
                TokenTree::Group(group) => {
                    if calls(group.stream(), name) {
                        return true;
                    }
                    before = ' ';
                }
                TokenTree::Ident(ident) => {
                    if ident == method && (before == '.' || before == ':') && !is_path {
                        return true;
                    }
                    // `Serialize::serialize` names the trait itself.
                    is_path = ident == name;
                    before = ' ';
                }
                TokenTree::Punct(punct) => before = punct.as_char(),
                TokenTree::Literal(_) => before = ' ',
            }
        }
        false
    }

    /// Whether the tokens name the trait other than by the path `::serde::..`.
    fn mentions(tokens: TokenStream, name: &str) -> bool {
        let mut before = Vec::new();
        for token in tokens {
            match token {
                TokenTree::Group(group) => {
                    if mentions(group.stream(), name) {
                        return true;
                    }
                    before.clear();
                }
                TokenTree::Ident(ident) => {
                    let ident = ident.to_string();
                    if ident == name && !before.ends_with(&["serde".to_owned(), "::".to_owned()]) {
                        return true;
                    }
                    before.push(ident);
                }
                TokenTree::Punct(punct) => {
                    if punct.as_char() == ':' && before.last().is_some_and(|last| last == ":") {
                        before.pop();
                        before.push("::".to_owned());
                    } else {
                        before.push(punct.to_string());
                    }
                }
                TokenTree::Literal(_) => before.clear(),
            }
        }
        false
    }

    impl Imports<'_> {
        fn items(&mut self, items: &[syn::Item]) {
            // A module in another file can take them from here, as by `use super::*`.
            if items.iter().any(|item| matches!(item, syn::Item::Mod(module) if module.content.is_none())) {
                return;
            }
            for item in items {
                let syn::Item::Use(item_use) = item else { continue };
                let syn::UseTree::Path(path) = &item_use.tree else { continue };
                if path.ident != "serde" || matches!(item_use.vis, syn::Visibility::Public(_)) {
                    continue;
                }
                let names: Vec<&syn::UseTree> = match &*path.tree {
                    syn::UseTree::Group(group) => group.items.iter().collect(),
                    one => vec![one],
                };
                let mut kept = Vec::new();
                for name in &names {
                    let is_used = match name {
                        syn::UseTree::Name(it) if it.ident == "Serialize" || it.ident == "Deserialize" => {
                            let name = it.ident.to_string();
                            items.iter().any(|other| {
                                let tokens = quote::ToTokens::to_token_stream(other);
                                !std::ptr::eq(other, item)
                                    && (mentions(tokens.clone(), &name) || calls(tokens, &name))
                            })
                        }
                        _ => true,
                    };
                    if is_used {
                        kept.push(text_of(self.text, name));
                    }
                }
                let range = range_of(item_use);
                if kept.len() == names.len() {
                    continue;
                }
                match kept.as_slice() {
                    [] => self.edits.remove_line(self.text, range),
                    [only] => self.edits.replace(range, format!("use serde::{only};")),
                    several => {
                        self.edits.replace(range, format!("use serde::{{{}}};", several.join(", ")));
                    }
                }
            }
        }
    }

    impl<'ast> Visit<'ast> for Imports<'_> {
        fn visit_file(&mut self, file: &'ast syn::File) {
            self.items(&file.items);
            syn::visit::visit_file(self, file);
        }

        fn visit_item_mod(&mut self, module: &'ast syn::ItemMod) {
            if let Some((_, items)) = &module.content {
                self.items(items);
            }
            syn::visit::visit_item_mod(self, module);
        }
    }

    if !text.contains("use serde::") {
        return Ok(text.to_owned());
    }
    let file = syn::parse_file(text).map_err(|error| {
        format!("the rewritten text doesn't parse, at line {}: {error}", error.span().start().line)
    })?;
    let mut imports = Imports { text, edits: Edits::new() };
    imports.visit_file(&file);
    imports.edits.apply(text)
}
