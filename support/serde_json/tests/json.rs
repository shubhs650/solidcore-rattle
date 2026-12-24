// SPDX-License-Identifier: Apache-2.0
//! JSON as solidcore reads and writes it.
//!
//! These use only what the real serde_json has too, with its `float_roundtrip` feature, and every
//! expected text here is what that crate gives: tools/parity/json-oracle runs this file against it.

use serde_json::{Value, from_slice, from_str, json, to_string, to_string_pretty, to_value, to_vec};
use std::collections::BTreeMap;

fn error<T: serde::de::DeserializeOwned>(text: &str) -> String {
    match from_str::<T>(text) {
        Ok(_) => "none".to_owned(),
        Err(error) => error.to_string(),
    }
}

#[test]
fn numbers_keep_their_bits() {
    for x in [
        0.0, -0.0, 1.0, 0.1, 1.0 / 3.0, 1e15, 1e16, 1e17, 123456789012345680.0, 1e-5, 1e-7, 5e-324,
        f64::MAX, f64::MIN_POSITIVE, 2.2250738585072011e-308, -9007199254740993.0,
    ] {
        let text = to_string(&x).unwrap();
        let back: f64 = from_str(&text).unwrap();
        assert_eq!(back.to_bits(), x.to_bits(), "{text}");
    }
}

#[test]
fn numbers_are_written_as_serde_json_does() {
    let numbers = [0.0, -0.0, 1.0, 1.5, 1e15, 1e16, 1e21, 1e-5, 1e-7, 1.7976931348623157e308];
    assert_eq!(
        to_string(&numbers).unwrap(),
        "[0.0,-0.0,1.0,1.5,1000000000000000.0,1e+16,1e+21,0.00001,1e-7,1.7976931348623157e+308]"
    );
    assert_eq!(to_string(&[f64::NAN, f64::INFINITY]).unwrap(), "[null,null]");
    assert_eq!(to_string(&(u64::MAX, i64::MIN, 0.1f32)).unwrap(), "[18446744073709551615,-9223372036854775808,0.1]");
}

/// A hash of the texts of many numbers, half of which are halfway between two decimals.
#[test]
fn many_numbers_are_written_as_serde_json_does() {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut state = 1u64;
    let mut add = |text: String| {
        for byte in text.bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for number in 0..40_000u64 {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        // k / 2^places, where the places and k's size are such that about 17 digits are needed
        let places = 10 + number % 17;
        let bits = 57 - (places * 7 / 3).min(50);
        let double = (state >> (64 - bits) | 1) as f64 / (1u64 << places) as f64;
        let single = (state >> 40 | 1) as f32 / (1u64 << (number % 24)) as f32;
        add(to_string(&[double, f64::from_bits(state >> 2)]).unwrap());
        add(to_string(&[single, f32::from_bits((state >> 34) as u32)]).unwrap());
    }
    assert_eq!(hash, 1_105_079_082_611_027_548);
}

#[test]
fn single_precision_numbers_are_read_from_their_text() {
    // Just above and below halfway between 1 and the next f32: an f64 can't tell these apart.
    for (text, bits) in [
        ("1.00000005960464477539062500000001", 0x3f80_0001),
        ("1.000000059604644775390625", 0x3f80_0000),
        ("1.00000017881393432617187499999999", 0x3f80_0001),
        ("7.006492321624085354618e-46", 0),
        ("7.006492321624085354619e-46", 1),
        ("3.4028235e38", 0x7f7f_ffff),
    ] {
        assert_eq!(from_str::<f32>(text).unwrap().to_bits(), bits, "{text}");
        assert_eq!(from_str::<Vec<f32>>(&format!("[{text}]")).unwrap()[0].to_bits(), bits, "{text}");
    }
    assert!(error::<f32>("3.5e38").starts_with("number out of range"));
    assert!(error::<f32>("0.61e95").starts_with("number out of range"));
    assert_eq!(from_str::<f64>("0.61e95").unwrap(), 6.1e94);
    // A Value holds an f64, which is then rounded.
    let value: Value = from_str("[1.00000005960464477539062500000001, 0.61e95]").unwrap();
    let singles: Vec<f32> = serde_json::from_value(value).unwrap();
    assert_eq!(singles, [1.0, f32::INFINITY]);
}

#[test]
fn numbers_are_read_exactly() {
    let read = |text: &str| from_str::<f64>(text).unwrap().to_bits();
    assert_eq!(read("0.1000000000000000055511151231257827021181583404541015625"), 0.1f64.to_bits());
    assert_eq!(read("9007199254740993"), 9007199254740992.0f64.to_bits());
    assert_eq!(read("1e-400"), 0.0f64.to_bits());
    assert_eq!(read("-0"), (-0.0f64).to_bits());
    assert_eq!(read("2.2250738585072012e-308"), f64::MIN_POSITIVE.to_bits());
    assert_eq!(error::<f64>("1e400"), "number out of range at line 1 column 5");
}

#[test]
fn texts_are_escaped_and_read_back() {
    let text = "a\"b\\c/\n\r\t\u{8}\u{c}\u{1}\u{7f}é😀";
    let written = to_string(&text).unwrap();
    assert_eq!(written, "\"a\\\"b\\\\c/\\n\\r\\t\\b\\f\\u0001\u{7f}é😀\"");
    assert_eq!(from_str::<String>(&written).unwrap(), text);
    assert_eq!(from_str::<String>(r#""\ud83d\ude00\u00e9\/""#).unwrap(), "😀é/");
}

#[test]
fn malformed_texts_name_the_place() {
    assert_eq!(error::<Value>(""), "EOF while parsing a value at line 1 column 0");
    assert_eq!(error::<Value>("[1,"), "EOF while parsing a value at line 1 column 3");
    assert_eq!(error::<Value>("[1 2]"), "expected `,` or `]` at line 1 column 4");
    assert_eq!(error::<Value>("[1,]"), "trailing comma at line 1 column 4");
    assert_eq!(error::<Value>("{\"a\" 1}"), "expected `:` at line 1 column 6");
    assert_eq!(error::<Value>("{\"a\":1,}"), "trailing comma at line 1 column 8");
    assert_eq!(error::<Value>("{1:2}"), "key must be a string at line 1 column 2");
    assert_eq!(error::<Value>("[\n  tru\n]"), "expected ident at line 3 column 0");
    assert_eq!(error::<Value>("1 1"), "trailing characters at line 1 column 3");
    assert_eq!(error::<Value>("01"), "invalid number at line 1 column 2");
    assert_eq!(error::<Value>("\"\\x\""), "invalid escape at line 1 column 3");
    assert_eq!(error::<Value>("\"\u{1}\""), "control character (\\u0000-\\u001F) found while parsing a string at line 1 column 2");
    assert_eq!(error::<Value>("\"\\ud800\""), "unexpected end of hex escape at line 1 column 8");
}

#[test]
fn text_that_is_not_utf_8_is_refused() {
    assert!(from_slice::<Value>(b"\"\xff\"").is_err());
}

#[test]
fn deep_texts_are_refused_and_do_not_run_out_of_stack() {
    let deep = "[".repeat(200);
    assert_eq!(error::<Value>(&deep), "recursion limit exceeded at line 1 column 128");
    let fine = format!("{}{}", "[".repeat(127), "]".repeat(127));
    assert!(from_str::<Value>(&fine).is_ok());
}

#[test]
fn objects_are_sorted_and_the_last_of_equal_keys_stays() {
    let value: Value = from_str(r#"{"b":1,"a":[true,null],"b":2}"#).unwrap();
    assert_eq!(value.to_string(), r#"{"a":[true,null],"b":2}"#);
    assert_eq!(value, json!({"a": [true, null], "b": 2}));
    assert_eq!(value["b"], 2);
    assert_eq!(value["zz"], Value::Null);
    assert_eq!(value.pointer("/a/0"), Some(&json!(true)));
}

#[test]
fn values_are_built_changed_and_read() {
    let mut value = json!({"list": [1, 2.5, "x"], "empty": {}});
    value["list"][0] = json!({"deep": -1});
    if let Some(list) = value["list"].as_array_mut() {
        list.push(json!(null));
    }
    assert_eq!(value.to_string(), r#"{"empty":{},"list":[{"deep":-1},2.5,"x",null]}"#);
    assert_eq!(value["list"][1].as_f64(), Some(2.5));
    assert_eq!(value["list"][0]["deep"].as_i64(), Some(-1));
    assert_eq!(value["list"][0]["deep"].as_u64(), None);
    assert_eq!(value["list"][2].as_str(), Some("x"));
    assert_eq!(value.as_object().map(|object| object.len()), Some(2));
}

#[test]
fn pretty_text_has_two_spaces_a_level() {
    let value = json!({"a": [1, {"b": []}], "c": {}});
    assert_eq!(
        to_string_pretty(&value).unwrap(),
        "{\n  \"a\": [\n    1,\n    {\n      \"b\": []\n    }\n  ],\n  \"c\": {}\n}"
    );
}

#[test]
fn the_standard_types_round_trip() {
    let map: BTreeMap<String, Vec<Option<(u8, char)>>> =
        [("k".to_owned(), vec![None, Some((7, 'é'))])].into_iter().collect();
    let text = to_string(&map).unwrap();
    assert_eq!(text, r#"{"k":[null,[7,"é"]]}"#);
    assert_eq!(from_str::<BTreeMap<String, Vec<Option<(u8, char)>>>>(&text).unwrap(), map);
    assert_eq!(to_vec(&[1u8, 2]).unwrap(), b"[1,2]");
    assert_eq!(to_value([1, 2]).unwrap(), json!([1, 2]));
    let keyed: BTreeMap<u32, bool> = from_str(r#"{"3":true}"#).unwrap();
    assert_eq!(to_string(&keyed).unwrap(), r#"{"3":true}"#);
}

#[test]
fn a_value_of_the_wrong_type_is_an_error() {
    assert!(error::<Vec<f64>>("[1,\"x\"]").starts_with("invalid type: string \"x\", expected f64"));
    assert!(error::<u8>("300").starts_with("invalid value: integer `300`, expected u8"));
    assert!(error::<[f64; 3]>("[1,2]").starts_with("invalid length 2, expected an array of length 3"));
    assert!(error::<bool>("null").starts_with("invalid type: null, expected a boolean"));
}
