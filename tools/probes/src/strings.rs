//! Text: characters, splitting, parsing, formatting traits, `Cow` and byte strings
use std::borrow::Cow;
use std::fmt::Write;
use std::str::FromStr;
#[derive(Debug, PartialEq)]
struct Pair(i32, i32);
impl FromStr for Pair {
    type Err = String;
    fn from_str(s: &str) -> Result<Pair, String> {
        let (a, b) = s.split_once(',').ok_or("no comma")?;
        let read = |x: &str| x.trim().parse::<i32>().map_err(|e| e.to_string());
        Ok(Pair(read(a)?, read(b)?))
    }
}
fn clean(text: &str) -> Cow<'_, str> {
    if text.contains(' ') { Cow::Owned(text.replace(' ', "_")) } else { Cow::Borrowed(text) }
}
fn main() {
    println!("{:?} {:?} {:?}", "1, 2".parse::<Pair>(), "1;2".parse::<Pair>(), "1,x".parse::<Pair>());
    let text = "#10=CARTESIAN_POINT('',(1.E0,2.));\r\n#11 = é;";
    println!("{:?}", text.lines().collect::<Vec<_>>());
    println!("{:?} {:?}", text.find('('), text.rfind(|c: char| c.is_ascii_digit()));
    println!("{:?}", text.char_indices().filter(|(_, c)| !c.is_ascii()).collect::<Vec<_>>());
    println!("{:?}", text.split(|c| c == '=' || c == ',').map(str::trim).collect::<Vec<_>>());
    println!("{:?} {:?}", text.strip_prefix("#10"), text.trim_end_matches(';').len());
    println!("{} {}", clean("a b"), clean("ab"));
    let mut out = String::new();
    write!(out, "{:?} {}", "q\"\n", 'c'.to_ascii_uppercase()).unwrap();
    out.insert(0, '>');
    println!("{out} {:?} {:?}", out.as_bytes().first(), String::from_utf8_lossy(b"a\xffb"));
    println!("{:?} {:?}", "ß".to_uppercase(), "a-b_c".split(['-', '_']).rev().collect::<Vec<_>>().join("+"));
    println!("{:?}", "x1y22".bytes().filter(u8::is_ascii_digit).map(|b| b - b'0').collect::<Vec<_>>());
}
