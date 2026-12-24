//! `Box<dyn Error>`, `source`, `From` through `?`, and `Result` adaptors
use std::error::Error;
use std::fmt;
#[derive(Debug)]
enum Failure { Parse(std::num::ParseIntError), Range { value: i64, limit: i64 } }
impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Failure::Parse(_) => f.write_str("not a number"),
            Failure::Range { value, limit } => write!(f, "{value} is over {limit}"),
        }
    }
}
impl Error for Failure {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self { Failure::Parse(e) => Some(e), _ => None }
    }
}
impl From<std::num::ParseIntError> for Failure {
    fn from(e: std::num::ParseIntError) -> Self { Failure::Parse(e) }
}
fn read(text: &str) -> Result<i64, Failure> {
    let value = text.parse::<i64>()?;
    if value > 10 { return Err(Failure::Range { value, limit: 10 }); }
    Ok(value)
}
fn outer(text: &str) -> Result<i64, Box<dyn Error + Send + Sync>> {
    if text.is_empty() { return Err("empty".into()); }
    Ok(read(text).map_err(|e| e.to_string())?)
}
fn main() {
    println!("{:?} {:?}", read("5").ok(), read("11").map_err(|e| e.to_string()));
    let error = read("x").unwrap_err();
    println!("{error} / {:?}", error.source().map(ToString::to_string));
    println!("{:?} {}", outer("").map_err(|e| e.to_string()), outer("99").unwrap_err());
    let all: Result<Vec<i64>, Failure> = ["1", "2", "33"].iter().map(|t| read(t)).collect();
    println!("{:?}", all.map_err(|e| e.to_string()));
    let some: Option<Vec<u32>> = ["1", "2"].iter().map(|t| t.parse().ok()).collect();
    println!("{some:?} {:?}", Some(3).ok_or("none").and_then(|x: i32| x.checked_sub(4).ok_or("under")));
}
