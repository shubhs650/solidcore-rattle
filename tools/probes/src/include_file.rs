//! `include_str!`, `option_env!`, `file!`, `line!` and `module_path!`
const TEXT: &str = include_str!("include_file.rs");
fn main() {
    println!("{}", TEXT.lines().count());
    println!("{} {} {:?}", line!(), module_path!(), option_env!("NO_SUCH_NAME"));
    println!("{}", file!().ends_with("include_file.rs"));
}
