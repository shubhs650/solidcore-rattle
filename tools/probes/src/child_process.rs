//! `std::process::Command`
fn main() {
    let output = std::process::Command::new("echo").arg("from a child").output().unwrap();
    print!("{}", String::from_utf8(output.stdout).unwrap());
}
