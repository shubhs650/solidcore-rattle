//! Formatting: widths, precisions, `{:#?}` of nested values, `{:e}` and padding by variables
#[derive(Debug, Clone, Default)]
struct Point { x: f64, tags: Vec<&'static str>, inner: Option<(u8, char)> }
fn main() {
    let p = Point { x: -0.0, tags: vec!["a", "b\n"], inner: Some((1, '\'')) };
    println!("{p:?}\n{p:#?}");
    println!("[{:8.3}] [{:<8.3}] [{:^+8.1}] [{:08.2}] [{:.0}]", 3.14159, 2.0, 1.25, -1.5, 2.5);
    println!("[{:>w$.p$}] [{:*^9}] [{:#010b}] [{:#?}]", 1.23456, "mid", 5, (1, "x"), w = 10, p = 2);
    println!("{:e} {:E} {:.2e} {:?} {:?}", 0.00012, 1e21, 123456.0, 1e16, 1e15);
    println!("{:?} {:?} {} {}", 1e-7, 0.1 + 0.2, 1e21, f64::MIN_POSITIVE);
    println!("{:5}|{:<5}|{:?}|{:?}", true, 'c', "tab\t\u{7f}é", 'é');
}
