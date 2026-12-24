//! `let else`, `if let` chains, slices and bindings in patterns, labelled blocks, `?` on options
#[derive(Debug, Clone)]
enum Curve { Line { from: [f64; 2], to: [f64; 2] }, Arc(f64), Many(Vec<Curve>) }
fn size(curve: &Curve) -> Option<f64> {
    Some(match curve {
        Curve::Line { from: [x0, y0], to: [x1, y1] } => (x1 - x0).hypot(y1 - y0),
        Curve::Arc(r @ (0.0..=1.0)) => *r,
        Curve::Arc(r) if *r < 0.0 => return None,
        Curve::Arc(_) => 9.0,
        Curve::Many(list) => match list.as_slice() {
            [] => 0.0,
            [only] => size(only)?,
            [first, .., last] => size(first)? + size(last)?,
        },
    })
}
fn main() {
    let line = Curve::Line { from: [0.0, 0.0], to: [3.0, 4.0] };
    println!("{:?} {:?}", size(&line), size(&Curve::Arc(-1.0)));
    println!("{:?}", size(&Curve::Many(vec![line.clone(), Curve::Arc(5.0), Curve::Arc(0.5)])));
    let Curve::Line { to, .. } = &line else { return };
    if let [x, y] = to && *x > 1.0 && let Some(z) = Some(y * 2.0) {
        println!("{z}");
    }
    let found = 'search: {
        for i in 0..10 {
            for j in 0..10 {
                if i * j == 42 { break 'search Some((i, j)); }
            }
        }
        None
    };
    println!("{found:?}");
    let (a, b);
    (a, [b, _]) = (1, [2, 3]);
    println!("{a} {b} {}", if let 1 | 2 = a { "low" } else { "high" });
}
