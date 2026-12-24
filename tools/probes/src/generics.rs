//! Const generics, associated types and constants, `impl Trait`, closures that are returned
use std::ops::{Add, Index, IndexMut, Mul};
#[derive(Clone, Copy, Debug, PartialEq)]
struct Matrix<const R: usize, const C: usize>([[f64; C]; R]);
impl<const R: usize, const C: usize, const K: usize> Mul<Matrix<C, K>> for Matrix<R, C> {
    type Output = Matrix<R, K>;
    fn mul(self, other: Matrix<C, K>) -> Matrix<R, K> {
        let mut out = Matrix([[0.0; K]; R]);
        for r in 0..R {
            for k in 0..K {
                out[(r, k)] = (0..C).map(|c| self[(r, c)] * other[(c, k)]).sum();
            }
        }
        out
    }
}
impl<const R: usize, const C: usize> Index<(usize, usize)> for Matrix<R, C> {
    type Output = f64;
    fn index(&self, (r, c): (usize, usize)) -> &f64 {
        &self.0[r][c]
    }
}
impl<const R: usize, const C: usize> IndexMut<(usize, usize)> for Matrix<R, C> {
    fn index_mut(&mut self, (r, c): (usize, usize)) -> &mut f64 {
        &mut self.0[r][c]
    }
}
trait Number: Copy + Add<Output = Self> + Mul<Output = Self> {
    const ZERO: Self;
    type Wide: From<Self> + std::fmt::Debug;
}
impl Number for f32 {
    const ZERO: f32 = 0.0;
    type Wide = f64;
}
impl Number for u8 {
    const ZERO: u8 = 0;
    type Wide = u32;
}
fn dot<T: Number, const N: usize>(a: [T; N], b: [T; N]) -> T::Wide {
    let sum = a.into_iter().zip(b).fold(T::ZERO, |sum, (x, y)| sum + x * y);
    T::Wide::from(sum)
}
fn above(limit: f64) -> impl Fn(&f64) -> bool + Clone {
    move |x| *x > limit
}
fn boxed(step: i32) -> Box<dyn FnMut() -> i32> {
    let mut at = 0;
    Box::new(move || {
        at += step;
        at
    })
}
fn main() {
    let a = Matrix([[1.0, 2.0], [3.0, 4.0]]);
    println!("{:?}", a * Matrix([[1.0], [0.5]]));
    println!("{:?} {:?}", dot([1.5f32, 2.0], [2.0, 4.0]), dot([1u8, 2, 3], [4, 5, 6]));
    println!("{:?}", [0.5, 1.5, 2.5].iter().filter(|x| above(1.0)(x)).count());
    let mut next = boxed(3);
    println!("{} {} {}", next(), next(), next());
}
