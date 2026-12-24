//! A closure that returns an iterator which borrows from its argument, and passes it to `Option::map`
fn group(list: &[usize], first: usize) -> impl Iterator<Item = usize> + '_ {
    list.iter().copied().filter(move |x| *x >= first)
}
fn main() {
    let list = [1, 4, 2];
    let count = |face: &[usize]| {
        let copies = |&first: &usize| group(&list, first).filter(|x| face.contains(x));
        face.first().map(copies).is_some_and(|found| found.count() == face.len())
    };
    println!("{} {}", count(&[2, 4]), count(&[1, 3]));
}
