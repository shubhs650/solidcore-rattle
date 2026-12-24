//! The order of equal elements after `sort_by_key`, `sort_unstable_by_key` and `select_nth_unstable_by_key`
fn order(list: &[(u32, usize)]) -> u64 {
    list.iter().fold(0, |hash: u64, it| hash.wrapping_mul(31).wrapping_add(it.1 as u64))
}
fn main() {
    for size in [5usize, 20, 21, 50, 300, 5000] {
        let list: Vec<(u32, usize)> = (0..size).map(|i| ((i * 7919 % 13) as u32, i)).collect();
        let mut stable = list.clone();
        stable.sort_by_key(|it| it.0);
        println!("stable {size} {:x}", order(&stable));
        let mut unstable = list.clone();
        unstable.sort_unstable_by_key(|it| it.0);
        println!("unstable {size} {:x}", order(&unstable));
        let mut selected = list;
        selected.select_nth_unstable_by_key(size / 2, |it| it.0);
        println!("select {size} {:x}", order(&selected));
    }
}
