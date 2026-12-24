//! `BTreeMap`, `BTreeSet`, `HashMap`, `VecDeque`, `BinaryHeap` and their entry and range methods
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet, VecDeque};
fn main() {
    let mut map: BTreeMap<&str, Vec<u32>> = BTreeMap::new();
    map.entry("b").or_default().push(1);
    map.entry("a").or_insert_with(Vec::new).extend([2, 3]);
    map.entry("b").and_modify(|list| list.push(4)).or_default();
    println!("{map:?} {:?} {:?}", map.range("a".."b").count(), map.first_key_value());
    println!("{:?} {:?}", map.pop_last(), map.remove("zz"));
    let mut set: BTreeSet<(u32, u32)> = [(1, 2), (1, 1), (0, 9)].into();
    println!("{:?} {:?}", set.range((1, 0)..).cloned().collect::<Vec<_>>(), set.pop_first());
    set.retain(|pair| pair.1 > 1);
    println!("{set:?}");
    let mut hash: HashMap<String, u32> = HashMap::with_capacity(4);
    *hash.entry("x".to_owned()).or_insert(1) += 5;
    println!("{:?} {:?}", hash.get("x"), hash.contains_key("y"));
    let seen: HashSet<[u64; 2]> = [[1, 2], [1, 2], [3, 4]].into_iter().collect();
    println!("{}", seen.len());
    let mut queue: VecDeque<u32> = (0..5).collect();
    queue.rotate_left(2);
    queue.push_front(9);
    println!("{queue:?}");
    println!("{:?}", queue.make_contiguous());
    let mut heap: BinaryHeap<Reverse<(u32, &str)>> = [Reverse((3, "c")), Reverse((1, "a"))].into();
    heap.push(Reverse((2, "b")));
    println!("{:?} {:?}", heap.pop(), heap.into_sorted_vec());
}
