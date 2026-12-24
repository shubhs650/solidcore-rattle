//! Slices and iterators: sorting, searching, windows, chunks, splitting, and iterator adaptors
fn main() {
    let mut list = vec![5.0, -0.0, 3.5, 0.0, f64::NEG_INFINITY];
    list.sort_by(f64::total_cmp);
    println!("{list:?} {:?}", list.binary_search_by(|x| x.total_cmp(&3.5)));
    let mut pairs = vec![(2, 'a'), (1, 'b'), (2, 'c'), (1, 'd')];
    pairs.sort_by_key(|pair| pair.0);
    println!("{pairs:?}");
    pairs.sort_unstable_by(|a, b| b.cmp(a));
    pairs.dedup_by_key(|pair| pair.0);
    println!("{pairs:?} {:?}", pairs.partition_point(|pair| pair.0 > 1));
    let numbers: Vec<i32> = (1..=10).collect();
    println!("{:?}", numbers.windows(3).map(|w| w.iter().sum::<i32>()).collect::<Vec<_>>());
    println!("{:?} {:?}", numbers.chunks(4).collect::<Vec<_>>(), numbers.chunks_exact(4).remainder());
    println!("{:?} {:?}", numbers.split_at(3), numbers.split_first());
    println!("{:?}", numbers.iter().rev().step_by(3).copied().collect::<Vec<_>>());
    println!("{:?}", numbers.iter().zip(numbers.iter().skip(1)).map(|(a, b)| a * b).max());
    println!("{:?}", numbers.iter().try_fold(0i32, |sum, x| sum.checked_add(*x)));
    println!("{:?}", numbers.iter().scan(0, |sum, x| { *sum += x; Some(*sum) }).take_while(|x| *x < 30).collect::<Vec<_>>());
    println!("{:?}", numbers.iter().partition::<Vec<i32>, _>(|x| **x % 2 == 0));
    println!("{:?}", numbers.iter().min_by(|a, b| (*a % 4).cmp(&(*b % 4))));
    println!("{:?}", numbers.iter().flat_map(|x| std::iter::repeat_n(*x, (*x % 3) as usize)).collect::<Vec<_>>());
    println!("{:?}", numbers.array_windows::<2>().filter(|[a, b]| a + b > 15).count());
    println!("{:?}", numbers.rchunks(4).next());
    println!("{:?}", numbers.split(|x| x % 4 == 0).map(<[i32]>::len).collect::<Vec<_>>());
    let mut grid = [[0u8; 3]; 2];
    grid[1][2] = 7;
    let [first, second] = &mut grid;
    std::mem::swap(first, second);
    println!("{grid:?} {:?}", grid.as_flattened());
    println!("{:?}", numbers.iter().sum::<i32>() as f64 / 4.0);
    println!("{:?}", std::iter::successors(Some(1u32), |x| x.checked_mul(10)).last());
}
