//! `std::thread::scope`, atomics, a `Mutex`, a channel and `available_parallelism`
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, mpsc};
fn main() {
    let items: Vec<u64> = (0..1000).collect();
    let next = AtomicUsize::new(0);
    let sums = Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                let mut sum = 0;
                while let Some(item) = items.get(next.fetch_add(1, Ordering::Relaxed)) {
                    sum += item;
                }
                sums.lock().unwrap().push(sum);
            });
        }
    });
    println!("{}", sums.into_inner().unwrap().iter().sum::<u64>());
    let halves: Vec<u64> = std::thread::scope(|scope| {
        let handles: Vec<_> = items.chunks(500).map(|half| scope.spawn(move || half.iter().sum())).collect();
        handles.into_iter().map(|handle| handle.join().unwrap()).collect()
    });
    println!("{halves:?}");
    let (sender, receiver) = mpsc::channel();
    let sender2 = sender.clone();
    std::thread::spawn(move || sender.send(1).unwrap());
    std::thread::spawn(move || sender2.send(2).unwrap());
    println!("{}", receiver.iter().sum::<i32>());
    println!("{}", std::thread::available_parallelism().is_ok());
}
