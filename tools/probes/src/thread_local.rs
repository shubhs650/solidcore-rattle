//! `thread_local!` with a `Cell`, a `RefCell`, a `const` start and a destructor
use std::cell::{Cell, RefCell};
struct Noisy;
impl Drop for Noisy {
    fn drop(&mut self) {
        println!("dropped");
    }
}
thread_local! {
    static COUNT: Cell<u32> = const { Cell::new(1) };
    static LIST: RefCell<Vec<u32>> = RefCell::new(vec![7]);
    static NOISY: RefCell<Option<Noisy>> = const { RefCell::new(None) };
}
fn main() {
    COUNT.with(|count| count.set(count.get() + 1));
    LIST.with_borrow_mut(|list| list.push(8));
    std::thread::spawn(|| {
        COUNT.set(COUNT.get() + 10);
        LIST.with_borrow(|list| println!("in the thread: {} {list:?}", COUNT.get()));
        NOISY.with(|noisy| *noisy.borrow_mut() = Some(Noisy));
    })
    .join()
    .unwrap();
    println!("outside: {} {:?}", COUNT.get(), LIST.take());
}
