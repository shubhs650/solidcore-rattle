//! `Rc`, `Weak`, `RefCell`, `Arc`, `RwLock`, `Condvar` and `Cow` on a slice
use std::cell::{OnceCell, RefCell};
use std::rc::{Rc, Weak};
use std::sync::{Arc, Condvar, Mutex, RwLock};
struct Node { name: u32, parent: RefCell<Weak<Node>>, children: RefCell<Vec<Rc<Node>>>, depth: OnceCell<u32> }
fn main() {
    let node = |name| Rc::new(Node { name, parent: RefCell::default(), children: RefCell::default(), depth: OnceCell::new() });
    let (root, leaf) = (node(1), node(2));
    *leaf.parent.borrow_mut() = Rc::downgrade(&root);
    root.children.borrow_mut().push(Rc::clone(&leaf));
    println!("{:?} {}", leaf.parent.borrow().upgrade().map(|p| p.name), Rc::strong_count(&leaf));
    println!("{} {:?}", leaf.depth.get_or_init(|| 4), leaf.depth.set(5));
    println!("{}", root.children.try_borrow_mut().is_ok());
    let mut shared = Arc::new(vec![1, 2]);
    Arc::make_mut(&mut shared).push(3);
    println!("{shared:?} {}", Arc::ptr_eq(&shared, &Arc::clone(&shared)));
    let lock = RwLock::new(5);
    { *lock.write().unwrap() += 1; }
    println!("{}", *lock.read().unwrap());
    let pair = Arc::new((Mutex::new(false), Condvar::new()));
    let other = Arc::clone(&pair);
    let thread = std::thread::spawn(move || { *other.0.lock().unwrap() = true; other.1.notify_one(); });
    let mut ready = pair.0.lock().unwrap();
    while !*ready { ready = pair.1.wait(ready).unwrap(); }
    thread.join().unwrap();
    println!("ready");
}
