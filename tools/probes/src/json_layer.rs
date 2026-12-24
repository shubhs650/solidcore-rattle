//! A generic visitor-like trait with associated types, as the serialisation layer needs
trait Out: Sized { type Ok; type Error; type List: List<Ok = Self::Ok, Error = Self::Error>; fn number(self, x: f64) -> Result<Self::Ok, Self::Error>; fn list(self) -> Result<Self::List, Self::Error>; }
trait List { type Ok; type Error; fn item<T: ?Sized + Put>(&mut self, it: &T) -> Result<(), Self::Error>; fn end(self) -> Result<Self::Ok, Self::Error>; }
trait Put { fn put<O: Out>(&self, out: O) -> Result<O::Ok, O::Error>; }
impl Put for f64 { fn put<O: Out>(&self, out: O) -> Result<O::Ok, O::Error> { out.number(*self) } }
impl<T: Put> Put for Vec<T> { fn put<O: Out>(&self, out: O) -> Result<O::Ok, O::Error> { let mut list = out.list()?; for it in self { list.item(it)?; } list.end() } }
struct Text<'t>(&'t mut String);
struct Items<'t>(&'t mut String, bool);
impl<'t> Out for Text<'t> { type Ok = (); type Error = String; type List = Items<'t>;
    fn number(self, x: f64) -> Result<(), String> { if x.is_nan() { return Err("NaN".into()); } self.0.push_str(&x.to_string()); Ok(()) }
    fn list(self) -> Result<Items<'t>, String> { self.0.push('['); Ok(Items(self.0, true)) } }
impl List for Items<'_> { type Ok = (); type Error = String;
    fn item<T: ?Sized + Put>(&mut self, it: &T) -> Result<(), String> { if !self.1 { self.0.push(','); } self.1 = false; it.put(Text(self.0)) }
    fn end(self) -> Result<(), String> { self.0.push(']'); Ok(()) } }
fn main() {
    let mut text = String::new();
    println!("{:?} {text}", vec![vec![1.0, 2.5], vec![], vec![-3.0]].put(Text(&mut text)).is_ok());
    let mut text = String::new();
    println!("{:?}", vec![f64::NAN].put(Text(&mut text)));
}
