// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The examples in the crate's documentation, which Rattle doesn't run by itself.

#[test]
fn threads_catalogue_line_16() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    mod solidcore { pub use solidcore_kernel::SolidError; pub use solidcore_threads::threads; } // the facade's paths
    use solidcore::threads::catalogue::{self, Item, Unit};
    use solidcore::threads::ThreadFailure;
    use solidcore::SolidError;
    let t = catalogue::find("M8x1.25")?; // any spelling the family accepts; the catalogue writes M8
    assert_eq!(t.item(), Item::IsoMetricCoarse);
    assert_eq!(t.dimensions()?.pitch, 1.25);
    let class = t.classes().into_iter().find(|c| c.name() == "6g");
    let class = class.ok_or_else(|| SolidError::new("example", ThreadFailure::NotFound { what: "class" }))?;
    assert_eq!(t.limits(class)?.limits.major_max, Some(7.972));
    assert_eq!(t.tap_drill()?.first().map(|d| d.diameter_mm), Some(6.8));
    let u = catalogue::find("1/4-20 UNC")?;
    assert_eq!(u.unit(), Unit::Inch);
    assert_eq!(u.dimensions()?.tpi, Some(20.0));
    Ok::<(), solidcore::SolidError>(())
    }
    example().unwrap();
}

#[test]
fn threads_line_25() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    mod solidcore { pub use solidcore_kernel::SolidError; pub use solidcore_threads::threads; } // the facade's paths
    use solidcore::threads::catalogue::{self, Item, Pitch, Unit};
    use solidcore::threads::ThreadFailure;
    use solidcore::SolidError;
    // A class of a catalogue thread by its name, or the failure that says the thread has no such class.
    let class = |t: catalogue::Thread, name: &str| {
        let found = t.classes().into_iter().find(|c| c.name() == name);
        found.ok_or_else(|| SolidError::new("example", ThreadFailure::NotFound { what: "class" }))
    };
    // A metric thread by any usual spelling; the catalogue lists it as M8.
    let m = catalogue::find("M8x1.25")?;
    assert_eq!((m.item(), m.unit()), (Item::IsoMetricCoarse, Unit::Millimetre));
    assert_eq!(m.form().included_angle(), Some(60.0));
    let l = m.limits(class(m, "6g")?)?;
    assert_eq!((l.limits.major_max, l.limits.pitch_min), (Some(7.972), Some(7.042)));
    assert_eq!(m.tap_drill()?.first().map(|d| d.diameter_mm), Some(6.8)); // ISO 2306
    // An inch thread, and the same thread by its item and numbers.
    let u = catalogue::find("1/4-20 UNC")?;
    assert_eq!(Item::Unc.find(0.25, Pitch::Tpi(20.0))?, u);
    assert_eq!(u.dimensions()?.pitch, 0.05);
    let l = u.limits(class(u, "2B")?)?;
    assert_eq!((l.limits.minor_min, l.limits_mm.minor_min), (Some(0.196), Some(4.9784)));
    let drills = u.tap_drill()?; // ISO 2306's 5.1 mm and the handbook's inch drills
    assert!(drills.iter().any(|d| d.drill.as_ref().and_then(|x| x.fraction.as_deref()) == Some("13/64")));
    // The items and their threads.
    assert_eq!(catalogue::all().len(), 2204);
    assert_eq!(Item::Unc.threads().len(), 33);
    Ok::<(), solidcore::SolidError>(())
    }
    example().unwrap();
}

#[test]
fn threads_line_107() {
    fn example() -> ::std::result::Result<(), impl ::std::fmt::Debug> {
    mod solidcore { pub use solidcore_kernel::SolidError; pub use solidcore_threads::threads; } // the facade's paths
    use solidcore::threads::unified::{self, Class, Options, Series};
    let t = unified::find(0.25, 20.0)?; // a thread of a series, by diameter (inches) and threads per inch
    assert_eq!(t.designation(), "1/4-20 UNC");
    assert_eq!(unified::Thread::from_designation("1-1/8-7 UNC")?.designation(), "1 1/8-7 UNC");
    let l = t.limits(Class::A2)?; // as the federal handbook's table 2.21 prints it
    assert_eq!(l.limits.pitch_max, Some(0.2164));
    assert_eq!(l.limits.to_mm_as_written()?.pitch_max, Some(5.4966));
    // a special thread in no series, by the same construction
    let s = unified::limits(0.3, 30.0, Series::Uns, Class::B2, Options::default())?;
    assert!(s.limits.minor_min < s.limits.minor_max);
    Ok::<(), solidcore::SolidError>(())
    }
    example().unwrap();
}
