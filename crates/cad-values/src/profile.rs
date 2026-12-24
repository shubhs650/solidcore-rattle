// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Planar profiles as data: closed loops of lines, circular arcs, Béziers and conics, and
//! regions (an outer loop minus holes). Sketches produce them; a kernel evaluates them and
//! turns them into faces.
use std::f64::consts::TAU;

use serde::{Deserialize, Serialize};

use crate::vec::Vec2;

pub mod line_family;

/// One boundary segment in sketch coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seg2 {
    Line {
        a: Vec2,
        b: Vec2,
    },
    /// Arc from `start` angle sweeping `sweep` radians (positive = counter-clockwise).
    Arc {
        center: Vec2,
        radius: f64,
        start: f64,
        sweep: f64,
    },
    /// Cubic Bézier.
    Cubic {
        p0: Vec2,
        p1: Vec2,
        p2: Vec2,
        p3: Vec2,
    },
    /// Rational quadratic Bézier from `a` to `b` with control `apex` of weight `w` (end
    /// weights 1): exact conic arcs (ellipses, parabolas, hyperbolas).
    Conic {
        a: Vec2,
        apex: Vec2,
        b: Vec2,
        w: f64,
    },
    /// Bézier of degree `n` (4…[`MAX_BEZIER_DEGREE`]) over `p[0..=n]` (the rest unused): pieces of
    /// higher-degree splines.
    Bezier {
        n: u8,
        p: [Vec2; MAX_BEZIER_CTRL],
    },
}

impl ::serde::Serialize for Seg2 {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Seg2::Line { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Seg2", 3)?;
                __state.serialize_field("type", &"line")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Seg2::Arc { center, radius, start, sweep } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Seg2", 5)?;
                __state.serialize_field("type", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("sweep", sweep)?;
                __state.end()
            }
            Seg2::Cubic { p0, p1, p2, p3 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Seg2", 5)?;
                __state.serialize_field("type", &"cubic")?;
                __state.serialize_field("p0", p0)?;
                __state.serialize_field("p1", p1)?;
                __state.serialize_field("p2", p2)?;
                __state.serialize_field("p3", p3)?;
                __state.end()
            }
            Seg2::Conic { a, apex, b, w } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Seg2", 5)?;
                __state.serialize_field("type", &"conic")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("apex", apex)?;
                __state.serialize_field("b", b)?;
                __state.serialize_field("w", w)?;
                __state.end()
            }
            Seg2::Bezier { n, p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Seg2", 3)?;
                __state.serialize_field("type", &"bezier")?;
                __state.serialize_field("n", n)?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Seg2 {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["line", "arc", "cubic", "conic", "bezier"];
        let (__variant, __content) = ::serde::de::tagged(__content, "type", "internally tagged enum Seg2", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "line" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Seg2::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Seg2::Line {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start", "sweep"];
                let mut center = None;
                let mut radius = None;
                let mut start = None;
                let mut sweep = None;
                for __entry in ::serde::de::fields(__content, "struct variant Seg2::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "sweep" => ::serde::de::set(&mut sweep, "sweep", __value)?,
                        _ => {}
                    }
                }
                Ok(Seg2::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start: ::serde::de::required(start, "start")?,
                    sweep: ::serde::de::required(sweep, "sweep")?,
                })
            }
            "cubic" => {
                const __FIELDS: &[&str] = &["p0", "p1", "p2", "p3"];
                let mut p0 = None;
                let mut p1 = None;
                let mut p2 = None;
                let mut p3 = None;
                for __entry in ::serde::de::fields(__content, "struct variant Seg2::Cubic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p0" => ::serde::de::set(&mut p0, "p0", __value)?,
                        "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                        "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                        "p3" => ::serde::de::set(&mut p3, "p3", __value)?,
                        _ => {}
                    }
                }
                Ok(Seg2::Cubic {
                    p0: ::serde::de::required(p0, "p0")?,
                    p1: ::serde::de::required(p1, "p1")?,
                    p2: ::serde::de::required(p2, "p2")?,
                    p3: ::serde::de::required(p3, "p3")?,
                })
            }
            "conic" => {
                const __FIELDS: &[&str] = &["a", "apex", "b", "w"];
                let mut a = None;
                let mut apex = None;
                let mut b = None;
                let mut w = None;
                for __entry in ::serde::de::fields(__content, "struct variant Seg2::Conic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "apex" => ::serde::de::set(&mut apex, "apex", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        "w" => ::serde::de::set(&mut w, "w", __value)?,
                        _ => {}
                    }
                }
                Ok(Seg2::Conic {
                    a: ::serde::de::required(a, "a")?,
                    apex: ::serde::de::required(apex, "apex")?,
                    b: ::serde::de::required(b, "b")?,
                    w: ::serde::de::required(w, "w")?,
                })
            }
            "bezier" => {
                const __FIELDS: &[&str] = &["n", "p"];
                let mut n = None;
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Seg2::Bezier", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Seg2::Bezier {
                    n: ::serde::de::required(n, "n")?,
                    p: ::serde::de::required(p, "p")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Highest degree of [`Seg2::Bezier`]: a degree-9 piece is the single Bézier a G4 blend curve
/// (`sketch.blend_curve` with `continuity: "g4"`) is made of.
pub const MAX_BEZIER_DEGREE: usize = 9;

/// Control points a [`Seg2::Bezier`] carries: its highest degree plus one (the unused tail is
/// zero).
pub const MAX_BEZIER_CTRL: usize = MAX_BEZIER_DEGREE + 1;

/// A closed loop of segments, each starting where the previous one ends.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loop2 {
    pub segs: Vec<Seg2>,
}

impl ::serde::Serialize for Loop2 {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Loop2", 1)?;
        __state.serialize_field("segs", &self.segs)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Loop2 {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["segs"];
        let mut segs = None;
        for __entry in ::serde::de::fields(__content, "struct Loop2", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "segs" => ::serde::de::set(&mut segs, "segs", __value)?,
                _ => {}
            }
        }
        Ok(Loop2 {
            segs: ::serde::de::required(segs, "segs")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["segs"]))
    }
}

impl Loop2 {
    /// Full circle as one arc from angle 0 (counter-clockwise): one closed curve, so a solid
    /// swept from it has one wall, and an edge round it is one edge.
    pub fn circle(center: Vec2, radius: f64) -> Loop2 {
        Loop2::circle_from(center, radius, 0.0)
    }
    /// Full circle as one arc starting (and ending) at angle `start`, counter-clockwise.
    pub fn circle_from(center: Vec2, radius: f64, start: f64) -> Loop2 {
        Loop2 {
            segs: vec![Seg2::Arc {
                center,
                radius,
                start,
                sweep: TAU,
            }],
        }
    }
    pub fn polygon(pts: &[Vec2]) -> Loop2 {
        let n = pts.len();
        Loop2 {
            segs: (0..n)
                .filter_map(|i| {
                    Some(Seg2::Line {
                        a: *pts.get(i)?,
                        b: *pts.get((i + 1) % n)?,
                    })
                })
                .collect(),
        }
    }
}

/// A planar region: outer loop (counter-clockwise) minus holes (clockwise).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region2 {
    pub outer: Loop2,
    pub holes: Vec<Loop2>,
}

impl ::serde::Serialize for Region2 {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Region2", 2)?;
        __state.serialize_field("outer", &self.outer)?;
        __state.serialize_field("holes", &self.holes)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Region2 {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["outer", "holes"];
        let mut outer = None;
        let mut holes = None;
        for __entry in ::serde::de::fields(__content, "struct Region2", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "outer" => ::serde::de::set(&mut outer, "outer", __value)?,
                "holes" => ::serde::de::set(&mut holes, "holes", __value)?,
                _ => {}
            }
        }
        Ok(Region2 {
            outer: ::serde::de::required(outer, "outer")?,
            holes: ::serde::de::required(holes, "holes")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["outer", "holes"]))
    }
}

impl Region2 {
    /// The outer loop, then the holes.
    pub fn loops(&self) -> impl Iterator<Item = &Loop2> + Clone {
        std::iter::once(&self.outer).chain(&self.holes)
    }
}
