// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.extent2d`: axis-aligned 2D extents (parameter domains).
//!
//! Ported from upstream `source/SMLib/src/SmExtent2d.cpp`; checked against its golden.
//! Rust: `solidcore::geom::extent2d`.
//!
//! | op (`inputs.op`)      | Rust                                               | upstream |
//! |-----------------------|----------------------------------------------------|----------|
//! | `from_points`         | `Extent2d::from_points`                            | `SmExtent2d(min, max)` |
//! | `from_point`          | `Extent2d::from_point`                             | `SmExtent2d(p)` |
//! | `new`                 | `Extent2d::new`, `is_init`, `has_negative_area`    | `SmExtent2d()` |
//! | `from_extent3d`       | `Extent2d::from_extent3d`                          | `SmExtent2d(const SmExtent3d&)` |
//! | `add_points`          | `add_point`                                        | `AddPoint2d` |
//! | `set_min_max`         | `set_min_max`                                      | `SetMinMax(p, p)` |
//! | `set_min_max_coords`  | `set_min_max_coords`                               | `SetMinMax(x4)` |
//! | `queries`             | accessors, lengths, intervals, `is_*`, `boundary_types` | `Get*`, `*Length`, `Is*` |
//! | `evaluate`            | `evaluate`                                         | `Evaluate` |
//! | `union`               | `union`                                            | `Union` |
//! | `intersect`           | `intersect`                                        | `Intersect` |
//! | `compare`             | `are_disjoint`, `are_equal`, `is_contained_by`, `are_same`, `max_boundary_dist` | `AreDisjoint`, `AreEqual`, `IsContainedBy`, `operator==`, `GetMaxBoundaryDist2d` |
//! | `expand_relative`     | `expand_relative`                                  | `ExpandRelative` |
//! | `expand_absolute`     | `expand_absolute`                                  | `ExpandAbsolute(double)` |
//! | `expand_absolute_vec` | `expand_absolute_vec`                              | `ExpandAbsolute(SmVector2d)` |
//! | `transpose`           | `transpose`                                        | `Transpose` |
//! | `point_ops`           | `contains_point(_dist)`, `classify_point`, `is_point_on_boundary`, `point_boundaries`, `clamp_point`, `u/v_left_eval` | `ContainsPoint2d`, `ClassifyPoint2d`, `IsPoint2dOnBoundary`, `GetPoint2dBoundaries`, `ClampPoint2d`, `GetU/VLeftEval` |
//! | `contains_periodic`   | `contains_periodic_point`                          | `ContainsPeriodicPoint2d` |
//! | `inversion`           | `inversion`                                        | `Inversion` |
//! | `clip_line`           | `clip_line`                                        | `ClipLine2d` |
//! | `intersect_line`      | `intersect_with_infinite_line`                     | `IntersectWithInfiniteLine` |
//! | `map_to_domain`       | `point_map_to_domain`                              | `Point2dMapToDomain` |
//! | `intervals`           | `u/v_interval`, `set_u/v_interval`                 | `GetU/VInterval`, `SetU/VInterval` |
//! | `scaled_zero`         | `ScaledZero for Extent2d`                          | `SmTol::GetScaledZero(const SmExtent2d&)` |
//! | `scale`               | `scale`                                            | `Scale` |
//!
//! Upstream statuses are compared as the int `status` (0 = `SM_SUCCESS`, else the
//! `SM_ERR_*` value; Rust `InvalidInput` is 1007). Every run has at least
//! [`MIN_GENERATED`] generated cases, plus the `scale` cases of `scale_cases`
//! (named edge cases and [`SCALE_GENERATED`] generated ones, kept apart from the main
//! generator so its cases keep their inputs).

use serde_json::Value;

use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent2d::Extent2d;
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::tol::ScaledZero;
use solidcore::geom::vector2d::{Point2, Vec2};
use solidcore::math::{EFF_ZERO, INFINITE_PARAMETER, INFINITE_PARAMETER_SQRT};
use solidcore::SolidError;

use crate::case::{CaseContext, CaseSource};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// Generated `scale` cases per run (`scale_gen<i>`, own seeds).
pub const SCALE_GENERATED: usize = 400;

/// `geom.extent2d` runner.
pub struct Runner;

type P2 = [f64; 2];
type E4 = [f64; 4];

#[derive(Debug, Clone)]
enum Inputs {
    FromPoints {
        a: P2,
        b: P2,
    },
    FromPoint {
        p: P2,
    },
    New {},
    FromExtent3d {
        x: [f64; 6],
    },
    AddPoints {
        e: E4,
        pts: Vec<P2>,
    },
    SetMinMax {
        e: E4,
        min: P2,
        max: P2,
    },
    SetMinMaxCoords {
        e: E4,
        c: E4,
    },
    Queries {
        e: E4,
        tol: f64,
    },
    Evaluate {
        e: E4,
        n: P2,
    },
    Union {
        e: E4,
        f: E4,
    },
    Intersect {
        e: E4,
        f: E4,
    },
    Compare {
        e: E4,
        f: E4,
        tol: f64,
    },
    ExpandRelative {
        e: E4,
        factor: f64,
    },
    ExpandAbsolute {
        e: E4,
        amount: f64,
    },
    ExpandAbsoluteVec {
        e: E4,
        d: P2,
    },
    Transpose {
        e: E4,
    },
    PointOps {
        e: E4,
        p: P2,
        tol: f64,
        tol_v: Option<f64>,
    },
    ContainsPeriodic {
        e: E4,
        p: P2,
        u_period: f64,
        v_period: f64,
        tol: f64,
    },
    Inversion {
        e: E4,
        p: P2,
        tol: f64,
    },
    ClipLine {
        e: E4,
        p: P2,
        v: P2,
        t: f64,
    },
    IntersectLine {
        e: E4,
        p: P2,
        v: P2,
        tol_u: Option<f64>,
        tol_v: Option<f64>,
    },
    MapToDomain {
        e: E4,
        p: P2,
        f: E4,
        switch: bool,
    },
    Intervals {
        e: E4,
        u: P2,
        v: P2,
    },
    ScaledZero {
        e: E4,
    },
    Scale {
        e: E4,
        s: f64,
        s_v: Option<f64>,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::FromPoints { a, b } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"from_points")?;
                __state.serialize_field("a", a)?;
                __state.serialize_field("b", b)?;
                __state.end()
            }
            Inputs::FromPoint { p } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"from_point")?;
                __state.serialize_field("p", p)?;
                __state.end()
            }
            Inputs::New {} => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 1)?;
                __state.serialize_field("op", &"new")?;
                __state.end()
            }
            Inputs::FromExtent3d { x } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"from_extent3d")?;
                __state.serialize_field("x", x)?;
                __state.end()
            }
            Inputs::AddPoints { e, pts } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"add_points")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("pts", pts)?;
                __state.end()
            }
            Inputs::SetMinMax { e, min, max } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"set_min_max")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("min", min)?;
                __state.serialize_field("max", max)?;
                __state.end()
            }
            Inputs::SetMinMaxCoords { e, c } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"set_min_max_coords")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("c", c)?;
                __state.end()
            }
            Inputs::Queries { e, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"queries")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Evaluate { e, n } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"evaluate")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("n", n)?;
                __state.end()
            }
            Inputs::Union { e, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"union")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
                __state.end()
            }
            Inputs::Intersect { e, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"intersect")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
                __state.end()
            }
            Inputs::Compare { e, f, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"compare")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::ExpandRelative { e, factor } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"expand_relative")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("factor", factor)?;
                __state.end()
            }
            Inputs::ExpandAbsolute { e, amount } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"expand_absolute")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("amount", amount)?;
                __state.end()
            }
            Inputs::ExpandAbsoluteVec { e, d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"expand_absolute_vec")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("d", d)?;
                __state.end()
            }
            Inputs::Transpose { e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"transpose")?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            Inputs::PointOps { e, p, tol, tol_v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"point_ops")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("tol_v", tol_v)?;
                __state.end()
            }
            Inputs::ContainsPeriodic { e, p, u_period, v_period, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"contains_periodic")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("u_period", u_period)?;
                __state.serialize_field("v_period", v_period)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::Inversion { e, p, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"inversion")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::ClipLine { e, p, v, t } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"clip_line")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("t", t)?;
                __state.end()
            }
            Inputs::IntersectLine { e, p, v, tol_u, tol_v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"intersect_line")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.serialize_field("tol_u", tol_u)?;
                __state.serialize_field("tol_v", tol_v)?;
                __state.end()
            }
            Inputs::MapToDomain { e, p, f, switch } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"map_to_domain")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("switch", switch)?;
                __state.end()
            }
            Inputs::Intervals { e, u, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"intervals")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("u", u)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Inputs::ScaledZero { e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"scaled_zero")?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            Inputs::Scale { e, s, s_v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"scale")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("s", s)?;
                __state.serialize_field("s_v", s_v)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["from_points", "from_point", "new", "from_extent3d", "add_points", "set_min_max", "set_min_max_coords", "queries", "evaluate", "union", "intersect", "compare", "expand_relative", "expand_absolute", "expand_absolute_vec", "transpose", "point_ops", "contains_periodic", "inversion", "clip_line", "intersect_line", "map_to_domain", "intervals", "scaled_zero", "scale"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "from_points" => {
                const __FIELDS: &[&str] = &["a", "b"];
                let mut a = None;
                let mut b = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FromPoints", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "a" => ::serde::de::set(&mut a, "a", __value)?,
                        "b" => ::serde::de::set(&mut b, "b", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FromPoints {
                    a: ::serde::de::required(a, "a")?,
                    b: ::serde::de::required(b, "b")?,
                })
            }
            "from_point" => {
                const __FIELDS: &[&str] = &["p"];
                let mut p = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FromPoint", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FromPoint {
                    p: ::serde::de::required(p, "p")?,
                })
            }
            "new" => {
                const __FIELDS: &[&str] = &[];
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::New", __FIELDS)? {
                    __entry?;
                }
                Ok(Inputs::New {})
            }
            "from_extent3d" => {
                const __FIELDS: &[&str] = &["x"];
                let mut x = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::FromExtent3d", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::FromExtent3d {
                    x: ::serde::de::required(x, "x")?,
                })
            }
            "add_points" => {
                const __FIELDS: &[&str] = &["e", "pts"];
                let mut e = None;
                let mut pts = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::AddPoints", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::AddPoints {
                    e: ::serde::de::required(e, "e")?,
                    pts: ::serde::de::required(pts, "pts")?,
                })
            }
            "set_min_max" => {
                const __FIELDS: &[&str] = &["e", "min", "max"];
                let mut e = None;
                let mut min = None;
                let mut max = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SetMinMax", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "min" => ::serde::de::set(&mut min, "min", __value)?,
                        "max" => ::serde::de::set(&mut max, "max", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SetMinMax {
                    e: ::serde::de::required(e, "e")?,
                    min: ::serde::de::required(min, "min")?,
                    max: ::serde::de::required(max, "max")?,
                })
            }
            "set_min_max_coords" => {
                const __FIELDS: &[&str] = &["e", "c"];
                let mut e = None;
                let mut c = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SetMinMaxCoords", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "c" => ::serde::de::set(&mut c, "c", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SetMinMaxCoords {
                    e: ::serde::de::required(e, "e")?,
                    c: ::serde::de::required(c, "c")?,
                })
            }
            "queries" => {
                const __FIELDS: &[&str] = &["e", "tol"];
                let mut e = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Queries", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Queries {
                    e: ::serde::de::required(e, "e")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "evaluate" => {
                const __FIELDS: &[&str] = &["e", "n"];
                let mut e = None;
                let mut n = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Evaluate", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "n" => ::serde::de::set(&mut n, "n", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Evaluate {
                    e: ::serde::de::required(e, "e")?,
                    n: ::serde::de::required(n, "n")?,
                })
            }
            "union" => {
                const __FIELDS: &[&str] = &["e", "f"];
                let mut e = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Union", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Union {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
                })
            }
            "intersect" => {
                const __FIELDS: &[&str] = &["e", "f"];
                let mut e = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Intersect", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Intersect {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
                })
            }
            "compare" => {
                const __FIELDS: &[&str] = &["e", "f", "tol"];
                let mut e = None;
                let mut f = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Compare", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Compare {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "expand_relative" => {
                const __FIELDS: &[&str] = &["e", "factor"];
                let mut e = None;
                let mut factor = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ExpandRelative", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "factor" => ::serde::de::set(&mut factor, "factor", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ExpandRelative {
                    e: ::serde::de::required(e, "e")?,
                    factor: ::serde::de::required(factor, "factor")?,
                })
            }
            "expand_absolute" => {
                const __FIELDS: &[&str] = &["e", "amount"];
                let mut e = None;
                let mut amount = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ExpandAbsolute", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "amount" => ::serde::de::set(&mut amount, "amount", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ExpandAbsolute {
                    e: ::serde::de::required(e, "e")?,
                    amount: ::serde::de::required(amount, "amount")?,
                })
            }
            "expand_absolute_vec" => {
                const __FIELDS: &[&str] = &["e", "d"];
                let mut e = None;
                let mut d = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ExpandAbsoluteVec", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "d" => ::serde::de::set(&mut d, "d", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ExpandAbsoluteVec {
                    e: ::serde::de::required(e, "e")?,
                    d: ::serde::de::required(d, "d")?,
                })
            }
            "transpose" => {
                const __FIELDS: &[&str] = &["e"];
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Transpose", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Transpose {
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "point_ops" => {
                const __FIELDS: &[&str] = &["e", "p", "tol", "tol_v"];
                let mut e = None;
                let mut p = None;
                let mut tol = None;
                let mut tol_v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::PointOps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "tol_v" => ::serde::de::set(&mut tol_v, "tol_v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::PointOps {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    tol_v: ::serde::de::required(tol_v, "tol_v")?,
                })
            }
            "contains_periodic" => {
                const __FIELDS: &[&str] = &["e", "p", "u_period", "v_period", "tol"];
                let mut e = None;
                let mut p = None;
                let mut u_period = None;
                let mut v_period = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ContainsPeriodic", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "u_period" => ::serde::de::set(&mut u_period, "u_period", __value)?,
                        "v_period" => ::serde::de::set(&mut v_period, "v_period", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ContainsPeriodic {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    u_period: ::serde::de::required(u_period, "u_period")?,
                    v_period: ::serde::de::required(v_period, "v_period")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "inversion" => {
                const __FIELDS: &[&str] = &["e", "p", "tol"];
                let mut e = None;
                let mut p = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Inversion", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Inversion {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "clip_line" => {
                const __FIELDS: &[&str] = &["e", "p", "v", "t"];
                let mut e = None;
                let mut p = None;
                let mut v = None;
                let mut t = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ClipLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "t" => ::serde::de::set(&mut t, "t", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ClipLine {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                    t: ::serde::de::required(t, "t")?,
                })
            }
            "intersect_line" => {
                const __FIELDS: &[&str] = &["e", "p", "v", "tol_u", "tol_v"];
                let mut e = None;
                let mut p = None;
                let mut v = None;
                let mut tol_u = None;
                let mut tol_v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::IntersectLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        "tol_u" => ::serde::de::set(&mut tol_u, "tol_u", __value)?,
                        "tol_v" => ::serde::de::set(&mut tol_v, "tol_v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::IntersectLine {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                    tol_u: ::serde::de::required(tol_u, "tol_u")?,
                    tol_v: ::serde::de::required(tol_v, "tol_v")?,
                })
            }
            "map_to_domain" => {
                const __FIELDS: &[&str] = &["e", "p", "f", "switch"];
                let mut e = None;
                let mut p = None;
                let mut f = None;
                let mut switch = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::MapToDomain", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "switch" => ::serde::de::set(&mut switch, "switch", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::MapToDomain {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    f: ::serde::de::required(f, "f")?,
                    switch: ::serde::de::required(switch, "switch")?,
                })
            }
            "intervals" => {
                const __FIELDS: &[&str] = &["e", "u", "v"];
                let mut e = None;
                let mut u = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Intervals", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "u" => ::serde::de::set(&mut u, "u", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Intervals {
                    e: ::serde::de::required(e, "e")?,
                    u: ::serde::de::required(u, "u")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "scaled_zero" => {
                const __FIELDS: &[&str] = &["e"];
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ScaledZero", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ScaledZero {
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "scale" => {
                const __FIELDS: &[&str] = &["e", "s", "s_v"];
                let mut e = None;
                let mut s = None;
                let mut s_v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Scale", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "s" => ::serde::de::set(&mut s, "s", __value)?,
                        "s_v" => ::serde::de::set(&mut s_v, "s_v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Scale {
                    e: ::serde::de::required(e, "e")?,
                    s: ::serde::de::required(s, "s")?,
                    s_v: ::serde::de::required(s_v, "s_v")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// Kind of an output slot.
#[derive(Clone, Copy)]
enum K {
    /// Floats.
    F,
    /// Integers (status, flags, enum codes, bit sets).
    I,
}

/// Output layout per op: `(key, length, kind)`, filled in order from the flat
/// result; a result may stop early (status-only error results).
fn layout(i: &Inputs) -> &'static [(&'static str, usize, K)] {
    const EXT: &[(&str, usize, K)] = &[("extent", 4, K::F)];
    const ST_EXT: &[(&str, usize, K)] = &[("status", 1, K::I), ("extent", 4, K::F)];
    const ST_PT: &[(&str, usize, K)] = &[("status", 1, K::I), ("point", 2, K::F)];
    match i {
        Inputs::FromPoints { .. }
        | Inputs::FromPoint { .. }
        | Inputs::FromExtent3d { .. }
        | Inputs::AddPoints { .. }
        | Inputs::Union { .. }
        | Inputs::ExpandRelative { .. }
        | Inputs::ExpandAbsolute { .. }
        | Inputs::ExpandAbsoluteVec { .. }
        | Inputs::Transpose { .. }
        | Inputs::Scale { .. } => EXT,
        Inputs::New {} => &[("extent", 4, K::F), ("flags", 2, K::I)],
        Inputs::SetMinMax { .. } | Inputs::SetMinMaxCoords { .. } | Inputs::Intersect { .. } => {
            ST_EXT
        }
        Inputs::Queries { .. } => &[
            ("mid", 2, K::F),
            ("uv_min_max", 4, K::F),
            ("max_dimension", 1, K::F),
            ("size", 2, K::F),
            ("xy_length", 2, K::F),
            ("intervals", 4, K::F),
            ("init_negarea_degenerate_bounded", 4, K::I),
            ("boundary_types", 2, K::I),
            ("bounded", 1, K::I),
        ],
        Inputs::Evaluate { .. } => &[("point", 2, K::F)],
        Inputs::Compare { .. } => &[
            ("disjoint_equal_contained_same", 4, K::I),
            ("max_boundary_dist", 1, K::F),
        ],
        Inputs::PointOps { .. } => &[
            ("contains", 2, K::I),
            ("outside_dist", 1, K::F),
            ("classify", 2, K::I),
            ("on_boundary", 1, K::I),
            ("binormal", 2, K::F),
            ("on_boundary_bits", 2, K::I),
            ("clamp", 2, K::F),
            ("left_eval", 2, K::I),
        ],
        Inputs::ContainsPeriodic { .. } => &[
            ("contained", 1, K::I),
            ("periodic_point", 2, K::F),
            ("contained_again", 1, K::I),
        ],
        Inputs::Inversion { .. } | Inputs::MapToDomain { .. } => ST_PT,
        Inputs::ClipLine { .. } => &[("t", 1, K::F)],
        Inputs::IntersectLine { .. } => &[("status_found", 2, K::I), ("interval", 2, K::F)],
        Inputs::Intervals { .. } => &[
            ("intervals", 4, K::F),
            ("statuses", 2, K::I),
            ("extent", 4, K::F),
        ],
        Inputs::ScaledZero { .. } => &[("scaled_zero", 1, K::F)],
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

/// Splits a flat result into keyed outputs following [`layout`].
fn split(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut out = Output::new();
    let mut rest = flat;
    for &(key, n, kind) in layout(i) {
        if rest.is_empty() {
            break;
        }
        let Some((head, tail)) = rest.split_at_checked(n) else {
            return Err(harness(format!("result too short for `{key}`: {flat:?}")));
        };
        out = match kind {
            K::F => out.values(key, head.to_vec()),
            K::I => out.ints(key, head.iter().map(|&v| v as i64).collect::<Vec<_>>()),
        };
        rest = tail;
    }
    if !rest.is_empty() {
        return Err(harness(format!("result too long: {flat:?}")));
    }
    Ok(out)
}

fn ext4(e: &Extent2d) -> E4 {
    let (a, b) = (e.min(), e.max());
    [a.x, a.y, b.x, b.y]
}

fn pt(p: P2) -> Point2 {
    Vec2::new(p[0], p[1])
}

fn ext(e: E4) -> Extent2d {
    Extent2d::from_bounds(e[0], e[1], e[2], e[3])
}

fn b(v: bool) -> f64 {
    if v {
        1.0
    } else {
        0.0
    }
}

/// Status value of a Rust error (upstream `SmStatus`).
fn status_of(e: &SolidError) -> Result<f64, HarnessError> {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => Ok(1007.0),
        SolidError::Upstream { code, .. } => Ok(f64::from(*code)),
        e if solidcore::error::upstream_status(e).is_some() => {
            Ok(f64::from(solidcore::error::upstream_status(e).unwrap_or(-1)))
        }
        other => Err(harness(format!("unexpected rust error: {other}"))),
    }
}

fn status<T>(r: &solidcore::Result<T>) -> Result<f64, HarnessError> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) => status_of(e),
    }
}

fn rust_flat(i: &Inputs) -> Result<Vec<f64>, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    match i {
        Inputs::FromPoints { a, b } => o.extend(ext4(&Extent2d::from_points(pt(*a), pt(*b)))),
        Inputs::FromPoint { p } => o.extend(ext4(&Extent2d::from_point(pt(*p)))),
        Inputs::New {} => {
            let e = Extent2d::new();
            o.extend(ext4(&e));
            o.push(b(e.is_init()));
            o.push(b(e.has_negative_area()));
        }
        Inputs::FromExtent3d { x } => {
            let x3 = Extent3d::from_bounds(x[0], x[1], x[2], x[3], x[4], x[5]);
            o.extend(ext4(&Extent2d::from(x3)));
        }
        Inputs::AddPoints { e, pts } => {
            let mut x = ext(*e);
            for p in pts {
                x.add_point(pt(*p));
            }
            o.extend(ext4(&x));
        }
        Inputs::SetMinMax { e, min, max } => {
            let mut x = ext(*e);
            let r = x.set_min_max(pt(*min), pt(*max));
            o.push(status(&r)?);
            o.extend(ext4(&x));
        }
        Inputs::SetMinMaxCoords { e, c } => {
            let mut x = ext(*e);
            let r = x.set_min_max_coords(c[0], c[1], c[2], c[3]);
            o.push(status(&r)?);
            o.extend(ext4(&x));
        }
        Inputs::Queries { e, tol } => {
            let x = ext(*e);
            o.extend(x.mid().to_array());
            o.extend([x.u_min(), x.u_max(), x.v_min(), x.v_max()]);
            o.push(x.max_dimension());
            o.extend(x.size().to_array());
            o.extend([x.x_length(), x.y_length()]);
            for ivl in [x.u_interval(), x.v_interval()] {
                o.extend([ivl.min(), ivl.max()]);
            }
            o.extend([
                b(x.is_init()),
                b(x.has_negative_area()),
                b(x.is_degenerate(*tol)),
                b(x.is_bounded()),
            ]);
            o.extend(x.boundary_types().map(|t| f64::from(t.code())));
            o.push(b(x.is_bounded()));
        }
        Inputs::Evaluate { e, n } => o.extend(ext(*e).evaluate(n[0], n[1]).to_array()),
        Inputs::Union { e, f } => o.extend(ext4(&ext(*e).union(&ext(*f)))),
        Inputs::Intersect { e, f } => {
            let r = ext(*e).intersect(&ext(*f));
            o.push(status(&r)?);
            if let Ok(x) = r {
                o.extend(ext4(&x));
            }
        }
        Inputs::Compare { e, f, tol } => {
            let (x, y) = (ext(*e), ext(*f));
            o.extend([
                b(x.are_disjoint(&y, *tol)),
                b(x.are_equal(&y, *tol)),
                b(x.is_contained_by(&y, *tol)),
                b(x.are_same(&y)),
                x.max_boundary_dist(&y),
            ]);
        }
        Inputs::ExpandRelative { e, factor } => {
            o.extend(ext4(ext(*e).expand_relative(*factor)));
        }
        Inputs::ExpandAbsolute { e, amount } => {
            o.extend(ext4(ext(*e).expand_absolute(*amount)));
        }
        Inputs::ExpandAbsoluteVec { e, d } => {
            o.extend(ext4(ext(*e).expand_absolute_vec(pt(*d))));
        }
        Inputs::Transpose { e } => {
            let mut x = ext(*e);
            x.transpose();
            o.extend(ext4(&x));
        }
        Inputs::PointOps { e, p, tol, tol_v } => {
            let (x, q) = (ext(*e), pt(*p));
            let (inside, dist) = x.contains_point_dist(q, *tol);
            o.extend([b(x.contains_point(q, *tol)), b(inside), dist]);
            let (cu, cv) = x.classify_point(q, *tol, *tol_v);
            o.extend([f64::from(cu.code()), f64::from(cv.code())]);
            let (on, bn) = x.is_point_on_boundary(q, *tol);
            o.push(b(on));
            o.extend(bn.to_array());
            o.push(b(on));
            o.push(f64::from(x.point_boundaries(q, *tol)));
            o.extend(x.clamp_point(q).to_array());
            o.extend([b(x.u_left_eval(q.x)), b(x.v_left_eval(q.y))]);
        }
        Inputs::ContainsPeriodic {
            e,
            p,
            u_period,
            v_period,
            tol,
        } => {
            let (c, per) = ext(*e).contains_periodic_point(pt(*p), *u_period, *v_period, *tol);
            o.push(b(c));
            o.extend(per.to_array());
            o.push(b(c));
        }
        Inputs::Inversion { e, p, tol } => {
            let r = ext(*e).inversion(pt(*p), *tol);
            o.push(status(&r)?);
            if let Ok(q) = r {
                o.extend(q.to_array());
            }
        }
        Inputs::ClipLine { e, p, v, t } => o.push(ext(*e).clip_line(pt(*p), pt(*v), *t)),
        Inputs::IntersectLine {
            e,
            p,
            v,
            tol_u,
            tol_v,
        } => {
            let r = ext(*e).intersect_with_infinite_line(pt(*p), pt(*v), *tol_u, *tol_v);
            o.push(0.0);
            o.push(b(r.is_some()));
            if let Some(ivl) = r {
                o.extend([ivl.min(), ivl.max()]);
            }
        }
        Inputs::MapToDomain { e, p, f, switch } => {
            let r = ext(*e).point_map_to_domain(pt(*p), &ext(*f), *switch);
            o.push(status(&r)?);
            if let Ok(q) = r {
                o.extend(q.to_array());
            }
        }
        Inputs::Intervals { e, u, v } => {
            let mut x = ext(*e);
            for ivl in [x.u_interval(), x.v_interval()] {
                o.extend([ivl.min(), ivl.max()]);
            }
            x.set_u_interval(&Extent1d::from_min_max(u[0], u[1]));
            x.set_v_interval(&Extent1d::from_min_max(v[0], v[1]));
            o.extend([0.0, 0.0]);
            o.extend(ext4(&x));
        }
        Inputs::ScaledZero { e } => o.push(ext(*e).scaled_zero()),
        Inputs::Scale { e, s, s_v } => {
            let mut x = ext(*e);
            x.scale(*s, *s_v);
            o.extend(ext4(&x));
        }
    }
    Ok(o)
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    split(i, &rust_flat(i)?)
}

// ---- generator -------------------------------------------------------------------

/// A coordinate: mostly ordinary, sometimes integral (exact ties), huge, tiny, or
/// one of upstream's sentinel values.
fn coord(rng: &mut Rng, scale: f64) -> f64 {
    let r = rng.unit();
    if r < 0.6 {
        rng.uniform(-scale, scale)
    } else if r < 0.85 {
        rng.range_i64(-4, 4) as f64
    } else if r < 0.92 {
        rng.uniform(-1e-9, 1e-9)
    } else {
        *rng.choose(&[0.0, -0.0, 1e6, -1e6, 1e15, -1e15])
            .unwrap_or(&0.0)
    }
}

fn point(rng: &mut Rng, scale: f64) -> P2 {
    [coord(rng, scale), coord(rng, scale)]
}

const SENTINELS: [f64; 4] = [
    INFINITE_PARAMETER,
    -INFINITE_PARAMETER,
    INFINITE_PARAMETER_SQRT,
    -INFINITE_PARAMETER_SQRT,
];

/// An extent: usually ordered, sometimes inverted, point sized, line shaped,
/// `Init`, or with unbounded ends.
fn extent(rng: &mut Rng, scale: f64) -> E4 {
    let r = rng.unit();
    if r < 0.04 {
        return ext4(&Extent2d::new());
    }
    let a = point(rng, scale);
    if r < 0.1 {
        return join(a, a);
    }
    let (mut lo, mut hi) = (a, point(rng, scale));
    if r < 0.9 {
        for (l, h) in lo.iter_mut().zip(hi.iter_mut()) {
            if *l > *h {
                core::mem::swap(l, h);
            }
        }
    }
    if rng.chance(0.08) {
        let k = rng.below(2) as usize;
        if let (Some(l), Some(h)) = (lo.get(k).copied(), hi.get_mut(k)) {
            *h = l;
        }
    }
    if rng.chance(0.15) {
        for (l, h) in lo.iter_mut().zip(hi.iter_mut()) {
            if rng.chance(0.4) {
                *l = -INFINITE_PARAMETER;
            }
            if rng.chance(0.4) {
                *h = INFINITE_PARAMETER;
            }
        }
        if rng.chance(0.15) {
            let k = rng.below(4) as usize;
            let v = *rng.choose(&SENTINELS).unwrap_or(&INFINITE_PARAMETER);
            if let Some(c) = lo.iter_mut().chain(hi.iter_mut()).nth(k) {
                *c = v;
            }
        }
    }
    join(lo, hi)
}

fn join(lo: P2, hi: P2) -> E4 {
    [lo[0], lo[1], hi[0], hi[1]]
}

const OFFSETS: [f64; 7] = [1e-13, 1e-12, 2e-12, 1e-10, 1e-6, 1e-3, 0.5];

/// A point related to `e`: a corner, a side point, slightly off a side, or random.
fn point_near(rng: &mut Rng, e: &E4, scale: f64) -> P2 {
    if rng.chance(0.25) {
        return point(rng, scale);
    }
    let lo = [e[0], e[1]];
    let hi = [e[2], e[3]];
    let mut p = [0.0; 2];
    for ((c, l), h) in p.iter_mut().zip(lo).zip(hi) {
        *c = match rng.below(6) {
            0 => l,
            1 => h,
            2 | 3 => l + rng.uniform(0.0, 1.0) * (h - l),
            4 => l - *rng.choose(&OFFSETS).unwrap_or(&0.0) * rng.uniform(-1.0, 1.0),
            _ => h + *rng.choose(&OFFSETS).unwrap_or(&0.0) * rng.uniform(-1.0, 1.0),
        };
    }
    p
}

fn tol(rng: &mut Rng) -> f64 {
    *rng.choose(&[
        0.0, 0.0, EFF_ZERO, 1e-12, 1e-9, 1e-6, 1.2e-8, 0.01, 0.2, 0.5, -1e-6,
    ])
    .unwrap_or(&0.0)
}

fn direction(rng: &mut Rng) -> P2 {
    let mut v = [0.0; 2];
    for c in &mut v {
        *c = match rng.below(6) {
            0 => 0.0,
            1 => rng.uniform(-1e-12, 1e-12),
            2 => *rng.choose(&[1.0, -1.0, 2e-12, -2e-12]).unwrap_or(&1.0),
            _ => rng.uniform(-3.0, 3.0),
        };
    }
    if rng.chance(0.03) {
        v = [0.0; 2];
    }
    v
}

/// A normalised coordinate for `Evaluate`.
fn norm(rng: &mut Rng) -> f64 {
    if rng.chance(0.3) {
        rng.unit()
    } else {
        *rng.choose(&[0.0, 1.0, 0.5, 0.25, 1.0 / 3.0, 0.1, 0.9])
            .unwrap_or(&0.0)
    }
}

/// A period for `ContainsPeriodicPoint2d`: often 0 (not periodic) or the interval
/// length (closed), sometimes larger.
///
/// Upstream `SmExtent1d::PeriodicWrap` steps one period at a time, so a period that
/// is tiny relative to the point's distance from the interval would loop for ages
/// (or forever); such periods (and non-positive ones) become 0.
fn period(rng: &mut Rng, len: f64, dist: f64) -> f64 {
    let p = match rng.below(5) {
        0 | 1 => 0.0,
        2 => len,
        3 => len * rng.uniform(1.0, 3.0),
        _ => *rng
            .choose(&[360.0, core::f64::consts::TAU, 1.0, 4.0])
            .unwrap_or(&1.0),
    };
    if p > 1e-6 && dist.abs() / p < 1e4 {
        p
    } else {
        0.0
    }
}

fn gen_inputs(rng: &mut Rng) -> Inputs {
    let scale = *rng.choose(&[1.0, 10.0, 1e-3, 1e4]).unwrap_or(&1.0);
    let e = extent(rng, scale);
    match rng.below(26) {
        0 => Inputs::FromPoints {
            a: point(rng, scale),
            b: point(rng, scale),
        },
        1 => Inputs::FromPoint {
            p: point(rng, scale),
        },
        2 => Inputs::FromExtent3d {
            x: [e[0], e[1], coord(rng, scale), e[2], e[3], coord(rng, scale)],
        },
        3 => {
            let n = rng.below(6) as usize;
            let pts = (0..n).map(|_| point_near(rng, &e, scale)).collect();
            Inputs::AddPoints { e, pts }
        }
        4 => Inputs::SetMinMax {
            e,
            min: point(rng, scale),
            max: point(rng, scale),
        },
        5 => {
            let c = extent(rng, scale);
            Inputs::SetMinMaxCoords { e, c }
        }
        6 => Inputs::Queries { e, tol: tol(rng) },
        7 => Inputs::Evaluate {
            e,
            n: [norm(rng), norm(rng)],
        },
        8 => Inputs::Union {
            e,
            f: extent(rng, scale),
        },
        9 => Inputs::Intersect {
            e,
            f: extent(rng, scale),
        },
        10 => {
            let f = if rng.chance(0.3) {
                let mut f = e;
                for c in &mut f {
                    *c += *rng
                        .choose(&[0.0, 1e-13, -1e-12, 1e-9, 0.05])
                        .unwrap_or(&0.0);
                }
                f
            } else {
                extent(rng, scale)
            };
            Inputs::Compare {
                e,
                f,
                tol: tol(rng),
            }
        }
        11 => Inputs::ExpandRelative {
            e,
            factor: rng.uniform(-1.0, 2.0),
        },
        12 => Inputs::ExpandAbsolute {
            e,
            amount: rng.uniform(-1.0, 1.0) * scale,
        },
        13 => Inputs::ExpandAbsoluteVec {
            e,
            d: [
                rng.uniform(-1.0, 1.0) * scale,
                rng.uniform(-1.0, 1.0) * scale,
            ],
        },
        14 => Inputs::Transpose { e },
        15..=17 => Inputs::PointOps {
            p: point_near(rng, &e, scale),
            e,
            tol: tol(rng),
            tol_v: rng.chance(0.4).then(|| tol(rng)),
        },
        18 => {
            let p = point_near(rng, &e, scale);
            let ul = e[2] - e[0];
            let vl = e[3] - e[1];
            let p = [
                p[0] + *rng.choose(&[0.0, 1.0, -1.0, 2.0]).unwrap_or(&0.0) * ul,
                p[1] + *rng.choose(&[0.0, 1.0, -1.0, 3.0]).unwrap_or(&0.0) * vl,
            ];
            Inputs::ContainsPeriodic {
                e,
                u_period: period(rng, ul, p[0] - e[0]),
                v_period: period(rng, vl, p[1] - e[1]),
                p,
                tol: tol(rng),
            }
        }
        19 => Inputs::Inversion {
            p: point_near(rng, &e, scale),
            e,
            tol: tol(rng),
        },
        20 => {
            let p = point_near(rng, &e, scale);
            let v = if rng.chance(0.4) {
                let q = point_near(rng, &e, scale);
                [q[0] - p[0], q[1] - p[1]]
            } else {
                direction(rng)
            };
            Inputs::ClipLine {
                e,
                p,
                v,
                t: *rng
                    .choose(&[1.0, 4.0, -1.0, 0.5, 0.0, 100.0])
                    .unwrap_or(&1.0),
            }
        }
        21 | 22 => {
            let p = point_near(rng, &e, scale);
            let v = if rng.chance(0.4) {
                let q = point_near(rng, &e, scale);
                [q[0] - p[0], q[1] - p[1]]
            } else {
                direction(rng)
            };
            Inputs::IntersectLine {
                e,
                p,
                v,
                tol_u: rng.chance(0.5).then(|| tol(rng)),
                tol_v: rng.chance(0.3).then(|| tol(rng)),
            }
        }
        23 => Inputs::MapToDomain {
            p: point_near(rng, &e, scale),
            e,
            f: extent(rng, scale),
            switch: rng.chance(0.5),
        },
        24 => {
            let mut ivl = || {
                let a = coord(rng, scale);
                let b = if rng.chance(0.2) {
                    a
                } else {
                    coord(rng, scale)
                };
                [a, b]
            };
            let u = ivl();
            let v = ivl();
            Inputs::Intervals { e, u, v }
        }
        _ => Inputs::ScaledZero { e },
    }
}

/// A `Scale` factor: ordinary, integral, negative, zero, huge or tiny.
fn scale_factor(rng: &mut Rng) -> f64 {
    match rng.below(5) {
        0 | 1 => rng.uniform(-4.0, 4.0),
        2 => rng.range_i64(-3, 3) as f64,
        3 => *rng
            .choose(&[0.0, -0.0, 1.0, -1.0, 1e-300, -1e-12, 1e12, 1e300, -1e300])
            .unwrap_or(&1.0),
        _ => rng.uniform(-1.0, 1.0) * *rng.choose(&[1e-9, 1e-6, 1e6, 1e9]).unwrap_or(&1.0),
    }
}

/// An extent for `Scale`: [`extent`], often with sentinel ends (and values next to
/// them, which must scale).
fn scale_extent(rng: &mut Rng) -> E4 {
    let scale = *rng.choose(&[1.0, 10.0, 1e-3, 1e4]).unwrap_or(&1.0);
    let mut e = extent(rng, scale);
    if rng.chance(0.4) {
        for c in &mut e {
            if rng.chance(0.35) {
                let v = *rng.choose(&SENTINELS).unwrap_or(&INFINITE_PARAMETER);
                *c = if rng.chance(0.15) {
                    v * (1.0 + f64::EPSILON)
                } else {
                    v
                };
            }
        }
    }
    e
}

fn gen_scale(rng: &mut Rng) -> Inputs {
    let e = scale_extent(rng);
    let s = scale_factor(rng);
    let s_v = rng.chance(0.6).then(|| scale_factor(rng));
    Inputs::Scale { e, s, s_v }
}

/// `Scale` cases: named edge cases (both factors and `None`, negative and zero
/// factors, every sentinel end, huge and tiny factors, an inverted and an `Init`
/// extent) and [`SCALE_GENERATED`] generated ones.
fn scale_cases(unit: &str) -> Vec<Case> {
    let ip = INFINITE_PARAMETER;
    let sq = INFINITE_PARAMETER_SQRT;
    let ord = [-1.0, 2.0, 3.0, 4.0];
    let edges: [(&str, E4, f64, Option<f64>); 20] = [
        ("none", ord, 2.0, None),
        ("both", ord, 0.5, Some(-3.0)),
        ("v_equal", ord, 2.5, Some(2.5)),
        ("negative_none", ord, -2.0, None),
        ("negative_u", ord, -1.5, Some(2.0)),
        ("negative_v", ord, 2.0, Some(-1.0)),
        ("zero_none", ord, 0.0, None),
        ("zero_v", ord, 3.0, Some(0.0)),
        ("neg_zero", ord, -0.0, Some(-0.0)),
        ("unbounded_ip", [-ip, -ip, ip, ip], 3.0, Some(-2.0)),
        ("unbounded_sqrt", [-sq, -sq, sq, sq], 3.0, Some(-2.0)),
        ("half_unbounded", [-ip, 1.0, 2.0, sq], -4.0, None),
        ("mixed_sentinels", [sq, -ip, -sq, ip], 7.0, Some(0.25)),
        ("near_sentinel", [-ip * (1.0 + f64::EPSILON), -sq, sq * (1.0 - f64::EPSILON), ip], 2.0, None),
        ("huge", ord, 1e300, Some(-1e300)),
        ("tiny", ord, 1e-300, Some(-5e-324)),
        ("huge_extent_tiny_factor", [-1e300, -1e15, 1e300, 1e15], 1e-12, Some(1e-300)),
        ("inverted", [3.0, 4.0, -1.0, 2.0], 2.0, Some(-0.5)),
        ("inverted_negative", [3.0, 4.0, -1.0, 2.0], -1.0, None),
        ("empty_init", ext4(&Extent2d::new()), 2.0, Some(-3.0)),
    ];
    let mut out: Vec<Case> = edges
        .iter()
        .filter_map(|&(name, e, s, s_v)| {
            let inputs = serde_json::to_value(Inputs::Scale { e, s, s_v }).ok()?;
            Some(Case {
                unit: unit.to_string(),
                name: format!("scale_{name}"),
                source: CaseSource::Inline,
                inputs,
            })
        })
        .collect();
    let gen_unit = format!("{unit}/scale");
    for i in 0..SCALE_GENERATED {
        let seed = CaseContext::seed_for(&gen_unit, i);
        let mut rng = Rng::new(seed);
        if let Ok(inputs) = serde_json::to_value(gen_scale(&mut rng)) {
            out.push(Case {
                unit: unit.to_string(),
                name: format!("scale_gen{i:04}"),
                source: CaseSource::Generated { seed },
                inputs,
            });
        }
    }
    out
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.extent2d"
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_inputs(rng)).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut cases = default_cases(self, &ctx)?;
        cases.extend(scale_cases(self.id()));
        Ok(cases)
    }
}
