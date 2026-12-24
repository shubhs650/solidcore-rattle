// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `geom.extent3d`: axis-aligned 3D extents (bounding boxes).
//!
//! Ported from upstream `source/SMLib/src/SmExtent3d.cpp`; checked against its golden.
//! Rust: `solidcore::geom::extent3d`.
//!
//! | op (`inputs.op`)        | Rust                                             | upstream |
//! |-------------------------|--------------------------------------------------|----------|
//! | `from_points`           | `Extent3d::from_points`                          | `SmExtent3d(min, max)` |
//! | `from_point`            | `Extent3d::from_point`                           | `SmExtent3d(p)` |
//! | `new`                   | `Extent3d::new`, `is_init`, `has_negative_volume` | `SmExtent3d()` |
//! | `add_points`            | `add_point`                                      | `AddPoint3d` |
//! | `set_min_max`           | `set_min_max`                                    | `SetMinMax(p, p)` |
//! | `set_min_max_coords`    | `set_min_max_coords`                             | `SetMinMax(x6)` |
//! | `set_bound`             | `set_u_min`, `set_u_max`, `set_v_min`, `set_v_max` | `SetUMin` .. `SetVMax` |
//! | `queries`               | accessors, lengths, `is_*`, `boundary_types`, `any_bounds` | `Get*`, `*Length`, `Is*`, `AnyBounds`, `AssertDefined` |
//! | `evaluate`              | `evaluate`                                       | `Evaluate` |
//! | `union`                 | `union`                                          | `Union` |
//! | `intersect`             | `intersect`                                      | `Intersect` |
//! | `distances`             | `max/min_distance(_squared)`                     | `Maximum/MinimumDistance(Squared)` |
//! | `expand_relative`       | `expand_relative`                                | `ExpandRelative` |
//! | `expand_absolute`       | `expand_absolute`                                | `ExpandAbsolute` |
//! | `corners_edges_planes`  | `corners`, `edges`, `planes`                     | `GetCorners`, `GetEdges`, `GetPlanes` |
//! | `sphere_bound`          | `sphere_bound`                                   | `ComputeSphereBound` |
//! | `cone_bound_to`         | `cone_bound_to`                                  | `ComputeConeBoundTo` |
//! | `disjoint_contained`    | `are_disjoint`, `is_contained_by`                | `AreDisjoint`, `IsContainedBy` |
//! | `point_predicates`      | `contains_point`, `is_point_on_boundary`         | `ContainsPoint3d`, `IsPoint3dOnBoundary` |
//! | `contains_line_seg`     | `contains_line_seg`                              | `ContainsLineSeg3d` |
//! | `intersect_line`        | `intersect_line`                                 | `IntersectLine` |
//! | `set_unbounded`         | `set_unbounded`                                  | `SetUnbounded` |
//! | `approximate_unbounded` | `approximate_unbounded_expanded`                 | `ApproximateUnbounded` |
//! | `circumscribe`          | `Extent3d::from_pseudo_box`                      | `SmExtent3d(SmPseudoBox)`, `Circumscribe` |
//! | `intervals`             | `u/v/w_interval`, `set_u/v_interval`             | `GetU/V/WInterval`, `SetU/VInterval` |
//!
//! Upstream statuses are compared as the int `status` (0 = `SM_SUCCESS`, else the
//! `SM_ERR_*` value; Rust `InvalidInput` is 1007). Every run has at least
//! [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::extent3d::{Extent3d, LineHit};
use solidcore::geom::pseudo_box::PseudoBox;
use solidcore::math::{Point3, Vec3, INFINITE_PARAMETER, INFINITE_PARAMETER_SQRT};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `geom.extent3d` runner.
pub struct Runner;

type P3 = [f64; 3];
type E6 = [f64; 6];

#[derive(Debug, Clone)]
enum Inputs {
    FromPoints {
        a: P3,
        b: P3,
    },
    FromPoint {
        p: P3,
    },
    New {},
    AddPoints {
        e: E6,
        pts: Vec<P3>,
    },
    SetMinMax {
        e: E6,
        min: P3,
        max: P3,
    },
    SetMinMaxCoords {
        e: E6,
        c: E6,
    },
    SetBound {
        e: E6,
        which: u8,
        v: f64,
    },
    Queries {
        e: E6,
        tol: f64,
    },
    Evaluate {
        e: E6,
        n: P3,
    },
    Union {
        e: E6,
        f: E6,
    },
    Intersect {
        e: E6,
        f: E6,
    },
    Distances {
        e: E6,
        f: E6,
    },
    ExpandRelative {
        e: E6,
        factor: f64,
    },
    ExpandAbsolute {
        e: E6,
        amount: f64,
    },
    CornersEdgesPlanes {
        e: E6,
    },
    SphereBound {
        e: E6,
    },
    ConeBoundTo {
        e: E6,
        f: E6,
    },
    DisjointContained {
        e: E6,
        f: E6,
        tol: f64,
    },
    PointPredicates {
        e: E6,
        p: P3,
        tol: f64,
    },
    ContainsLineSeg {
        e: E6,
        p: P3,
        q: P3,
        tol: f64,
    },
    IntersectLine {
        e: E6,
        p: P3,
        v: P3,
    },
    SetUnbounded {
        e: E6,
    },
    ApproximateUnbounded {
        e: E6,
        center: Option<P3>,
        half_size: f64,
    },
    Circumscribe {
        basis: [P3; 3],
        intervals: [[f64; 2]; 3],
    },
    Intervals {
        e: E6,
        u: [f64; 2],
        v: [f64; 2],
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
            Inputs::SetBound { e, which, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"set_bound")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("which", which)?;
                __state.serialize_field("v", v)?;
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
            Inputs::Distances { e, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"distances")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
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
            Inputs::CornersEdgesPlanes { e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"corners_edges_planes")?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            Inputs::SphereBound { e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"sphere_bound")?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            Inputs::ConeBoundTo { e, f } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"cone_bound_to")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
                __state.end()
            }
            Inputs::DisjointContained { e, f, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"disjoint_contained")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("f", f)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::PointPredicates { e, p, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"point_predicates")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::ContainsLineSeg { e, p, q, tol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"contains_line_seg")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("q", q)?;
                __state.serialize_field("tol", tol)?;
                __state.end()
            }
            Inputs::IntersectLine { e, p, v } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"intersect_line")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("v", v)?;
                __state.end()
            }
            Inputs::SetUnbounded { e } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"set_unbounded")?;
                __state.serialize_field("e", e)?;
                __state.end()
            }
            Inputs::ApproximateUnbounded { e, center, half_size } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 4)?;
                __state.serialize_field("op", &"approximate_unbounded")?;
                __state.serialize_field("e", e)?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("half_size", half_size)?;
                __state.end()
            }
            Inputs::Circumscribe { basis, intervals } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"circumscribe")?;
                __state.serialize_field("basis", basis)?;
                __state.serialize_field("intervals", intervals)?;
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
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["from_points", "from_point", "new", "add_points", "set_min_max", "set_min_max_coords", "set_bound", "queries", "evaluate", "union", "intersect", "distances", "expand_relative", "expand_absolute", "corners_edges_planes", "sphere_bound", "cone_bound_to", "disjoint_contained", "point_predicates", "contains_line_seg", "intersect_line", "set_unbounded", "approximate_unbounded", "circumscribe", "intervals"];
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
            "set_bound" => {
                const __FIELDS: &[&str] = &["e", "which", "v"];
                let mut e = None;
                let mut which = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SetBound", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "which" => ::serde::de::set(&mut which, "which", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SetBound {
                    e: ::serde::de::required(e, "e")?,
                    which: ::serde::de::required(which, "which")?,
                    v: ::serde::de::required(v, "v")?,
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
            "distances" => {
                const __FIELDS: &[&str] = &["e", "f"];
                let mut e = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Distances", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Distances {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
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
            "corners_edges_planes" => {
                const __FIELDS: &[&str] = &["e"];
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CornersEdgesPlanes", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CornersEdgesPlanes {
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "sphere_bound" => {
                const __FIELDS: &[&str] = &["e"];
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SphereBound", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SphereBound {
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "cone_bound_to" => {
                const __FIELDS: &[&str] = &["e", "f"];
                let mut e = None;
                let mut f = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ConeBoundTo", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ConeBoundTo {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
                })
            }
            "disjoint_contained" => {
                const __FIELDS: &[&str] = &["e", "f", "tol"];
                let mut e = None;
                let mut f = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::DisjointContained", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "f" => ::serde::de::set(&mut f, "f", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::DisjointContained {
                    e: ::serde::de::required(e, "e")?,
                    f: ::serde::de::required(f, "f")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "point_predicates" => {
                const __FIELDS: &[&str] = &["e", "p", "tol"];
                let mut e = None;
                let mut p = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::PointPredicates", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::PointPredicates {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "contains_line_seg" => {
                const __FIELDS: &[&str] = &["e", "p", "q", "tol"];
                let mut e = None;
                let mut p = None;
                let mut q = None;
                let mut tol = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ContainsLineSeg", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "q" => ::serde::de::set(&mut q, "q", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ContainsLineSeg {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    q: ::serde::de::required(q, "q")?,
                    tol: ::serde::de::required(tol, "tol")?,
                })
            }
            "intersect_line" => {
                const __FIELDS: &[&str] = &["e", "p", "v"];
                let mut e = None;
                let mut p = None;
                let mut v = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::IntersectLine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "v" => ::serde::de::set(&mut v, "v", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::IntersectLine {
                    e: ::serde::de::required(e, "e")?,
                    p: ::serde::de::required(p, "p")?,
                    v: ::serde::de::required(v, "v")?,
                })
            }
            "set_unbounded" => {
                const __FIELDS: &[&str] = &["e"];
                let mut e = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SetUnbounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SetUnbounded {
                    e: ::serde::de::required(e, "e")?,
                })
            }
            "approximate_unbounded" => {
                const __FIELDS: &[&str] = &["e", "center", "half_size"];
                let mut e = None;
                let mut center = None;
                let mut half_size = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::ApproximateUnbounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "e" => ::serde::de::set(&mut e, "e", __value)?,
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "half_size" => ::serde::de::set(&mut half_size, "half_size", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::ApproximateUnbounded {
                    e: ::serde::de::required(e, "e")?,
                    center: ::serde::de::required(center, "center")?,
                    half_size: ::serde::de::required(half_size, "half_size")?,
                })
            }
            "circumscribe" => {
                const __FIELDS: &[&str] = &["basis", "intervals"];
                let mut basis = None;
                let mut intervals = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Circumscribe", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "basis" => ::serde::de::set(&mut basis, "basis", __value)?,
                        "intervals" => ::serde::de::set(&mut intervals, "intervals", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Circumscribe {
                    basis: ::serde::de::required(basis, "basis")?,
                    intervals: ::serde::de::required(intervals, "intervals")?,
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
    /// Integers (status, flags, counts, enum codes).
    I,
}

/// Output layout per op: `(key, length, kind)`, filled in order from the flat
/// result; a result may stop early (status-only error results).
fn layout(i: &Inputs) -> &'static [(&'static str, usize, K)] {
    const EXT: &[(&str, usize, K)] = &[("extent", 6, K::F)];
    const ST_EXT: &[(&str, usize, K)] = &[("status", 1, K::I), ("extent", 6, K::F)];
    match i {
        Inputs::FromPoints { .. }
        | Inputs::FromPoint { .. }
        | Inputs::AddPoints { .. }
        | Inputs::Union { .. }
        | Inputs::ExpandRelative { .. }
        | Inputs::ExpandAbsolute { .. }
        | Inputs::SetUnbounded { .. }
        | Inputs::Circumscribe { .. } => EXT,
        Inputs::New {} => &[("extent", 6, K::F), ("flags", 2, K::I)],
        Inputs::SetMinMax { .. }
        | Inputs::SetMinMaxCoords { .. }
        | Inputs::SetBound { .. }
        | Inputs::Intersect { .. } => ST_EXT,
        Inputs::Queries { .. } => &[
            ("mid", 3, K::F),
            ("uvw_min_max", 6, K::F),
            ("min_max_at", 8, K::F),
            ("max_length", 1, K::F),
            ("max_dimension", 1, K::F),
            ("size", 3, K::F),
            ("xyz_length", 3, K::F),
            ("defined_negvol_init_bounded", 4, K::I),
            ("boundary_types", 3, K::I),
            ("any_bounds_point_sized", 2, K::I),
        ],
        Inputs::Evaluate { .. } => &[("point", 3, K::F)],
        Inputs::Distances { .. } => &[
            ("max_sq", 1, K::F),
            ("min_sq", 1, K::F),
            ("max", 1, K::F),
            ("min", 1, K::F),
        ],
        Inputs::CornersEdgesPlanes { .. } => &[
            ("corners", 24, K::F),
            ("edges", 72, K::F),
            ("plane_points", 18, K::F),
            ("plane_normals", 18, K::F),
        ],
        Inputs::SphereBound { .. } => &[("center", 3, K::F), ("radii", 2, K::F)],
        Inputs::ConeBoundTo { .. } => &[("status", 1, K::I), ("axis", 3, K::F), ("angle", 1, K::F)],
        Inputs::DisjointContained { .. } => &[("disjoint_contained", 2, K::I)],
        Inputs::PointPredicates { .. } => {
            &[("contains_on_boundary", 2, K::I), ("binormal", 3, K::F)]
        }
        Inputs::ContainsLineSeg { .. } => &[("contains", 1, K::I)],
        Inputs::IntersectLine { .. } => &[("status", 1, K::I), ("count", 1, K::I), ("t", 2, K::F)],
        Inputs::ApproximateUnbounded { .. } => &[("approx", 6, K::F), ("expanded", 6, K::F)],
        Inputs::Intervals { .. } => &[
            ("intervals", 6, K::F),
            ("statuses", 2, K::I),
            ("extent", 6, K::F),
        ],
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

fn ext6(e: &Extent3d) -> E6 {
    let (a, b) = (e.min(), e.max());
    [a.x, a.y, a.z, b.x, b.y, b.z]
}

fn pt(p: P3) -> Point3 {
    Vec3::new(p[0], p[1], p[2])
}

fn ext(e: E6) -> Extent3d {
    Extent3d::from_bounds(e[0], e[1], e[2], e[3], e[4], e[5])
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
        err if solidcore::error::upstream_status(err).is_some() => Ok(f64::from(solidcore::error::upstream_status(err).unwrap_or(-1))),
        other => Err(harness(format!("unexpected rust error: {other}"))),
    }
}

fn status<T>(r: &solidcore::Result<T>) -> Result<f64, HarnessError> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) => status_of(e),
    }
}

fn rust_flat(i: &Inputs) -> Result<Result<Vec<f64>, Output>, HarnessError> {
    let mut o: Vec<f64> = Vec::new();
    match i {
        Inputs::FromPoints { a, b } => o.extend(ext6(&Extent3d::from_points(pt(*a), pt(*b)))),
        Inputs::FromPoint { p } => o.extend(ext6(&Extent3d::from_point(pt(*p)))),
        Inputs::New {} => {
            let e = Extent3d::new();
            o.extend(ext6(&e));
            o.push(b(e.is_init()));
            o.push(b(e.has_negative_volume()));
        }
        Inputs::AddPoints { e, pts } => {
            let mut x = ext(*e);
            for p in pts {
                x.add_point(pt(*p));
            }
            o.extend(ext6(&x));
        }
        Inputs::SetMinMax { e, min, max } => {
            let mut x = ext(*e);
            let r = x.set_min_max(pt(*min), pt(*max));
            o.push(status(&r)?);
            o.extend(ext6(&x));
        }
        Inputs::SetMinMaxCoords { e, c } => {
            let mut x = ext(*e);
            let r = x.set_min_max_coords(c[0], c[1], c[2], c[3], c[4], c[5]);
            o.push(status(&r)?);
            o.extend(ext6(&x));
        }
        Inputs::SetBound { e, which, v } => {
            let mut x = ext(*e);
            let r = match which {
                0 => x.set_u_min(*v),
                1 => x.set_u_max(*v),
                2 => x.set_v_min(*v),
                3 => x.set_v_max(*v),
                w => return Err(harness(format!("which = {w}"))),
            };
            o.push(status(&r)?);
            o.extend(ext6(&x));
        }
        Inputs::Queries { e, tol } => {
            let x = ext(*e);
            o.extend(x.mid().to_array());
            o.extend([
                x.u_min(),
                x.u_max(),
                x.v_min(),
                x.v_max(),
                x.w_min(),
                x.w_max(),
            ]);
            for k in 0..4 {
                o.push(x.min_at(k));
                o.push(x.max_at(k));
            }
            o.push(x.max_length());
            o.push(x.max_dimension());
            o.extend(x.size().to_array());
            o.extend([x.x_length(), x.y_length(), x.z_length()]);
            o.extend([
                b(x.is_defined()),
                b(x.has_negative_volume()),
                b(x.is_init()),
                b(x.is_bounded()),
            ]);
            o.extend(x.boundary_types().map(|t| f64::from(t.code())));
            o.push(b(x.any_bounds()));
            o.push(b(x.is_point_sized(*tol)));
        }
        Inputs::Evaluate { e, n } => o.extend(ext(*e).evaluate(n[0], n[1], n[2]).to_array()),
        Inputs::Union { e, f } => o.extend(ext6(&ext(*e).union(&ext(*f)))),
        Inputs::Intersect { e, f } => {
            let r = ext(*e).intersect(&ext(*f));
            o.push(status(&r)?);
            if let Ok(x) = r {
                o.extend(ext6(&x));
            }
        }
        Inputs::Distances { e, f } => {
            let (x, y) = (ext(*e), ext(*f));
            o.extend([
                x.max_distance_squared(&y),
                x.min_distance_squared(&y),
                x.max_distance(&y),
                x.min_distance(&y),
            ]);
        }
        Inputs::ExpandRelative { e, factor } => {
            o.extend(ext6(ext(*e).expand_relative(*factor)));
        }
        Inputs::ExpandAbsolute { e, amount } => {
            o.extend(ext6(ext(*e).expand_absolute(*amount)));
        }
        Inputs::CornersEdgesPlanes { e } => {
            let x = ext(*e);
            let (pp, pn) = x.planes();
            for p in x.corners().iter().chain(&x.edges()).chain(&pp).chain(&pn) {
                o.extend(p.to_array());
            }
        }
        Inputs::SphereBound { e } => {
            let s = ext(*e).sphere_bound();
            o.extend(s.center.to_array());
            o.extend([s.radius, s.min_radius]);
        }
        Inputs::ConeBoundTo { e, f } => {
            let r = ext(*e).cone_bound_to(&ext(*f));
            o.push(status(&r)?);
            if let Ok((v, a)) = r {
                o.extend(v.to_array());
                o.push(a);
            }
        }
        Inputs::DisjointContained { e, f, tol } => {
            let (x, y) = (ext(*e), ext(*f));
            o.extend([b(x.are_disjoint(&y, *tol)), b(x.is_contained_by(&y, *tol))]);
        }
        Inputs::PointPredicates { e, p, tol } => {
            let x = ext(*e);
            let (on, bn) = x.is_point_on_boundary(pt(*p), *tol);
            o.extend([b(x.contains_point(pt(*p), *tol)), b(on)]);
            o.extend(bn.to_array());
        }
        Inputs::ContainsLineSeg { e, p, q, tol } => {
            o.push(b(ext(*e).contains_line_seg(pt(*p), pt(*q), *tol)));
        }
        Inputs::IntersectLine { e, p, v } => {
            let r = ext(*e).intersect_line(pt(*p), pt(*v));
            o.push(status(&r)?);
            if let Ok(hit) = r {
                o.push(f64::from(hit.count()));
                match hit {
                    LineHit::Miss => o.extend([f64::NAN, f64::NAN]),
                    LineHit::Touch { t } => o.extend([t, t]),
                    LineHit::Through { enter, exit } => o.extend([enter, exit]),
                }
            }
        }
        Inputs::SetUnbounded { e } => {
            let mut x = ext(*e);
            x.set_unbounded();
            o.extend(ext6(&x));
        }
        Inputs::ApproximateUnbounded {
            e,
            center,
            half_size,
        } => {
            let (a, x) = ext(*e).approximate_unbounded_expanded(center.map(pt), *half_size);
            o.extend(ext6(&a));
            o.extend(ext6(&x.unwrap_or_default()));
        }
        Inputs::Circumscribe { basis, intervals } => {
            let ivl = |i: [f64; 2]| Extent1d::from_min_max(i[0], i[1]);
            let pb = PseudoBox::from_basis_intervals(basis.map(pt), intervals.map(ivl));
            o.extend(ext6(&Extent3d::from_pseudo_box(&pb)));
        }
        Inputs::Intervals { e, u, v } => {
            let mut x = ext(*e);
            for ivl in [x.u_interval(), x.v_interval(), x.w_interval()] {
                o.extend([ivl.min(), ivl.max()]);
            }
            x.set_u_interval(&Extent1d::from_min_max(u[0], u[1]));
            x.set_v_interval(&Extent1d::from_min_max(v[0], v[1]));
            o.extend([0.0, 0.0]);
            o.extend(ext6(&x));
        }
    }
    Ok(Ok(o))
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    match rust_flat(i)? {
        Ok(flat) => split(i, &flat),
        Err(deferred) => Ok(deferred),
    }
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

fn point(rng: &mut Rng, scale: f64) -> P3 {
    [coord(rng, scale), coord(rng, scale), coord(rng, scale)]
}

const SENTINELS: [f64; 4] = [
    INFINITE_PARAMETER,
    -INFINITE_PARAMETER,
    INFINITE_PARAMETER_SQRT,
    -INFINITE_PARAMETER_SQRT,
];

/// An extent: usually ordered, sometimes inverted, point sized, `Init`, or with
/// unbounded ends.
fn extent(rng: &mut Rng, scale: f64) -> E6 {
    let r = rng.unit();
    if r < 0.05 {
        return ext6(&Extent3d::new());
    }
    let a = point(rng, scale);
    if r < 0.12 {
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
    if rng.chance(0.2) {
        for (l, h) in lo.iter_mut().zip(hi.iter_mut()) {
            if rng.chance(0.4) {
                *l = -INFINITE_PARAMETER;
            }
            if rng.chance(0.4) {
                *h = INFINITE_PARAMETER;
            }
        }
        if rng.chance(0.15) {
            let k = rng.below(6) as usize;
            let v = *rng.choose(&SENTINELS).unwrap_or(&INFINITE_PARAMETER);
            if let Some(c) = lo.iter_mut().chain(hi.iter_mut()).nth(k) {
                *c = v;
            }
        }
    }
    join(lo, hi)
}

fn join(lo: P3, hi: P3) -> E6 {
    [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]]
}

fn halves(e: &E6) -> (P3, P3) {
    ([e[0], e[1], e[2]], [e[3], e[4], e[5]])
}

/// A point related to `e`: a corner, a face point, slightly off a face, or random.
fn point_near(rng: &mut Rng, e: &E6, scale: f64) -> P3 {
    let r = rng.unit();
    if r < 0.3 {
        return point(rng, scale);
    }
    let (lo, hi) = halves(e);
    let mut p = [0.0; 3];
    for ((c, l), h) in p.iter_mut().zip(lo).zip(hi) {
        *c = match rng.below(5) {
            0 => l,
            1 => h,
            2 => l + rng.uniform(0.0, 1.0) * (h - l),
            3 => {
                l - *rng
                    .choose(&[1e-13, 1e-12, 2e-12, 1e-6, 0.5])
                    .unwrap_or(&0.0)
            }
            _ => {
                h + *rng
                    .choose(&[1e-13, 1e-12, 2e-12, 1e-6, 0.5])
                    .unwrap_or(&0.0)
            }
        };
    }
    p
}

fn tol(rng: &mut Rng) -> f64 {
    *rng.choose(&[0.0, 0.0, 1e-12, 1e-9, 1e-6, 0.01, 0.5, -1e-6])
        .unwrap_or(&0.0)
}

fn direction(rng: &mut Rng) -> P3 {
    let mut v = [0.0; 3];
    for c in &mut v {
        *c = match rng.below(6) {
            0 => 0.0,
            1 => rng.uniform(-1e-12, 1e-12),
            2 => *rng.choose(&[1.0, -1.0, 2e-12, -2e-12]).unwrap_or(&1.0),
            _ => rng.uniform(-3.0, 3.0),
        };
    }
    if rng.chance(0.03) {
        v = [0.0; 3];
    }
    v
}

fn gen_inputs(rng: &mut Rng) -> Inputs {
    let scale = *rng.choose(&[1.0, 10.0, 1e-3, 1e4]).unwrap_or(&1.0);
    let e = extent(rng, scale);
    match rng.below(25) {
        0 => Inputs::FromPoints {
            a: point(rng, scale),
            b: point(rng, scale),
        },
        1 => Inputs::FromPoint {
            p: point(rng, scale),
        },
        2 => {
            let n = rng.below(6) as usize;
            let pts = (0..n).map(|_| point_near(rng, &e, scale)).collect();
            Inputs::AddPoints { e, pts }
        }
        3 => Inputs::SetMinMax {
            e,
            min: point(rng, scale),
            max: point(rng, scale),
        },
        4 => {
            let f = extent(rng, scale);
            Inputs::SetMinMaxCoords { e, c: f }
        }
        5 => {
            let which = rng.below(4) as u8;
            let v = if rng.chance(0.5) {
                e.get(usize::from(which % 2) * 3 + usize::from(which / 2))
                    .copied()
                    .unwrap_or(0.0)
            } else {
                coord(rng, scale)
            };
            Inputs::SetBound { e, which, v }
        }
        6 | 7 => Inputs::Queries { e, tol: tol(rng) },
        8 => {
            let mut n = [0.0; 3];
            for c in &mut n {
                *c = *rng
                    .choose(&[0.0, 1.0, 0.5, 0.25, 1.0 / 3.0, -0.5, 1.5])
                    .unwrap_or(&0.0);
                if rng.chance(0.3) {
                    *c = rng.unit();
                }
            }
            Inputs::Evaluate { e, n }
        }
        9 => Inputs::Union {
            e,
            f: extent(rng, scale),
        },
        10 => Inputs::Intersect {
            e,
            f: extent(rng, scale),
        },
        11 => Inputs::Distances {
            e,
            f: extent(rng, scale),
        },
        12 => Inputs::ExpandRelative {
            e,
            factor: rng.uniform(-1.0, 2.0),
        },
        13 => Inputs::ExpandAbsolute {
            e,
            amount: rng.uniform(-1.0, 1.0) * scale,
        },
        14 => Inputs::CornersEdgesPlanes { e },
        15 => Inputs::SphereBound { e },
        16 => {
            let f = if rng.chance(0.2) {
                e
            } else {
                extent(rng, scale)
            };
            Inputs::ConeBoundTo { e, f }
        }
        17 => Inputs::DisjointContained {
            e,
            f: extent(rng, scale),
            tol: tol(rng),
        },
        18 => Inputs::PointPredicates {
            p: point_near(rng, &e, scale),
            e,
            tol: tol(rng),
        },
        19 => Inputs::ContainsLineSeg {
            p: point_near(rng, &e, scale),
            q: point_near(rng, &e, scale),
            e,
            tol: tol(rng),
        },
        20 | 21 => {
            let p = point_near(rng, &e, scale);
            let v = if rng.chance(0.4) {
                // Aim at a point of the box (often a corner or edge: grazing).
                let q = point_near(rng, &e, scale);
                [q[0] - p[0], q[1] - p[1], q[2] - p[2]]
            } else {
                direction(rng)
            };
            Inputs::IntersectLine { e, p, v }
        }
        22 => Inputs::ApproximateUnbounded {
            e,
            center: rng.chance(0.6).then(|| point(rng, scale)),
            half_size: *rng.choose(&[33.0, 1.0, 10.0, 0.0, -5.0]).unwrap_or(&33.0),
        },
        23 => {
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
        _ => Inputs::SetUnbounded { e },
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "geom.extent3d"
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
        default_cases(self, &ctx)
    }
}
