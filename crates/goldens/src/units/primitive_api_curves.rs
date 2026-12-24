// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `primitive.api_curves`: the `SM_API` curve constructors, and
//! `SmApiRemoveCurveKnots` on a curve one of them made.
//!
//! Ported from upstream `source/SM_API/src/SmApiCurves.cpp`; checked against its golden. Rust: `solidcore::primitive::api_curves`.
//!
//! A case is one API call (`op` plus its arguments; floats may be `"NaN"`, `"inf"`,
//! `"-inf"`). The record is the status
//! (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust `InvalidInput`, `-1`
//! for a Rust error upstream cannot produce), then the created curve(s), reported as
//! the values `rec`. A case that reaches an unported unit is deferred.
//!
//! A `remove_knots` case wraps one constructor call (not a rectangle or polygon): its
//! record is the creation status, then on success the removal's status and the curve's
//! state after it. Besides the fixtures, [`REMOVE_KNOTS_GENERATED`] such cases are
//! generated from their own seeds (the constructor generator's cases do not move):
//! constructor curves, and B-splines made by inserting knots into a Bezier curve (so
//! that the knots are removable), with one control point moved by up to about the
//! tolerance, at small, moderate and large scales.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::Value;

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::curve::ellipse::Ellipse;
use solidcore::curve::line::Line;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use solidcore::primitive::api_curves as api;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1500;

/// Generated `remove_knots` cases per run.
pub const REMOVE_KNOTS_GENERATED: usize = 400;

/// `primitive.api_curves` runner.
pub struct Runner;

// ---- inputs -------------------------------------------------------------------------

/// A float that may be written `"NaN"`, `"inf"` or `"-inf"` in JSON.
#[derive(Debug, Clone, Copy, PartialEq)]
struct F(f64);

impl Serialize for F {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        if self.0.is_nan() {
            s.serialize_str("NaN")
        } else if self.0 == f64::INFINITY {
            s.serialize_str("inf")
        } else if self.0 == f64::NEG_INFINITY {
            s.serialize_str("-inf")
        } else {
            s.serialize_f64(self.0)
        }
    }
}

impl<'de> Deserialize<'de> for F {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        match Value::deserialize(d)? {
            Value::Number(n) => n
                .as_f64()
                .map(F)
                .ok_or_else(|| serde::de::Error::custom("bad number")),
            Value::String(s) if s == "NaN" => Ok(F(f64::NAN)),
            Value::String(s) if s == "inf" => Ok(F(f64::INFINITY)),
            Value::String(s) if s == "-inf" => Ok(F(f64::NEG_INFINITY)),
            other => Err(serde::de::Error::custom(format!("bad float {other}"))),
        }
    }
}

type P3 = [F; 3];

fn yes() -> bool {
    true
}

#[derive(Debug, Clone)]
enum In {
    LineSegment {
        start: P3,
        end: P3,
    },
    Line {
        start: P3,
        direction: P3,
    },
    Circle {
        center: P3,
        radius: F,
    },
    AnalyticCircle {
        center: P3,
        radius: F,
    },
    Ellipse {
        origin: P3,
        radius1: F,
        radius2: F,
    },
    Arc {
        center: P3,
        radius: F,
        start_deg: F,
        end_deg: F,
    },
    Helix {
        origin: P3,
        height: F,
        radius_start: F,
        radius_end: F,
        num_turns: F,
        right_handed: bool,
        tolerance: F,
    },
    Rectangle {
        center: P3,
        length: F,
        width: F,
    },
    Polygon {
        center: P3,
        sides: u64,
        radius: F,
    },
    Curve {
        points: Vec<P3>,
    },
    Canonical {
        points: Vec<P3>,
        knots: Vec<F>,
        mults: Vec<usize>,
        weights: Option<Vec<F>>,
        degree: usize,
        form: u32,
    },
    RemoveKnots {
        curve: Box<In>,
    },
}

impl ::serde::Serialize for In {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            In::LineSegment { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"line_segment")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            In::Line { start, direction } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"line")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("direction", direction)?;
                __state.end()
            }
            In::Circle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            In::AnalyticCircle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"analytic_circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            In::Ellipse { origin, radius1, radius2 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"ellipse")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("radius1", radius1)?;
                __state.serialize_field("radius2", radius2)?;
                __state.end()
            }
            In::Arc { center, radius, start_deg, end_deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 5)?;
                __state.serialize_field("op", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start_deg", start_deg)?;
                __state.serialize_field("end_deg", end_deg)?;
                __state.end()
            }
            In::Helix { origin, height, radius_start, radius_end, num_turns, right_handed, tolerance } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 8)?;
                __state.serialize_field("op", &"helix")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("height", height)?;
                __state.serialize_field("radius_start", radius_start)?;
                __state.serialize_field("radius_end", radius_end)?;
                __state.serialize_field("num_turns", num_turns)?;
                __state.serialize_field("right_handed", right_handed)?;
                __state.serialize_field("tolerance", tolerance)?;
                __state.end()
            }
            In::Rectangle { center, length, width } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"rectangle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("length", length)?;
                __state.serialize_field("width", width)?;
                __state.end()
            }
            In::Polygon { center, sides, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"polygon")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("sides", sides)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            In::Curve { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 2)?;
                __state.serialize_field("op", &"curve")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            In::Canonical { points, knots, mults, weights, degree, form } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 6 + usize::from(!Option::is_none(weights)))?;
                __state.serialize_field("op", &"canonical")?;
                __state.serialize_field("points", points)?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("mults", mults)?;
                if !Option::is_none(weights) {
                    __state.serialize_field("weights", weights)?;
                }
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("form", form)?;
                __state.end()
            }
            In::RemoveKnots { curve } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 2)?;
                __state.serialize_field("op", &"remove_knots")?;
                __state.serialize_field("curve", curve)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for In {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["line_segment", "line", "circle", "analytic_circle", "ellipse", "arc", "helix", "rectangle", "polygon", "curve", "canonical", "remove_knots"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum In", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "line_segment" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::LineSegment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => {}
                    }
                }
                Ok(In::LineSegment {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "line" => {
                const __FIELDS: &[&str] = &["start", "direction"];
                let mut start = None;
                let mut direction = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "direction" => ::serde::de::set(&mut direction, "direction", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Line {
                    start: ::serde::de::required(start, "start")?,
                    direction: ::serde::de::required(direction, "direction")?,
                })
            }
            "circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Circle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Circle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "analytic_circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::AnalyticCircle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(In::AnalyticCircle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "ellipse" => {
                const __FIELDS: &[&str] = &["origin", "radius1", "radius2"];
                let mut origin = None;
                let mut radius1 = None;
                let mut radius2 = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Ellipse", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "radius1" => ::serde::de::set(&mut radius1, "radius1", __value)?,
                        "radius2" => ::serde::de::set(&mut radius2, "radius2", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Ellipse {
                    origin: ::serde::de::required(origin, "origin")?,
                    radius1: ::serde::de::required(radius1, "radius1")?,
                    radius2: ::serde::de::required(radius2, "radius2")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start_deg", "end_deg"];
                let mut center = None;
                let mut radius = None;
                let mut start_deg = None;
                let mut end_deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start_deg" => ::serde::de::set(&mut start_deg, "start_deg", __value)?,
                        "end_deg" => ::serde::de::set(&mut end_deg, "end_deg", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start_deg: ::serde::de::required(start_deg, "start_deg")?,
                    end_deg: ::serde::de::required(end_deg, "end_deg")?,
                })
            }
            "helix" => {
                const __FIELDS: &[&str] = &["origin", "height", "radius_start", "radius_end", "num_turns", "right_handed", "tolerance"];
                let mut origin = None;
                let mut height = None;
                let mut radius_start = None;
                let mut radius_end = None;
                let mut num_turns = None;
                let mut right_handed = None;
                let mut tolerance = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Helix", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "height" => ::serde::de::set(&mut height, "height", __value)?,
                        "radius_start" => ::serde::de::set(&mut radius_start, "radius_start", __value)?,
                        "radius_end" => ::serde::de::set(&mut radius_end, "radius_end", __value)?,
                        "num_turns" => ::serde::de::set(&mut num_turns, "num_turns", __value)?,
                        "right_handed" => ::serde::de::set(&mut right_handed, "right_handed", __value)?,
                        "tolerance" => ::serde::de::set(&mut tolerance, "tolerance", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Helix {
                    origin: ::serde::de::required(origin, "origin")?,
                    height: ::serde::de::required(height, "height")?,
                    radius_start: ::serde::de::required(radius_start, "radius_start")?,
                    radius_end: ::serde::de::required(radius_end, "radius_end")?,
                    num_turns: ::serde::de::required(num_turns, "num_turns")?,
                    right_handed: right_handed.unwrap_or_else(yes),
                    tolerance: ::serde::de::required(tolerance, "tolerance")?,
                })
            }
            "rectangle" => {
                const __FIELDS: &[&str] = &["center", "length", "width"];
                let mut center = None;
                let mut length = None;
                let mut width = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Rectangle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "length" => ::serde::de::set(&mut length, "length", __value)?,
                        "width" => ::serde::de::set(&mut width, "width", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Rectangle {
                    center: ::serde::de::required(center, "center")?,
                    length: ::serde::de::required(length, "length")?,
                    width: ::serde::de::required(width, "width")?,
                })
            }
            "polygon" => {
                const __FIELDS: &[&str] = &["center", "sides", "radius"];
                let mut center = None;
                let mut sides = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Polygon", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Polygon {
                    center: ::serde::de::required(center, "center")?,
                    sides: ::serde::de::required(sides, "sides")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "curve" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Curve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Curve {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "canonical" => {
                const __FIELDS: &[&str] = &["points", "knots", "mults", "weights", "degree", "form"];
                let mut points = None;
                let mut knots = None;
                let mut mults = None;
                let mut weights = None;
                let mut degree = None;
                let mut form = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Canonical", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "mults" => ::serde::de::set(&mut mults, "mults", __value)?,
                        "weights" => ::serde::de::set(&mut weights, "weights", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "form" => ::serde::de::set(&mut form, "form", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Canonical {
                    points: ::serde::de::required(points, "points")?,
                    knots: ::serde::de::required(knots, "knots")?,
                    mults: ::serde::de::required(mults, "mults")?,
                    weights: weights.unwrap_or_default(),
                    degree: ::serde::de::required(degree, "degree")?,
                    form: form.unwrap_or_else(six),
                })
            }
            "remove_knots" => {
                const __FIELDS: &[&str] = &["curve"];
                let mut curve = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::RemoveKnots", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        _ => {}
                    }
                }
                Ok(In::RemoveKnots {
                    curve: ::serde::de::required(curve, "curve")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn six() -> u32 {
    6
}

fn a3(p: &P3) -> [f64; 3] {
    [p[0].0, p[1].0, p[2].0]
}

fn v3(p: &P3) -> Vec3 {
    Vec3::from_array(a3(p))
}

fn fs(v: &[F]) -> Vec<f64> {
    v.iter().map(|x| x.0).collect()
}

// ---- Rust side --------------------------------------------------------------------

fn b(x: bool) -> f64 {
    if x {
        1.0
    } else {
        0.0
    }
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

fn put_vec(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn put_ivl(o: &mut Vec<f64>, e: &Extent1d) {
    o.extend([e.min(), e.max()]);
}

/// `put_bspline` of the shim; `type_code` and `natural` are the virtual
/// `GetType` / `GetNaturalInterval` of the object.
fn put_bspline(o: &mut Vec<f64>, type_code: i64, c: &BSplineCurve, natural: &Extent1d) {
    o.extend([
        type_code as f64,
        c.dim() as f64,
        f64::from(c.knot_type() as i32),
        f64::from(c.form() as i32),
    ]);
    match c.gw_nurb() {
        None => o.push(0.0),
        Some(cur) => {
            o.extend([1.0, cur.n() as f64, cur.degree() as f64, cur.m() as f64]);
            for p in cur.cpts() {
                o.extend([p.x, p.y, p.z, p.w]);
            }
            o.extend_from_slice(cur.knots());
            put_ivl(o, natural);
        }
    }
}

fn put_line(o: &mut Vec<f64>, l: &Line) {
    put_vec(o, l.line_point());
    put_vec(o, l.line_vector());
    put_ivl(o, &l.step_interval());
    o.extend([l.line_scale(), b(l.inside_out())]);
    put_bspline(o, l.type_code(), l.base(), &l.natural_interval());
}

fn put_ellipse(o: &mut Vec<f64>, e: &Ellipse) {
    o.push(e.type_code() as f64);
    let pos = e.position();
    put_vec(o, pos.origin());
    put_vec(o, pos.x_axis());
    put_vec(o, pos.y_axis());
    put_ivl(o, &e.step_interval());
    o.extend([e.x_radius(), e.y_radius(), b(e.inside_out())]);
    let pc = e.polar_converter();
    o.push(b(pc.is_polar_conversion_possible()));
    o.push(pc.natural_knots().len() as f64);
    o.extend_from_slice(pc.natural_knots());
    o.push(pc.angles().len() as f64);
    o.extend_from_slice(pc.angles());
    o.push(pc.exact_conversion().len() as f64);
    o.extend(pc.exact_conversion().iter().map(|&x| b(x)));
    put_bspline(o, e.type_code(), e.base(), &e.base().natural_interval());
}

fn form_of(code: u32) -> Option<BSplineCurveForm> {
    Some(match code {
        0 => BSplineCurveForm::PolylineForm,
        1 => BSplineCurveForm::CircularArc,
        2 => BSplineCurveForm::EllipticArc,
        3 => BSplineCurveForm::ParabolicArc,
        4 => BSplineCurveForm::HyperbolicArc,
        5 => BSplineCurveForm::HelicalArc,
        6 => BSplineCurveForm::Unspecified,
        _ => return None,
    })
}

/// The record of a result: status, then the dump of the value.
fn rec<T>(r: solidcore::Result<T>, put: impl FnOnce(&mut Vec<f64>, &T)) -> Output {
    match r {
        Ok(v) => {
            let mut o = vec![0.0];
            put(&mut o, &v);
            Output::new().values("rec", o)
        }
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return d;
            }
            Output::new().values("rec", vec![status(&e)])
        }
    }
}

fn put_plain(o: &mut Vec<f64>, c: &BSplineCurve) {
    put_bspline(o, BSplineCurve::TYPE, c, &c.natural_interval());
}

fn put_lines(o: &mut Vec<f64>, v: &Vec<Line>) {
    o.push(v.len() as f64);
    for l in v {
        put_line(o, l);
    }
}

/// The state of a curve made by one constructor call, as the shim puts it.
fn put_curve(o: &mut Vec<f64>, c: &Curve) {
    match c.kind() {
        CurveKind::Line(l) => put_line(o, l),
        CurveKind::Ellipse(e) => put_ellipse(o, e),
        CurveKind::BSpline(b) => put_plain(o, b),
        _ => {}
    }
}

/// The curve of one constructor call (not a segment array).
fn made_curve(k: &Kernel, i: &In) -> Result<solidcore::Result<Curve>, HarnessError> {
    Ok(match i {
        In::LineSegment { start, end } => {
            api::create_line_segment(v3(start), v3(end)).map(Curve::from)
        }
        In::Line { start, direction } => {
            api::create_line(v3(start), v3(direction)).map(Curve::from)
        }
        In::Circle { center, radius } => api::create_circle(v3(center), radius.0).map(Curve::from),
        In::AnalyticCircle { center, radius } => {
            api::create_analytic_circle(k, v3(center), radius.0).map(Curve::from)
        }
        In::Ellipse {
            origin,
            radius1,
            radius2,
        } => api::create_ellipse(k, v3(origin), radius1.0, radius2.0).map(Curve::from),
        In::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => api::create_arc(v3(center), radius.0, start_deg.0, end_deg.0).map(Curve::from),
        In::Helix {
            origin,
            height,
            radius_start,
            radius_end,
            num_turns,
            right_handed,
            tolerance,
        } => api::create_helix(&api::HelixParams {
            origin: v3(origin),
            height: height.0,
            radius_start: radius_start.0,
            radius_end: radius_end.0,
            num_turns: num_turns.0,
            right_handed: *right_handed,
            tolerance: tolerance.0,
        })
        .map(Curve::from),
        In::Curve { points } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api::create_curve(&pts).map(Curve::from)
        }
        In::Canonical {
            points,
            knots,
            mults,
            weights,
            degree,
            form,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            let kn = fs(knots);
            let w = weights.as_deref().map(fs);
            let form = form_of(*form).ok_or_else(|| HarnessError::new("bad form"))?;
            api::create_canonical_curve(&api::CanonicalCurveParams {
                points: &pts,
                knots: &kn,
                knot_multiplicities: mults,
                weights: w.as_deref(),
                degree: *degree,
                form,
            })
            .map(Curve::from)
        }
        In::Rectangle { .. } | In::Polygon { .. } | In::RemoveKnots { .. } => {
            return Err(HarnessError::new(
                "knot removal of a segment array or a removal",
            ))
        }
    })
}

/// `SmApiRemoveCurveKnots` on the curve of `i`: creation status, then on success the
/// removal's status and the curve.
fn rust_remove_knots(k: &Kernel, i: &In) -> Result<Output, HarnessError> {
    let mut curve = match made_curve(k, i)? {
        Ok(c) => c,
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return Ok(d);
            }
            return Ok(Output::new().values("rec", vec![status(&e)]));
        }
    };
    let removed = match api::remove_curve_knots(k, &mut curve) {
        Ok(()) => 0.0,
        Err(e) => {
            if let Some(d) = Output::unported(&e) {
                return Ok(d);
            }
            status(&e)
        }
    };
    let mut o = vec![0.0, removed];
    put_curve(&mut o, &curve);
    Ok(Output::new().values("rec", o))
}

fn rust(i: &In) -> Result<Output, HarnessError> {
    let k = Kernel::default();
    Ok(match i {
        In::RemoveKnots { curve } => return rust_remove_knots(&k, curve),
        In::LineSegment { start, end } => {
            rec(api::create_line_segment(v3(start), v3(end)), put_line)
        }
        In::Line { start, direction } => rec(api::create_line(v3(start), v3(direction)), put_line),
        In::Circle { center, radius } => rec(api::create_circle(v3(center), radius.0), put_plain),
        In::AnalyticCircle { center, radius } => rec(
            api::create_analytic_circle(&k, v3(center), radius.0),
            put_ellipse,
        ),
        In::Ellipse {
            origin,
            radius1,
            radius2,
        } => rec(
            api::create_ellipse(&k, v3(origin), radius1.0, radius2.0),
            put_ellipse,
        ),
        In::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => rec(
            api::create_arc(v3(center), radius.0, start_deg.0, end_deg.0),
            put_plain,
        ),
        In::Helix {
            origin,
            height,
            radius_start,
            radius_end,
            num_turns,
            right_handed,
            tolerance,
        } => rec(
            api::create_helix(&api::HelixParams {
                origin: v3(origin),
                height: height.0,
                radius_start: radius_start.0,
                radius_end: radius_end.0,
                num_turns: num_turns.0,
                right_handed: *right_handed,
                tolerance: tolerance.0,
            }),
            put_plain,
        ),
        In::Rectangle {
            center,
            length,
            width,
        } => rec(
            api::create_rectangle(v3(center), length.0, width.0),
            put_lines,
        ),
        In::Polygon {
            center,
            sides,
            radius,
        } => rec(
            api::create_regular_polygon(v3(center), *sides, radius.0),
            put_lines,
        ),
        In::Curve { points } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            rec(api::create_curve(&pts), put_plain)
        }
        In::Canonical {
            points,
            knots,
            mults,
            weights,
            degree,
            form,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            let kn = fs(knots);
            let w = weights.as_deref().map(fs);
            let form = form_of(*form).ok_or_else(|| HarnessError::new("bad form"))?;
            rec(
                api::create_canonical_curve(&api::CanonicalCurveParams {
                    points: &pts,
                    knots: &kn,
                    knot_multiplicities: mults,
                    weights: w.as_deref(),
                    degree: *degree,
                    form,
                }),
                put_plain,
            )
        }
    })
}

// ---- generation -------------------------------------------------------------------

fn f(x: f64) -> F {
    F(x)
}

fn p3(p: [f64; 3]) -> P3 {
    [F(p[0]), F(p[1]), F(p[2])]
}

/// A "nasty" float: NaN, infinities, zero, negatives, tiny or huge values.
fn nasty(rng: &mut Rng) -> f64 {
    let choices = [
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        0.0,
        -1.0,
        1.0e-12,
        2.0e-12,
        1.0e-7,
        1.0e18,
        1.0e19,
        f64::MAX,
        5e-324,
    ];
    rng.choose(&choices).copied().unwrap_or(0.0)
}

/// Mostly a moderate value in `[lo, hi]`, sometimes a nasty one.
fn val(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    if rng.chance(0.08) {
        nasty(rng)
    } else {
        rng.uniform(lo, hi)
    }
}

fn pt(rng: &mut Rng) -> P3 {
    match rng.below(20) {
        0 => {
            let mut p = rng.point3(-50.0, 50.0);
            let i = rng.below(3) as usize;
            if let Some(c) = p.get_mut(i) {
                *c = nasty(rng);
            }
            p3(p)
        }
        // far from the origin: extents may collapse in double precision
        1 => p3(rng.point3(-1.0e16, 1.0e16)),
        _ => p3(rng.point3(-50.0, 50.0)),
    }
}

fn gen_case(rng: &mut Rng) -> In {
    match rng.below(11) {
        0 => {
            let start = pt(rng);
            let end = if rng.chance(0.1) { start } else { pt(rng) };
            In::LineSegment { start, end }
        }
        1 => {
            let direction = if rng.chance(0.1) {
                p3([0.0, 0.0, rng.uniform(-1e-12, 1e-12)])
            } else {
                pt(rng)
            };
            In::Line {
                start: pt(rng),
                direction,
            }
        }
        2 => In::Circle {
            center: pt(rng),
            radius: f(val(rng, 1e-3, 100.0)),
        },
        3 => In::AnalyticCircle {
            center: pt(rng),
            radius: f(val(rng, 1e-3, 100.0)),
        },
        4 => In::Ellipse {
            origin: pt(rng),
            radius1: f(val(rng, 1e-3, 100.0)),
            radius2: f(val(rng, 1e-3, 100.0)),
        },
        5 => In::Arc {
            center: pt(rng),
            radius: f(val(rng, 1e-3, 100.0)),
            start_deg: f(val(rng, -400.0, 400.0)),
            end_deg: f(val(rng, -400.0, 400.0)),
        },
        6 => {
            let r0 = val(rng, 0.1, 10.0);
            let r1 = if rng.chance(0.5) {
                r0
            } else {
                val(rng, 0.1, 10.0)
            };
            In::Helix {
                origin: pt(rng),
                height: f(val(rng, 0.1, 50.0)),
                radius_start: f(r0),
                radius_end: f(r1),
                num_turns: f(if rng.chance(0.05) {
                    rng.uniform(100.0, 130.0)
                } else {
                    val(rng, 0.05, 8.0)
                }),
                right_handed: rng.chance(0.5),
                tolerance: f(if rng.chance(0.2) {
                    rng.uniform(1e-6, 1e-5)
                } else {
                    val(rng, 1e-4, 1e-1)
                }),
            }
        }
        7 => In::Rectangle {
            center: pt(rng),
            length: f(val(rng, 1e-3, 100.0)),
            width: f(val(rng, 1e-3, 100.0)),
        },
        8 => In::Polygon {
            center: pt(rng),
            sides: rng.below(40),
            radius: f(val(rng, 1e-6, 100.0)),
        },
        9 => {
            let n = rng.below(12) as usize;
            In::Curve {
                points: (0..n).map(|_| pt(rng)).collect(),
            }
        }
        _ => {
            let degree = 1 + rng.below(5) as usize;
            let n = degree + 1 + rng.below(8) as usize;
            // clamped knot vector with n + degree + 1 entries
            let interior = n - degree - 1;
            let mut knots = vec![0.0];
            let mut mults = vec![degree + 1];
            let mut u = 0.0;
            let mut left = interior;
            while left > 0 {
                let m = (1 + rng.below(degree as u64) as usize).min(left);
                u += rng.uniform(0.05, 1.0);
                knots.push(u);
                mults.push(m);
                left -= m;
            }
            knots.push(u + rng.uniform(0.05, 1.0));
            mults.push(degree + 1);
            let weights = if rng.chance(0.5) {
                Some(
                    (0..n)
                        .map(|_| {
                            f(if rng.chance(0.05) {
                                -1.0
                            } else {
                                rng.uniform(0.2, 3.0)
                            })
                        })
                        .collect(),
                )
            } else {
                None
            };
            In::Canonical {
                points: (0..n).map(|_| p3(rng.point3(-20.0, 20.0))).collect(),
                knots: knots.into_iter().map(F).collect(),
                mults,
                weights,
                degree,
                form: rng.below(7) as u32,
            }
        }
    }
}

/// The homogeneous control points `pw` (`x w, y w, z w, w`) of degree `p` with knot
/// vector `knots`, and the knots, after inserting the knot `u` once (Boehm); `None`
/// for a knot outside the clamped range.
fn insert_knot(
    pw: &[[f64; 4]],
    knots: &[f64],
    p: usize,
    u: f64,
) -> Option<(Vec<[f64; 4]>, Vec<f64>)> {
    // span k: knots[k] <= u < knots[k + 1]
    let k = knots
        .iter()
        .rposition(|&t| t <= u)?
        .min(knots.len().checked_sub(p + 2)?);
    let mut q = Vec::with_capacity(pw.len() + 1);
    for i in 0..=pw.len() {
        let point = if i + p <= k {
            *pw.get(i)?
        } else if i > k {
            *pw.get(i - 1)?
        } else {
            let (ki, kip) = (*knots.get(i)?, *knots.get(i + p)?);
            let a = (u - ki) / (kip - ki);
            let (lo, hi) = (pw.get(i.checked_sub(1)?)?, pw.get(i)?);
            [
                (1.0 - a) * lo[0] + a * hi[0],
                (1.0 - a) * lo[1] + a * hi[1],
                (1.0 - a) * lo[2] + a * hi[2],
                (1.0 - a) * lo[3] + a * hi[3],
            ]
        };
        q.push(point);
    }
    let mut kn = knots.to_vec();
    kn.insert(k + 1, u);
    Some((q, kn))
}

/// A B-spline whose interior knots were inserted into a Bezier curve, so that they are
/// removable; one control point is then moved by about the removal tolerance or more.
fn gen_removable(rng: &mut Rng) -> In {
    let p = 1 + rng.below(4) as usize;
    let scale = *rng.choose(&[1.0e-4, 1.0, 1.0, 1.0, 1.0e4]).unwrap_or(&1.0);
    let collinear = rng.chance(0.2);
    let dir = rng.point3(-1.0, 1.0);
    let rational = rng.chance(0.3);
    let mut pw: Vec<[f64; 4]> = (0..=p)
        .map(|i| {
            let x = if collinear {
                let t = i as f64 / p as f64;
                [dir[0] * t, dir[1] * t, dir[2] * t]
            } else {
                rng.point3(-1.0, 1.0)
            };
            let w = if rational { rng.uniform(0.5, 2.0) } else { 1.0 };
            [x[0] * scale * w, x[1] * scale * w, x[2] * scale * w, w]
        })
        .collect();
    let mut knots: Vec<f64> = std::iter::repeat_n(0.0, p + 1)
        .chain(std::iter::repeat_n(1.0, p + 1))
        .collect();
    for _ in 0..=rng.below(5) {
        // a new knot, or (sometimes) one more copy of an earlier one
        let interior: Vec<f64> = knots
            .iter()
            .copied()
            .filter(|&t| t > 0.0 && t < 1.0)
            .collect();
        let u = match rng.choose(&interior) {
            Some(&t) if rng.chance(0.3) => t,
            _ => rng.uniform(0.05, 0.95),
        };
        if knots.iter().filter(|&&t| t == u).count() >= p {
            continue;
        }
        if let Some((q, kn)) = insert_knot(&pw, &knots, p, u) {
            (pw, knots) = (q, kn);
        }
    }
    // move one interior control point by a multiple of the scale
    let eps = *rng
        .choose(&[0.0, 0.0, 1.0e-9, 1.0e-7, 2.5e-7, 1.0e-6, 1.0e-5, 1.0e-3])
        .unwrap_or(&0.0);
    if pw.len() > 2 && eps > 0.0 {
        let i = 1 + rng.below(pw.len() as u64 - 2) as usize;
        let c = rng.below(3) as usize;
        if let Some(q) = pw.get_mut(i) {
            let w = q[3];
            if let Some(x) = q.get_mut(c) {
                *x += eps * scale.max(1.0) * w;
            }
        }
    }
    let mut uniq: Vec<f64> = Vec::new();
    let mut mults: Vec<usize> = Vec::new();
    for &t in &knots {
        if uniq.last() == Some(&t) {
            if let Some(m) = mults.last_mut() {
                *m += 1;
            }
        } else {
            uniq.push(t);
            mults.push(1);
        }
    }
    In::Canonical {
        points: pw
            .iter()
            .map(|q| p3([q[0] / q[3], q[1] / q[3], q[2] / q[3]]))
            .collect(),
        knots: uniq.into_iter().map(F).collect(),
        mults,
        weights: rational.then(|| pw.iter().map(|q| F(q[3])).collect()),
        degree: p,
        form: 6,
    }
}

/// One generated `remove_knots` case.
fn gen_remove_knots(rng: &mut Rng) -> In {
    let curve = if rng.chance(0.6) {
        gen_removable(rng)
    } else {
        loop {
            let c = gen_case(rng);
            if !matches!(c, In::Rectangle { .. } | In::Polygon { .. }) {
                break c;
            }
        }
    };
    In::RemoveKnots {
        curve: Box::new(curve),
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "primitive.api_curves"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        let mut cases = default_cases(self, &ctx)?;
        let unit = "primitive.api_curves/remove_knots";
        for i in 0..REMOVE_KNOTS_GENERATED {
            let seed = CaseContext::seed_for(unit, i);
            let mut rng = Rng::new(seed);
            let inputs = serde_json::to_value(gen_remove_knots(&mut rng))
                .map_err(|e| HarnessError::new(e.to_string()))?;
            cases.push(Case {
                unit: self.id().to_string(),
                name: format!("remove_knots{i:04}"),
                source: crate::case::CaseSource::Generated { seed },
                inputs,
            });
        }
        Ok(cases)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}
