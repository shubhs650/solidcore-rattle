// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `primitive.api_curve_ops`: the `SM_API` curve utilities
//! (`SmApiCreateCurveInterpPoints`, `SmApiOffsetCurve`, `SmApiEvaluateContinuity`,
//! `SmApiMakeCurvesCompatible`, `SmApiOrderCurves`).
//!
//! Ported from upstream `source/SM_API/src/SmApiCurves.cpp`; checked against its golden.
//! Rust: `solidcore::primitive::api_curve_ops`.
//!
//! A case is one API call (`op` plus its arguments; floats may be `"NaN"`, `"inf"`,
//! `"-inf"`). Input curves are made by the `SM_API` curve constructors
//! (`primitive.api_curves`); a constructor failure records `-2` alone. The record is
//! the status (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust `InvalidInput`, `-1` for a Rust error
//! upstream cannot produce), then the result, reported as the values `rec`. A
//! continuity parameter given as `relative` is the curve's natural interval evaluated
//! there (`SmExtent1d::Evaluate`). A case that reaches an unported unit is deferred.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use serde_json::Value;

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::primitive::api_curve_ops as api;
use solidcore::primitive::api_curves;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 600;

/// `primitive.api_curve_ops` runner.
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

/// One input curve, made by an `SM_API` constructor.
#[derive(Debug, Clone)]
enum Crv {
    Curve { points: Vec<P3> },
    Circle { center: P3, radius: F },
    Arc { center: P3, radius: F, start_deg: F, end_deg: F },
    Segment { start: P3, end: P3 },
    AnalyticCircle { center: P3, radius: F },
    Rectangle { center: P3, length: F, width: F },
}

impl ::serde::Serialize for Crv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Crv::Curve { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 2)?;
                __state.serialize_field("kind", &"curve")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Crv::Circle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 3)?;
                __state.serialize_field("kind", &"circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Crv::Arc { center, radius, start_deg, end_deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 5)?;
                __state.serialize_field("kind", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start_deg", start_deg)?;
                __state.serialize_field("end_deg", end_deg)?;
                __state.end()
            }
            Crv::Segment { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 3)?;
                __state.serialize_field("kind", &"segment")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            Crv::AnalyticCircle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 3)?;
                __state.serialize_field("kind", &"analytic_circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            Crv::Rectangle { center, length, width } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Crv", 4)?;
                __state.serialize_field("kind", &"rectangle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("length", length)?;
                __state.serialize_field("width", width)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Crv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["curve", "circle", "arc", "segment", "analytic_circle", "rectangle"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Crv", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "curve" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Curve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Curve {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Circle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Circle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start_deg", "end_deg"];
                let mut center = None;
                let mut radius = None;
                let mut start_deg = None;
                let mut end_deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start_deg" => ::serde::de::set(&mut start_deg, "start_deg", __value)?,
                        "end_deg" => ::serde::de::set(&mut end_deg, "end_deg", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start_deg: ::serde::de::required(start_deg, "start_deg")?,
                    end_deg: ::serde::de::required(end_deg, "end_deg")?,
                })
            }
            "segment" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Segment", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Segment {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "analytic_circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::AnalyticCircle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::AnalyticCircle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "rectangle" => {
                const __FIELDS: &[&str] = &["center", "length", "width"];
                let mut center = None;
                let mut length = None;
                let mut width = None;
                for __entry in ::serde::de::fields(__content, "struct variant Crv::Rectangle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "length" => ::serde::de::set(&mut length, "length", __value)?,
                        "width" => ::serde::de::set(&mut width, "width", __value)?,
                        _ => {}
                    }
                }
                Ok(Crv::Rectangle {
                    center: ::serde::de::required(center, "center")?,
                    length: ::serde::de::required(length, "length")?,
                    width: ::serde::de::required(width, "width")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[derive(Debug, Clone)]
enum In {
    Interp {
        points: Vec<P3>,
        /// `SmCurveParameterizationType` code: 0 uniform, 1 chord length, 2 centripetal.
        parameterization: u32,
    },
    Offset {
        curve: Crv,
        distance: F,
    },
    Continuity {
        curve: Crv,
        parameter: F,
        /// `parameter` is relative to the curve's natural interval.
        relative: bool,
    },
    Compatible {
        curves: Vec<Crv>,
    },
    Order {
        curves: Vec<Crv>,
    },
}

impl ::serde::Serialize for In {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            In::Interp { points, parameterization } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"interp")?;
                __state.serialize_field("points", points)?;
                __state.serialize_field("parameterization", parameterization)?;
                __state.end()
            }
            In::Offset { curve, distance } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 3)?;
                __state.serialize_field("op", &"offset")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("distance", distance)?;
                __state.end()
            }
            In::Continuity { curve, parameter, relative } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 4)?;
                __state.serialize_field("op", &"continuity")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("parameter", parameter)?;
                __state.serialize_field("relative", relative)?;
                __state.end()
            }
            In::Compatible { curves } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 2)?;
                __state.serialize_field("op", &"compatible")?;
                __state.serialize_field("curves", curves)?;
                __state.end()
            }
            In::Order { curves } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("In", 2)?;
                __state.serialize_field("op", &"order")?;
                __state.serialize_field("curves", curves)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for In {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["interp", "offset", "continuity", "compatible", "order"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum In", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "interp" => {
                const __FIELDS: &[&str] = &["points", "parameterization"];
                let mut points = None;
                let mut parameterization = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Interp", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        "parameterization" => ::serde::de::set(&mut parameterization, "parameterization", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Interp {
                    points: ::serde::de::required(points, "points")?,
                    parameterization: parameterization.unwrap_or_default(),
                })
            }
            "offset" => {
                const __FIELDS: &[&str] = &["curve", "distance"];
                let mut curve = None;
                let mut distance = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Offset", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Offset {
                    curve: ::serde::de::required(curve, "curve")?,
                    distance: ::serde::de::required(distance, "distance")?,
                })
            }
            "continuity" => {
                const __FIELDS: &[&str] = &["curve", "parameter", "relative"];
                let mut curve = None;
                let mut parameter = None;
                let mut relative = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Continuity", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "parameter" => ::serde::de::set(&mut parameter, "parameter", __value)?,
                        "relative" => ::serde::de::set(&mut relative, "relative", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Continuity {
                    curve: ::serde::de::required(curve, "curve")?,
                    parameter: ::serde::de::required(parameter, "parameter")?,
                    relative: relative.unwrap_or_default(),
                })
            }
            "compatible" => {
                const __FIELDS: &[&str] = &["curves"];
                let mut curves = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Compatible", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curves" => ::serde::de::set(&mut curves, "curves", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Compatible {
                    curves: ::serde::de::required(curves, "curves")?,
                })
            }
            "order" => {
                const __FIELDS: &[&str] = &["curves"];
                let mut curves = None;
                for __entry in ::serde::de::fields(__content, "struct variant In::Order", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curves" => ::serde::de::set(&mut curves, "curves", __value)?,
                        _ => {}
                    }
                }
                Ok(In::Order {
                    curves: ::serde::de::required(curves, "curves")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn a3(p: &P3) -> [f64; 3] {
    [p[0].0, p[1].0, p[2].0]
}

fn v3(p: &P3) -> Vec3 {
    Vec3::from_array(a3(p))
}

// ---- Rust side --------------------------------------------------------------------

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

/// [`put_bspline`] of a curve of an `SmBSplineCurve` class.
fn put_curve(o: &mut Vec<f64>, c: &Curve) -> Result<(), HarnessError> {
    let base = match c.kind() {
        CurveKind::BSpline(b) => b,
        CurveKind::Line(l) => l.base(),
        CurveKind::Ellipse(e) => e.base(),
        _ => return Err(HarnessError::new("result is not an SmBSplineCurve class")),
    };
    put_bspline(o, c.type_code(), base, &c.natural_interval());
    Ok(())
}

/// How making an input curve went.
enum Made {
    /// Made (appended).
    Yes,
    /// The constructor failed: the `-2` record.
    Failed,
    /// The constructor reached an unported unit.
    Deferred(Box<Output>),
}

impl Made {
    fn of<T>(r: solidcore::Result<T>, push: impl FnOnce(T)) -> Self {
        match r {
            Ok(v) => {
                push(v);
                Self::Yes
            }
            Err(e) => match Output::unported(&e) {
                Some(d) => Self::Deferred(Box::new(d)),
                None => Self::Failed,
            },
        }
    }
}

/// The curves `c` makes, appended to `out`.
fn build(k: &Kernel, c: &Crv, out: &mut Vec<Curve>) -> Made {
    let made: solidcore::Result<Vec<Curve>> = match c {
        Crv::Curve { points } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api_curves::create_curve(&pts).map(|b| vec![Curve::from(b)])
        }
        Crv::Circle { center, radius } => {
            api_curves::create_circle(v3(center), radius.0).map(|b| vec![Curve::from(b)])
        }
        Crv::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => api_curves::create_arc(v3(center), radius.0, start_deg.0, end_deg.0)
            .map(|b| vec![Curve::from(b)]),
        Crv::Segment { start, end } => {
            api_curves::create_line_segment(v3(start), v3(end)).map(|l| vec![Curve::from(l)])
        }
        Crv::AnalyticCircle { center, radius } => {
            api_curves::create_analytic_circle(k, v3(center), radius.0)
                .map(|e| vec![Curve::from(e)])
        }
        Crv::Rectangle {
            center,
            length,
            width,
        } => api_curves::create_rectangle(v3(center), length.0, width.0)
            .map(|v| v.into_iter().map(Curve::from).collect()),
    };
    Made::of(made, |v| out.extend(v))
}

/// The B-spline curve `c` makes (kinds curve, circle, arc), as [`build`].
fn build_plain(c: &Crv, out: &mut Vec<BSplineCurve>) -> Made {
    let made = match c {
        Crv::Curve { points } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            api_curves::create_curve(&pts)
        }
        Crv::Circle { center, radius } => api_curves::create_circle(v3(center), radius.0),
        Crv::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => api_curves::create_arc(v3(center), radius.0, start_deg.0, end_deg.0),
        _ => return Made::Failed,
    };
    Made::of(made, |b| out.push(b))
}

fn record(o: Vec<f64>) -> Output {
    Output::new().values("rec", o)
}

fn failed(e: &SolidError) -> Output {
    Output::unported(e).unwrap_or_else(|| record(vec![status(e)]))
}

fn param_method(code: u32) -> Option<ParamMethod> {
    Some(match code {
        0 => ParamMethod::Uniform,
        1 => ParamMethod::ChordLength,
        2 => ParamMethod::Centripetal,
        _ => return None,
    })
}

fn rust(i: &In) -> Result<Output, HarnessError> {
    let k = crate::runner_kernel();
    // the one curve of an offset or continuity case, else the case's record
    let one = |c: &Crv| -> Result<Result<Curve, Box<Output>>, HarnessError> {
        let mut v = Vec::new();
        match build(&k, c, &mut v) {
            Made::Deferred(d) => Ok(Err(d)),
            Made::Failed => Ok(Err(Box::new(record(vec![-2.0])))),
            Made::Yes => v
                .into_iter()
                .next()
                .map(Ok)
                .ok_or_else(|| HarnessError::new("no curve built")),
        }
    };
    Ok(match i {
        In::Interp {
            points,
            parameterization,
        } => {
            let pts: Vec<Vec3> = points.iter().map(v3).collect();
            let par = param_method(*parameterization)
                .ok_or_else(|| HarnessError::new("bad parameterization"))?;
            match api::create_curve_interp_points(&pts, par) {
                Ok(c) => {
                    let mut o = vec![0.0];
                    put_bspline(&mut o, BSplineCurve::TYPE, &c, &c.natural_interval());
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
        In::Offset { curve, distance } => {
            let c = match one(curve)? {
                Ok(c) => c,
                Err(out) => return Ok(*out),
            };
            match api::offset_curve(&k, &c, distance.0) {
                Ok(r) => {
                    let mut o = vec![0.0];
                    put_curve(&mut o, &r)?;
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
        In::Continuity {
            curve,
            parameter,
            relative,
        } => {
            let c = match one(curve)? {
                Ok(c) => c,
                Err(out) => return Ok(*out),
            };
            let t = if *relative {
                c.natural_interval().evaluate(parameter.0)
            } else {
                parameter.0
            };
            match api::evaluate_continuity(&k, &c, t) {
                Ok(ct) => record(vec![0.0, f64::from(ct as i32)]),
                Err(e) => failed(&e),
            }
        }
        In::Compatible { curves } => {
            let mut v = Vec::new();
            for c in curves {
                match build_plain(c, &mut v) {
                    Made::Deferred(d) => return Ok(*d),
                    Made::Failed => return Ok(record(vec![-2.0])),
                    Made::Yes => {}
                }
            }
            match api::make_curves_compatible(&mut v) {
                Ok(()) => {
                    let mut o = vec![0.0, v.len() as f64];
                    for c in &v {
                        put_bspline(&mut o, BSplineCurve::TYPE, c, &c.natural_interval());
                    }
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
        In::Order { curves } => {
            let mut v = Vec::new();
            for c in curves {
                match build(&k, c, &mut v) {
                    Made::Deferred(d) => return Ok(*d),
                    Made::Failed => return Ok(record(vec![-2.0])),
                    Made::Yes => {}
                }
            }
            match api::order_curves(&k, &v) {
                Ok(order) => {
                    let mut o = vec![0.0, order.len() as f64];
                    o.extend(order.iter().map(|&i| i as f64));
                    record(o)
                }
                Err(e) => failed(&e),
            }
        }
    })
}

// ---- generation -------------------------------------------------------------------

fn p3(p: [f64; 3]) -> P3 {
    [F(p[0]), F(p[1]), F(p[2])]
}

/// A "nasty" float: NaN, infinities, zero, negatives, tiny or huge values.
fn nasty(rng: &mut Rng) -> f64 {
    let choices = [
        f64::NAN,
        f64::INFINITY,
        0.0,
        -1.0,
        1.0e-12,
        1.0e-7,
        1.0e12,
    ];
    rng.choose(&choices).copied().unwrap_or(0.0)
}

/// Mostly a moderate value in `[lo, hi]`, sometimes a nasty one.
fn val(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    if rng.chance(0.04) {
        nasty(rng)
    } else {
        rng.uniform(lo, hi)
    }
}

fn pt(rng: &mut Rng) -> P3 {
    if rng.chance(0.02) {
        let mut p = rng.point3(-50.0, 50.0);
        if let Some(c) = p.get_mut(rng.below(3) as usize) {
            *c = nasty(rng);
        }
        p3(p)
    } else {
        p3(rng.point3(-50.0, 50.0))
    }
}

/// A planar point (z = `z`) in a box.
fn flat(rng: &mut Rng, z: f64) -> P3 {
    p3([rng.uniform(-30.0, 30.0), rng.uniform(-30.0, 30.0), z])
}

/// One curve of the kinds up to `max` (0 curve, 1 circle, 2 arc, 3 segment, 4 analytic
/// circle), planar at `z` most of the time.
fn gen_curve(rng: &mut Rng, max: u64) -> Crv {
    let z = if rng.chance(0.8) { 0.0 } else { rng.uniform(-5.0, 5.0) };
    match rng.below(max + 1) {
        0 => {
            let n = 4 + rng.below(6) as usize;
            Crv::Curve {
                points: (0..n)
                    .map(|_| if rng.chance(0.85) { flat(rng, z) } else { pt(rng) })
                    .collect(),
            }
        }
        1 => Crv::Circle {
            center: flat(rng, z),
            radius: F(val(rng, 0.5, 30.0)),
        },
        2 => Crv::Arc {
            center: flat(rng, z),
            radius: F(val(rng, 0.5, 30.0)),
            start_deg: F(rng.uniform(-180.0, 180.0)),
            end_deg: F(rng.uniform(-180.0, 360.0)),
        },
        3 => Crv::Segment {
            start: flat(rng, z),
            end: if rng.chance(0.85) { flat(rng, z) } else { pt(rng) },
        },
        _ => Crv::AnalyticCircle {
            center: flat(rng, z),
            radius: F(val(rng, 0.5, 30.0)),
        },
    }
}

/// The segments of a closed polygon through `corners`, shuffled and some reversed.
fn polygon_loop(rng: &mut Rng, corners: &[[f64; 3]]) -> Vec<Crv> {
    let n = corners.len();
    let mut segs: Vec<Crv> = (0..n)
        .map(|i| {
            let a = corners.get(i).copied().unwrap_or([0.0; 3]);
            let b = corners.get((i + 1) % n).copied().unwrap_or([0.0; 3]);
            if rng.chance(0.3) {
                Crv::Segment {
                    start: p3(b),
                    end: p3(a),
                }
            } else {
                Crv::Segment {
                    start: p3(a),
                    end: p3(b),
                }
            }
        })
        .collect();
    // Fisher-Yates with the case's generator
    for i in (1..segs.len()).rev() {
        let j = rng.below(i as u64 + 1) as usize;
        segs.swap(i, j);
    }
    segs
}

fn gen_case(rng: &mut Rng) -> In {
    match rng.below(5) {
        0 => {
            let n = 2 + rng.below(9) as usize;
            let mut points: Vec<P3> = (0..n).map(|_| pt(rng)).collect();
            if n > 2 && rng.chance(0.1) {
                // coincident neighbours
                if let Some(&a) = points.first() {
                    if let Some(b) = points.get_mut(1) {
                        *b = a;
                    }
                }
            }
            In::Interp {
                points,
                parameterization: rng.below(3) as u32,
            }
        }
        1 => In::Offset {
            curve: gen_curve(rng, 4),
            distance: F(if rng.chance(0.1) {
                nasty(rng)
            } else {
                rng.uniform(-5.0, 5.0)
            }),
        },
        2 => {
            let relative = rng.chance(0.9);
            let parameter = if relative {
                *rng.choose(&[0.0, 0.25, 0.5, 0.75, 1.0, -0.1, 1.1])
                    .unwrap_or(&0.5)
            } else {
                rng.uniform(-1.0, 2.0)
            };
            In::Continuity {
                curve: gen_curve(rng, 4),
                parameter: F(if rng.chance(0.03) { f64::NAN } else { parameter }),
                relative,
            }
        }
        3 => {
            let n = rng.below(5) as usize;
            In::Compatible {
                curves: (0..n).map(|_| gen_curve(rng, 2)).collect(),
            }
        }
        _ => {
            let curves = match rng.below(5) {
                0 => vec![Crv::Rectangle {
                    center: flat(rng, 0.0),
                    length: F(val(rng, 0.5, 40.0)),
                    width: F(val(rng, 0.5, 40.0)),
                }],
                1 | 2 => {
                    let n = 3 + rng.below(4) as usize;
                    let c = [rng.uniform(-10.0, 10.0), rng.uniform(-10.0, 10.0)];
                    let r = rng.uniform(1.0, 20.0);
                    let corners: Vec<[f64; 3]> = (0..n)
                        .map(|i| {
                            let a = core::f64::consts::TAU * i as f64 / n as f64;
                            [c[0] + r * det::cos(a), c[1] + r * det::sin(a), 0.0]
                        })
                        .collect();
                    polygon_loop(rng, &corners)
                }
                3 => (0..2 + rng.below(3))
                    .map(|_| Crv::Circle {
                        center: flat(rng, 0.0),
                        radius: F(rng.uniform(0.5, 10.0)),
                    })
                    .collect(),
                _ => (0..rng.below(5)).map(|_| gen_curve(rng, 4)).collect(),
            };
            In::Order { curves }
        }
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "primitive.api_curve_ops"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)).ok()
    }

    fn cases(&self, ctx: &CaseContext) -> Result<Vec<Case>, HarnessError> {
        let ctx = CaseContext {
            seeds: ctx.seeds.max(MIN_GENERATED),
            ..ctx.clone()
        };
        default_cases(self, &ctx)
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        rust(&case.parse()?)
    }
}
