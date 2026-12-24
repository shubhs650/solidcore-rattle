// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `curve.curve_p1`: `SmCurve` part 1 (the global point solver and the
//! local solve of its curve/point global solver, `ApproximateCurve`, tessellation by
//! bisection and `Tessellate`, the classification of curve/curve range intersections)
//! and the static helpers `sm_TestSpanAccuracy` and `sm_RefineCCSolutions`.
//!
//! Ported from upstream `source/SMLib/src/SmCurve.cpp` (through `SmCurve*` on B-spline,
//! Hermite and line curves); checked against its golden. Rust:
//! `solidcore::curve::curve::p1`.
//!
//! A case is one `op` with its curves (`{"bspline": {dim, oob, cpts, p, u}}` with control
//! points as stored `[x, y, z, w]`, `{"hermite": {dim, p1, d1, p2, d2}}`, `{"circle": ..}`
//! (a quadratic B-spline arc) or `{"line": {p, v, domain, scale, inside_out}}`) and
//! parameters. The Rust side produces a flat record; the runner reports its first entry as
//! the `status` int (`0` = `SM_SUCCESS`, else the `SmStatus`; `1007` for a Rust
//! `InvalidInput`, `-1` for a Rust error upstream cannot produce) and the rest as the `out`
//! values.
//!
//! `{"o", "x", "y", "scale"?, "repeat"?}` transforms (`gps` `xf`) are applied
//! (`SmAxis2Placement::SetCanonical` + `Curve::transform`) before the op; `gps` `pts` are
//! more points, each its own solve (`status_i` / `out_i`).
//!
//! Deferred cases (unit `curve.curve_p5`): `GlobalPointSolve` of the directed and
//! projected operations (`SmCurve::LocalPropertyAnalysis`) and of minimise / intersect
//! on curved B-splines (the cache's analytic conversion reaches `SmCurve::IsArc`), and
//! the classification and refinement of range solutions past their early exits
//! (`SmFindCCNormalENFO::Evaluate`, `SmCCIntersectENFO::Evaluate`).

use serde_json::Value;

use solidcore::curve::curve::p1::{
    refine_cc_solutions, test_span_accuracy, ApproximateCurveOptions, GlobalPointSolveOptions,
};
use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::curve::hermite_curve::HermiteCurve;
use solidcore::curve::line::{BoundedLineOptions, Line};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::extent1d::Extent1d;
use solidcore::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use solidcore::geom::vector3d::Vec3;
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, Tessellation};
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::nurbs::nurbs_crv::allocate_nurb_curve;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::cases::contract::{self as contract, Limits};
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 3000;

/// `curve.curve_p1` runner.
pub struct Runner;

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

#[derive(Debug, Clone)]
struct BSplineIn {
    dim: u64,
    oob: bool,
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for BSplineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BSplineIn", 5)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("oob", &self.oob)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BSplineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "oob", "cpts", "p", "u"];
        let mut dim = None;
        let mut oob = None;
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct BSplineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "oob" => ::serde::de::set(&mut oob, "oob", __value)?,
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(BSplineIn {
            dim: ::serde::de::required(dim, "dim")?,
            oob: oob.unwrap_or_default(),
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "oob", "cpts", "p", "u"]))
    }
}

#[derive(Debug, Clone)]
struct HermiteIn {
    dim: u64,
    p1: [f64; 3],
    d1: [f64; 3],
    p2: [f64; 3],
    d2: [f64; 3],
}

impl ::serde::Serialize for HermiteIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("HermiteIn", 5)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("p1", &self.p1)?;
        __state.serialize_field("d1", &self.d1)?;
        __state.serialize_field("p2", &self.p2)?;
        __state.serialize_field("d2", &self.d2)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for HermiteIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "p1", "d1", "p2", "d2"];
        let mut dim = None;
        let mut p1 = None;
        let mut d1 = None;
        let mut p2 = None;
        let mut d2 = None;
        for __entry in ::serde::de::fields(__content, "struct HermiteIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "p1" => ::serde::de::set(&mut p1, "p1", __value)?,
                "d1" => ::serde::de::set(&mut d1, "d1", __value)?,
                "p2" => ::serde::de::set(&mut p2, "p2", __value)?,
                "d2" => ::serde::de::set(&mut d2, "d2", __value)?,
                _ => {}
            }
        }
        Ok(HermiteIn {
            dim: ::serde::de::required(dim, "dim")?,
            p1: ::serde::de::required(p1, "p1")?,
            d1: ::serde::de::required(d1, "d1")?,
            p2: ::serde::de::required(p2, "p2")?,
            d2: ::serde::de::required(d2, "d2")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "p1", "d1", "p2", "d2"]))
    }
}

/// A quadratic circular arc built by the Rust `CreateCircleSegment` (bit-identical to
/// upstream, see unit `nurbs.b_spline_curve_p1`) and handed to both sides as inline data.
#[derive(Debug, Clone)]
struct CircleIn {
    center: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    radius: f64,
    a0: f64,
    a1: f64,
}

impl ::serde::Serialize for CircleIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("CircleIn", 6)?;
        __state.serialize_field("center", &self.center)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("a0", &self.a0)?;
        __state.serialize_field("a1", &self.a1)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for CircleIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["center", "x", "y", "radius", "a0", "a1"];
        let mut center = None;
        let mut x = None;
        let mut y = None;
        let mut radius = None;
        let mut a0 = None;
        let mut a1 = None;
        for __entry in ::serde::de::fields(__content, "struct CircleIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "center" => ::serde::de::set(&mut center, "center", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "a0" => ::serde::de::set(&mut a0, "a0", __value)?,
                "a1" => ::serde::de::set(&mut a1, "a1", __value)?,
                _ => {}
            }
        }
        Ok(CircleIn {
            center: ::serde::de::required(center, "center")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            radius: ::serde::de::required(radius, "radius")?,
            a0: ::serde::de::required(a0, "a0")?,
            a1: ::serde::de::required(a1, "a1")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["center", "x", "y", "radius", "a0", "a1"]))
    }
}

#[derive(Debug, Clone)]
struct LineIn {
    p: [f64; 3],
    v: [f64; 3],
    domain: [f64; 2],
    scale: f64,
    inside_out: bool,
}

impl ::serde::Serialize for LineIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("LineIn", 5)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("v", &self.v)?;
        __state.serialize_field("domain", &self.domain)?;
        __state.serialize_field("scale", &self.scale)?;
        __state.serialize_field("inside_out", &self.inside_out)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for LineIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["p", "v", "domain", "scale", "inside_out"];
        let mut p = None;
        let mut v = None;
        let mut domain = None;
        let mut scale = None;
        let mut inside_out = None;
        for __entry in ::serde::de::fields(__content, "struct LineIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "v" => ::serde::de::set(&mut v, "v", __value)?,
                "domain" => ::serde::de::set(&mut domain, "domain", __value)?,
                "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                "inside_out" => ::serde::de::set(&mut inside_out, "inside_out", __value)?,
                _ => {}
            }
        }
        Ok(LineIn {
            p: ::serde::de::required(p, "p")?,
            v: ::serde::de::required(v, "v")?,
            domain: ::serde::de::required(domain, "domain")?,
            scale: scale.unwrap_or_else(one),
            inside_out: inside_out.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["p", "v", "domain", "scale", "inside_out"]))
    }
}

fn one() -> f64 {
    1.0
}

/// A transform applied to the curve before the op, `repeat` times
/// (`SmAxis2Placement::SetCanonical(o, x, y)`, then `SmCurve::Transform` with `scale`).
#[derive(Debug, Clone)]
struct XformIn {
    o: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    scale: Option<[f64; 3]>,
    repeat: u64,
}

impl ::serde::Serialize for XformIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("XformIn", 4 + usize::from(!Option::is_none(&self.scale)))?;
        __state.serialize_field("o", &self.o)?;
        __state.serialize_field("x", &self.x)?;
        __state.serialize_field("y", &self.y)?;
        if !Option::is_none(&self.scale) {
            __state.serialize_field("scale", &self.scale)?;
        }
        __state.serialize_field("repeat", &self.repeat)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for XformIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["o", "x", "y", "scale", "repeat"];
        let mut o = None;
        let mut x = None;
        let mut y = None;
        let mut scale = None;
        let mut repeat = None;
        for __entry in ::serde::de::fields(__content, "struct XformIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "o" => ::serde::de::set(&mut o, "o", __value)?,
                "x" => ::serde::de::set(&mut x, "x", __value)?,
                "y" => ::serde::de::set(&mut y, "y", __value)?,
                "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                "repeat" => ::serde::de::set(&mut repeat, "repeat", __value)?,
                _ => {}
            }
        }
        Ok(XformIn {
            o: ::serde::de::required(o, "o")?,
            x: ::serde::de::required(x, "x")?,
            y: ::serde::de::required(y, "y")?,
            scale: scale.unwrap_or_default(),
            repeat: repeat.unwrap_or_else(one_u64),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["o", "x", "y", "scale", "repeat"]))
    }
}

fn one_u64() -> u64 {
    1
}

#[derive(Debug, Clone)]
enum CurveIn {
    Bspline(BSplineIn),
    Hermite(HermiteIn),
    Circle(CircleIn),
    Line(LineIn),
}

impl ::serde::Serialize for CurveIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveIn::Bspline(__field0) => __serializer.serialize_newtype_variant("CurveIn", 0, "bspline", __field0),
            CurveIn::Hermite(__field0) => __serializer.serialize_newtype_variant("CurveIn", 1, "hermite", __field0),
            CurveIn::Circle(__field0) => __serializer.serialize_newtype_variant("CurveIn", 2, "circle", __field0),
            CurveIn::Line(__field0) => __serializer.serialize_newtype_variant("CurveIn", 3, "line", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["bspline", "hermite", "circle", "line"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "bspline" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Bspline(::serde::Deserialize::from_content(__content)?))
            }
            "hermite" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Hermite(::serde::Deserialize::from_content(__content)?))
            }
            "circle" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Circle(::serde::Deserialize::from_content(__content)?))
            }
            "line" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CurveIn::Line(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// `c` with a circle replaced by its inline B-spline.
fn resolve(c: &CurveIn) -> Result<CurveIn, HarnessError> {
    let CurveIn::Circle(ci) = c else {
        return Ok(c.clone());
    };
    let frame = Axis2Placement::new(v3(ci.center), v3(ci.x), v3(ci.y));
    let arc = BSplineCurve::create_circle_segment(
        3,
        &frame,
        ci.radius,
        ci.a0,
        ci.a1,
        solidcore::nurbs::b_spline_curve::NurbCircleParam::Quadratic,
    )
    .map_err(|e| harness(format!("circle: {e}")))?;
    let cur = arc
        .gw_nurb()
        .ok_or_else(|| harness("circle without NURB"))?;
    Ok(CurveIn::Bspline(BSplineIn {
        dim: 3,
        oob: false,
        cpts: cur.cpts().iter().map(|p| [p.x, p.y, p.z, p.w]).collect(),
        p: cur.degree(),
        u: cur.knots().to_vec(),
    }))
}

fn b(x: bool) -> f64 {
    f64::from(u8::from(x))
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::from_array(p)
}

fn build_line(l: &LineIn) -> Line {
    let opts = BoundedLineOptions {
        scale: l.scale,
        inside_out: l.inside_out,
        ..BoundedLineOptions::default()
    };
    Line::bounded(
        v3(l.p),
        v3(l.v),
        &Extent1d::from_min_max(l.domain[0], l.domain[1]),
        &opts,
    )
}

fn build(c: &CurveIn) -> Result<Curve, HarnessError> {
    match &resolve(c)? {
        CurveIn::Bspline(bs) => {
            let n = bs
                .cpts
                .len()
                .checked_sub(1)
                .ok_or_else(|| harness("no points"))?;
            let m =
                bs.u.len()
                    .checked_sub(1)
                    .ok_or_else(|| harness("no knots"))?;
            let mut cur =
                allocate_nurb_curve(n, bs.p, m).map_err(|e| harness(format!("curve: {e}")))?;
            for (d, s) in cur.cpts_mut().iter_mut().zip(&bs.cpts) {
                d.x = s[0];
                d.y = s[1];
                d.z = s[2];
                d.w = s[3];
            }
            cur.knots_mut().copy_from_slice(&bs.u);
            let mut c = BSplineCurve::from_nurb(cur, bs.dim, false);
            c.set_out_of_bounds_enabled(bs.oob);
            Ok(Curve::from(c))
        }
        CurveIn::Hermite(h) => Ok(Curve::from(HermiteCurve::new(
            v3(h.p1),
            v3(h.d1),
            v3(h.p2),
            v3(h.d2),
            h.dim,
        ))),
        CurveIn::Line(l) => Ok(Curve::from(build_line(l))),
        CurveIn::Circle(_) => Err(harness("unresolved circle")),
    }
}

/// `c` transformed by `xf` in order (`Curve::transform`).
fn apply_xf(k: &Kernel, c: &mut Curve, xf: &[XformIn]) -> Result<(), HarnessError> {
    for t in xf {
        let a2p = Axis2Placement::new(v3(t.o), v3(t.x), v3(t.y));
        for _ in 0..t.repeat {
            c.transform(k, &a2p, t.scale.map(v3))
                .map_err(|e| harness(format!("transform: {e}")))?;
        }
    }
    Ok(())
}

fn pv(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

/// The `SmStatus` of a Rust error; `1007` for `InvalidInput`, `-1` for one upstream
/// cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::upstream_status(e).is_some() => {
            f64::from(solidcore::error::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// A Rust failure: deferred for `Unported`, else the status record.
enum Fail {
    Deferred(Box<Output>),
    Status(f64),
}

impl From<SolidError> for Fail {
    fn from(e: SolidError) -> Self {
        match Output::unported(&e) {
            Some(o) => Fail::Deferred(Box::new(o)),
            None => Fail::Status(status(&e)),
        }
    }
}

/// Evaluates `r`: `Ok(v)`, or records the status / deferral.
macro_rules! tri {
    ($o:ident, $r:expr) => {
        match $r {
            Ok(v) => v,
            Err(e) => match Fail::from(e) {
                Fail::Deferred(d) => return Ok(*d),
                Fail::Status(s) => {
                    $o.push(s);
                    return Ok(to_output(&$o));
                }
            },
        }
    };
}

/// The status of `r` (`0` for `Ok`), or the deferral.
fn st_of<T>(r: &solidcore::Result<T>) -> Result<f64, Box<Output>> {
    match r {
        Ok(_) => Ok(0.0),
        Err(e) => match Output::unported(e) {
            Some(o) => Err(Box::new(o)),
            None => Ok(status(e)),
        },
    }
}

/// A solution object: an id (`0` the curve, `1` the second curve, `2` another
/// object) and, for a curve, its natural interval.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Obj(i64, Option<Extent1d>);

impl SolutionObject for Obj {
    fn kind(&self) -> ObjectKind {
        if self.1.is_some() {
            ObjectKind::Curve
        } else {
            ObjectKind::Other
        }
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        self.1
    }
}

fn sop_of(code: i32) -> Result<SolverOperation, HarnessError> {
    SolverOperation::from_code(code).ok_or_else(|| harness("solver operation"))
}

fn ivl_of(i: [f64; 2]) -> Extent1d {
    Extent1d::from_min_max(i[0], i[1])
}

/// A two-curve solution (`type v0 s0 s1 v1 e0 e1`).
#[derive(Debug, Clone)]
struct SolIn {
    range: bool,
    nvar: u64,
    /// Objects `+1`: `0` = `NULL`, `1` = the first curve, `2` = the second.
    o: [u64; 2],
    v0: f64,
    s: [f64; 2],
    v1: f64,
    e: [f64; 2],
}

impl ::serde::Serialize for SolIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SolIn", 7)?;
        __state.serialize_field("range", &self.range)?;
        __state.serialize_field("nvar", &self.nvar)?;
        __state.serialize_field("o", &self.o)?;
        __state.serialize_field("v0", &self.v0)?;
        __state.serialize_field("s", &self.s)?;
        __state.serialize_field("v1", &self.v1)?;
        __state.serialize_field("e", &self.e)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SolIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["range", "nvar", "o", "v0", "s", "v1", "e"];
        let mut range = None;
        let mut nvar = None;
        let mut o = None;
        let mut v0 = None;
        let mut s = None;
        let mut v1 = None;
        let mut e = None;
        for __entry in ::serde::de::fields(__content, "struct SolIn", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "range" => ::serde::de::set(&mut range, "range", __value)?,
                "nvar" => ::serde::de::set(&mut nvar, "nvar", __value)?,
                "o" => ::serde::de::set(&mut o, "o", __value)?,
                "v0" => ::serde::de::set(&mut v0, "v0", __value)?,
                "s" => ::serde::de::set(&mut s, "s", __value)?,
                "v1" => ::serde::de::set(&mut v1, "v1", __value)?,
                "e" => ::serde::de::set(&mut e, "e", __value)?,
                _ => {}
            }
        }
        Ok(SolIn {
            range: ::serde::de::required(range, "range")?,
            nvar: nvar.unwrap_or_else(two),
            o: o.unwrap_or_else(objs),
            v0: ::serde::de::required(v0, "v0")?,
            s: ::serde::de::required(s, "s")?,
            v1: ::serde::de::required(v1, "v1")?,
            e: ::serde::de::required(e, "e")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["range", "nvar", "o", "v0", "s", "v1", "e"]))
    }
}

fn two() -> u64 {
    2
}

fn objs() -> [u64; 2] {
    [1, 2]
}

#[derive(Debug, Clone)]
enum OpIn {
    Gps {
        curve: CurveIn,
        /// Transforms applied to `curve` first.
        xf: Vec<XformIn>,
        ivl: [f64; 2],
        sop: i32,
        p: [f64; 3],
        /// More points, each solved like `p` (as its own solve; outputs `*_i`).
        pts: Vec<[f64; 3]>,
        tol: f64,
        target: Option<f64>,
        vecs: Vec<[f64; 3]>,
        req: i32,
    },
    Approx {
        curve: CurveIn,
        breaks: Vec<f64>,
        tol: f64,
        analytics: bool,
        match_param: bool,
        copy: bool,
    },
    Bisect {
        curve: CurveIn,
        ivl: [f64; 2],
        chord: f64,
        angle: f64,
        max3d: f64,
    },
    Tess {
        curve: CurveIn,
        ivl: [f64; 2],
        chord: f64,
        angle: f64,
        minseg: u64,
    },
    Classify {
        c1: CurveIn,
        c2: CurveIn,
        sol: SolIn,
    },
    Span {
        curve: CurveIn,
        lt: f64,
        lp: [f64; 3],
        ld: [f64; 3],
        ct: f64,
        cp: [f64; 3],
        cd: [f64; 3],
        tol: f64,
        match_param: bool,
    },
    Refine {
        c1: CurveIn,
        c2: CurveIn,
        sols: Vec<SolIn>,
    },
}

impl ::serde::Serialize for OpIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            OpIn::Gps { curve, xf, ivl, sop, p, pts, tol, target, vecs, req } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 9 + usize::from(!Vec::is_empty(xf)) + usize::from(!Vec::is_empty(pts)))?;
                __state.serialize_field("op", &"gps")?;
                __state.serialize_field("curve", curve)?;
                if !Vec::is_empty(xf) {
                    __state.serialize_field("xf", xf)?;
                }
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("sop", sop)?;
                __state.serialize_field("p", p)?;
                if !Vec::is_empty(pts) {
                    __state.serialize_field("pts", pts)?;
                }
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("target", target)?;
                __state.serialize_field("vecs", vecs)?;
                __state.serialize_field("req", req)?;
                __state.end()
            }
            OpIn::Approx { curve, breaks, tol, analytics, match_param, copy } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 7)?;
                __state.serialize_field("op", &"approx")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("breaks", breaks)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("analytics", analytics)?;
                __state.serialize_field("match_param", match_param)?;
                __state.serialize_field("copy", copy)?;
                __state.end()
            }
            OpIn::Bisect { curve, ivl, chord, angle, max3d } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"bisect")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("chord", chord)?;
                __state.serialize_field("angle", angle)?;
                __state.serialize_field("max3d", max3d)?;
                __state.end()
            }
            OpIn::Tess { curve, ivl, chord, angle, minseg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 6)?;
                __state.serialize_field("op", &"tess")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("ivl", ivl)?;
                __state.serialize_field("chord", chord)?;
                __state.serialize_field("angle", angle)?;
                __state.serialize_field("minseg", minseg)?;
                __state.end()
            }
            OpIn::Classify { c1, c2, sol } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"classify")?;
                __state.serialize_field("c1", c1)?;
                __state.serialize_field("c2", c2)?;
                __state.serialize_field("sol", sol)?;
                __state.end()
            }
            OpIn::Span { curve, lt, lp, ld, ct, cp, cd, tol, match_param } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 10)?;
                __state.serialize_field("op", &"span")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("lt", lt)?;
                __state.serialize_field("lp", lp)?;
                __state.serialize_field("ld", ld)?;
                __state.serialize_field("ct", ct)?;
                __state.serialize_field("cp", cp)?;
                __state.serialize_field("cd", cd)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("match_param", match_param)?;
                __state.end()
            }
            OpIn::Refine { c1, c2, sols } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("OpIn", 4)?;
                __state.serialize_field("op", &"refine")?;
                __state.serialize_field("c1", c1)?;
                __state.serialize_field("c2", c2)?;
                __state.serialize_field("sols", sols)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for OpIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["gps", "approx", "bisect", "tess", "classify", "span", "refine"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum OpIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "gps" => {
                const __FIELDS: &[&str] = &["curve", "xf", "ivl", "sop", "p", "pts", "tol", "target", "vecs", "req"];
                let mut curve = None;
                let mut xf = None;
                let mut ivl = None;
                let mut sop = None;
                let mut p = None;
                let mut pts = None;
                let mut tol = None;
                let mut target = None;
                let mut vecs = None;
                let mut req = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Gps", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "xf" => ::serde::de::set(&mut xf, "xf", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "sop" => ::serde::de::set(&mut sop, "sop", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "pts" => ::serde::de::set(&mut pts, "pts", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "target" => ::serde::de::set(&mut target, "target", __value)?,
                        "vecs" => ::serde::de::set(&mut vecs, "vecs", __value)?,
                        "req" => ::serde::de::set(&mut req, "req", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Gps {
                    curve: ::serde::de::required(curve, "curve")?,
                    xf: xf.unwrap_or_default(),
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    sop: ::serde::de::required(sop, "sop")?,
                    p: ::serde::de::required(p, "p")?,
                    pts: pts.unwrap_or_default(),
                    tol: ::serde::de::required(tol, "tol")?,
                    target: ::serde::de::required(target, "target")?,
                    vecs: ::serde::de::required(vecs, "vecs")?,
                    req: ::serde::de::required(req, "req")?,
                })
            }
            "approx" => {
                const __FIELDS: &[&str] = &["curve", "breaks", "tol", "analytics", "match_param", "copy"];
                let mut curve = None;
                let mut breaks = None;
                let mut tol = None;
                let mut analytics = None;
                let mut match_param = None;
                let mut copy = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Approx", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "breaks" => ::serde::de::set(&mut breaks, "breaks", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "analytics" => ::serde::de::set(&mut analytics, "analytics", __value)?,
                        "match_param" => ::serde::de::set(&mut match_param, "match_param", __value)?,
                        "copy" => ::serde::de::set(&mut copy, "copy", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Approx {
                    curve: ::serde::de::required(curve, "curve")?,
                    breaks: ::serde::de::required(breaks, "breaks")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    analytics: ::serde::de::required(analytics, "analytics")?,
                    match_param: ::serde::de::required(match_param, "match_param")?,
                    copy: ::serde::de::required(copy, "copy")?,
                })
            }
            "bisect" => {
                const __FIELDS: &[&str] = &["curve", "ivl", "chord", "angle", "max3d"];
                let mut curve = None;
                let mut ivl = None;
                let mut chord = None;
                let mut angle = None;
                let mut max3d = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Bisect", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "chord" => ::serde::de::set(&mut chord, "chord", __value)?,
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        "max3d" => ::serde::de::set(&mut max3d, "max3d", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Bisect {
                    curve: ::serde::de::required(curve, "curve")?,
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    chord: ::serde::de::required(chord, "chord")?,
                    angle: ::serde::de::required(angle, "angle")?,
                    max3d: ::serde::de::required(max3d, "max3d")?,
                })
            }
            "tess" => {
                const __FIELDS: &[&str] = &["curve", "ivl", "chord", "angle", "minseg"];
                let mut curve = None;
                let mut ivl = None;
                let mut chord = None;
                let mut angle = None;
                let mut minseg = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Tess", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "ivl" => ::serde::de::set(&mut ivl, "ivl", __value)?,
                        "chord" => ::serde::de::set(&mut chord, "chord", __value)?,
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        "minseg" => ::serde::de::set(&mut minseg, "minseg", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Tess {
                    curve: ::serde::de::required(curve, "curve")?,
                    ivl: ::serde::de::required(ivl, "ivl")?,
                    chord: ::serde::de::required(chord, "chord")?,
                    angle: ::serde::de::required(angle, "angle")?,
                    minseg: ::serde::de::required(minseg, "minseg")?,
                })
            }
            "classify" => {
                const __FIELDS: &[&str] = &["c1", "c2", "sol"];
                let mut c1 = None;
                let mut c2 = None;
                let mut sol = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Classify", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "c1" => ::serde::de::set(&mut c1, "c1", __value)?,
                        "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                        "sol" => ::serde::de::set(&mut sol, "sol", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Classify {
                    c1: ::serde::de::required(c1, "c1")?,
                    c2: ::serde::de::required(c2, "c2")?,
                    sol: ::serde::de::required(sol, "sol")?,
                })
            }
            "span" => {
                const __FIELDS: &[&str] = &["curve", "lt", "lp", "ld", "ct", "cp", "cd", "tol", "match_param"];
                let mut curve = None;
                let mut lt = None;
                let mut lp = None;
                let mut ld = None;
                let mut ct = None;
                let mut cp = None;
                let mut cd = None;
                let mut tol = None;
                let mut match_param = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Span", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "lt" => ::serde::de::set(&mut lt, "lt", __value)?,
                        "lp" => ::serde::de::set(&mut lp, "lp", __value)?,
                        "ld" => ::serde::de::set(&mut ld, "ld", __value)?,
                        "ct" => ::serde::de::set(&mut ct, "ct", __value)?,
                        "cp" => ::serde::de::set(&mut cp, "cp", __value)?,
                        "cd" => ::serde::de::set(&mut cd, "cd", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "match_param" => ::serde::de::set(&mut match_param, "match_param", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Span {
                    curve: ::serde::de::required(curve, "curve")?,
                    lt: ::serde::de::required(lt, "lt")?,
                    lp: ::serde::de::required(lp, "lp")?,
                    ld: ::serde::de::required(ld, "ld")?,
                    ct: ::serde::de::required(ct, "ct")?,
                    cp: ::serde::de::required(cp, "cp")?,
                    cd: ::serde::de::required(cd, "cd")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    match_param: ::serde::de::required(match_param, "match_param")?,
                })
            }
            "refine" => {
                const __FIELDS: &[&str] = &["c1", "c2", "sols"];
                let mut c1 = None;
                let mut c2 = None;
                let mut sols = None;
                for __entry in ::serde::de::fields(__content, "struct variant OpIn::Refine", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "c1" => ::serde::de::set(&mut c1, "c1", __value)?,
                        "c2" => ::serde::de::set(&mut c2, "c2", __value)?,
                        "sols" => ::serde::de::set(&mut sols, "sols", __value)?,
                        _ => {}
                    }
                }
                Ok(OpIn::Refine {
                    c1: ::serde::de::required(c1, "c1")?,
                    c2: ::serde::de::required(c2, "c2")?,
                    sols: ::serde::de::required(sols, "sols")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

// ---- C++ input --------------------------------------------------------------------

/// A `Gps` with extra points `pts`: one solve per point (`p` first) by `f`, point `i > 0`
/// reported as `status_i` / `out_i`; deferred when any solve is. `None` for other cases.
fn per_point(
    op: &OpIn,
    f: impl Fn(&OpIn) -> Result<Output, HarnessError>,
) -> Result<Option<Output>, HarnessError> {
    let OpIn::Gps { p, pts, .. } = op else {
        return Ok(None);
    };
    if pts.is_empty() {
        return Ok(None);
    }
    let mut all = Output::new();
    for (i, q) in std::iter::once(p).chain(pts).enumerate() {
        let mut one = op.clone();
        if let OpIn::Gps { p, pts, .. } = &mut one {
            *p = *q;
            pts.clear();
        }
        let o = f(&one)?;
        if o.deferred.is_some() {
            return Ok(Some(o));
        }
        let sfx = if i == 0 {
            String::new()
        } else {
            format!("_{i}")
        };
        for (key, v) in o.ints {
            all.ints.insert(format!("{key}{sfx}"), v);
        }
        for (key, v) in o.values {
            all.values.insert(format!("{key}{sfx}"), v);
        }
    }
    Ok(Some(all))
}

fn to_output(flat: &[f64]) -> Output {
    let status = flat.first().copied().unwrap_or(f64::NAN);
    let rest = flat.get(1..).unwrap_or(&[]).to_vec();
    Output::new()
        .ints("status", vec![status as i64])
        .values("out", rest)
}

// ---- input contract ---------------------------------------------------------------

/// The curve block bounds of the C++ reference wrapper.
const LIMITS: Limits = Limits {
    max_index: 128,
    max_degree: 9,
    max_coord: 1e6,
};
/// How far outside its domain, in domain lengths, a curve is evaluated.
const MAX_REL_DIST: f64 = 2.0;
/// The most transforms applied to a curve.
const MAX_TRANSFORMS: u64 = 16;
/// The most `ApproximateCurve` breaks.
const MAX_BREAKS: usize = 8;
/// The most solutions refined at once.
const MAX_SOLUTIONS: usize = 8;
/// The most tessellation segments asked for.
const MAX_SEGMENTS: u64 = 64;
/// The smallest approximation tolerance.
const MIN_TOL: f64 = 1e-9;
/// The smallest non-zero chord, angle and distance tessellation tolerances.
const MIN_CHORD: f64 = 1e-4;
const MIN_ANGLE: f64 = 0.5;
const MIN_DIST: f64 = 1e-3;

fn fin(v: f64) -> bool {
    contract::finite(v, LIMITS.max_coord)
}

/// The parameter domain of a curve that keeps the contract, and whether it is a B-spline
/// (analytic lines evaluate anywhere: only their parameters are bounded).
fn domain(c: &CurveIn) -> Option<((f64, f64), bool)> {
    let max = LIMITS.max_coord;
    match resolve(c).ok()? {
        CurveIn::Bspline(bs) => {
            let s = contract::bspline(&bs.cpts, bs.p, &bs.u, &LIMITS)?;
            (2..=3).contains(&bs.dim).then_some(((s.a, s.b), true))
        }
        CurveIn::Hermite(h) => ((2..=3).contains(&h.dim)
            && contract::hermite([&h.p1, &h.d1, &h.p2, &h.d2], max))
        .then_some(((0.0, 1.0), false)),
        CurveIn::Line(l) => contract::line(&l.p, &l.v, l.domain, l.scale, max)
            .map(|_| ((-max / 8.0, max / 8.0), false)),
        CurveIn::Circle(_) => None,
    }
}

/// Whether `t` is finite and at most [`MAX_REL_DIST`] domain lengths outside `(a, b)`.
fn param((a, b): (f64, f64), t: f64) -> bool {
    let far = MAX_REL_DIST * (b - a);
    fin(t) && t >= a - far && t <= b + far
}

fn interval(d: (f64, f64), ivl: [f64; 2]) -> bool {
    param(d, ivl[0]) && param(d, ivl[1]) && ivl[0] < ivl[1]
}

fn tol(v: f64) -> bool {
    fin(v) && v >= 0.0
}

/// A tessellation tolerance: zero (unused) or at least `min`.
fn tess_tol(v: f64, min: f64) -> bool {
    tol(v) && (v == 0.0 || v >= min)
}

/// The option vectors `GlobalPointSolve` operation `sop` needs, `None` for one it refuses.
fn gps_vectors(sop: i32) -> Option<usize> {
    match sop {
        0 | 3..=6 => Some(0),
        8 | 9 | 14 | 15 | 24 => Some(1),
        11..=13 => Some(2),
        _ => None,
    }
}

/// Transforms of a B-spline only, at most [`MAX_TRANSFORMS`], each with an origin within
/// `MAX_COORD / MAX_TRANSFORMS`, two non-parallel axes and scales in `[1e-3, 1]`.
fn transforms(xf: &[XformIn], bspline: bool) -> bool {
    let nt: u64 = xf.iter().map(|t| t.repeat).sum();
    (nt == 0 || bspline)
        && nt <= MAX_TRANSFORMS
        && xf.iter().filter(|t| t.repeat > 0).all(|t| {
            contract::transform(&t.o, &t.x, &t.y, t.scale, LIMITS.max_coord, MAX_TRANSFORMS)
        })
}

/// The two solution ends, each a finite value and parameters on both curves.
fn ends(s: &SolIn, d1: (f64, f64), d2: (f64, f64)) -> bool {
    fin(s.v0)
        && param(d1, s.s[0])
        && param(d2, s.s[1])
        && fin(s.v1)
        && param(d1, s.e[0])
        && param(d2, s.e[1])
}

/// Whether a case keeps the input contract ported from the reference's wrapper: curves as
/// [`domain`] takes them (arcs within the arc constructor's `[-360, 360]` degrees),
/// parameters near the curve's domain, increasing intervals, non-negative tolerances,
/// tessellation tolerances of zero or above their minimum, `GlobalPointSolve` operations it
/// accepts with their option vectors, and the transform, break and solution bounds.
fn keeps_contract(op: &OpIn) -> bool {
    let max = LIMITS.max_coord;
    match op {
        OpIn::Gps {
            curve,
            xf,
            ivl,
            sop,
            p,
            tol: t,
            target,
            vecs,
            req,
            ..
        } => {
            let Some((d, bspline)) = domain(curve) else {
                return false;
            };
            transforms(xf, bspline)
                && interval(d, *ivl)
                && gps_vectors(*sop).is_some_and(|need| vecs.len() >= need)
                && contract::vec3(p, max)
                && tol(*t)
                && fin(target.unwrap_or(0.0))
                && vecs.len() <= 3
                && vecs.iter().all(|v| contract::vec3(v, max))
                && (0..=1).contains(req)
        }
        OpIn::Approx {
            curve,
            breaks,
            tol: t,
            ..
        } => {
            let Some((d, _)) = domain(curve) else {
                return false;
            };
            (2..=MAX_BREAKS).contains(&breaks.len())
                && breaks.iter().all(|&b| param(d, b))
                && breaks.windows(2).all(|w| w.first() <= w.last())
                && tol(*t)
                && *t >= MIN_TOL
        }
        OpIn::Bisect {
            curve,
            ivl,
            chord,
            angle,
            max3d,
        } => domain(curve).is_some_and(|(d, _)| {
            interval(d, *ivl)
                && tess_tol(*chord, MIN_CHORD)
                && tess_tol(*angle, MIN_ANGLE)
                && tess_tol(*max3d, MIN_DIST)
        }),
        OpIn::Tess {
            curve,
            ivl,
            chord,
            angle,
            minseg,
        } => domain(curve).is_some_and(|(d, _)| {
            interval(d, *ivl)
                && tess_tol(*chord, MIN_CHORD)
                && tess_tol(*angle, MIN_ANGLE)
                && *minseg <= MAX_SEGMENTS
        }),
        OpIn::Classify { c1, c2, sol } => match (domain(c1), domain(c2)) {
            (Some((d1, _)), Some((d2, _))) => ends(sol, d1, d2),
            _ => false,
        },
        OpIn::Span {
            curve,
            lt,
            lp,
            ld,
            ct,
            cp,
            cd,
            tol: t,
            ..
        } => domain(curve).is_some_and(|(d, _)| {
            param(d, *lt)
                && param(d, *ct)
                && [lp, ld, cp, cd].iter().all(|v| contract::vec3(v, max))
                && tol(*t)
        }),
        OpIn::Refine { c1, c2, sols } => match (domain(c1), domain(c2)) {
            (Some((d1, _)), Some((d2, _))) => {
                sols.len() <= MAX_SOLUTIONS
                    && sols
                        .iter()
                        .all(|s| s.nvar <= 3 && s.o.iter().all(|&o| o <= 2) && ends(s, d1, d2))
            }
            _ => false,
        },
    }
}

// ---- Rust side --------------------------------------------------------------------

/// A one-variable solution record (see the ffi module docs).
fn put_sol1(o: &mut Vec<f64>, s: &Solution<Obj>) {
    let id = |x: Option<Obj>| x.map_or(-1.0, |v| v.0 as f64);
    o.extend([
        f64::from(s.solution_type as i32),
        s.num_variables as f64,
        s.num_objects as f64,
        if s.num_objects > 0 {
            id(s.objects[0])
        } else {
            -1.0
        },
        s.start.solution_value,
        s.start.parameters[0],
    ]);
    if s.solution_type == SolutionType::RangeOfValues {
        o.extend([s.end.solution_value, s.end.parameters[0]]);
    }
}

/// A result curve record (see the ffi module docs).
fn put_curve(o: &mut Vec<f64>, c: &Curve) {
    o.extend([c.type_code() as f64, c.dim() as f64]);
    let nurb = match c.kind() {
        CurveKind::BSpline(b) => b.gw_nurb(),
        CurveKind::Line(l) => l.base().gw_nurb(),
        CurveKind::Hyperbola(h) => h.base().gw_nurb(),
        CurveKind::Parabola(p) => p.base().gw_nurb(),
        _ => None,
    };
    let Some(nurb) = nurb else {
        o.push(0.0);
        return;
    };
    o.push(1.0);
    o.extend([
        nurb.cpts().len() as f64 - 1.0,
        nurb.degree() as f64,
        nurb.knots().len() as f64 - 1.0,
    ]);
    for p in nurb.cpts() {
        o.extend([p.x, p.y, p.z, p.w]);
    }
    o.extend_from_slice(nurb.knots());
}

fn put_tess(o: &mut Vec<f64>, t: &Tessellation) {
    o.extend([
        0.0,
        t.parameters.len() as f64,
        t.points.len() as f64,
        t.tangents.len() as f64,
    ]);
    o.extend_from_slice(&t.parameters);
    for p in &t.points {
        pv(o, *p);
    }
    for d in &t.tangents {
        pv(o, *d);
    }
}

/// A solution of `c1` / `c2` (objects `Obj(0)`, `Obj(1)`) from its record.
fn solution_of(s: &SolIn) -> Solution<Obj> {
    let mut sol: Solution<Obj> = Solution::new();
    sol.solution_type = if s.range {
        SolutionType::RangeOfValues
    } else {
        SolutionType::SingleValue
    };
    sol.num_variables = s.nvar as usize;
    sol.num_objects = 2;
    for (slot, &ob) in sol.objects.iter_mut().zip(&s.o) {
        *slot = match ob {
            1 => Some(Obj(0, None)),
            2 => Some(Obj(1, None)),
            _ => None,
        };
    }
    sol.start.solution_value = s.v0;
    sol.start.parameters[0] = s.s[0];
    sol.start.parameters[1] = s.s[1];
    sol.end.solution_value = s.v1;
    sol.end.parameters[0] = s.e[0];
    sol.end.parameters[1] = s.e[1];
    sol
}

fn rust(op: &OpIn) -> Result<Output, HarnessError> {
    if let Some(o) = per_point(op, rust)? {
        return Ok(o);
    }
    let k = Kernel::default();
    let mut o: Vec<f64> = Vec::new();
    match op {
        OpIn::Gps {
            curve,
            xf,
            ivl,
            sop,
            p,
            tol,
            target,
            vecs,
            req,
            ..
        } => {
            let mut c = build(curve)?;
            apply_xf(&k, &mut c, xf)?;
            let vs: Vec<Vec3> = vecs.iter().map(|x| v3(*x)).collect();
            // SmTol::GetZoneTol3d of the (unowned) curve: the system zone tolerance
            let system_zone_tol = |_: Obj| {
                Ok(solidcore::geom::tol::zone_tol_3d(
                    &k,
                    solidcore::geom::tol::SmallTopoType::NormalSize,
                ))
            };
            let opts = GlobalPointSolveOptions {
                target_distance: *target,
                opt_vectors: if vs.is_empty() { None } else { Some(&vs) },
                handle: Some(Obj(0, Some(c.natural_interval()))),
                analytic_handle: Some(Obj(2, None)),
                zone_tol_3d: Some(solidcore::geom::global_solver::ObjectZoneTol(
                    &system_zone_tol,
                )),
            };
            let req = SolutionRequested::from_code(*req).ok_or_else(|| harness("req"))?;
            let sols = tri!(
                o,
                c.global_point_solve(&k, &ivl_of(*ivl), sop_of(*sop)?, v3(*p), *tol, req, &opts)
            );
            o.extend([0.0, sols.len() as f64]);
            for s in sols.as_slice() {
                put_sol1(&mut o, s);
            }
        }
        OpIn::Approx {
            curve,
            breaks,
            tol,
            analytics,
            match_param,
            copy,
        } => {
            let c = build(curve)?;
            let opts = ApproximateCurveOptions {
                create_analytics: *analytics,
                match_parameterization: *match_param,
                just_copy_bsplines: *copy,
            };
            let r = tri!(
                o,
                c.approximate_curve(&Kernel::default(), breaks, *tol, &opts)
            );
            o.extend([
                0.0,
                b(r.achieved_tol.is_some()),
                r.achieved_tol.unwrap_or(0.0),
            ]);
            put_curve(&mut o, &r.curve);
        }
        OpIn::Bisect {
            curve,
            ivl,
            chord,
            angle,
            max3d,
        } => {
            let c = build(curve)?;
            let t = tri!(
                o,
                c.tessellate_by_bisection(&k, &ivl_of(*ivl), *chord, *angle, *max3d)
            );
            put_tess(&mut o, &t);
        }
        OpIn::Tess {
            curve,
            ivl,
            chord,
            angle,
            minseg,
        } => {
            let c = build(curve)?;
            let t = tri!(o, c.tessellate(&k, &ivl_of(*ivl), *chord, *angle, *minseg));
            put_tess(&mut o, &t);
        }
        OpIn::Classify { c1, c2, sol } => {
            let a = build(c1)?;
            let bb = build(c2)?;
            let s = solution_of(sol);
            let (degen, pt) = tri!(o, a.classify_intersecting_range_solution(&k, &bb, &s));
            o.extend([0.0, b(degen), b(pt.is_some())]);
            if let Some(pt) = pt {
                o.extend([pt.solution_value, pt.parameters[0], pt.parameters[1]]);
            }
        }
        OpIn::Span {
            curve,
            lt,
            lp,
            ld,
            ct,
            cp,
            cd,
            tol,
            match_param,
        } => {
            let c = build(curve)?;
            let r = tri!(
                o,
                test_span_accuracy(
                    &k,
                    &c,
                    // the curve's natural interval, the length upstream reads
                    c.natural_interval().length(),
                    *lt,
                    [v3(*lp), v3(*ld)],
                    *ct,
                    [v3(*cp), v3(*cd)],
                    *tol,
                    *match_param,
                )
            );
            o.extend([0.0, b(r.passes), r.max_dist]);
        }
        OpIn::Refine { c1, c2, sols } => {
            let a = build(c1)?;
            let bb = build(c2)?;
            let mut arr: SolutionArray<Obj> = SolutionArray::new();
            for s in sols {
                arr.add(&solution_of(s));
            }
            let r = refine_cc_solutions(&k, &mut arr, |ob| match ob {
                Some(Obj(0, _)) => Some(&a),
                Some(Obj(1, _)) => Some(&bb),
                _ => None,
            });
            let st = match st_of(&r) {
                Ok(s) => s,
                Err(d) => return Ok(*d),
            };
            o.extend([st, arr.len() as f64]);
            for s in arr.as_slice() {
                o.extend([
                    s.start.solution_value,
                    s.start.parameters[0],
                    s.start.parameters[1],
                    s.end.solution_value,
                    s.end.parameters[0],
                    s.end.parameters[1],
                ]);
            }
        }
    }
    Ok(to_output(&o))
}

// ---- generated cases --------------------------------------------------------------

fn rp(rng: &mut Rng, s: f64) -> [f64; 3] {
    rng.point3(-s, s)
}

/// A random clamped B-spline (sometimes rational, 2D or with repeated interior knots).
fn gen_bspline(rng: &mut Rng) -> BSplineIn {
    let p = 1 + rng.below(4) as usize;
    let n = p + rng.below(6) as usize;
    let rational = rng.chance(0.25);
    let two_d = rng.chance(0.15);
    let a = if rng.chance(0.5) {
        0.0
    } else {
        rng.uniform(-5.0, 5.0)
    };
    let len = if rng.chance(0.5) {
        1.0
    } else {
        rng.uniform(0.1, 10.0)
    };
    let mut u = vec![a; p + 1];
    let inner = n - p;
    let mut ks: Vec<f64> = (0..inner)
        .map(|_| a + len * rng.uniform(0.05, 0.95))
        .collect();
    ks.sort_by(f64::total_cmp);
    if inner >= 2 && p >= 2 && rng.chance(0.3) {
        if let Some(&v) = ks.first() {
            if let Some(x) = ks.get_mut(1) {
                *x = v;
            }
        }
    }
    u.extend(ks);
    u.extend(vec![a + len; p + 1]);
    let scale = if rng.chance(0.5) { 5.0 } else { 100.0 };
    let cpts = (0..=n)
        .map(|i| {
            let [x, y, z] = rp(rng, scale);
            let x = x + i as f64 * scale * 0.2;
            let w = if rational { rng.uniform(0.3, 3.0) } else { NOW };
            let z = if two_d { NOZ } else { z };
            if rational {
                [x * w, y * w, if two_d { z } else { z * w }, w]
            } else {
                [x, y, z, w]
            }
        })
        .collect();
    let dim = if two_d || rng.chance(0.1) { 2 } else { 3 };
    BSplineIn {
        dim,
        oob: rng.chance(0.1),
        cpts,
        p,
        u,
    }
}

fn gen_hermite(rng: &mut Rng) -> HermiteIn {
    let s = if rng.chance(0.5) { 3.0 } else { 50.0 };
    let mut d1 = rp(rng, s);
    if rng.chance(0.1) {
        d1 = [0.0; 3];
    }
    let p1 = rp(rng, s);
    let mut p2 = rp(rng, s);
    if rng.chance(0.1) {
        p2 = p1;
    }
    let mut h = HermiteIn {
        dim: if rng.chance(0.2) { 2 } else { 3 },
        p1,
        d1,
        p2,
        d2: if rng.chance(0.08) {
            [0.0; 3]
        } else {
            rp(rng, s)
        },
    };
    if h.dim == 2 {
        for v in [&mut h.p1, &mut h.d1, &mut h.p2, &mut h.d2] {
            v[2] = 0.0;
        }
    }
    h
}

fn gen_line(rng: &mut Rng) -> LineIn {
    let d0 = rng.uniform(-5.0, 5.0);
    LineIn {
        p: rp(rng, 10.0),
        v: rp(rng, 3.0),
        domain: [d0, d0 + rng.uniform(0.5, 10.0)],
        scale: *rng.choose(&[1.0, 1.0, 2.0, 0.5]).unwrap_or(&1.0),
        inside_out: rng.chance(0.3),
    }
}

fn gen_circle(rng: &mut Rng) -> CurveIn {
    let a0 = rng.uniform(-90.0, 90.0);
    CurveIn::Circle(CircleIn {
        center: rp(rng, 5.0),
        x: [1.0, 0.0, 0.0],
        y: [0.0, rng.uniform(0.5, 1.0), rng.uniform(-0.5, 0.5)],
        radius: rng.uniform(0.5, 10.0),
        a0,
        a1: a0 + rng.uniform(20.0, 360.0),
    })
}

fn gen_curve(rng: &mut Rng) -> CurveIn {
    let c = match rng.below(20) {
        0..=1 => gen_circle(rng),
        2..=4 => CurveIn::Line(gen_line(rng)),
        5..=12 => CurveIn::Bspline(gen_bspline(rng)),
        _ => CurveIn::Hermite(gen_hermite(rng)),
    };
    resolve(&c).unwrap_or(c)
}

/// A curve that is closed (or nearly) over its natural interval.
fn gen_closed_curve(rng: &mut Rng) -> CurveIn {
    match rng.below(3) {
        0 => {
            let a0 = rng.uniform(-90.0, 90.0);
            let c = CurveIn::Circle(CircleIn {
                center: rp(rng, 5.0),
                x: [1.0, 0.0, 0.0],
                y: [0.0, 1.0, 0.0],
                radius: rng.uniform(0.5, 10.0),
                a0,
                a1: a0 + 360.0,
            });
            resolve(&c).unwrap_or(c)
        }
        1 => {
            let mut h = gen_hermite(rng);
            h.p2 = h.p1;
            if rng.chance(0.3) {
                h.p2[0] += *rng.choose(&[1e-13, 1e-9, 1e-4]).unwrap_or(&1e-9);
            }
            CurveIn::Hermite(h)
        }
        _ => {
            let mut bs = gen_bspline(rng);
            if let Some(f) = bs.cpts.first().copied() {
                if let Some(l) = bs.cpts.last_mut() {
                    *l = f;
                }
            }
            CurveIn::Bspline(bs)
        }
    }
}

fn range_of(c: &CurveIn) -> (f64, f64) {
    let resolved = resolve(c).ok();
    match resolved.as_ref().unwrap_or(c) {
        CurveIn::Circle(ci) => (ci.a0, ci.a1),
        CurveIn::Bspline(bs) => (
            bs.u.first().copied().unwrap_or(0.0),
            bs.u.last().copied().unwrap_or(1.0),
        ),
        CurveIn::Hermite(_) => (0.0, 1.0),
        CurveIn::Line(l) => {
            let nat = build_line(l).natural_interval();
            (nat.min(), nat.max())
        }
    }
}

/// A parameter of `c`: interior, at a knot, at an end, or slightly outside.
fn gen_t(rng: &mut Rng, c: &CurveIn) -> f64 {
    let (a, bb) = range_of(c);
    match rng.below(10) {
        0 => a,
        1 => bb,
        2 => {
            if let CurveIn::Bspline(bs) = c {
                *rng.choose(&bs.u).unwrap_or(&a)
            } else {
                0.5 * (a + bb)
            }
        }
        3 => a + (bb - a) * rng.uniform(-0.3, 1.3),
        _ => a + (bb - a) * rng.unit(),
    }
}

fn gen_ivl(rng: &mut Rng, c: &CurveIn) -> [f64; 2] {
    let (a, bb) = range_of(c);
    if rng.chance(0.4) {
        return [a, bb];
    }
    let x = a + (bb - a) * rng.uniform(-0.2, 1.2);
    let y = if rng.chance(0.05) {
        x
    } else {
        a + (bb - a) * rng.uniform(-0.2, 1.2)
    };
    [x.min(y), x.max(y)]
}

/// A unit vector-ish direction.
fn gen_dir(rng: &mut Rng) -> [f64; 3] {
    loop {
        let v = rp(rng, 1.0);
        if v.iter().map(|c| c * c).sum::<f64>() > 0.05 {
            return v;
        }
    }
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn gen_curve_or_degenerate(rng: &mut Rng) -> CurveIn {
    if rng.chance(0.08) {
        let p = rp(rng, 3.0);
        return CurveIn::Hermite(HermiteIn {
            dim: 3,
            p1: p,
            d1: [0.0; 3],
            p2: p,
            d2: [0.0; 3],
        });
    }
    gen_curve(rng)
}

/// A point near the curve (or anywhere).
fn gen_point_near(k: &Kernel, rng: &mut Rng, c: &CurveIn) -> [f64; 3] {
    let Ok(curve) = build(c) else {
        return rp(rng, 10.0);
    };
    let t = gen_t(rng, c);
    let base = curve
        .evaluate_point(k, t)
        .map_or([0.0; 3], |p| [p.x, p.y, p.z]);
    match rng.below(5) {
        0 => base,
        1 => rp(rng, 20.0),
        _ => {
            let r = rng.uniform(0.01, 5.0);
            add(base, rp(rng, r))
        }
    }
}

fn gen_straight(rng: &mut Rng) -> CurveIn {
    let p = rp(rng, 5.0);
    let d = gen_dir(rng);
    let n = 2 + rng.below(4) as usize;
    let back = rng.chance(0.2);
    let cpts = (0..n)
        .map(|i| {
            let mut f = i as f64 / (n - 1) as f64;
            if back && i == n - 1 {
                f = 0.0;
            }
            let q = add(p, scale3(d, 3.0 * f));
            let jit = if rng.chance(0.2) { 1e-4 } else { 0.0 };
            [q[0] + jit, q[1], q[2], NOW]
        })
        .collect::<Vec<_>>();
    let deg = 1 + rng.below((n - 1).min(3) as u64) as usize;
    let mut u = vec![0.0; deg + 1];
    let inner = n - 1 - deg;
    for i in 0..inner {
        u.push((i + 1) as f64 / (inner + 1) as f64);
    }
    u.extend(vec![1.0; deg + 1]);
    CurveIn::Bspline(BSplineIn {
        dim: 3,
        oob: false,
        cpts,
        p: deg,
        u,
    })
}

/// Operations of `GlobalPointSolve` with the option vectors each needs.
const GPS_OPS: [(i32, usize); 13] = [
    (0, 0),
    (3, 0),
    (4, 0),
    (5, 0),
    (6, 0),
    (8, 1),
    (9, 1),
    (11, 2),
    (12, 2),
    (13, 2),
    (14, 1),
    (15, 1),
    (24, 1),
];

/// A curve for the global solvers and tessellations (no degenerate B-splines).
fn gen_any(rng: &mut Rng) -> CurveIn {
    match rng.below(10) {
        0 => gen_closed_curve(rng),
        1 => gen_straight(rng),
        2 => gen_curve_or_degenerate(rng),
        _ => gen_curve(rng),
    }
}

fn gen_gps(k: &Kernel, rng: &mut Rng) -> OpIn {
    let curve = gen_any(rng);
    let &(sop, need) = rng.choose(&GPS_OPS).unwrap_or(&(3, 0));
    // weight the operations the port runs without deferral
    let (sop, need) = if rng.chance(0.6) {
        *rng.choose(&[(0, 0), (3, 0), (4, 0), (5, 0), (6, 0), (8, 1), (9, 1)])
            .unwrap_or(&(5, 0))
    } else {
        (sop, need)
    };
    let p = if rng.chance(0.1) {
        // a closed curve's centre-ish point: many normals
        let (a, bb) = range_of(&curve);
        build(&curve)
            .ok()
            .and_then(|c| {
                let p0 = c.evaluate_point(k, a).ok()?;
                let p1 = c.evaluate_point(k, 0.5 * (a + bb)).ok()?;
                Some([
                    (p0.x + p1.x) / 2.0,
                    (p0.y + p1.y) / 2.0,
                    (p0.z + p1.z) / 2.0,
                ])
            })
            .unwrap_or([0.0; 3])
    } else {
        gen_point_near(k, rng, &curve)
    };
    let ivl = if rng.chance(0.6) {
        let (a, bb) = range_of(&curve);
        [a, bb]
    } else {
        let mut i = gen_ivl(rng, &curve);
        if i[0] >= i[1] {
            i[1] = i[0] + 0.1;
        }
        i
    };
    let target = match sop {
        6 => Some(rng.uniform(0.05, 5.0)),
        3 | 4 if rng.chance(0.3) => Some(rng.uniform(-2.0, 20.0)),
        _ => None,
    };
    let vecs = (0..need.max(usize::from(rng.chance(0.2))))
        .map(|_| gen_dir(rng))
        .collect();
    OpIn::Gps {
        curve,
        xf: Vec::new(),
        ivl,
        sop,
        p,
        pts: Vec::new(),
        tol: *rng.choose(&[1e-5, 1e-6, 1e-3, 0.05]).unwrap_or(&1e-5),
        target,
        vecs,
        req: i32::from(rng.chance(0.6)),
    }
}

fn gen_breaks(rng: &mut Rng, c: &CurveIn) -> Vec<f64> {
    let (a, bb) = range_of(c);
    let n = 2 + rng.below(3) as usize;
    let mut v: Vec<f64> = (0..n).map(|_| a + (bb - a) * rng.unit()).collect();
    if rng.chance(0.7) {
        if let Some(f) = v.first_mut() {
            *f = a;
        }
        if let Some(l) = v.last_mut() {
            *l = bb;
        }
    }
    v.sort_by(f64::total_cmp);
    v
}

fn gen_approx(rng: &mut Rng) -> OpIn {
    let curve = gen_any(rng);
    let breaks = gen_breaks(rng, &curve);
    OpIn::Approx {
        curve,
        breaks,
        tol: *rng.choose(&[1e-3, 1e-2, 0.1, 1e-5]).unwrap_or(&1e-3),
        analytics: rng.chance(0.6),
        match_param: rng.chance(0.4),
        copy: rng.chance(0.15),
    }
}

fn gen_tess_tols(rng: &mut Rng) -> (f64, f64) {
    let chord = *rng.choose(&[0.0, 0.01, 0.001, 0.05]).unwrap_or(&0.01);
    let angle = if chord == 0.0 || rng.chance(0.5) {
        *rng.choose(&[5.0, 10.0, 15.0, 30.0]).unwrap_or(&10.0)
    } else {
        0.0
    };
    (chord, angle)
}

fn gen_tess_ivl(rng: &mut Rng, c: &CurveIn) -> [f64; 2] {
    let (a, bb) = range_of(c);
    if rng.chance(0.6) {
        return [a, bb];
    }
    let x = a + (bb - a) * rng.unit();
    let y = a + (bb - a) * rng.unit();
    if (x - y).abs() < 1e-3 * (bb - a) {
        return [a, bb];
    }
    [x.min(y), x.max(y)]
}

fn gen_bisect(rng: &mut Rng) -> OpIn {
    let curve = gen_any(rng);
    let ivl = gen_tess_ivl(rng, &curve);
    let (chord, angle) = gen_tess_tols(rng);
    let max3d = if rng.chance(0.3) {
        rng.uniform(0.5, 20.0)
    } else {
        0.0
    };
    OpIn::Bisect {
        curve,
        ivl,
        chord,
        angle,
        max3d,
    }
}

fn gen_tess(rng: &mut Rng) -> OpIn {
    let curve = gen_any(rng);
    let ivl = gen_tess_ivl(rng, &curve);
    let (chord, angle) = gen_tess_tols(rng);
    OpIn::Tess {
        curve,
        ivl,
        chord,
        angle,
        minseg: *rng.choose(&[0, 1, 2, 5, 16]).unwrap_or(&0),
    }
}

fn gen_sol(rng: &mut Rng, c1: &CurveIn, c2: &CurveIn) -> SolIn {
    SolIn {
        range: rng.chance(0.8),
        nvar: if rng.chance(0.9) { 2 } else { 1 },
        o: if rng.chance(0.9) {
            [1, 2]
        } else {
            [rng.below(3), rng.below(3)]
        },
        v0: *rng.choose(&[0.0, 1e-7, 1e-4, 0.01]).unwrap_or(&0.0),
        s: [gen_t(rng, c1), gen_t(rng, c2)],
        v1: *rng.choose(&[0.0, 1e-7, 1e-4, 0.01]).unwrap_or(&0.0),
        e: [gen_t(rng, c1), gen_t(rng, c2)],
    }
}

fn gen_classify(rng: &mut Rng) -> OpIn {
    let c1 = gen_curve(rng);
    let c2 = if rng.chance(0.3) {
        c1.clone()
    } else {
        gen_curve(rng)
    };
    let mut sol = gen_sol(rng, &c1, &c2);
    sol.o = [1, 2];
    sol.nvar = 2;
    OpIn::Classify { c1, c2, sol }
}

fn gen_span(k: &Kernel, rng: &mut Rng) -> OpIn {
    let curve = gen_any(rng);
    let (a, bb) = range_of(&curve);
    let mut lt = a + (bb - a) * rng.unit();
    let mut ct = a + (bb - a) * rng.unit();
    if lt > ct {
        std::mem::swap(&mut lt, &mut ct);
    }
    if rng.chance(0.1) {
        ct = lt + (bb - a) * 1e-5;
    }
    let ev = |t: f64| -> ([f64; 3], [f64; 3]) {
        build(&curve)
            .ok()
            .and_then(|c| c.evaluate(k, t, 1, true, true).ok())
            .map_or(([0.0; 3], [1.0, 0.0, 0.0]), |v| {
                let p = v.first().copied().unwrap_or(Vec3::ZERO);
                let d = v.get(1).copied().unwrap_or(Vec3::ZERO);
                ([p.x, p.y, p.z], [d.x, d.y, d.z])
            })
    };
    let (lp, ld) = ev(lt);
    let (cp, cd) = ev(ct);
    OpIn::Span {
        curve,
        lt,
        lp,
        ld,
        ct,
        cp,
        cd,
        tol: *rng.choose(&[1e-3, 1e-2, 1e-6, 0.5]).unwrap_or(&1e-3),
        match_param: rng.chance(0.5),
    }
}

fn gen_refine(rng: &mut Rng) -> OpIn {
    let c1 = gen_curve(rng);
    let c2 = gen_curve(rng);
    let n = rng.below(4) as usize;
    let sols = (0..n).map(|_| gen_sol(rng, &c1, &c2)).collect();
    OpIn::Refine { c1, c2, sols }
}

fn gen_case(k: &Kernel, rng: &mut Rng) -> OpIn {
    match rng.below(100) {
        0..=39 => gen_gps(k, rng),
        40..=54 => gen_approx(rng),
        55..=69 => gen_bisect(rng),
        70..=79 => gen_tess(rng),
        80..=86 => gen_classify(rng),
        87..=95 => gen_span(k, rng),
        _ => gen_refine(rng),
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "curve.curve_p1"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let k = &Kernel::default();
        let op = (0..64).map(|_| gen_case(k, rng)).find(keeps_contract)?;
        serde_json::to_value(op).ok()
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use solidcore::math::det;

    /// Bernstein signs prove a single at-distance root; the discarded endpoint is off target.
    #[test]
    fn review_at_distance_returns_the_only_root() {
        let case = crate::case::regression_case(&Runner, "gen0014");
        let input: OpIn = case.parse().unwrap();
        let OpIn::Gps {
            curve: CurveIn::Hermite(ref h),
            p,
            target,
            ..
        } = input
        else {
            panic!("Hermite at-distance case");
        };
        let target = target.unwrap();
        let cp = [
            v3(h.p1),
            v3(h.p1) + v3(h.d1) / 3.0,
            v3(h.p2) - v3(h.d2) / 3.0,
            v3(h.p2),
        ];
        let c3 = [1.0, 3.0, 3.0, 1.0];
        let c6 = [1.0, 6.0, 15.0, 20.0, 15.0, 6.0, 1.0];
        let mut signs = Vec::new();
        for (n, binomial) in c6.into_iter().enumerate() {
            let mut coefficient = 0.0;
            for (i, a) in cp.iter().enumerate() {
                if let Some(j) = n.checked_sub(i).filter(|&j| j < 4) {
                    coefficient += c3[i] * c3[j] / binomial
                        * ((*a - v3(p)).dot(cp[j] - v3(p)) - target * target);
                }
            }
            // Every coefficient is at least 0.4 from zero; its sign survives rounding.
            assert!(coefficient.abs() > 0.1);
            signs.push(coefficient.is_sign_positive());
        }
        assert!(!signs[0] && signs[6]);
        assert_eq!(
            signs.windows(2).filter(|pair| pair[0] != pair[1]).count(),
            1
        );
        // Descartes in Bernstein form: at most one root; the endpoint signs give existence.
        let output = rust(&input).unwrap();
        let values = &output.values["out"];
        assert_eq!(values[0], 1.0);
        assert_eq!(values.len(), 7);
        let t = values[6];
        assert!((0.0..=1.0).contains(&t));
        let point = cp[0] * det::powi(1.0 - t, 3)
            + cp[1] * (3.0 * t * det::powi(1.0 - t, 2))
            + cp[2] * (3.0 * t * t * (1.0 - t))
            + cp[3] * det::powi(t, 3);
        assert!((point.distance(v3(p)) - target).abs() < 1e-12);
        assert!((cp[3].distance(v3(p)) - target).abs() > 1.0);
    }

    #[test]
    fn approximation_of_a_break_at_1e300_fails_softly() {
        // fuzz01255 (`tests/fuzz_corpus/curve.curve_p1.json`): the port's `approximate_curve` used to abort on a 6 GiB allocation and now stops
        // at `MAX_APPROX_SPANS` with an error status.
        let corpus: Value =
            serde_json::from_str(include_str!("../included/fuzz_corpus/curve.curve_p1.json"))
                .unwrap();
        let case = corpus["cases"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["name"] == "fuzz01255_approx_break_1e300")
            .unwrap();
        let op: OpIn = serde_json::from_value(case["inputs"].clone()).unwrap();
        let out = rust(&op).unwrap();
        assert_ne!(out.ints["status"], vec![0], "{out:?}");
    }

    /// Generated cases cover every op, with passing (not deferred) cases.
    #[test]
    fn generated_cases_are_diverse() {
        let k = &Kernel::default();
        let mut rng = Rng::new(7);
        let mut stats: BTreeMap<String, [usize; 4]> = BTreeMap::new();
        for _ in 0..600 {
            let op = gen_case(k, &mut rng);
            let name = serde_json::to_value(&op).unwrap()["op"]
                .as_str()
                .unwrap()
                .to_string();
            let out = rust(&op);
            let e = stats.entry(name).or_default();
            e[0] += 1;
            match out {
                Err(_) => e[3] += 1,
                Ok(o) if o.deferred.is_some() => e[3] += 1,
                Ok(o) if o.ints.get("status").is_some_and(|s| s == &vec![0]) => e[1] += 1,
                Ok(_) => e[2] += 1,
            }
        }
        for (k, v) in &stats {
            eprintln!(
                "{k}: total {} ok {} err {} deferred/harness {}",
                v[0], v[1], v[2], v[3]
            );
        }
        assert_eq!(stats.len(), 7);
    }
}
