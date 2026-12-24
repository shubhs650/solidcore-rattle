// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.crv_offset`: the planar curve offset by point sampling
//! (`N_CrvOffsetPtSampling`).
//!
//! Ported from upstream
//! `source/SMLib/src/NL_CrvOffset.cpp`; checked against its golden. Rust: `solidcore::nurbs::crv_offset`
//! ([`Curve::offset_pt_sampling`]).
//!
//! Inputs: a curve (inline `cpts` `[x, y, z, w]`, degree `p`, knots `u`, or an upstream
//! `.smc` file `{"smc": {"$upstream_file": "crvToOffset.smc"}}`), the plane normal `b`,
//! the distance `d`, the approximation degree `deg`, `tangents` (`tan = NL_YES`), `par`
//! (`uniform`, `chord_length`, `centripetal`, `inherited`) and `tol`.
//!
//! Output keys: `status` (`0` ok, else the `NL_*_ERR` number, `1000` for upstream's
//! bare error flags, `-1` for any other error, such as the sample bound's refusal),
//! then on success `dims` (`n p m`), `cpts` (homogeneous `x y z w`) and `knots` of the
//! offset curve.
//!
//! Every run has at least [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::crv_adv::p1::BARE_FLAG_REASON;
use solidcore::nurbs::crv_basic::{ConicType, Curve};
use solidcore::nurbs::crv_common::{circ_arc, Arc};
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::crv_offset::OffsetParam;
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::{SolidError, Vec3};

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1500;

/// `nlib.crv_offset` runner.
pub struct Runner;

/// An inline curve.
#[derive(Debug, Clone)]
struct InlineCrv {
    cpts: Vec<[f64; 4]>,
    p: usize,
    u: Vec<f64>,
}

impl ::serde::Serialize for InlineCrv {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("InlineCrv", 3)?;
        __state.serialize_field("cpts", &self.cpts)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("u", &self.u)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for InlineCrv {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["cpts", "p", "u"];
        let mut cpts = None;
        let mut p = None;
        let mut u = None;
        for __entry in ::serde::de::fields(__content, "struct InlineCrv", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "u" => ::serde::de::set(&mut u, "u", __value)?,
                _ => {}
            }
        }
        Ok(InlineCrv {
            cpts: ::serde::de::required(cpts, "cpts")?,
            p: ::serde::de::required(p, "p")?,
            u: ::serde::de::required(u, "u")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["cpts", "p", "u"]))
    }
}

/// A curve input.
#[derive(Debug, Clone)]
enum CrvIn {
    /// An upstream `.smc` file (absolute path after fixture expansion).
    File { smc: String },
    /// Inline data.
    Inline(InlineCrv),
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CrvIn::File { smc } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("smc", smc)?;
                __state.end()
            }
            CrvIn::Inline(__field0) => ::serde::Serialize::serialize(__field0, __serializer),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        let __content = __content.whole()?.held();
        fn __file(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            const __FIELDS: &[&str] = &["smc"];
            let mut smc = None;
            for __entry in ::serde::de::fields(__content, "struct variant CrvIn::File", __FIELDS)? {
                let (__key, __value) = __entry?;
                match __key.as_str() {
                    "smc" => ::serde::de::set(&mut smc, "smc", __value)?,
                    _ => {}
                }
            }
            Ok(CrvIn::File {
                smc: ::serde::de::required(smc, "smc")?,
            })
        }
        if let Ok(__value) = __file(__content.clone()) {
            return Ok(__value);
        }
        fn __inline(__content: ::serde::de::Content) -> ::std::result::Result<CrvIn, ::serde::de::ContentError> {
            Ok(CrvIn::Inline(::serde::Deserialize::from_content(__content)?))
        }
        if let Ok(__value) = __inline(__content.clone()) {
            return Ok(__value);
        }
        Err(::serde::de::no_variant_matched("CrvIn"))
    }
}

/// Upstream `par` flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ParIn {
    Uniform,
    ChordLength,
    Centripetal,
    Inherited,
}

impl ::serde::Serialize for ParIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ParIn::Uniform => __serializer.serialize_unit_variant("ParIn", 0, "uniform"),
            ParIn::ChordLength => __serializer.serialize_unit_variant("ParIn", 1, "chord_length"),
            ParIn::Centripetal => __serializer.serialize_unit_variant("ParIn", 2, "centripetal"),
            ParIn::Inherited => __serializer.serialize_unit_variant("ParIn", 3, "inherited"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ParIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["uniform", "chord_length", "centripetal", "inherited"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "uniform" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ParIn::Uniform)
            }
            "chord_length" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ParIn::ChordLength)
            }
            "centripetal" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ParIn::Centripetal)
            }
            "inherited" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ParIn::Inherited)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl ParIn {
    fn par(self) -> OffsetParam {
        match self {
            ParIn::Uniform => OffsetParam::Fit(ParamMethod::Uniform),
            ParIn::ChordLength => OffsetParam::Fit(ParamMethod::ChordLength),
            ParIn::Centripetal => OffsetParam::Fit(ParamMethod::Centripetal),
            ParIn::Inherited => OffsetParam::Inherited,
        }
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    crv: CrvIn,
    b: [f64; 3],
    d: f64,
    deg: usize,
    tangents: bool,
    par: ParIn,
    tol: f64,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 7)?;
        __state.serialize_field("crv", &self.crv)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("d", &self.d)?;
        __state.serialize_field("deg", &self.deg)?;
        __state.serialize_field("tangents", &self.tangents)?;
        __state.serialize_field("par", &self.par)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["crv", "b", "d", "deg", "tangents", "par", "tol"];
        let mut crv = None;
        let mut b = None;
        let mut d = None;
        let mut deg = None;
        let mut tangents = None;
        let mut par = None;
        let mut tol = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "d" => ::serde::de::set(&mut d, "d", __value)?,
                "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                "tangents" => ::serde::de::set(&mut tangents, "tangents", __value)?,
                "par" => ::serde::de::set(&mut par, "par", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                _ => {}
            }
        }
        Ok(Inputs {
            crv: ::serde::de::required(crv, "crv")?,
            b: ::serde::de::required(b, "b")?,
            d: ::serde::de::required(d, "d")?,
            deg: ::serde::de::required(deg, "deg")?,
            tangents: tangents.unwrap_or_default(),
            par: ::serde::de::required(par, "par")?,
            tol: ::serde::de::required(tol, "tol")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["crv", "b", "d", "deg", "tangents", "par", "tol"]))
    }
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -----------------------------------------------------------------------

fn read_smc(path: &str) -> Result<InlineCrv, HarnessError> {
    let c = crate::fixtures::text_curve::read(path)?;
    Ok(InlineCrv {
        cpts: c.cpts,
        p: c.p,
        u: c.u,
    })
}

fn resolve(c: &CrvIn) -> Result<InlineCrv, HarnessError> {
    match c {
        CrvIn::File { smc } => read_smc(smc),
        CrvIn::Inline(c) => Ok(c.clone()),
    }
}

fn to_curve(c: &InlineCrv) -> Result<Curve, HarnessError> {
    let pw = c
        .cpts
        .iter()
        .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
        .collect();
    Curve::new(pw, c.p, c.u.clone()).map_err(|e| harness(format!("curve: {e}")))
}

// ---- records ----------------------------------------------------------------------

fn take<'a>(flat: &'a [f64], at: &mut usize, k: usize) -> Result<&'a [f64], HarnessError> {
    let part = at
        .checked_add(k)
        .and_then(|end| flat.get(*at..end))
        .ok_or_else(|| harness(format!("record too short ({} values)", flat.len())))?;
    *at += k;
    Ok(part)
}

fn count(x: f64) -> Result<usize, HarnessError> {
    if x.fract() != 0.0 || !(0.0..=1e8).contains(&x) {
        return Err(harness(format!("bad count {x} in record")));
    }
    Ok(x as usize)
}

/// Splits a record (status, then on success `n p m`, control points, knots).
fn to_output(flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let status = take(flat, &mut at, 1)?.to_vec();
    let ok = status == [0.0];
    let mut out = Output::new().values("status", status);
    if ok {
        let dims = take(flat, &mut at, 3)?.to_vec();
        let n = count(dims.first().copied().unwrap_or(f64::NAN))?;
        let m = count(dims.last().copied().unwrap_or(f64::NAN))?;
        out = out.values("dims", dims);
        out = out.values("cpts", take(flat, &mut at, 4 * (n + 1))?.to_vec());
        out = out.values("knots", take(flat, &mut at, m + 1)?.to_vec());
    }
    if at != flat.len() {
        return Err(harness(format!(
            "record has {} values, layout used {at}",
            flat.len()
        )));
    }
    Ok(out)
}

// ---- Rust side --------------------------------------------------------------------

/// Status of a Rust error: the NLib number, `1000` for upstream's bare error flags,
/// `-1` for anything else.
fn status(e: &SolidError) -> f64 {
    match e {
        e if nlib_number(e).is_some() => f64::from(nlib_number(e).unwrap_or_default()),
        SolidError::NotConverged { operation, .. } if operation.starts_with("nurbs::bezier") => {
            1000.0
        }
        SolidError::InvalidInput { reason, .. } | SolidError::PortInvariant { reason, .. } if *reason == BARE_FLAG_REASON => 1000.0,
        _ => -1.0,
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    to_output(&rust_record(i)?)
}

/// The Rust offset of the case's curve; the outer error is the harness's.
fn rust_offset(i: &Inputs) -> Result<solidcore::Result<Curve>, HarnessError> {
    let cur = to_curve(&resolve(&i.crv)?)?;
    let [bx, by, bz] = i.b;
    Ok(cur.offset_pt_sampling(
        Vec3::new(bx, by, bz),
        i.d,
        i.deg,
        i.tangents,
        i.par.par(),
        i.tol,
    ))
}

/// The Rust record (status, then the curve on success).
fn rust_record(i: &Inputs) -> Result<Vec<f64>, HarnessError> {
    let rec = match rust_offset(i)? {
        Ok(q) => {
            let mut o = vec![0.0, q.n() as f64, q.degree() as f64, q.m() as f64];
            for &pw in q.cpts() {
                o.extend(pw.to_array());
            }
            o.extend_from_slice(q.knots());
            o
        }
        Err(e) => vec![status(&e)],
    };
    Ok(rec)
}

// ---- generated cases --------------------------------------------------------------

/// A random rotation (orthonormal columns) from three uniform angles.
fn gen_frame(rng: &mut Rng) -> [[f64; 3]; 3] {
    let (a, b, c) = (
        rng.uniform(0.0, std::f64::consts::TAU),
        rng.uniform(0.0, std::f64::consts::TAU),
        rng.uniform(0.0, std::f64::consts::TAU),
    );
    let (sa, ca) = det::sin_cos(a);
    let (sb, cb) = det::sin_cos(b);
    let (sc, cc) = det::sin_cos(c);
    [
        [ca * cb, ca * sb * sc - sa * cc, ca * sb * cc + sa * sc],
        [sa * cb, sa * sb * sc + ca * cc, sa * sb * cc - ca * sc],
        [-sb, cb * sc, cb * cc],
    ]
}

/// A plane: origin, frame (columns 0 and 1 span it, column 2 is the normal), and
/// whether the curve is the 2D / 3D `z = 0` plane.
struct Plane {
    o: [f64; 3],
    f: [[f64; 3]; 3],
    xy: bool,
    two_d: bool,
}

impl Plane {
    fn gen(rng: &mut Rng) -> Plane {
        let xy = rng.chance(0.6);
        if xy {
            let o = rng.point3(-10.0, 10.0);
            Plane {
                o: [o[0], o[1], 0.0],
                f: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                xy,
                two_d: rng.chance(0.5),
            }
        } else {
            Plane {
                o: rng.point3(-10.0, 10.0),
                f: gen_frame(rng),
                xy,
                two_d: false,
            }
        }
    }

    fn point(&self, x: f64, y: f64) -> [f64; 3] {
        let (o, f) = (self.o, self.f);
        [
            o[0] + f[0][0] * x + f[0][1] * y,
            o[1] + f[1][0] * x + f[1][1] * y,
            o[2] + f[2][0] * x + f[2][1] * y,
        ]
    }

    fn normal(&self) -> [f64; 3] {
        [self.f[0][2], self.f[1][2], self.f[2][2]]
    }

    /// Homogeneous control point of the plane point `(x, y)` with weight `w`
    /// (`None` = non-rational).
    fn cpt(&self, x: f64, y: f64, w: Option<f64>) -> [f64; 4] {
        let [px, py, pz] = self.point(x, y);
        let pz = if self.xy { 0.0 } else { pz };
        let ww = w.unwrap_or(1.0);
        let z = if self.two_d { NOZ } else { pz * ww };
        [px * ww, py * ww, z, w.unwrap_or(NOW)]
    }
}

/// Clamped knots of degree `p` with `n - p` interior knots (some with
/// multiplicity up to `p - 1`, keeping the curve G1 for smooth polygons).
fn gen_knots(rng: &mut Rng, n: usize, p: usize) -> Vec<f64> {
    let (a, len) = if rng.chance(0.4) {
        (0.0, 1.0)
    } else {
        (rng.uniform(-5.0, 5.0), rng.uniform(0.25, 10.0))
    };
    let b = a + len;
    let mut inner: Vec<f64> = Vec::new();
    let mut remaining = n - p;
    while remaining > 0 {
        let v = a + len * rng.uniform(0.05, 0.95);
        if inner.contains(&v) {
            continue;
        }
        let mult = if p > 2 && rng.chance(0.15) {
            1 + rng.below((p - 1).min(remaining) as u64) as usize
        } else {
            1
        };
        inner.extend(std::iter::repeat_n(v, mult));
        remaining -= mult;
    }
    inner.sort_by(f64::total_cmp);
    let mut u = vec![a; p + 1];
    u.extend(inner);
    u.extend(std::iter::repeat_n(b, p + 1));
    u
}

/// A smooth planar free-form curve: control polygon from a turning walk.
fn gen_freeform(rng: &mut Rng, pl: &Plane) -> InlineCrv {
    let p = 1 + rng.below(5) as usize;
    let p = if p == 1 && rng.chance(0.7) { 3 } else { p };
    let n = p + rng.below(7) as usize;
    let rational = rng.chance(0.25);
    let scale = if rng.chance(0.2) {
        rng.uniform(0.01, 0.5)
    } else {
        rng.uniform(1.0, 20.0)
    };
    let (mut x, mut y) = (0.0, 0.0);
    let mut ang = rng.uniform(0.0, std::f64::consts::TAU);
    let turn = rng.uniform(0.1, 1.2);
    let cpts = (0..=n)
        .map(|_| {
            let w = rational.then(|| rng.uniform(0.5, 2.0));
            let c = pl.cpt(x, y, w);
            let step = scale * rng.uniform(0.5, 1.5);
            x += step * det::cos(ang);
            y += step * det::sin(ang);
            ang += rng.uniform(-turn, turn);
            c
        })
        .collect();
    InlineCrv {
        cpts,
        p,
        u: gen_knots(rng, n, p),
    }
}

/// A straight curve (collinear control points, monotone along the line).
fn gen_line(rng: &mut Rng, pl: &Plane) -> InlineCrv {
    let p = 1 + rng.below(3) as usize;
    let n = p + rng.below(3) as usize;
    let ang = rng.uniform(0.0, std::f64::consts::TAU);
    let len = rng.uniform(0.5, 30.0);
    let mut ts: Vec<f64> = (0..=n).map(|_| rng.unit()).collect();
    ts.sort_by(f64::total_cmp);
    if let Some(f) = ts.first_mut() {
        *f = 0.0;
    }
    if let Some(l) = ts.last_mut() {
        *l = 1.0;
    }
    let cpts = ts
        .iter()
        .map(|&t| pl.cpt(t * len * det::cos(ang), t * len * det::sin(ang), None))
        .collect();
    InlineCrv {
        cpts,
        p,
        u: gen_knots(rng, n, p),
    }
}

/// A circular arc or circle built by the port's `N_CreateCircArc`.
fn gen_circle(rng: &mut Rng, pl: &Plane) -> Option<InlineCrv> {
    let full = rng.chance(0.3);
    let end = if full {
        360.0
    } else {
        rng.uniform(10.0, 350.0)
    };
    let ctp = *rng.choose(&[ConicType::Quadratic, ConicType::Quartic, ConicType::Quintic])?;
    let [cx, cy, cz] = pl.point(0.0, 0.0);
    let cz = if pl.xy { 0.0 } else { cz };
    let x = Vec3::new(pl.f[0][0], pl.f[1][0], pl.f[2][0]);
    let y = Vec3::new(pl.f[0][1], pl.f[1][1], pl.f[2][1]);
    let arc = Arc {
        center: Vec3::new(cx, cy, cz),
        x,
        y,
        r: rng.uniform(0.2, 20.0),
        start: 0.0,
        end,
    };
    let mut c = circ_arc(&arc, ctp).ok()?;
    if pl.two_d {
        c.to_2d();
    }
    Some(InlineCrv {
        cpts: c.cpts().iter().map(|q| q.to_array()).collect(),
        p: c.degree(),
        u: c.knots().to_vec(),
    })
}

fn gen_inputs(rng: &mut Rng) -> Option<Inputs> {
    let pl = Plane::gen(rng);
    let kind = rng.below(10);
    let c = match kind {
        0 => gen_line(rng, &pl),
        1 => gen_circle(rng, &pl)?,
        _ => gen_freeform(rng, &pl),
    };
    let size = c
        .cpts
        .iter()
        .map(|q| {
            let w = if q[3] == NOW { 1.0 } else { q[3] };
            (q[0] / w).abs().max((q[1] / w).abs())
        })
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let mut b = pl.normal();
    match rng.below(20) {
        0 => b = [0.0, 0.0, 0.0],
        1 | 2 => b = b.map(|v| -v),
        3 => b = b.map(|v| v * rng.uniform(0.1, 10.0)),
        4 => {
            // Not the plane normal: tilted.
            let t = rng.point3(-0.3, 0.3);
            b = [b[0] + t[0], b[1] + t[1], b[2] + t[2]];
        }
        _ => {}
    }
    let d = match rng.below(10) {
        0 => 0.0,
        1 => rng.uniform(-0.5, 0.5) * size,
        _ => rng.uniform(-0.1, 0.1) * size,
    };
    let deg = match rng.below(12) {
        0 => 1,
        1..=3 => 2,
        4..=8 => 3,
        9 => 4,
        10 => 5,
        _ => 6 + rng.below(3) as usize,
    };
    let par = *rng.choose(&[
        ParIn::Inherited,
        ParIn::Inherited,
        ParIn::Uniform,
        ParIn::ChordLength,
        ParIn::Centripetal,
    ])?;
    let tol = match rng.below(30) {
        0 => 0.0,
        1 => 1.0,
        _ => *rng.choose(&[1e-1, 1e-2, 1e-3, 1e-4, 1e-5])? * size,
    };
    let tol = tol.min(1.0);
    Some(Inputs {
        crv: CrvIn::Inline(c),
        b,
        d,
        deg,
        tangents: rng.chance(0.4),
        par,
        tol,
    })
}

/// A generated case (redrawn up to 64 times while the curve cannot be built).
fn gen_case(rng: &mut Rng) -> Option<Inputs> {
    (0..64).find_map(|_| gen_inputs(rng))
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.crv_offset"
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        serde_json::to_value(gen_case(rng)?).ok()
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
    use solidcore::nurbs::crv_offset::TOO_MANY_SAMPLES_REASON;
    use std::collections::BTreeMap;

    /// The generator reaches success and the main error statuses. The only error
    /// without an `NL_*_ERR` number it reaches is the sample bound's refusal of an
    /// offset with a cusp: seed 216 offsets a cubic by 0.87 across a span whose
    /// radius of curvature falls to 1.9e-4, which needs 17 743 samples where the
    /// bound is 16 384.
    #[test]
    fn generated_cases_cover_statuses() {
        let mut tally: BTreeMap<i64, usize> = BTreeMap::new();
        for s in 0..400 {
            let mut rng = Rng::new(1000 + s);
            let Some(i) = gen_case(&mut rng) else {
                continue;
            };
            let st = rust_record(&i).unwrap()[0];
            if st == -1.0 {
                let e = rust_offset(&i).unwrap().unwrap_err();
                let bound = matches!(&e, SolidError::InvalidInput { reason, .. }
                    if *reason == TOO_MANY_SAMPLES_REASON);
                assert!(bound, "seed {s}: {e:?}");
            }
            *tally.entry(st as i64).or_default() += 1;
        }
        eprintln!("{tally:?}");
        assert!(tally.get(&0).copied().unwrap_or(0) > 200, "{tally:?}");
        assert!(tally.get(&-1).copied().unwrap_or(0) <= 1, "{tally:?}");
    }
}
