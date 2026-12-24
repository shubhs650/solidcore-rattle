// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `nlib.crv_approx`: the number of control points of a
//! non-rational circle (`N_CalcNumCPtsToApproxArc`), the non-rational fit of a
//! circular arc (`N_ApproxCircArcWithCrvData`) and the non-rational approximation of
//! a NURBS curve (`N_ApproxNurbsWithNonRatCrv`).
//!
//! Ported from upstream
//! `source/SMLib/src/NL_CrvApprox.cpp`; checked against its golden. Rust: `solidcore::nurbs::crv_approx`.
//!
//! Each case runs one routine (`inputs.op`). Both sides produce the same flat record
//! of doubles, split into keys: `status` (`0` ok, else the `NL_*_ERR` number, `1000`
//! for upstream's bare error flags (the recursion limit of the Bezier arc length);
//! `-1` on the Rust side for any other error, which never matches), then on success
//! `nc` (`num_cpts`) or the curve as `dims` (`n p m`), `cpts`, `knots`.
//!
//! A curve input is inline (`cpts` `[x, y, z, w]`, degree `p`, knots `u`) or an
//! upstream `.smc` file (`{"smc": {"$upstream_file": "curve0.smc"}}`). Every run has
//! at least [`MIN_GENERATED`] generated cases.

use serde_json::Value;

use solidcore::error::nurbs::nlib_number;
use solidcore::nurbs::crv_adv::p1::BARE_FLAG_REASON;
use solidcore::nurbs::crv_approx::{
    approx_circ_arc_with_crv_data, approx_nurbs_with_non_rat_crv, arc_cpts_function,
    calc_num_cpts_to_approx_arc, CircArcData,
};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_fit::p1::ParamMethod;
use solidcore::nurbs::crv_fit::p3::ParamSource;
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::util::v3;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 1500;

/// `nlib.crv_approx` runner.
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

/// The `par` flag of `N_ApproxNurbsWithNonRatCrv`.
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
    fn source(self) -> ParamSource {
        match self {
            ParIn::Uniform => ParamSource::Method(ParamMethod::Uniform),
            ParIn::ChordLength => ParamSource::Method(ParamMethod::ChordLength),
            ParIn::Centripetal => ParamSource::Method(ParamMethod::Centripetal),
            ParIn::Inherited => ParamSource::Inherited,
        }
    }
}

/// How `num_cpts` gets its surface function.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SfnMode {
    /// `sfn` NULL, `flg = NL_NO`.
    Local,
    /// `sfn` NULL, `flg = NL_YES`.
    Kept,
    /// `sfn` built by an earlier call and passed in.
    Given,
}

impl ::serde::Serialize for SfnMode {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SfnMode::Local => __serializer.serialize_unit_variant("SfnMode", 0, "local"),
            SfnMode::Kept => __serializer.serialize_unit_variant("SfnMode", 1, "kept"),
            SfnMode::Given => __serializer.serialize_unit_variant("SfnMode", 2, "given"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SfnMode {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["local", "kept", "given"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "local" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SfnMode::Local)
            }
            "kept" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SfnMode::Kept)
            }
            "given" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SfnMode::Given)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
enum Inputs {
    NumCpts {
        tol: f64,
        ang: f64,
        deg: usize,
        mode: SfnMode,
    },
    CircArc {
        cen: [f64; 3],
        x: [f64; 3],
        y: [f64; 3],
        rad: f64,
        as_: f64,
        ae: f64,
        /// Start point; on the circle when absent.
        ps: Option<[f64; 3]>,
        /// End point; on the circle when absent.
        pe: Option<[f64; 3]>,
        deg: usize,
        nc: usize,
    },
    NonRat {
        crv: CrvIn,
        tol: f64,
        deg: usize,
        par: ParIn,
        tan: bool,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::NumCpts { tol, ang, deg, mode } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"num_cpts")?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("ang", ang)?;
                __state.serialize_field("deg", deg)?;
                __state.serialize_field("mode", mode)?;
                __state.end()
            }
            Inputs::CircArc { cen, x, y, rad, as_, ae, ps, pe, deg, nc } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 11)?;
                __state.serialize_field("op", &"circ_arc")?;
                __state.serialize_field("cen", cen)?;
                __state.serialize_field("x", x)?;
                __state.serialize_field("y", y)?;
                __state.serialize_field("rad", rad)?;
                __state.serialize_field("as", as_)?;
                __state.serialize_field("ae", ae)?;
                __state.serialize_field("ps", ps)?;
                __state.serialize_field("pe", pe)?;
                __state.serialize_field("deg", deg)?;
                __state.serialize_field("nc", nc)?;
                __state.end()
            }
            Inputs::NonRat { crv, tol, deg, par, tan } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 6)?;
                __state.serialize_field("op", &"non_rat")?;
                __state.serialize_field("crv", crv)?;
                __state.serialize_field("tol", tol)?;
                __state.serialize_field("deg", deg)?;
                __state.serialize_field("par", par)?;
                __state.serialize_field("tan", tan)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["num_cpts", "circ_arc", "non_rat"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "num_cpts" => {
                const __FIELDS: &[&str] = &["tol", "ang", "deg", "mode"];
                let mut tol = None;
                let mut ang = None;
                let mut deg = None;
                let mut mode = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::NumCpts", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "ang" => ::serde::de::set(&mut ang, "ang", __value)?,
                        "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                        "mode" => ::serde::de::set(&mut mode, "mode", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::NumCpts {
                    tol: ::serde::de::required(tol, "tol")?,
                    ang: ::serde::de::required(ang, "ang")?,
                    deg: ::serde::de::required(deg, "deg")?,
                    mode: mode.unwrap_or_else(default_mode),
                })
            }
            "circ_arc" => {
                const __FIELDS: &[&str] = &["cen", "x", "y", "rad", "as", "ae", "ps", "pe", "deg", "nc"];
                let mut cen = None;
                let mut x = None;
                let mut y = None;
                let mut rad = None;
                let mut as_ = None;
                let mut ae = None;
                let mut ps = None;
                let mut pe = None;
                let mut deg = None;
                let mut nc = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::CircArc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "cen" => ::serde::de::set(&mut cen, "cen", __value)?,
                        "x" => ::serde::de::set(&mut x, "x", __value)?,
                        "y" => ::serde::de::set(&mut y, "y", __value)?,
                        "rad" => ::serde::de::set(&mut rad, "rad", __value)?,
                        "as" => ::serde::de::set(&mut as_, "as", __value)?,
                        "ae" => ::serde::de::set(&mut ae, "ae", __value)?,
                        "ps" => ::serde::de::set(&mut ps, "ps", __value)?,
                        "pe" => ::serde::de::set(&mut pe, "pe", __value)?,
                        "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                        "nc" => ::serde::de::set(&mut nc, "nc", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::CircArc {
                    cen: ::serde::de::required(cen, "cen")?,
                    x: ::serde::de::required(x, "x")?,
                    y: ::serde::de::required(y, "y")?,
                    rad: ::serde::de::required(rad, "rad")?,
                    as_: ::serde::de::required(as_, "as")?,
                    ae: ::serde::de::required(ae, "ae")?,
                    ps: ps.unwrap_or_default(),
                    pe: pe.unwrap_or_default(),
                    deg: ::serde::de::required(deg, "deg")?,
                    nc: ::serde::de::required(nc, "nc")?,
                })
            }
            "non_rat" => {
                const __FIELDS: &[&str] = &["crv", "tol", "deg", "par", "tan"];
                let mut crv = None;
                let mut tol = None;
                let mut deg = None;
                let mut par = None;
                let mut tan = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::NonRat", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "crv" => ::serde::de::set(&mut crv, "crv", __value)?,
                        "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                        "deg" => ::serde::de::set(&mut deg, "deg", __value)?,
                        "par" => ::serde::de::set(&mut par, "par", __value)?,
                        "tan" => ::serde::de::set(&mut tan, "tan", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::NonRat {
                    crv: ::serde::de::required(crv, "crv")?,
                    tol: ::serde::de::required(tol, "tol")?,
                    deg: ::serde::de::required(deg, "deg")?,
                    par: ::serde::de::required(par, "par")?,
                    tan: tan.unwrap_or_default(),
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn default_mode() -> SfnMode {
    SfnMode::Local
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

/// The point at `ang` degrees on the circle (`cen + rad cos X + rad sin Y` with the
/// axes as given, as the runner's default end points; identical on both sides).
fn circle_pt(cen: [f64; 3], x: [f64; 3], y: [f64; 3], rad: f64, ang: f64) -> [f64; 3] {
    let t = ang.to_radians();
    let (s, c) = det::sin_cos(t);
    let nx = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
    let ny = (y[0] * y[0] + y[1] * y[1] + y[2] * y[2]).sqrt();
    let (nx, ny) = (if nx > 0.0 { nx } else { 1.0 }, if ny > 0.0 { ny } else { 1.0 });
    [
        cen[0] + rad * c * x[0] / nx + rad * s * y[0] / ny,
        cen[1] + rad * c * x[1] / nx + rad * s * y[1] / ny,
        cen[2] + rad * c * x[2] / nx + rad * s * y[2] / ny,
    ]
}

/// The arc data with default end points filled in.
#[allow(clippy::too_many_arguments)]
fn arc_ends(
    cen: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    rad: f64,
    as_: f64,
    ae: f64,
    ps: Option<[f64; 3]>,
    pe: Option<[f64; 3]>,
) -> ([f64; 3], [f64; 3]) {
    (
        ps.unwrap_or_else(|| circle_pt(cen, x, y, rad, as_)),
        pe.unwrap_or_else(|| circle_pt(cen, x, y, rad, ae)),
    )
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

fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut at = 0usize;
    let a = &mut at;
    let status = take(flat, a, 1)?.to_vec();
    let ok = status == [0.0];
    let mut out = Output::new().values("status", status);
    if ok {
        if let Inputs::NumCpts { .. } = i {
            out = out.values("nc", take(flat, a, 1)?.to_vec());
        } else {
            let dims = take(flat, a, 3)?.to_vec();
            let n = count(dims.first().copied().unwrap_or(f64::NAN))?;
            let m = count(dims.last().copied().unwrap_or(f64::NAN))?;
            out = out.values("dims", dims);
            out = out.values("cpts", take(flat, a, 4 * (n + 1))?.to_vec());
            out = out.values("knots", take(flat, a, m + 1)?.to_vec());
        }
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

/// Status of a Rust error: the NLib number, `1000` for upstream's bare error flags
/// (the recursion limit of the Bezier arc length), `-1` for anything else.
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

fn push_crv(o: &mut Vec<f64>, c: &Curve) {
    o.extend([c.n() as f64, c.degree() as f64, c.m() as f64]);
    for &q in c.cpts() {
        o.extend(q.to_array());
    }
    o.extend_from_slice(c.knots());
}

fn rust_record(i: &Inputs) -> Result<Vec<f64>, HarnessError> {
    let res: Result<Vec<f64>, SolidError> = match i {
        Inputs::NumCpts {
            tol,
            ang,
            deg,
            mode,
        } => match mode {
            SfnMode::Local | SfnMode::Kept => calc_num_cpts_to_approx_arc(*tol, *ang, *deg, None),
            SfnMode::Given => arc_cpts_function(*deg)
                .and_then(|f| calc_num_cpts_to_approx_arc(*tol, *ang, *deg, Some(&f))),
        }
        .map(|nc| vec![0.0, nc as f64]),
        Inputs::CircArc {
            cen,
            x,
            y,
            rad,
            as_,
            ae,
            ps,
            pe,
            deg,
            nc,
        } => {
            let (ps, pe) = arc_ends(*cen, *x, *y, *rad, *as_, *ae, *ps, *pe);
            let arc = CircArcData {
                center: v3(*cen),
                x: v3(*x),
                y: v3(*y),
                radius: *rad,
                start_angle: *as_,
                end_angle: *ae,
                start: v3(ps),
                end: v3(pe),
            };
            approx_circ_arc_with_crv_data(&arc, *deg, *nc).map(|c| {
                let mut o = vec![0.0];
                push_crv(&mut o, &c);
                o
            })
        }
        Inputs::NonRat {
            crv,
            tol,
            deg,
            par,
            tan,
        } => {
            let cur = to_curve(&resolve(crv)?)?;
            approx_nurbs_with_non_rat_crv(&cur, *tol, *deg, par.source(), *tan).map(|c| {
                let mut o = vec![0.0];
                push_crv(&mut o, &c);
                o
            })
        }
    };
    Ok(match res {
        Ok(o) => o,
        Err(e) => vec![status(&e)],
    })
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    to_output(i, &rust_record(i)?)
}

// ---- generator --------------------------------------------------------------------

fn log_uniform(rng: &mut Rng, lo: f64, hi: f64) -> f64 {
    det::exp(rng.uniform(det::ln(lo), det::ln(hi)))
}

/// A random clamped curve: degree `1..=4`, interior knots possibly repeated (up to
/// the degree), optionally rational and/or 2D.
fn gen_curve(rng: &mut Rng) -> InlineCrv {
    let p = 1 + rng.below(4) as usize;
    let n = p + rng.below(7) as usize;
    let rational = rng.chance(0.5);
    let two_d = rng.chance(0.3);
    let scale = log_uniform(rng, 0.1, 100.0);
    let cpts = (0..=n)
        .map(|_| {
            let [x, y, z] = rng.point3(-scale, scale);
            let z = if two_d { NOZ } else { z };
            let w = if rational { rng.uniform(0.3, 3.0) } else { NOW };
            if rational {
                let zz = if two_d { NOZ } else { z * w };
                [x * w, y * w, zz, w]
            } else {
                [x, y, z, w]
            }
        })
        .collect();
    let a = rng.uniform(-5.0, 5.0);
    let len = log_uniform(rng, 0.1, 20.0);
    // Interior knots: n - p sorted values in (0, 1), some repeated (multiplicity <= p).
    let mut raw: Vec<f64> = (0..n - p).map(|_| rng.uniform(0.02, 0.98)).collect();
    raw.sort_by(f64::total_cmp);
    let mut inner: Vec<f64> = Vec::with_capacity(raw.len());
    let mut run = 1;
    for k in raw {
        let next = match inner.last().copied() {
            Some(prev) if run < p && rng.chance(0.3) => {
                run += 1;
                prev
            }
            Some(prev) => {
                run = 1;
                if k == prev {
                    (k + 1e-3).min(0.99)
                } else {
                    k
                }
            }
            None => k,
        };
        inner.push(next);
    }
    inner.sort_by(f64::total_cmp);
    let mut u = vec![a; p + 1];
    u.extend(inner.iter().map(|&t| a + t * len));
    u.extend(std::iter::repeat_n(a + len, p + 1));
    InlineCrv { cpts, p, u }
}

/// The exact rational quarter / half / full circles (degree 2, weights `cos(45)`).
fn gen_circle(rng: &mut Rng) -> InlineCrv {
    let r = log_uniform(rng, 0.1, 50.0);
    let [cx, cy, cz] = rng.point3(-10.0, 10.0);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let quarters = 1 + rng.below(4) as usize;
    let dirs = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (1.0, 0.0)];
    let mut cpts = Vec::new();
    for (k, &(dx, dy)) in dirs.iter().take(2 * quarters + 1).enumerate() {
        let wk = if k % 2 == 1 { w } else { 1.0 };
        let (x, y) = (cx + r * dx, cy + r * dy);
        cpts.push([x * wk, y * wk, cz * wk, wk]);
    }
    let mut u = vec![0.0; 3];
    for q in 1..quarters {
        let t = q as f64 / quarters as f64;
        u.extend([t, t]);
    }
    u.extend([1.0; 3]);
    InlineCrv { cpts, p: 2, u }
}

fn gen_non_rat(rng: &mut Rng) -> Inputs {
    let crv = if rng.chance(0.2) {
        gen_circle(rng)
    } else {
        gen_curve(rng)
    };
    let tol = if rng.chance(0.05) {
        1.0
    } else {
        log_uniform(rng, 1e-5, 0.2)
    };
    let deg = 1 + rng.below(5) as usize;
    let par = *rng
        .choose(&[
            ParIn::Uniform,
            ParIn::ChordLength,
            ParIn::Centripetal,
            ParIn::Inherited,
        ])
        .unwrap_or(&ParIn::Inherited);
    Inputs::NonRat {
        crv: CrvIn::Inline(crv),
        tol,
        deg,
        par,
        tan: rng.chance(0.5),
    }
}

fn gen_num_cpts(rng: &mut Rng) -> Inputs {
    let tol = if rng.chance(0.2) {
        *rng.choose(&[1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 0.01, 0.1, 1.0, 3.0])
            .unwrap_or(&0.1)
    } else {
        log_uniform(rng, 1e-8, 5.0)
    };
    let ang = if rng.chance(0.2) {
        *rng.choose(&[-10.0, 0.0, 1e-9, 45.0, 90.0, 180.0, 359.99, 360.0, 360.5])
            .unwrap_or(&90.0)
    } else {
        rng.uniform(0.0, 360.0)
    };
    let deg = if rng.chance(0.1) {
        *rng.choose(&[0, 1, 5]).unwrap_or(&1)
    } else {
        2 + rng.below(3) as usize
    };
    let mode = *rng
        .choose(&[SfnMode::Local, SfnMode::Kept, SfnMode::Given])
        .unwrap_or(&SfnMode::Local);
    Inputs::NumCpts {
        tol,
        ang,
        deg,
        mode,
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn gen_circ_arc(rng: &mut Rng) -> Inputs {
    let cen = rng.point3(-20.0, 20.0);
    let (x, y) = loop {
        let x = rng.point3(-2.0, 2.0);
        let y = if rng.chance(0.3) {
            // Perpendicular-ish frames, as from real circles.
            let len = (dot(x, x)).sqrt();
            [-x[1] * len, x[0] * len, rng.uniform(-0.1, 0.1)]
        } else {
            rng.point3(-2.0, 2.0)
        };
        let (nx, ny) = (dot(x, x).sqrt(), dot(y, y).sqrt());
        if nx > 0.1 && ny > 0.1 && (dot(x, y) / (nx * ny)).abs() < 0.9 {
            break (x, y);
        }
    };
    let rad = if rng.chance(0.03) {
        *rng.choose(&[0.0, -1.0]).unwrap_or(&0.0)
    } else {
        log_uniform(rng, 0.01, 100.0)
    };
    let as_ = rng.uniform(-360.0, 360.0);
    let sweep = if rng.chance(0.15) {
        *rng.choose(&[360.0, 359.99995, 90.0, 180.0, 270.0])
            .unwrap_or(&90.0)
    } else {
        rng.uniform(1.0, 359.0)
    };
    let ae = if rng.chance(0.2) {
        as_ + sweep - 360.0 // ae < as: upstream adds 360
    } else {
        as_ + sweep
    };
    let deg = if rng.chance(0.05) {
        *rng.choose(&[1, 5]).unwrap_or(&1)
    } else {
        2 + rng.below(3) as usize
    };
    let mut nc = if rng.chance(0.3) {
        deg
    } else if rng.chance(0.05) {
        deg.saturating_sub(1)
    } else {
        deg + rng.below(40) as usize
    };
    // Degree 2 parabolic arcs need clearly non-parallel end tangents.
    let eff = {
        let mut e = ae;
        if e <= as_ {
            e += 360.0;
        }
        e - as_
    };
    if deg == 2 && nc == 2 && ((eff - 180.0).abs() < 5.0 || eff > 355.0) {
        nc = 3;
    }
    let perturb = |rng: &mut Rng, p: [f64; 3]| {
        let d = rng.point3(-1e-3, 1e-3);
        [p[0] + d[0], p[1] + d[1], p[2] + d[2]]
    };
    let (ps0, pe0) = arc_ends(cen, x, y, rad, as_, ae, None, None);
    let ps = if rng.chance(0.2) {
        Some(perturb(rng, ps0))
    } else {
        None
    };
    let pe = if rng.chance(0.2) {
        Some(perturb(rng, pe0))
    } else {
        None
    };
    Inputs::CircArc {
        cen,
        x,
        y,
        rad,
        as_,
        ae,
        ps,
        pe,
        deg,
        nc,
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    match rng.below(10) {
        0..=1 => gen_num_cpts(rng),
        2..=5 => gen_circ_arc(rng),
        _ => gen_non_rat(rng),
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "nlib.crv_approx"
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[test]
    fn oversampled_approximation_fails_softly() {
        // fuzz05147 (`tests/fuzz_corpus/nlib.crv_approx.json`): the FFI refuses its
        // mixed-sign weights, so the runner never hands it to the port; run directly,
        // the approximation sampled ten million points and its knot removal ran for
        // minutes (issue #504). It now fails past `MAX_APPROX_SAMPLES`.
        let corpus: Value = serde_json::from_str(include_str!("../included/fuzz_corpus/nlib.crv_approx.json"))
        .unwrap();
        let case = corpus["cases"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["name"] == "fuzz05147_rust_hang")
            .unwrap();
        let input: Inputs = serde_json::from_value(case["inputs"].clone()).unwrap();
        let out = rust(&input).unwrap();
        assert_eq!(out.values["status"], vec![-1.0], "{out:?}");
    }


    /// The generator reaches success of every routine and no Rust-only error.
    #[test]
    fn generated_cases_cover_statuses() {
        let mut tally: BTreeMap<(String, i64), usize> = BTreeMap::new();
        let mut rng = Rng::new(7);
        for _ in 0..600 {
            let i = gen_case(&mut rng);
            let op = serde_json::to_value(&i).unwrap()["op"]
                .as_str()
                .unwrap()
                .to_string();
            let rec = rust_record(&i).unwrap();
            *tally.entry((op, rec[0] as i64)).or_default() += 1;
        }
        eprintln!("{tally:?}");
        for op in ["num_cpts", "circ_arc", "non_rat"] {
            assert!(tally.contains_key(&(op.to_string(), 0)), "{op} never succeeds");
        }
        assert!(!tally.keys().any(|(_, s)| *s == -1), "unexpected Rust-only errors");
    }
}
