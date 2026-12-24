// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `sweep.api_surfaces`: the `SM_API` surface and skin entry points.
//!
//! Ported from upstream `source/SM_API/src/SmApiSurfaces.cpp` and
//! `source/SM_API/src/SmApiPrimitives.cpp`; checked against its golden.
//! Rust: `solidcore::sweep::api_surfaces`.
//!
//! A case is one API call (`op` plus its arguments). Curve arguments are built from
//! raw NURB data (`SmBSplineCurve(gw_CURVE*, dim, FALSE)`), or the
//! `SM_API` curve constructors (`SmApiCreateCurve`, `SmApiCreateArc`,
//! `SmApiCreateCircle`, `SmApiCreateLineSegment`), ported in `primitive.api_curves`.
//! The flat record is split into keys:
//! `status` (`0` = `SM_SUCCESS`, else the `SmStatus`: `1001` `SM_ERR`, `1007`
//! `SM_ERR_INVALID_INPUT`; `-1` on the Rust side for an error upstream cannot
//! produce), the created surface (`srf_has`, `srf_flags`, `srf_dims`, `srf_cpts`,
//! `srf_u`, `srf_v`) and, for extrusions, the extruded curve's NURB afterwards
//! (`crv_has`, `crv_n`, `crv_cpts`).
//!
//! Successful revolutions retain the API status/presence fields and compare the
//! detached surface's owner state, natural UV domain and 25 virtual point
//! evaluations/statuses. Skin construction can still defer at actual face/cache
//! services. Input validation (`NULL` curve, malformed profiles, bad degree)
//! remains compared. Every run has at least [`MIN_GENERATED`] generated cases.
#[allow(unused_imports)]
use ::solidcore::methods::*;


use serde_json::Value;

use solidcore::curve::curve::Curve as SmCurve;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::crv_basic::Curve as NurbCurve;
use solidcore::nurbs::math::{CPoint, NOW, NOZ};
use solidcore::primitive::api_curves;
use solidcore::sweep::api_surfaces as api;
use solidcore::SolidError;

use crate::case::CaseContext;
use crate::runner::default_cases;
use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Generated cases per run, whatever `--seeds` says (it can only raise this).
pub const MIN_GENERATED: usize = 800;

/// `sweep.api_surfaces` runner.
pub struct Runner;

/// The skin `create_skin_primitive_with_sources` makes is the one `create_skin_primitive`
/// makes, bit for bit (faces, their roles, and each face's surface, whose `Debug` prints every
/// f64 exactly), each on a fresh kernel; or both refuse alike. A difference is a harness error,
/// so a case whose trace changed its skin fails rather than passes.
fn traced_is_plain(
    counts: &[usize],
    refs: &[Option<&SmCurve>],
    degree: usize,
    cap: bool,
) -> Result<(), HarnessError> {
    use solidcore::topology::brep::p1::faces;
    use solidcore::topology::face::p2::surface;
    let plain = api::create_skin_primitive(&mut Kernel::default(), counts, refs, degree, cap);
    let traced =
        api::create_skin_primitive_with_sources(&mut Kernel::default(), counts, refs, degree, cap);
    let (plain, traced) = match (plain, traced) {
        (Ok(p), Ok((t, _))) => (p, t),
        (Err(a), Err(b)) if format!("{a:?}") == format!("{b:?}") => return Ok(()),
        (a, b) => {
            return Err(harness(format!(
                "the traced skin differs: {:?} vs {:?}",
                a.err(),
                b.err()
            )))
        }
    };
    let roles = |s: &api::SkinPrimitive| {
        (
            s.start_faces.clone(),
            s.side_faces.clone(),
            s.end_faces.clone(),
        )
    };
    if roles(&plain) != roles(&traced) {
        return Err(harness("the traced skin's face roles differ"));
    }
    let fp = faces(&plain.brep, None).map_err(|e| harness(format!("faces: {e}")))?;
    let ft = faces(&traced.brep, None).map_err(|e| harness(format!("faces: {e}")))?;
    if fp != ft {
        return Err(harness("the traced skin's faces differ"));
    }
    for f in fp {
        let a = format!("{:?}", surface(&plain.brep, f));
        let b = format!("{:?}", surface(&traced.brep, f));
        if a != b {
            return Err(harness(format!(
                "the traced skin's face {f:?} surface differs"
            )));
        }
    }
    Ok(())
}

fn harness(msg: impl Into<String>) -> HarnessError {
    HarnessError::new(msg)
}

// ---- inputs -------------------------------------------------------------------------

type P3 = [f64; 3];

/// A curve argument.
#[derive(Debug, Clone)]
enum CrvIn {
    /// `NULL`.
    Null,
    /// Raw NURB data.
    Nurb {
        dim: usize,
        p: usize,
        cpts: Vec<[f64; 4]>,
        knots: Vec<f64>,
    },
    /// `SmApiCreateCurve`.
    Curve { points: Vec<P3> },
    /// `SmApiCreateArc`.
    Arc {
        center: P3,
        radius: f64,
        start_deg: f64,
        end_deg: f64,
    },
    /// `SmApiCreateCircle` (B-spline).
    Circle { center: P3, radius: f64 },
    /// `SmApiCreateLineSegment`.
    Line { start: P3, end: P3 },
    /// `SmApiCreateCircle` (analytic `SmCircle`).
    AnalyticCircle { center: P3, radius: f64 },
}

impl ::serde::Serialize for CrvIn {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CrvIn::Null => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 1)?;
                __state.serialize_field("kind", &"null")?;
                __state.end()
            }
            CrvIn::Nurb { dim, p, cpts, knots } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 5)?;
                __state.serialize_field("kind", &"nurb")?;
                __state.serialize_field("dim", dim)?;
                __state.serialize_field("p", p)?;
                __state.serialize_field("cpts", cpts)?;
                __state.serialize_field("knots", knots)?;
                __state.end()
            }
            CrvIn::Curve { points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 2)?;
                __state.serialize_field("kind", &"curve")?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            CrvIn::Arc { center, radius, start_deg, end_deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 5)?;
                __state.serialize_field("kind", &"arc")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.serialize_field("start_deg", start_deg)?;
                __state.serialize_field("end_deg", end_deg)?;
                __state.end()
            }
            CrvIn::Circle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 3)?;
                __state.serialize_field("kind", &"circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
            CrvIn::Line { start, end } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 3)?;
                __state.serialize_field("kind", &"line")?;
                __state.serialize_field("start", start)?;
                __state.serialize_field("end", end)?;
                __state.end()
            }
            CrvIn::AnalyticCircle { center, radius } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CrvIn", 3)?;
                __state.serialize_field("kind", &"analytic_circle")?;
                __state.serialize_field("center", center)?;
                __state.serialize_field("radius", radius)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CrvIn {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["null", "nurb", "curve", "arc", "circle", "line", "analytic_circle"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum CrvIn", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "null" => Ok(CrvIn::Null),
            "nurb" => {
                const __FIELDS: &[&str] = &["dim", "p", "cpts", "knots"];
                let mut dim = None;
                let mut p = None;
                let mut cpts = None;
                let mut knots = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Nurb", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                        "p" => ::serde::de::set(&mut p, "p", __value)?,
                        "cpts" => ::serde::de::set(&mut cpts, "cpts", __value)?,
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::Nurb {
                    dim: dim.unwrap_or_else(three),
                    p: ::serde::de::required(p, "p")?,
                    cpts: ::serde::de::required(cpts, "cpts")?,
                    knots: ::serde::de::required(knots, "knots")?,
                })
            }
            "curve" => {
                const __FIELDS: &[&str] = &["points"];
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Curve", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::Curve {
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "arc" => {
                const __FIELDS: &[&str] = &["center", "radius", "start_deg", "end_deg"];
                let mut center = None;
                let mut radius = None;
                let mut start_deg = None;
                let mut end_deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Arc", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        "start_deg" => ::serde::de::set(&mut start_deg, "start_deg", __value)?,
                        "end_deg" => ::serde::de::set(&mut end_deg, "end_deg", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::Arc {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                    start_deg: ::serde::de::required(start_deg, "start_deg")?,
                    end_deg: ::serde::de::required(end_deg, "end_deg")?,
                })
            }
            "circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Circle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::Circle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            "line" => {
                const __FIELDS: &[&str] = &["start", "end"];
                let mut start = None;
                let mut end = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::Line", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "start" => ::serde::de::set(&mut start, "start", __value)?,
                        "end" => ::serde::de::set(&mut end, "end", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::Line {
                    start: ::serde::de::required(start, "start")?,
                    end: ::serde::de::required(end, "end")?,
                })
            }
            "analytic_circle" => {
                const __FIELDS: &[&str] = &["center", "radius"];
                let mut center = None;
                let mut radius = None;
                for __entry in ::serde::de::fields(__content, "struct variant CrvIn::AnalyticCircle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "center" => ::serde::de::set(&mut center, "center", __value)?,
                        "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                        _ => {}
                    }
                }
                Ok(CrvIn::AnalyticCircle {
                    center: ::serde::de::required(center, "center")?,
                    radius: ::serde::de::required(radius, "radius")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

fn three() -> usize {
    3
}

fn yes() -> bool {
    true
}

#[derive(Debug, Clone)]
enum Inputs {
    Extrude {
        curve: CrvIn,
        vector: P3,
    },
    Sweep {
        curve: CrvIn,
        path: CrvIn,
    },
    Ruled {
        curve1: CrvIn,
        curve2: CrvIn,
    },
    Revolution {
        curve: CrvIn,
        origin: P3,
        axis: P3,
        angle_deg: f64,
    },
    Skin {
        profiles: Vec<CrvIn>,
    },
    SkinPrimitive {
        counts: Vec<u64>,
        curves: Vec<CrvIn>,
        degree: u64,
        cap_ends: bool,
    },
    SkinFromFaces {
        circles: Vec<(P3, f64)>,
        degree: u64,
    },
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Inputs::Extrude { curve, vector } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"extrude")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("vector", vector)?;
                __state.end()
            }
            Inputs::Sweep { curve, path } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"sweep")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("path", path)?;
                __state.end()
            }
            Inputs::Ruled { curve1, curve2 } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"ruled")?;
                __state.serialize_field("curve1", curve1)?;
                __state.serialize_field("curve2", curve2)?;
                __state.end()
            }
            Inputs::Revolution { curve, origin, axis, angle_deg } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"revolution")?;
                __state.serialize_field("curve", curve)?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("axis", axis)?;
                __state.serialize_field("angle_deg", angle_deg)?;
                __state.end()
            }
            Inputs::Skin { profiles } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 2)?;
                __state.serialize_field("op", &"skin")?;
                __state.serialize_field("profiles", profiles)?;
                __state.end()
            }
            Inputs::SkinPrimitive { counts, curves, degree, cap_ends } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 5)?;
                __state.serialize_field("op", &"skin_primitive")?;
                __state.serialize_field("counts", counts)?;
                __state.serialize_field("curves", curves)?;
                __state.serialize_field("degree", degree)?;
                __state.serialize_field("cap_ends", cap_ends)?;
                __state.end()
            }
            Inputs::SkinFromFaces { circles, degree } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Inputs", 3)?;
                __state.serialize_field("op", &"skin_from_faces")?;
                __state.serialize_field("circles", circles)?;
                __state.serialize_field("degree", degree)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["extrude", "sweep", "ruled", "revolution", "skin", "skin_primitive", "skin_from_faces"];
        let (__variant, __content) = ::serde::de::tagged(__content, "op", "internally tagged enum Inputs", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "extrude" => {
                const __FIELDS: &[&str] = &["curve", "vector"];
                let mut curve = None;
                let mut vector = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Extrude", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "vector" => ::serde::de::set(&mut vector, "vector", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Extrude {
                    curve: ::serde::de::required(curve, "curve")?,
                    vector: ::serde::de::required(vector, "vector")?,
                })
            }
            "sweep" => {
                const __FIELDS: &[&str] = &["curve", "path"];
                let mut curve = None;
                let mut path = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Sweep", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "path" => ::serde::de::set(&mut path, "path", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Sweep {
                    curve: ::serde::de::required(curve, "curve")?,
                    path: ::serde::de::required(path, "path")?,
                })
            }
            "ruled" => {
                const __FIELDS: &[&str] = &["curve1", "curve2"];
                let mut curve1 = None;
                let mut curve2 = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Ruled", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve1" => ::serde::de::set(&mut curve1, "curve1", __value)?,
                        "curve2" => ::serde::de::set(&mut curve2, "curve2", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Ruled {
                    curve1: ::serde::de::required(curve1, "curve1")?,
                    curve2: ::serde::de::required(curve2, "curve2")?,
                })
            }
            "revolution" => {
                const __FIELDS: &[&str] = &["curve", "origin", "axis", "angle_deg"];
                let mut curve = None;
                let mut origin = None;
                let mut axis = None;
                let mut angle_deg = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Revolution", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "curve" => ::serde::de::set(&mut curve, "curve", __value)?,
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                        "angle_deg" => ::serde::de::set(&mut angle_deg, "angle_deg", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Revolution {
                    curve: ::serde::de::required(curve, "curve")?,
                    origin: ::serde::de::required(origin, "origin")?,
                    axis: ::serde::de::required(axis, "axis")?,
                    angle_deg: ::serde::de::required(angle_deg, "angle_deg")?,
                })
            }
            "skin" => {
                const __FIELDS: &[&str] = &["profiles"];
                let mut profiles = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::Skin", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "profiles" => ::serde::de::set(&mut profiles, "profiles", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::Skin {
                    profiles: ::serde::de::required(profiles, "profiles")?,
                })
            }
            "skin_primitive" => {
                const __FIELDS: &[&str] = &["counts", "curves", "degree", "cap_ends"];
                let mut counts = None;
                let mut curves = None;
                let mut degree = None;
                let mut cap_ends = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SkinPrimitive", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "counts" => ::serde::de::set(&mut counts, "counts", __value)?,
                        "curves" => ::serde::de::set(&mut curves, "curves", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        "cap_ends" => ::serde::de::set(&mut cap_ends, "cap_ends", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SkinPrimitive {
                    counts: ::serde::de::required(counts, "counts")?,
                    curves: ::serde::de::required(curves, "curves")?,
                    degree: ::serde::de::required(degree, "degree")?,
                    cap_ends: cap_ends.unwrap_or_else(yes),
                })
            }
            "skin_from_faces" => {
                const __FIELDS: &[&str] = &["circles", "degree"];
                let mut circles = None;
                let mut degree = None;
                for __entry in ::serde::de::fields(__content, "struct variant Inputs::SkinFromFaces", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "circles" => ::serde::de::set(&mut circles, "circles", __value)?,
                        "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                        _ => {}
                    }
                }
                Ok(Inputs::SkinFromFaces {
                    circles: ::serde::de::required(circles, "circles")?,
                    degree: ::serde::de::required(degree, "degree")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

// ---- C++ side -----------------------------------------------------------------------

// ---- output splitting ---------------------------------------------------------------

struct Split<'a> {
    flat: &'a [f64],
    at: usize,
    out: Output,
}

impl Split<'_> {
    fn take(&mut self, k: usize) -> Result<Vec<f64>, HarnessError> {
        let part = self
            .at
            .checked_add(k)
            .and_then(|end| self.flat.get(self.at..end))
            .ok_or_else(|| harness(format!("record too short ({} values)", self.flat.len())))?;
        self.at += k;
        Ok(part.to_vec())
    }

    fn put(&mut self, key: &str, v: Vec<f64>) {
        let out = std::mem::take(&mut self.out);
        self.out = out.values(key, v);
    }

    fn vals(&mut self, key: &str, k: usize) -> Result<Vec<f64>, HarnessError> {
        let v = self.take(k)?;
        self.put(key, v.clone());
        Ok(v)
    }

    fn flag(&mut self, key: &str) -> Result<bool, HarnessError> {
        Ok(self.vals(key, 1)?.first().copied() == Some(1.0))
    }

    fn count(v: &[f64], i: usize) -> Result<usize, HarnessError> {
        let x = v.get(i).copied().unwrap_or(f64::NAN);
        if x.fract() != 0.0 || !(0.0..=1e6).contains(&x) {
            return Err(harness(format!("bad count {x} in record")));
        }
        Ok(x as usize)
    }

    /// `has` then `has_nurb oob borrowed knot_type form [n m p q r s cpts u v]`.
    fn surface(&mut self) -> Result<(), HarnessError> {
        if !self.flag("srf_has")? {
            return Ok(());
        }
        let flags = self.vals("srf_flags", 5)?;
        if flags.first().copied() != Some(1.0) {
            return Ok(());
        }
        let dims = self.vals("srf_dims", 6)?;
        let (n, m) = (Self::count(&dims, 0)?, Self::count(&dims, 1)?);
        let (r, s) = (Self::count(&dims, 4)?, Self::count(&dims, 5)?);
        self.vals("srf_cpts", 4 * (n + 1) * (m + 1))?;
        self.vals("srf_u", r + 1)?;
        self.vals("srf_v", s + 1)?;
        Ok(())
    }
}

/// Splits a flat record into keys (layout in the FFI module docs).
fn to_output(i: &Inputs, flat: &[f64]) -> Result<Output, HarnessError> {
    let mut s = Split {
        flat,
        at: 0,
        out: Output::new(),
    };
    let ok = s.vals("status", 1)?.first().copied() == Some(0.0);
    match i {
        Inputs::Extrude { .. } => {
            if ok {
                s.surface()?;
            }
            if s.flag("crv_has")? {
                let n = s.vals("crv_n", 1)?;
                let n = Split::count(&n, 0)?;
                s.vals("crv_cpts", 4 * (n + 1))?;
            }
        }
        Inputs::Sweep { .. } | Inputs::Ruled { .. } | Inputs::Skin { .. } => {
            if ok {
                s.surface()?;
            }
        }
        Inputs::Revolution { .. } => {
            if ok && s.flag("has")? {
                s.vals("revolution_owner_clear", 1)?;
                s.vals("revolution_domain", 4)?;
                let mut statuses = Vec::new();
                let mut points = Vec::new();
                for _ in 0..25 {
                    let status = s.take(1)?;
                    if status.first().copied() == Some(0.0) {
                        points.extend(s.take(3)?);
                    }
                    statuses.extend(status);
                }
                s.put("revolution_status", statuses);
                s.put("revolution_points", points);
            }
        }
        Inputs::SkinPrimitive { .. } => {
            if ok {
                s.vals("faces", 4)?;
            }
        }
        Inputs::SkinFromFaces { .. } => {
            if ok {
                s.vals("faces", 2)?;
            }
        }
    }
    if s.at != flat.len() {
        return Err(harness(format!(
            "record has {} trailing values",
            flat.len() - s.at
        )));
    }
    Ok(s.out)
}

// ---- Rust side ----------------------------------------------------------------------

fn pt(p: &P3) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn built<T>(r: solidcore::Result<T>, what: &str) -> Result<T, HarnessError> {
    r.map_err(|e| harness(format!("{what}: {e}")))
}

/// The B-spline curve of a curve argument (`None` for `NULL`).
fn bspline(c: &CrvIn) -> Result<Option<BSplineCurve>, HarnessError> {
    Ok(Some(match c {
        CrvIn::Null => return Ok(None),
        CrvIn::Nurb {
            dim,
            p,
            cpts,
            knots,
        } => {
            let pw = cpts
                .iter()
                .map(|&[x, y, z, w]| CPoint::new(x, y, z, w))
                .collect();
            let cur = built(NurbCurve::new(pw, *p, knots.clone()), "nurb")?;
            BSplineCurve::from_nurb(cur, *dim as u64, false)
        }
        CrvIn::Curve { points } => {
            let pts: Vec<Point3> = points.iter().map(pt).collect();
            built(api_curves::create_curve(&pts), "api curve")?
        }
        CrvIn::Arc {
            center,
            radius,
            start_deg,
            end_deg,
        } => built(
            api_curves::create_arc(pt(center), *radius, *start_deg, *end_deg),
            "arc",
        )?,
        CrvIn::Circle { center, radius } => {
            built(api_curves::create_circle(pt(center), *radius), "circle")?
        }
        CrvIn::Line { .. } | CrvIn::AnalyticCircle { .. } => {
            return Err(harness("not a B-spline curve"))
        }
    }))
}

fn need(c: Option<BSplineCurve>) -> Result<BSplineCurve, HarnessError> {
    c.ok_or_else(|| harness("NULL curve"))
}

/// The `SmCurve` of a curve argument (`None` for `NULL`).
fn any_curve(k: &Kernel, c: &CrvIn) -> Result<Option<SmCurve>, HarnessError> {
    Ok(match c {
        CrvIn::Line { start, end } => Some(SmCurve::from(built(
            api_curves::create_line_segment(pt(start), pt(end)),
            "line",
        )?)),
        CrvIn::AnalyticCircle { center, radius } => Some(SmCurve::from(built(
            api_curves::create_analytic_circle(k, pt(center), *radius),
            "analytic circle",
        )?)),
        other => bspline(other)?.map(SmCurve::from),
    })
}

fn flag(b: bool) -> f64 {
    f64::from(u8::from(b))
}

fn dump_surface(o: &mut Vec<f64>, s: &BSplineSurface) {
    o.extend([
        1.0,
        flag(s.gw_nurb().is_some()),
        flag(s.is_out_of_bounds_enabled()),
        flag(s.is_nurb_borrowed()),
        f64::from(s.knot_type() as i32),
        f64::from(s.form() as i32),
    ]);
    if let Some(sur) = s.gw_nurb() {
        let ix = sur.indices();
        o.extend([ix.n, ix.m, ix.p, ix.q, ix.r, ix.s].map(|x| x as f64));
        for row in sur.rows() {
            for p in row {
                o.extend([p.x, p.y, p.z, p.w]);
            }
        }
        o.extend_from_slice(sur.u_knots());
        o.extend_from_slice(sur.v_knots());
    }
}

/// The `SmStatus` of a Rust error; `-1` for one upstream cannot return.
fn status(e: &SolidError) -> f64 {
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => 1007.0,
        e if solidcore::error::nurbs::upstream_status(e).is_some() => {
            f64::from(solidcore::error::nurbs::upstream_status(e).unwrap_or(-1))
        }
        _ => -1.0,
    }
}

/// Pushes the status then, on success, the surface.
fn surface_result(
    o: &mut Vec<f64>,
    r: solidcore::Result<BSplineSurface>,
) -> Result<(), SolidError> {
    match r {
        Ok(s) => {
            o.push(0.0);
            dump_surface(o, &s);
            Ok(())
        }
        Err(e) if e.is_unported() => Err(e),
        Err(e) => {
            o.push(status(&e));
            Ok(())
        }
    }
}

fn rust(i: &Inputs) -> Result<Output, HarnessError> {
    let mut k = Kernel::default();
    let mut o = Vec::new();
    let res: Result<(), SolidError> = match i {
        Inputs::Extrude { curve, vector } => {
            let mut c = need(bspline(curve)?)?;
            let r = api::create_extrude(&mut c, Vec3::new(vector[0], vector[1], vector[2]));
            let res = surface_result(&mut o, r);
            match c.gw_nurb() {
                Some(cur) => {
                    o.extend([1.0, cur.n() as f64]);
                    for p in cur.cpts() {
                        o.extend([p.x, p.y, p.z, p.w]);
                    }
                }
                None => o.push(0.0),
            }
            res
        }
        Inputs::Sweep { curve, path } => {
            let c = need(bspline(curve)?)?;
            let p = need(bspline(path)?)?;
            surface_result(&mut o, api::create_sweep(&c, &p))
        }
        Inputs::Ruled { curve1, curve2 } => {
            let c1 = need(bspline(curve1)?)?;
            let c2 = need(bspline(curve2)?)?;
            surface_result(&mut o, api::create_ruled_surface(&c1, &c2))
        }
        Inputs::Revolution {
            curve,
            origin,
            axis,
            angle_deg,
        } => {
            let c = bspline(curve)?;
            match api::create_surface_revolution(
                &mut k,
                c.as_ref(),
                pt(origin),
                Vec3::new(axis[0], axis[1], axis[2]),
                *angle_deg,
            ) {
                Ok(surface) => {
                    o.extend([0.0, 1.0, flag(surface.owner().is_none())]);
                    let domain = surface
                        .natural_uv_domain_with_nurb(&k)
                        .map_err(|e| HarnessError::new(e.to_string()))?;
                    o.extend([
                        domain.min().x,
                        domain.min().y,
                        domain.max().x,
                        domain.max().y,
                    ]);
                    let mut result = Ok(());
                    for u in 0..=4 {
                        for v in 0..=4 {
                            match surface.evaluate_point(
                                &k,
                                domain.evaluate(f64::from(u) / 4.0, f64::from(v) / 4.0),
                            ) {
                                Ok(point) => {
                                    o.push(0.0);
                                    o.extend(point.to_array());
                                }
                                Err(e) if e.is_unported() => {
                                    result = Err(e);
                                    break;
                                }
                                Err(e) => o.push(status(&e)),
                            }
                        }
                        if result.is_err() {
                            break;
                        }
                    }
                    result
                }
                Err(e) if e.is_unported() => Err(e),
                Err(e) => {
                    o.push(status(&e));
                    Ok(())
                }
            }
        }
        Inputs::Skin { profiles } => {
            let ps = profiles
                .iter()
                .map(|c| need(bspline(c)?))
                .collect::<Result<Vec<_>, _>>()?;
            surface_result(&mut o, api::create_skin(&k, &ps))
        }
        Inputs::SkinPrimitive {
            counts,
            curves,
            degree,
            cap_ends,
        } => {
            let cs = curves
                .iter()
                .map(|c| any_curve(&k, c))
                .collect::<Result<Vec<_>, _>>()?;
            let refs: Vec<Option<&SmCurve>> = cs.iter().map(Option::as_ref).collect();
            let counts = counts
                .iter()
                .map(|&c| usize::try_from(c).map_err(|_| harness("count too large")))
                .collect::<Result<Vec<_>, _>>()?;
            let degree = usize::try_from(*degree).map_err(|_| harness("degree too large"))?;
            // the traced skin is the plain one, bit for bit (tangency-labs/solidcraft#13632)
            traced_is_plain(&counts, &refs, degree, *cap_ends)?;
            match api::create_skin_primitive(&mut k, &counts, &refs, degree, *cap_ends) {
                Ok(r) => {
                    o.extend([
                        0.0,
                        1.0,
                        r.start_faces.len() as f64,
                        r.side_faces.len() as f64,
                        r.end_faces.len() as f64,
                    ]);
                    Ok(())
                }
                Err(e) if e.is_unported() => Err(e),
                Err(e) => {
                    o.push(status(&e));
                    Ok(())
                }
            }
        }
        Inputs::SkinFromFaces { circles, degree } => {
            let degree = usize::try_from(*degree).map_err(|_| harness("degree too large"))?;
            // The first face of each `SmApiCreatePlanarCircle` B-rep, as the C++ side.
            let discs = circles
                .iter()
                .map(|(c, r)| {
                    solidcore::primitive::api_primitives::create_planar_circle(&mut k, pt(c), *r)
                })
                .collect::<solidcore::Result<Vec<_>>>();
            let discs = match discs {
                Ok(d) => d,
                Err(e) if e.is_unported() => {
                    return Output::unported(&e).ok_or_else(|| harness("unported"))
                }
                Err(e) => return Err(harness(format!("planar circle: {e}"))),
            };
            let mut faces = Vec::new();
            for b in &discs {
                if let Some(f) = solidcore::topology::brep::p1::faces(b, None)
                    .map_err(|e| harness(format!("faces: {e}")))?
                    .first()
                {
                    faces.push((b, *f));
                }
            }
            match api::create_skin_from_faces(&mut k, &faces, degree) {
                Ok(r) => {
                    o.extend([0.0, 1.0, r.new_faces.len() as f64]);
                    Ok(())
                }
                Err(e) if e.is_unported() => Err(e),
                Err(e) => {
                    o.push(status(&e));
                    Ok(())
                }
            }
        }
    };
    match res {
        Ok(()) => to_output(i, &o),
        Err(e) => match Output::unported(&e) {
            Some(out) => Ok(out),
            None => Err(harness(format!("rust: {e}"))),
        },
    }
}

// ---- generators ---------------------------------------------------------------------

/// A length scale: mostly moderate, sometimes tiny or huge.
fn gen_scale(rng: &mut Rng) -> f64 {
    match rng.below(10) {
        0 => det::powi(10f64, -(rng.range_i64(3, 6) as i32)),
        1 => det::powi(10f64, rng.range_i64(3, 6) as i32),
        _ => rng.uniform(0.2, 20.0),
    }
}

fn scaled(p: P3, s: f64, off: P3) -> P3 {
    [p[0] * s + off[0], p[1] * s + off[1], p[2] * s + off[2]]
}

/// A clamped knot vector of degree `p` for `n + 1` control points over `[a, b]`.
fn gen_knots(rng: &mut Rng, n: usize, p: usize, a: f64, b: f64) -> Vec<f64> {
    let interior = n - p;
    let mut inner: Vec<f64> = if rng.chance(0.5) {
        (1..=interior)
            .map(|i| i as f64 / (interior + 1) as f64)
            .collect()
    } else {
        (0..interior).map(|_| rng.uniform(0.05, 0.95)).collect()
    };
    inner.sort_by(f64::total_cmp);
    let mut prev = f64::NEG_INFINITY;
    for t in &mut inner {
        if *t <= prev + 1e-3 {
            *t = prev + 1e-3;
        }
        prev = *t;
    }
    let mut k = vec![a; p + 1];
    k.extend(inner.iter().map(|t| a + (b - a) * t.min(0.999)));
    k.extend(vec![b; p + 1]);
    k
}

/// A wavy polyline-like point sequence of `n` points along x, in the plane `z`.
fn wave_points(rng: &mut Rng, n: usize, s: f64, off: P3, z: f64) -> Vec<P3> {
    (0..n)
        .map(|i| {
            let x = i as f64 * rng.uniform(0.5, 2.0) + i as f64;
            let y = rng.uniform(-2.0, 2.0);
            let dz = if rng.chance(0.3) {
                rng.uniform(-1.0, 1.0)
            } else {
                0.0
            };
            scaled([x, y, z + dz], s, off)
        })
        .collect()
}

/// A raw NURB curve (possibly rational, 2D, or degenerate).
fn gen_nurb(rng: &mut Rng, s: f64, off: P3, z: f64, allow_2d: bool) -> CrvIn {
    let p = 1 + rng.below(4) as usize;
    let n = p + rng.below(5) as usize;
    let rational = rng.chance(0.35);
    let two_d = allow_2d && rng.chance(0.3);
    let degenerate = rng.chance(0.08);
    let pts = wave_points(rng, n + 1, s, off, z);
    let first = pts.first().copied().unwrap_or([0.0; 3]);
    let cpts = pts
        .iter()
        .map(|q| {
            let q = if degenerate { first } else { *q };
            let w = if rational { rng.uniform(0.3, 3.0) } else { NOW };
            let (x, y, zz) = if rational {
                (q[0] * w, q[1] * w, q[2] * w)
            } else {
                (q[0], q[1], q[2])
            };
            if two_d {
                [x, y, NOZ, w]
            } else {
                [x, y, zz, w]
            }
        })
        .collect();
    let (a, b) = if rng.chance(0.5) {
        (0.0, 1.0)
    } else {
        let a = rng.uniform(-3.0, 3.0);
        (a, a + rng.uniform(0.1, 5.0))
    };
    let dim = if two_d { 2 } else { 3 };
    CrvIn::Nurb {
        dim,
        p,
        cpts,
        knots: gen_knots(rng, n, p, a, b),
    }
}

/// A B-spline curve argument in the plane `z` (raw NURB, `SmApiCreateCurve`, arc or
/// circle).
fn gen_bspline(rng: &mut Rng, s: f64, off: P3, z: f64, allow_2d: bool) -> CrvIn {
    match rng.below(6) {
        0 | 1 => gen_nurb(rng, s, off, z, allow_2d),
        2 | 3 => {
            let n = 4 + rng.below(7) as usize;
            let mut points = wave_points(rng, n, s, off, z);
            if rng.chance(0.08) {
                // the degenerate curve of the upstream tests: every point the same
                let first = points.first().copied().unwrap_or([0.0; 3]);
                points.fill(first);
            }
            CrvIn::Curve { points }
        }
        4 => {
            let a0 = rng.uniform(-180.0, 0.0);
            CrvIn::Arc {
                center: scaled([0.0, 0.0, z], s, off),
                radius: s * rng.uniform(0.5, 5.0),
                start_deg: a0,
                end_deg: a0 + rng.uniform(5.0, 360.0),
            }
        }
        _ => CrvIn::Circle {
            center: scaled([0.0, 0.0, z], s, off),
            radius: s * rng.uniform(0.5, 5.0),
        },
    }
}

fn gen_vector(rng: &mut Rng, s: f64) -> P3 {
    match rng.below(12) {
        0 => [0.0, 0.0, 0.0],
        // straddling SM_EFF_ZERO (1e-12) in length
        1 => [0.0, 0.0, 0.9e-12],
        2 => [0.0, 1.1e-12, 0.0],
        3 => [1e-12, 0.0, 0.0],
        4 => [0.0, 0.0, 1.0],
        _ => {
            let v = rng.point3(-1.0, 1.0);
            [v[0] * s, v[1] * s, v[2] * s]
        }
    }
}

fn gen_extrude(rng: &mut Rng) -> Inputs {
    let s = gen_scale(rng);
    let off = rng.point3(-10.0, 10.0);
    Inputs::Extrude {
        curve: gen_bspline(rng, s, off, 0.0, true),
        vector: gen_vector(rng, s),
    }
}

fn gen_sweep(rng: &mut Rng) -> Inputs {
    let s = gen_scale(rng);
    let off = rng.point3(-10.0, 10.0);
    let curve = gen_bspline(rng, s, off, 0.0, true);
    let path = match rng.below(5) {
        // a path rising out of the section's plane
        0 | 1 => {
            let n = 4 + rng.below(4) as usize;
            let points = (0..n)
                .map(|i| {
                    let t = i as f64;
                    scaled(
                        [rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0), 2.0 * t],
                        s,
                        off,
                    )
                })
                .collect();
            CrvIn::Curve { points }
        }
        // zero-length path (upstream test)
        2 if rng.chance(0.5) => CrvIn::Curve {
            points: vec![scaled([5.0, 5.0, 5.0], s, off); 4],
        },
        _ => {
            let z = rng.uniform(1.0, 10.0);
            gen_bspline(rng, s, off, z, true)
        }
    };
    Inputs::Sweep { curve, path }
}

fn gen_ruled(rng: &mut Rng) -> Inputs {
    let s = gen_scale(rng);
    let off = rng.point3(-10.0, 10.0);
    let curve1 = gen_bspline(rng, s, off, 0.0, true);
    let curve2 = if rng.chance(0.3) {
        // the same construction raised (upstream test)
        match &curve1 {
            CrvIn::Curve { points } => CrvIn::Curve {
                points: points
                    .iter()
                    .map(|q| [q[0], q[1], q[2] + 10.0 * s])
                    .collect(),
            },
            _ => gen_bspline(rng, s, off, 10.0, true),
        }
    } else {
        let z = rng.uniform(0.0, 10.0);
        gen_bspline(rng, s, off, z, true)
    };
    Inputs::Ruled { curve1, curve2 }
}

fn gen_skin(rng: &mut Rng) -> Inputs {
    let s = gen_scale(rng);
    let off = rng.point3(-10.0, 10.0);
    let k = match rng.below(10) {
        0 => rng.below(2) as usize,
        _ => 2 + rng.below(4) as usize,
    };
    let circles = rng.chance(0.5);
    let profiles = (0..k)
        .map(|i| {
            let z = i as f64 * rng.uniform(1.0, 5.0);
            if circles {
                CrvIn::Circle {
                    center: scaled([0.0, 0.0, z], s, off),
                    radius: s * rng.uniform(1.0, 5.0),
                }
            } else {
                gen_bspline(rng, s, off, z, true)
            }
        })
        .collect();
    Inputs::Skin { profiles }
}

fn gen_revolution(rng: &mut Rng) -> Inputs {
    let s = gen_scale(rng);
    let null = rng.chance(0.7);
    let curve = if null {
        CrvIn::Null
    } else {
        let points = (0..6)
            .map(|i| [2.0 * f64::from(i), rng.uniform(1.0, 7.0), 0.0].map(|x| x * s))
            .collect();
        CrvIn::Curve { points }
    };
    let axis = match rng.below(6) {
        0 | 1 => [1.0, 0.0, 0.0],
        2 => [0.0, 0.0, 0.0],
        _ => rng.point3(-1.0, 1.0),
    };
    Inputs::Revolution {
        curve,
        origin: if null {
            rng.point3(-5.0, 5.0)
        } else {
            [0.0; 3]
        },
        axis,
        angle_deg: rng.uniform(-360.0, 360.0),
    }
}

/// A closed profile curve at height `z` of any kind.
fn gen_profile_curve(rng: &mut Rng, z: f64, r: f64) -> CrvIn {
    match rng.below(4) {
        0 => CrvIn::AnalyticCircle {
            center: [0.0, 0.0, z],
            radius: r,
        },
        1 => CrvIn::Circle {
            center: [0.0, 0.0, z],
            radius: r,
        },
        2 => CrvIn::Line {
            start: [0.0, 0.0, z],
            end: [r, 0.0, z],
        },
        _ => CrvIn::Arc {
            center: [0.0, 0.0, z],
            radius: r,
            start_deg: 0.0,
            end_deg: 360.0,
        },
    }
}

fn gen_skin_primitive(rng: &mut Rng) -> Inputs {
    let np = rng.below(5) as usize;
    let mut counts: Vec<u64> = (0..np).map(|_| 1 + rng.below(2)).collect();
    let total: u64 = counts.iter().sum();
    let mut curves: Vec<CrvIn> = (0..total)
        .map(|i| {
            let r = rng.uniform(1.0, 6.0);
            gen_profile_curve(rng, i as f64 * 2.0, r)
        })
        .collect();
    let mut degree = 1 + rng.below(3);
    // break the structure in one of the ways the validation rejects
    match rng.below(9) {
        0 => degree = 0,
        1 => degree = 4 + rng.below(1000),
        2 => {
            if let Some(c) = counts.first_mut() {
                *c = 0;
            }
        }
        3 => {
            if let Some(c) = counts.last_mut() {
                *c += 1 + rng.below(3);
            }
        }
        4 => curves.push(gen_profile_curve(rng, 50.0, 2.0)),
        5 => {
            if !curves.is_empty() {
                let i = rng.below(curves.len() as u64) as usize;
                if let Some(c) = curves.get_mut(i) {
                    *c = CrvIn::Null;
                }
            }
        }
        6 => {
            curves.pop();
        }
        7 => counts.truncate(1),
        // a valid structure (deferred unless it has fewer than two profiles)
        _ => {}
    }
    Inputs::SkinPrimitive {
        counts,
        curves,
        degree,
        cap_ends: rng.chance(0.7),
    }
}

fn gen_skin_from_faces(rng: &mut Rng) -> Inputs {
    let n = 1 + rng.below(3) as usize;
    let circles = (0..n)
        .map(|i| ([0.0, 0.0, 10.0 * i as f64], rng.uniform(2.0, 8.0)))
        .collect();
    Inputs::SkinFromFaces {
        circles,
        degree: 1 + rng.below(3),
    }
}

fn gen_case(rng: &mut Rng) -> Inputs {
    match rng.below(40) {
        0..=9 => gen_extrude(rng),
        10..=17 => gen_sweep(rng),
        18..=25 => gen_ruled(rng),
        26..=31 => gen_skin(rng),
        32..=33 => gen_revolution(rng),
        34..=38 => gen_skin_primitive(rng),
        _ => gen_skin_from_faces(rng),
    }
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "sweep.api_surfaces"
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

    /// The `fuzz00746` input of the 2026-10-20 fuzz sweep (HANG-5): an arc swept along a
    /// five-point `SmApiCreateCurve` path whose fourth point is at `y`.
    fn spike_path_sweep(y: f64) -> Inputs {
        serde_json::from_value(serde_json::json!({
            "op": "sweep",
            "curve": {"kind": "arc", "center": [9.691279491139237, -0.25065508872083697,
                      0.10543616211517737], "radius": 0.5613553819727618,
                      "start_deg": -21.215518313383996, "end_deg": 221.33817097968685},
            "path": {"kind": "curve", "points": [
                [9.310532027500017, 0.03441225140058868, 0.10543616211517737],
                [9.543316912856312, -0.2627291077483791, 0.8765544036562793],
                [9.795804103350964, -0.5334509891102114, 1.6476726451973813],
                [9.493750182254796, y, 2.418790886738483],
                [9.416473612794082, 0.040403946082708864, 0.0]
            ]}
        }))
        .unwrap()
    }

    /// A unit circle swept along a quarter arc of `radius`.
    fn arc_path_sweep(radius: f64) -> Inputs {
        serde_json::from_value(serde_json::json!({
            "op": "sweep",
            "curve": {"kind": "circle", "center": [0.0, 0.0, 0.0], "radius": 1.0},
            "path": {"kind": "arc", "center": [0.0, 0.0, 0.0], "radius": radius,
                     "start_deg": 0.0, "end_deg": 90.0}
        }))
        .unwrap()
    }

    /// HANG-5: upstream's path polygonization never returns for a path point of `1e300`
    /// and gives no result in 30 s for a quarter-arc path of radius `1e8`. The port
    /// returns a record for both, as for the spike path at `4.9e7`.
    #[test]
    fn huge_curved_sweep_path_returns() {
        let r = rust(&spike_path_sweep(4.9e7)).unwrap();
        assert!(r.deferred.is_none(), "{:?}", r.deferred);
        for i in [spike_path_sweep(1e300), arc_path_sweep(1e8)] {
            rust(&i).unwrap();
        }
    }

    #[test]
    fn successful_revolution_records_detached_surface_geometry() {
        let context = CaseContext {
            root: std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../.."),
            seeds: 0,
        };
        let cases = context.fixture_cases("sweep.api_surfaces").unwrap();
        let case = cases
            .iter()
            .find(|case| case.name == "revolution_wave_x_axis")
            .unwrap();
        let inputs = case.parse().unwrap();
        let surface = rust(&inputs).unwrap();
        assert_eq!(surface.values.get("status"), Some(&vec![0.0]));
        assert_eq!(surface.values.get("has"), Some(&vec![1.0]));
        assert_eq!(
            surface.values.get("revolution_owner_clear"),
            Some(&vec![1.0])
        );
        assert_eq!(
            surface.values.get("revolution_status"),
            Some(&vec![0.0; 25])
        );
        let points = surface.values.get("revolution_points").unwrap();
        assert_eq!(points.len(), 75);
        assert!(points.iter().any(|value| *value != 0.0));
    }

    /// The generators reach success and failure of the compared ops on the Rust side.
    #[test]
    fn generated_cases_cover_every_op() {
        let mut tally: BTreeMap<(String, String), usize> = BTreeMap::new();
        for seed in 0..800u64 {
            let mut rng = Rng::new(0x5eed_0000 + seed);
            let i = gen_case(&mut rng);
            let op = serde_json::to_value(&i).expect("json")["op"]
                .as_str()
                .expect("op")
                .to_string();
            let out = rust(&i).expect("harness");
            let kind = if let Some(d) = &out.deferred {
                format!("deferred:{}", d.symbol)
            } else {
                let st = out.values.get("status").and_then(|v| v.first()).copied();
                format!("status:{}", st.unwrap_or(f64::NAN))
            };
            *tally.entry((op, kind)).or_default() += 1;
        }
        for (k, v) in &tally {
            eprintln!("{k:?} {v}");
        }
        // (`CreateRuledSurface` has no failure reachable with valid curves)
        for op in ["extrude", "sweep", "ruled", "skin"] {
            let ok = tally.keys().any(|(o, k)| o == op && k == "status:0");
            assert!(ok, "{op} never succeeds");
            let failed = tally
                .keys()
                .any(|(o, k)| o == op && k.starts_with("status:") && k != "status:0");
            assert!(failed || op == "ruled", "{op} never fails");
        }
        let compared: usize = tally
            .iter()
            .filter(|((_, k), _)| k.starts_with("status:"))
            .map(|(_, v)| v)
            .sum();
        assert!(compared * 10 >= 800 * 8, "only {compared} compared cases");
    }
}

/// #14246 G1 (WR-662 retired): the skin-from-faces rows whose success became a refusal.
/// Each skins through a single section (one disc). A skin surface runs from one section to
/// the next, so through one section it has no extent across the sections: its knot vector
/// in that direction has fewer than two unique knots, and the face main made on it had no
/// area. The refusal names exactly that.
#[cfg(test)]
mod moved_rows {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;

    const ROWS: [&str; 10] = [
        "gen0067", "gen0089", "gen0243", "gen0321", "gen0415", "gen0453", "gen0631",
        "gen0671", "gen0690", "gen0740",
    ];

    #[test]
    fn each_moved_skin_of_one_section_is_refused() {
        for name in ROWS {
            let case = crate::case::regression_case(&Runner, name);
            let i: Inputs = case.parse().unwrap();
            let Inputs::SkinFromFaces { circles, degree } = &i else {
                panic!("{name}");
            };
            assert_eq!(circles.len(), 1, "{name}: one section");
            let mut k = Kernel::default();
            let discs: Vec<_> = circles
                .iter()
                .map(|(c, r)| {
                    solidcore::primitive::api_primitives::create_planar_circle(&mut k, pt(c), *r)
                        .unwrap()
                })
                .collect();
            let faces: Vec<_> = discs
                .iter()
                .map(|b| (b, solidcore::topology::brep::p1::faces(b, None).unwrap()[0]))
                .collect();
            let error = api::create_skin_from_faces(&mut k, &faces, usize::try_from(*degree).unwrap())
                .map(|_| ())
                .expect_err(name);
            assert_eq!(
                error.operation(),
                "surface::surface::p6::Surface::calculate_continuities",
                "{name}: {error:?}"
            );
            assert!(
                error.to_string().contains("fewer than two unique knots"),
                "{name}: {error}"
            );
        }
    }
}
