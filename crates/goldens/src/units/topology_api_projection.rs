// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Runner for unit `topology.api_projection`: `SmApiProjectBrepOntoPlane`,
//! `SmApiCreateSilhouetteCurves` and both `SmApiProjectCurve`s (and through them the
//! file-static `SmApiAddCurveOutputSlots`, unit `topology.api_files`). Ported from upstream
//! `SmApi` projection wrappers; checked against its golden.
//!
//! The case builds its inputs: an upstream `.smb` B-rep (the Rust reader
//! `own_reader::read_file`) or a box (`create_box`), optionally filleted on every edge
//! (`circular_fillet`) and moved (`transform`); a curve from control points
//! (`create_curve`); a bilinear surface from four corners (`CreateBilinearSurface`). The
//! output array may start with null entries (`prefill`), as upstream's tests append to
//! arrays holding curves. Recorded: the status (`status`) and the record (`record`).

use serde_json::Value;
use solidcore::curve::curve::Curve;
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::surface::surface::Surface;
use solidcore::topology::api_projection::{
    create_silhouette_curves, project_brep_onto_plane, project_curve_onto_brep,
    project_curve_onto_surface, SurfaceProjection,
};
use solidcore::topology::Brep;
use solidcore::{Result as SolidResult, SolidError};

use crate::{Case, HarnessError, Output, Rng, UnitDiff};
use solidcore::math::det;

/// Why a normal whose squared length overflows is refused (UB-169).
const NORMAL_OVERFLOWS: &str =
    "UB-169: the normal's squared length overflows, so it unitizes to a zero vector";

/// Whether `normal`'s squared length (`SmVector3d::LengthSquared`) overflows, so that
/// `Unitize` succeeds with a zero vector (UB-169). Ops 1 and 2 refuse such a normal.
fn normal_overflows([x, y, z]: [f64; 3]) -> bool {
    (x * x + y * y + z * z).is_infinite()
}

/// The runner of the `SM_API` projection wrappers.
pub struct Runner;

/// Upstream B-rep files (relative to `TestFiles/pt_TestFiles`) the generated cases use.
const FILES: [&str; 8] = [
    "Solids/box.smb",
    "Solids/cylinder.smb",
    "Solids/sphere.smb",
    "Solids/nurb_fillet.smb",
    "cone.smb",
    "torus.smb",
    "box_with_large_fillet.smb",
    "disk.smb",
];

/// The B-rep of ops 1-3.
#[derive(Debug, Clone)]
enum Body {
    /// A null B-rep.
    Null,
    /// An upstream test file, relative to `upstream/TestFiles/pt_TestFiles`.
    File { file: String },
    /// `SmApiCreateBox(0, size)`, then `SmApiCircularFillet(fillet)` when `fillet > 0`.
    Box { size: [f64; 3], fillet: f64 },
}

impl ::serde::Serialize for Body {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Body::Null => __serializer.serialize_unit_variant("Body", 0, "null"),
            Body::File { file } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 1, "file", 1)?;
                __state.serialize_field("file", file)?;
                __state.end()
            }
            Body::Box { size, fillet } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("Body", 2, "box", 2)?;
                __state.serialize_field("size", size)?;
                __state.serialize_field("fillet", fillet)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Body {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["null", "file", "box"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "null" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Body::Null)
            }
            "file" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["file"];
                let mut file = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::File", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "file" => ::serde::de::set(&mut file, "file", __value)?,
                        _ => {}
                    }
                }
                Ok(Body::File {
                    file: ::serde::de::required(file, "file")?,
                })
            }
            "box" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["size", "fillet"];
                let mut size = None;
                let mut fillet = None;
                for __entry in ::serde::de::fields(__content, "struct variant Body::Box", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "size" => ::serde::de::set(&mut size, "size", __value)?,
                        "fillet" => ::serde::de::set(&mut fillet, "fillet", __value)?,
                        _ => {}
                    }
                }
                Ok(Body::Box {
                    size: ::serde::de::required(size, "size")?,
                    fillet: ::serde::de::required(fillet, "fillet")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    /// `SmApiProjectBrepOntoPlane(body, point, normal, out)`.
    ProjectBrep,
    /// `SmApiCreateSilhouetteCurves(body, point, normal, out)`.
    Silhouette,
    /// `SmApiProjectCurve(body, curve, normal, out)`.
    ProjectCurveBrep,
    /// `SmApiProjectCurve(curve, surface, want_2d, want_3d)`.
    ProjectCurveSurface,
}

impl ::serde::Serialize for Op {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Op::ProjectBrep => __serializer.serialize_unit_variant("Op", 0, "project_brep"),
            Op::Silhouette => __serializer.serialize_unit_variant("Op", 1, "silhouette"),
            Op::ProjectCurveBrep => __serializer.serialize_unit_variant("Op", 2, "project_curve_brep"),
            Op::ProjectCurveSurface => __serializer.serialize_unit_variant("Op", 3, "project_curve_surface"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Op {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["project_brep", "silhouette", "project_curve_brep", "project_curve_surface"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "project_brep" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Op::ProjectBrep)
            }
            "silhouette" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Op::Silhouette)
            }
            "project_curve_brep" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Op::ProjectCurveBrep)
            }
            "project_curve_surface" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(Op::ProjectCurveSurface)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

#[derive(Debug, Clone)]
struct Inputs {
    op: Op,
    body: Body,
    /// Move the body first: `Transform` of an `SmAxis2Placement` translated by this.
    translate: Option<[f64; 3]>,
    point: [f64; 3],
    /// The plane normal, or the projection vector of op 3.
    normal: [f64; 3],
    /// Null entries already in the output array.
    prefill: u8,
    /// The control points of the curve (ops 3 and 4).
    points: Vec<[f64; 3]>,
    /// The surface corners `u0v0 u1v0 u0v1 u1v1` (op 4).
    corners: [[f64; 3]; 4],
    want_2d: bool,
    want_3d: bool,
}

impl ::serde::Serialize for Inputs {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("Inputs", 10)?;
        __state.serialize_field("op", &self.op)?;
        __state.serialize_field("body", &self.body)?;
        __state.serialize_field("translate", &self.translate)?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("normal", &self.normal)?;
        __state.serialize_field("prefill", &self.prefill)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("corners", &self.corners)?;
        __state.serialize_field("want_2d", &self.want_2d)?;
        __state.serialize_field("want_3d", &self.want_3d)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for Inputs {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["op", "body", "translate", "point", "normal", "prefill", "points", "corners", "want_2d", "want_3d"];
        let mut op = None;
        let mut body = None;
        let mut translate = None;
        let mut point = None;
        let mut normal = None;
        let mut prefill = None;
        let mut points = None;
        let mut corners = None;
        let mut want_2d = None;
        let mut want_3d = None;
        for __entry in ::serde::de::fields(__content, "struct Inputs", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "op" => ::serde::de::set(&mut op, "op", __value)?,
                "body" => ::serde::de::set(&mut body, "body", __value)?,
                "translate" => ::serde::de::set(&mut translate, "translate", __value)?,
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                "prefill" => ::serde::de::set(&mut prefill, "prefill", __value)?,
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "corners" => ::serde::de::set(&mut corners, "corners", __value)?,
                "want_2d" => ::serde::de::set(&mut want_2d, "want_2d", __value)?,
                "want_3d" => ::serde::de::set(&mut want_3d, "want_3d", __value)?,
                _ => {}
            }
        }
        let __default: Inputs = ::std::default::Default::default();
        Ok(Inputs {
            op: op.unwrap_or(__default.op),
            body: body.unwrap_or(__default.body),
            translate: translate.unwrap_or(__default.translate),
            point: point.unwrap_or(__default.point),
            normal: normal.unwrap_or(__default.normal),
            prefill: prefill.unwrap_or(__default.prefill),
            points: points.unwrap_or(__default.points),
            corners: corners.unwrap_or(__default.corners),
            want_2d: want_2d.unwrap_or(__default.want_2d),
            want_3d: want_3d.unwrap_or(__default.want_3d),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["op", "body", "translate", "point", "normal", "prefill", "points", "corners", "want_2d", "want_3d"]))
    }
}

impl Default for Inputs {
    fn default() -> Self {
        Self {
            op: Op::ProjectBrep,
            body: Body::Box {
                size: [10.0, 10.0, 10.0],
                fillet: 0.0,
            },
            translate: None,
            point: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            prefill: 0,
            points: Vec::new(),
            corners: [
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [10.0, 10.0, 0.0],
            ],
            want_2d: true,
            want_3d: true,
        }
    }
}

fn herr(e: impl std::fmt::Display) -> HarnessError {
    HarnessError::new(e.to_string())
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn output(raw: &[f64]) -> Result<Output, HarnessError> {
    let (&st, record) = raw.split_first().ok_or_else(|| herr("empty record"))?;
    Ok(Output::new()
        .scalar("status", st)
        .values("record", record.to_vec()))
}

/// The status code of a wrapper error (`SM_SUCCESS` is `0`).
fn status(e: &SolidError) -> Option<f64> {
    match e {
        up_err if solidcore::error::upstream_status(up_err).is_some() => Some(f64::from(solidcore::error::upstream_status(up_err).unwrap_or(-1))),
        SolidError::InvalidInput { .. } => Some(1007.),
        _ => None,
    }
}

/// The shim's `put_curve`.
fn put_curve(k: &Kernel, out: &mut Vec<f64>, c: Option<&Curve>) {
    let Some(c) = c else {
        out.push(-1.);
        return;
    };
    out.push(c.type_code() as f64);
    let d = c.natural_interval();
    out.extend([d.min(), d.max()]);
    for i in 0..5 {
        match c.evaluate_point(k, d.evaluate(f64::from(i) / 4.0)) {
            Ok(p) => out.extend([0., p.x, p.y, p.z]),
            Err(_) => out.push(1.),
        }
    }
}

/// `create_box(0, size)`, then `circular_fillet(fillet)` when `fillet > 0`.
fn build_box(k: &mut Kernel, size: [f64; 3], fillet: f64) -> SolidResult<Brep> {
    let mut b =
        solidcore::primitive::api_primitives::create_box(k, Vec3::ZERO, size[0], size[1], size[2])?;
    if fillet > 0.0 {
        solidcore::blend::fillet_executive::api::circular_fillet(k, &mut b, fillet)?;
    }
    Ok(b)
}

/// The Rust body of `i` (`None` for a null B-rep).
fn build(k: &mut Kernel, i: &Inputs) -> Result<SolidResult<Option<Brep>>, HarnessError> {
    let built = match &i.body {
        Body::Null => return Ok(Ok(None)),
        Body::File { file } => {
            let p = crate::fixtures::upstream_test_file(&crate::case::repo_root(), file)?;
            crate::own_reader::read_file(k, &p.to_string_lossy())?
        }
        Body::Box { size, fillet } => build_box(k, *size, *fillet),
    };
    let mut b = match built {
        Ok(b) => b,
        Err(e) => return Ok(Err(e)),
    };
    if let Some(t) = i.translate {
        let mut placement = solidcore::geom::axis2_placement::Axis2Placement::default();
        placement.translate(v(t));
        if let Err(e) = solidcore::topology::brep::p5::transform(k, &mut b, &placement, None, true)
        {
            return Ok(Err(e));
        }
    }
    Ok(Ok(Some(b)))
}

/// The Rust record of `i` after the status, and the status.
fn rust_record(k: &mut Kernel, i: &Inputs) -> Result<Output, HarnessError> {
    let curve = if matches!(i.op, Op::ProjectCurveBrep | Op::ProjectCurveSurface) {
        let pts: Vec<Vec3> = i.points.iter().map(|&p| v(p)).collect();
        match solidcore::primitive::api_curves::create_curve(&pts) {
            Ok(c) => Some(c),
            Err(e) => {
                return Output::unported(&e).ok_or_else(|| herr(format!("rust curve: {e}")));
            }
        }
    } else {
        None
    };

    if i.op == Op::ProjectCurveSurface {
        let corners = i.corners.map(v);
        let surface = match BSplineSurface::create_bilinear_surface(
            corners[0], corners[1], corners[2], corners[3],
        ) {
            Ok(s) => Surface::from(s),
            Err(e) => {
                return Output::unported(&e).ok_or_else(|| herr(format!("rust surface: {e}")));
            }
        };
        let mut c2 = Vec::new();
        let mut c3 = Vec::new();
        let r = project_curve_onto_surface(
            k,
            curve.as_ref(),
            Some(&surface),
            SurfaceProjection {
                curves_2d: i.want_2d.then_some(&mut c2),
                curves_3d: i.want_3d.then_some(&mut c3),
            },
        );
        let st = match &r {
            Ok(()) => 0.0,
            Err(e) => match (Output::unported(e), status(e)) {
                (Some(o), _) => return Ok(o),
                (None, Some(code)) => code,
                (None, None) => return Err(herr(format!("rust: {e}"))),
            },
        };
        let mut o = vec![st];
        for (want, curves) in [(i.want_2d, &c2), (i.want_3d, &c3)] {
            if want {
                o.push(curves.len() as f64);
                for c in curves {
                    put_curve(k, &mut o, Some(c));
                }
            } else {
                o.push(-1.0);
            }
        }
        return output(&o);
    }

    // `SmApiCreateSilhouetteCurves` dereferences a null B-rep once its normal unitizes:
    // the FFI guard refuses that input, and so does this side (the port's InvalidInput).
    if i.op == Op::Silhouette && matches!(i.body, Body::Null) && i.normal != [0.0; 3] {
        return Ok(Output::rejected(
            "null B-rep dereferenced upstream (SmApiCreateSilhouetteCurves)",
        ));
    }
    // nor a normal that unitizes to a zero vector, which ops 1 and 2 go on with
    // through uninitialised vectors upstream (UB-169)
    if matches!(i.op, Op::ProjectBrep | Op::Silhouette) && normal_overflows(i.normal) {
        return Ok(Output::rejected(format!(
            "ffi guard: invalid argument: {NORMAL_OVERFLOWS}"
        )));
    }
    let mut body = match build(k, i)? {
        Ok(b) => b,
        Err(e) => {
            return Output::unported(&e).ok_or_else(|| herr(format!("rust body build: {e}")));
        }
    };
    let prefill = usize::from(i.prefill);
    let mut out: Vec<Option<Curve>> = (0..prefill).map(|_| None).collect();
    let (point, normal) = (v(i.point), v(i.normal));
    let r = match i.op {
        Op::ProjectBrep => project_brep_onto_plane(k, body.as_ref(), point, normal, &mut out),
        Op::Silhouette => create_silhouette_curves(k, body.as_ref(), point, normal, &mut out),
        _ => project_curve_onto_brep(k, body.as_mut(), curve.as_ref(), normal, &mut out),
    };
    let st = match &r {
        Ok(()) => 0.0,
        Err(e) => match (Output::unported(e), status(e)) {
            (Some(o), _) => return Ok(o),
            (None, Some(code)) => code,
            (None, None) => return Err(herr(format!("rust: {e}"))),
        },
    };
    let mut o = vec![st, out.len() as f64];
    for c in out.iter().skip(prefill) {
        put_curve(k, &mut o, c.as_ref());
    }
    output(&o)
}

impl UnitDiff for Runner {
    fn id(&self) -> &'static str {
        "topology.api_projection"
    }

    fn run_rust(&self, case: &Case) -> Result<Output, HarnessError> {
        let i: Inputs = case.parse()?;
        let mut k = crate::runner_kernel();
        rust_record(&mut k, &i)
    }

    fn generate(&self, rng: &mut Rng) -> Option<Value> {
        let scale = det::powi(10f64, rng.range_i64(-1, 1) as i32);
        let op = match rng.below(4) {
            0 => Op::ProjectBrep,
            1 => Op::Silhouette,
            2 => Op::ProjectCurveBrep,
            _ => Op::ProjectCurveSurface,
        };
        let size = [
            rng.uniform(2.0, 20.0) * scale,
            rng.uniform(2.0, 20.0) * scale,
            rng.uniform(2.0, 20.0) * scale,
        ];
        let smallest = size[0].min(size[1]).min(size[2]);
        let body = if rng.chance(0.3) {
            Body::File {
                file: (*rng.choose(&FILES).unwrap_or(&"disk.smb")).to_string(),
            }
        } else {
            Body::Box {
                size,
                fillet: if rng.chance(0.3) {
                    rng.uniform(0.05, 0.2) * smallest
                } else {
                    0.0
                },
            }
        };
        let mut normal = match rng.below(4) {
            0 => [0.0, 0.0, 1.0],
            1 => [1.0, 0.0, 0.0],
            2 => [0.0, 0.0, rng.uniform(0.5, 5.0)],
            _ => [
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
                rng.uniform(-1.0, 1.0),
            ],
        };
        let point = rng.point3(-20.0 * scale, 20.0 * scale);
        let prefill = rng.below(3) as u8;
        let mut points = Vec::new();
        let (mut want_2d, mut want_3d) = (true, true);
        if matches!(op, Op::ProjectCurveBrep | Op::ProjectCurveSurface) {
            let n = 4 + rng.below(4) as usize;
            let reach = 20.0 * scale;
            for j in 0..n {
                let x = -0.5 * reach + reach * j as f64 / (n - 1) as f64;
                let y = rng.uniform(-0.3, 0.6) * reach;
                let z = if op == Op::ProjectCurveBrep {
                    rng.uniform(1.2, 2.0) * reach
                } else {
                    rng.uniform(-1.0, 3.0)
                };
                points.push([x, y, z]);
            }
            if op == Op::ProjectCurveBrep {
                normal = [0.0, 0.0, -1.0];
            } else {
                want_2d = rng.chance(0.7);
                want_3d = rng.chance(0.7);
            }
        }
        let i = Inputs {
            op,
            body,
            point,
            normal,
            prefill,
            points,
            want_2d,
            want_3d,
            ..Inputs::default()
        };
        serde_json::to_value(i).ok()
    }
}
