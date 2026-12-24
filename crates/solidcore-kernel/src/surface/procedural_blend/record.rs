// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A procedural blend as plain data (#2388): everything its definition S needs, and its
//! certified net B, as serde records. Data only: nothing here evaluates, measures or
//! compares geometry, and nothing depends on the kernel's types, so the module moves into
//! `solidcore-record` unchanged (`docs/layers.md`). The kernel's side, the exact rebuild and
//! the net's re-certification, is [`super::convert`] and
//! [`crate::surface::procedural_blend::ProceduralBlend::recertify`].
//!
//! Not upstream. Its numbers are the kernel's stored values, bit for bit: a NURBS keeps
//! its control points as stored (weighted when rational) and its full knot vectors, so a
//! record written, read back and rebuilt evaluates as the blend it was written from.
//!
//! Deviations: none (no upstream counterpart). Recursion: [`ProceduralBlendRecord::validate`]
//! walks nested supports at most [`RECORD_MAX_DEPTH`] deep and refuses deeper records
//! before descending.


/// The most definitions a record nests, the kernel's `SM_BLEND_MAX_DEPTH` (a round on a
/// round on a round).
pub const RECORD_MAX_DEPTH: u32 = 3;

/// A NURBS curve of a definition (the leader, a seed, a radius law), as stored.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsCurveRecord {
    /// The curve's image dimension (`m_lDim`): 2 or 3.
    pub dim: u32,
    /// Whether the control points carry a z (the NURB's own dimension).
    pub points_3d: bool,
    /// The degree p.
    pub degree: u32,
    /// The full knot vector, `points.len() + degree + 1` knots.
    pub knots: Vec<f64>,
    /// The control points as stored: `(w x, w y, w z)` when rational, else `(x, y, z)`;
    /// z is 0 when `points_3d` is false.
    pub points: Vec<[f64; 3]>,
    /// The weights, one per control point, when the curve is rational.
    pub weights: Option<Vec<f64>>,
}

impl ::serde::Serialize for NurbsCurveRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("NurbsCurveRecord", 6)?;
        __state.serialize_field("dim", &self.dim)?;
        __state.serialize_field("points_3d", &self.points_3d)?;
        __state.serialize_field("degree", &self.degree)?;
        __state.serialize_field("knots", &self.knots)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("weights", &self.weights)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for NurbsCurveRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["dim", "points_3d", "degree", "knots", "points", "weights"];
        let mut dim = None;
        let mut points_3d = None;
        let mut degree = None;
        let mut knots = None;
        let mut points = None;
        let mut weights = None;
        for __entry in ::serde::de::fields(__content, "struct NurbsCurveRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "dim" => ::serde::de::set(&mut dim, "dim", __value)?,
                "points_3d" => ::serde::de::set(&mut points_3d, "points_3d", __value)?,
                "degree" => ::serde::de::set(&mut degree, "degree", __value)?,
                "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "weights" => ::serde::de::set(&mut weights, "weights", __value)?,
                _ => {}
            }
        }
        Ok(NurbsCurveRecord {
            dim: ::serde::de::required(dim, "dim")?,
            points_3d: ::serde::de::required(points_3d, "points_3d")?,
            degree: ::serde::de::required(degree, "degree")?,
            knots: ::serde::de::required(knots, "knots")?,
            points: ::serde::de::required(points, "points")?,
            weights: ::serde::de::required(weights, "weights")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["dim", "points_3d", "degree", "knots", "points", "weights"]))
    }
}

/// A NURBS surface (a support, or the net B), as stored.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsSurfaceRecord {
    /// The degree in u.
    pub u_degree: u32,
    /// The degree in v.
    pub v_degree: u32,
    /// The number of control points along u.
    pub u_count: u32,
    /// The number of control points along v.
    pub v_count: u32,
    /// The full u knot vector, `u_count + u_degree + 1` knots.
    pub u_knots: Vec<f64>,
    /// The full v knot vector, `v_count + v_degree + 1` knots.
    pub v_knots: Vec<f64>,
    /// The control points u-major (`points[i * v_count + j]`), as stored: weighted when
    /// rational.
    pub points: Vec<[f64; 3]>,
    /// The weights, one per control point, when the surface is rational.
    pub weights: Option<Vec<f64>>,
}

impl ::serde::Serialize for NurbsSurfaceRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("NurbsSurfaceRecord", 8)?;
        __state.serialize_field("u_degree", &self.u_degree)?;
        __state.serialize_field("v_degree", &self.v_degree)?;
        __state.serialize_field("u_count", &self.u_count)?;
        __state.serialize_field("v_count", &self.v_count)?;
        __state.serialize_field("u_knots", &self.u_knots)?;
        __state.serialize_field("v_knots", &self.v_knots)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("weights", &self.weights)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for NurbsSurfaceRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["u_degree", "v_degree", "u_count", "v_count", "u_knots", "v_knots", "points", "weights"];
        let mut u_degree = None;
        let mut v_degree = None;
        let mut u_count = None;
        let mut v_count = None;
        let mut u_knots = None;
        let mut v_knots = None;
        let mut points = None;
        let mut weights = None;
        for __entry in ::serde::de::fields(__content, "struct NurbsSurfaceRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "u_degree" => ::serde::de::set(&mut u_degree, "u_degree", __value)?,
                "v_degree" => ::serde::de::set(&mut v_degree, "v_degree", __value)?,
                "u_count" => ::serde::de::set(&mut u_count, "u_count", __value)?,
                "v_count" => ::serde::de::set(&mut v_count, "v_count", __value)?,
                "u_knots" => ::serde::de::set(&mut u_knots, "u_knots", __value)?,
                "v_knots" => ::serde::de::set(&mut v_knots, "v_knots", __value)?,
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "weights" => ::serde::de::set(&mut weights, "weights", __value)?,
                _ => {}
            }
        }
        Ok(NurbsSurfaceRecord {
            u_degree: ::serde::de::required(u_degree, "u_degree")?,
            v_degree: ::serde::de::required(v_degree, "v_degree")?,
            u_count: ::serde::de::required(u_count, "u_count")?,
            v_count: ::serde::de::required(v_count, "v_count")?,
            u_knots: ::serde::de::required(u_knots, "u_knots")?,
            v_knots: ::serde::de::required(v_knots, "v_knots")?,
            points: ::serde::de::required(points, "points")?,
            weights: ::serde::de::required(weights, "weights")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["u_degree", "v_degree", "u_count", "v_count", "u_knots", "v_knots", "points", "weights"]))
    }
}

/// A cone or cylinder the NURBS form was built from: the placement's origin and axes,
/// the radius at the origin, and the semi-angle in degrees (0 for a cylinder). The axis
/// is `x_axis × y_axis`. A reader uses it only where the form lies on that cone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RevolutionRecord {
    /// A point of the axis, where [`Self::radius`] is measured.
    pub origin: [f64; 3],
    /// The placement's unit X axis, the sweep's 0° direction.
    pub x_axis: [f64; 3],
    /// The placement's unit Y axis, square to [`Self::x_axis`].
    pub y_axis: [f64; 3],
    /// The radius at [`Self::origin`].
    pub radius: f64,
    /// The semi-angle, degrees. 0 is a cylinder.
    pub semi_angle_deg: f64,
}

impl ::serde::Serialize for RevolutionRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("RevolutionRecord", 5)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_axis", &self.x_axis)?;
        __state.serialize_field("y_axis", &self.y_axis)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("semi_angle_deg", &self.semi_angle_deg)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for RevolutionRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_axis", "y_axis", "radius", "semi_angle_deg"];
        let mut origin = None;
        let mut x_axis = None;
        let mut y_axis = None;
        let mut radius = None;
        let mut semi_angle_deg = None;
        for __entry in ::serde::de::fields(__content, "struct RevolutionRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_axis" => ::serde::de::set(&mut x_axis, "x_axis", __value)?,
                "y_axis" => ::serde::de::set(&mut y_axis, "y_axis", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "semi_angle_deg" => ::serde::de::set(&mut semi_angle_deg, "semi_angle_deg", __value)?,
                _ => {}
            }
        }
        Ok(RevolutionRecord {
            origin: ::serde::de::required(origin, "origin")?,
            x_axis: ::serde::de::required(x_axis, "x_axis")?,
            y_axis: ::serde::de::required(y_axis, "y_axis")?,
            radius: ::serde::de::required(radius, "radius")?,
            semi_angle_deg: ::serde::de::required(semi_angle_deg, "semi_angle_deg")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_axis", "y_axis", "radius", "semi_angle_deg"]))
    }
}

/// A plane the NURBS form was built from: its placement's origin and orthonormal axes,
/// and the parameter scales along those axes. A reader uses it only where the form lies
/// on that plane and reproduces its parametrisation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneSupportRecord {
    /// The placement's origin, the point at `(u, v) = (0, 0)`.
    pub origin: [f64; 3],
    /// The placement's unit X axis.
    pub x_axis: [f64; 3],
    /// The placement's unit Y axis, square to [`Self::x_axis`].
    pub y_axis: [f64; 3],
    /// The parameter scales `[su, sv]` along `x_axis` and `y_axis`.
    pub uv_scale: [f64; 2],
}

impl ::serde::Serialize for PlaneSupportRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PlaneSupportRecord", 4)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_axis", &self.x_axis)?;
        __state.serialize_field("y_axis", &self.y_axis)?;
        __state.serialize_field("uv_scale", &self.uv_scale)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PlaneSupportRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_axis", "y_axis", "uv_scale"];
        let mut origin = None;
        let mut x_axis = None;
        let mut y_axis = None;
        let mut uv_scale = None;
        for __entry in ::serde::de::fields(__content, "struct PlaneSupportRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_axis" => ::serde::de::set(&mut x_axis, "x_axis", __value)?,
                "y_axis" => ::serde::de::set(&mut y_axis, "y_axis", __value)?,
                "uv_scale" => ::serde::de::set(&mut uv_scale, "uv_scale", __value)?,
                _ => {}
            }
        }
        Ok(PlaneSupportRecord {
            origin: ::serde::de::required(origin, "origin")?,
            x_axis: ::serde::de::required(x_axis, "x_axis")?,
            y_axis: ::serde::de::required(y_axis, "y_axis")?,
            uv_scale: ::serde::de::required(uv_scale, "uv_scale")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_axis", "y_axis", "uv_scale"]))
    }
}

/// The analytic kind of a support, a label beside its NURBS form, which is the support's
/// one geometric truth: the kernel derives the analytic surface from the form.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SupportKindRecord {
    /// No analytic kind: a B-spline surface (or a kind the record keeps as its form only).
    #[default]
    Free,
    /// A plane.
    Plane,
    /// A cylinder.
    Cylinder,
    /// A cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus.
    Torus,
}

impl ::serde::Serialize for SupportKindRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SupportKindRecord::Free => __serializer.serialize_unit_variant("SupportKindRecord", 0, "Free"),
            SupportKindRecord::Plane => __serializer.serialize_unit_variant("SupportKindRecord", 1, "Plane"),
            SupportKindRecord::Cylinder => __serializer.serialize_unit_variant("SupportKindRecord", 2, "Cylinder"),
            SupportKindRecord::Cone => __serializer.serialize_unit_variant("SupportKindRecord", 3, "Cone"),
            SupportKindRecord::Sphere => __serializer.serialize_unit_variant("SupportKindRecord", 4, "Sphere"),
            SupportKindRecord::Torus => __serializer.serialize_unit_variant("SupportKindRecord", 5, "Torus"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SupportKindRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Free", "Plane", "Cylinder", "Cone", "Sphere", "Torus"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Free" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Free)
            }
            "Plane" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Plane)
            }
            "Cylinder" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Cylinder)
            }
            "Cone" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Cone)
            }
            "Sphere" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Sphere)
            }
            "Torus" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(SupportKindRecord::Torus)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl SupportKindRecord {
    /// Whether it is [`Self::Free`], the kind a foot blend's record without a net kind has.
    #[must_use]
    pub fn is_free(&self) -> bool {
        *self == Self::Free
    }
}

/// A surface the ball rolls on: a NURBS form (what the stations are solved on) with its
/// analytic kind, or itself a blend by its definition.
#[allow(clippy::large_enum_variant)] // boxing the NURBS form would allocate every support
#[derive(Debug, Clone, PartialEq)]
pub enum SupportRecord {
    /// A surface by its NURBS form, and its analytic kind.
    Nurbs {
        /// The analytic kind ([`SupportKindRecord::Free`]: none).
        kind: SupportKindRecord,
        /// The NURBS form.
        form: NurbsSurfaceRecord,
        /// The cone or cylinder the form was built from. None for any other surface.
        revolution: Option<RevolutionRecord>,
        /// The plane the form was built from. None for any other surface.
        plane: Option<PlaneSupportRecord>,
    },
    /// A procedural blend (nested, at most [`RECORD_MAX_DEPTH`] deep in all).
    Blend(Box<ProceduralBlendRecord>),
}

impl ::serde::Serialize for SupportRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SupportRecord::Nurbs { kind, form, revolution, plane } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("SupportRecord", 0, "Nurbs", 2 + usize::from(!Option::is_none(revolution)) + usize::from(!Option::is_none(plane)))?;
                __state.serialize_field("kind", kind)?;
                __state.serialize_field("form", form)?;
                if !Option::is_none(revolution) {
                    __state.serialize_field("revolution", revolution)?;
                }
                if !Option::is_none(plane) {
                    __state.serialize_field("plane", plane)?;
                }
                __state.end()
            }
            SupportRecord::Blend(__field0) => __serializer.serialize_newtype_variant("SupportRecord", 1, "Blend", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SupportRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Nurbs", "Blend"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Nurbs" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["kind", "form", "revolution", "plane"];
                let mut kind = None;
                let mut form = None;
                let mut revolution = None;
                let mut plane = None;
                for __entry in ::serde::de::fields(__content, "struct variant SupportRecord::Nurbs", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                        "form" => ::serde::de::set(&mut form, "form", __value)?,
                        "revolution" => ::serde::de::set(&mut revolution, "revolution", __value)?,
                        "plane" => ::serde::de::set(&mut plane, "plane", __value)?,
                        _ => {}
                    }
                }
                Ok(SupportRecord::Nurbs {
                    kind: ::serde::de::required(kind, "kind")?,
                    form: ::serde::de::required(form, "form")?,
                    revolution: revolution.unwrap_or_default(),
                    plane: plane.unwrap_or_default(),
                })
            }
            "Blend" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(SupportRecord::Blend(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The ball's radius.
#[derive(Debug, Clone, PartialEq)]
pub enum RadiusRecord {
    /// A ball of constant offsets from the two supports.
    Constant {
        /// The offsets from S1 and S2. A chamfer signs them towards the inside of its reference wedge.
        offsets: [f64; 2],
    },
    /// A ball whose radius is the x of a curve over the leader's parameter.
    Law(NurbsCurveRecord),
    /// No ball: a chamfer whose setbacks hold at every station
    /// ([`ChamferKindRecord::Setbacks`]). The leader is the edge itself, extended past its
    /// ends and stored as written; the seeds are the feet's (u, v) on each support.
    Edge,
    /// The ball's offsets are set by the chamfer's setbacks at each pair of feet: equal ones
    /// (one rolling radius) or, since T-7073, two that differ (each support's own offset; a
    /// reader from before refuses those).
    EqualSetback,
}

impl ::serde::Serialize for RadiusRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            RadiusRecord::Constant { offsets } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("RadiusRecord", 0, "Constant", 1)?;
                __state.serialize_field("offsets", offsets)?;
                __state.end()
            }
            RadiusRecord::Law(__field0) => __serializer.serialize_newtype_variant("RadiusRecord", 1, "Law", __field0),
            RadiusRecord::Edge => __serializer.serialize_unit_variant("RadiusRecord", 2, "Edge"),
            RadiusRecord::EqualSetback => __serializer.serialize_unit_variant("RadiusRecord", 3, "EqualSetback"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for RadiusRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Constant", "Law", "Edge", "EqualSetback"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Constant" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["offsets"];
                let mut offsets = None;
                for __entry in ::serde::de::fields(__content, "struct variant RadiusRecord::Constant", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "offsets" => ::serde::de::set(&mut offsets, "offsets", __value)?,
                        _ => {}
                    }
                }
                Ok(RadiusRecord::Constant {
                    offsets: ::serde::de::required(offsets, "offsets")?,
                })
            }
            "Law" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(RadiusRecord::Law(::serde::Deserialize::from_content(__content)?))
            }
            "Edge" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RadiusRecord::Edge)
            }
            "EqualSetback" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(RadiusRecord::EqualSetback)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// How a chamfer's size was asked for (#2486).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ChamferSizeRecord {
    /// The setbacks from the edge along supports 1 and 2.
    Distances([f64; 2]),
    /// The setback along support 1 and the chamfer's angle (radians) to it.
    DistanceAngle {
        /// The setback along support 1.
        distance: f64,
        /// The chamfer's angle to support 1.
        angle: f64,
    },
    /// The chord between the rails.
    Chord(f64),
}

impl ::serde::Serialize for ChamferSizeRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ChamferSizeRecord::Distances(__field0) => __serializer.serialize_newtype_variant("ChamferSizeRecord", 0, "Distances", __field0),
            ChamferSizeRecord::DistanceAngle { distance, angle } => {
                use ::serde::ser::SerializeStructVariant as _;
                let mut __state = __serializer.serialize_struct_variant("ChamferSizeRecord", 1, "DistanceAngle", 2)?;
                __state.serialize_field("distance", distance)?;
                __state.serialize_field("angle", angle)?;
                __state.end()
            }
            ChamferSizeRecord::Chord(__field0) => __serializer.serialize_newtype_variant("ChamferSizeRecord", 2, "Chord", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ChamferSizeRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Distances", "DistanceAngle", "Chord"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Distances" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ChamferSizeRecord::Distances(::serde::Deserialize::from_content(__content)?))
            }
            "DistanceAngle" => {
                let __content = ::serde::de::payload(__payload, "struct variant")?;
                const __FIELDS: &[&str] = &["distance", "angle"];
                let mut distance = None;
                let mut angle = None;
                for __entry in ::serde::de::fields(__content, "struct variant ChamferSizeRecord::DistanceAngle", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                        "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                        _ => {}
                    }
                }
                Ok(ChamferSizeRecord::DistanceAngle {
                    distance: ::serde::de::required(distance, "distance")?,
                    angle: ::serde::de::required(angle, "angle")?,
                })
            }
            "Chord" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(ChamferSizeRecord::Chord(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// How a chamfer's sizes hold along its edge.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ChamferKindRecord {
    /// Converted to the constant offsets of a ball's centre at the wedge angle `wedge`: the
    /// sizes hold where that wedge was measured (every record written before the kind).
    #[default]
    Offsets,
    /// Setbacks held at every station: each foot a straight line of its size from the edge, in
    /// the plane square to the edge (`blend::fillet_section::setback_station`). Its radius is
    /// [`RadiusRecord::Edge`] and its `wedge` is 0, which no chamfer of offsets has: a reader
    /// that does not know the kind refuses the wedge rather than read offsets. Its sizes are
    /// two distances or a chord; a distance and an angle under it is reserved, not defined
    /// yet (the angle's reference is undecided), and refused. Nothing builds one yet: the
    /// kernel refuses it when read.
    Setbacks,
}

impl ::serde::Serialize for ChamferKindRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ChamferKindRecord::Offsets => __serializer.serialize_unit_variant("ChamferKindRecord", 0, "Offsets"),
            ChamferKindRecord::Setbacks => __serializer.serialize_unit_variant("ChamferKindRecord", 1, "Setbacks"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ChamferKindRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Offsets", "Setbacks"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Offsets" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ChamferKindRecord::Offsets)
            }
            "Setbacks" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ChamferKindRecord::Setbacks)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

impl ChamferKindRecord {
    /// Whether it is [`Self::Offsets`], the kind a record without one has.
    #[must_use]
    pub fn is_offsets(&self) -> bool {
        *self == Self::Offsets
    }
}

/// A chamfer's sizes and the wedge angle they were converted to offsets at (#2486), or
/// setbacks held at every station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChamferRecord {
    /// The sizes as asked.
    pub size: ChamferSizeRecord,
    /// The angle between the supports the sizes were converted at; 0 for
    /// [`ChamferKindRecord::Setbacks`].
    pub wedge: f64,
    /// How the sizes hold; absent (and not written) for [`ChamferKindRecord::Offsets`], so a
    /// record of offsets reads and writes as it did before the kind.
    pub kind: ChamferKindRecord,
}

impl ::serde::Serialize for ChamferRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ChamferRecord", 2 + usize::from(!ChamferKindRecord::is_offsets(&self.kind)))?;
        __state.serialize_field("size", &self.size)?;
        __state.serialize_field("wedge", &self.wedge)?;
        if !ChamferKindRecord::is_offsets(&self.kind) {
            __state.serialize_field("kind", &self.kind)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ChamferRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["size", "wedge", "kind"];
        let mut size = None;
        let mut wedge = None;
        let mut kind = None;
        for __entry in ::serde::de::fields(__content, "struct ChamferRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "size" => ::serde::de::set(&mut size, "size", __value)?,
                "wedge" => ::serde::de::set(&mut wedge, "wedge", __value)?,
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                _ => {}
            }
        }
        Ok(ChamferRecord {
            size: ::serde::de::required(size, "size")?,
            wedge: ::serde::de::required(wedge, "wedge")?,
            kind: kind.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["size", "wedge", "kind"]))
    }
}

impl ChamferRecord {
    /// The structural check of a chamfer's numbers: finite; a chamfer of setbacks of two
    /// distances or a chord, positive, its wedge 0.
    ///
    /// # Errors
    ///
    /// The [`RecordError`] for `field`.
    pub fn validate(&self, field: &'static str) -> Result<(), RecordError> {
        let sizes = match self.size {
            ChamferSizeRecord::Distances([a, b]) => [a, b, self.wedge],
            ChamferSizeRecord::DistanceAngle { distance, angle } => [distance, angle, self.wedge],
            ChamferSizeRecord::Chord(l) => [l, l, self.wedge],
        };
        if !all_finite(&sizes) {
            return Err(refuse(field, "a definition's numbers are finite"));
        }
        if self.kind == ChamferKindRecord::Setbacks {
            let [a, b, _] = sizes;
            if !(a > 0.0 && b > 0.0) {
                return Err(refuse(field, "a chamfer of setbacks has positive sizes"));
            }
            if self.wedge != 0.0 {
                return Err(refuse(field, "a chamfer of setbacks has no wedge: it is 0"));
            }
            if matches!(self.size, ChamferSizeRecord::DistanceAngle { .. }) {
                return Err(refuse(
                    field,
                    "a chamfer of setbacks by a distance and an angle is not defined yet",
                ));
            }
        }
        Ok(())
    }

    /// Whether its sizes are setbacks held at every station.
    #[must_use]
    pub fn is_setbacks(&self) -> bool {
        self.kind == ChamferKindRecord::Setbacks
    }
}

/// The affine map from the net's (u, v) to the definition's (s, t):
/// `(s, t) = (a[0] + b[0] p, a[1] + b[1] q)`, `(p, q)` = `(u, v)`, or `(v, u)` when swapped.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParameterMapRecord {
    /// The offsets a.
    pub a: [f64; 2],
    /// The scales b.
    pub b: [f64; 2],
    /// Whether `(p, q)` is `(v, u)`.
    pub swapped: bool,
}

impl ::serde::Serialize for ParameterMapRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ParameterMapRecord", 3)?;
        __state.serialize_field("a", &self.a)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("swapped", &self.swapped)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ParameterMapRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["a", "b", "swapped"];
        let mut a = None;
        let mut b = None;
        let mut swapped = None;
        for __entry in ::serde::de::fields(__content, "struct ParameterMapRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "a" => ::serde::de::set(&mut a, "a", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "swapped" => ::serde::de::set(&mut swapped, "swapped", __value)?,
                _ => {}
            }
        }
        Ok(ParameterMapRecord {
            a: ::serde::de::required(a, "a")?,
            b: ::serde::de::required(b, "b")?,
            swapped: ::serde::de::required(swapped, "swapped")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["a", "b", "swapped"]))
    }
}

/// The definition S of a rolling-ball blend.
#[derive(Debug, Clone, PartialEq)]
pub struct BlendDefinitionRecord {
    /// The supports S1, S2, by value.
    pub supports: [SupportRecord; 2],
    /// The ball's side of each support, +1 or -1 along its normal.
    pub sides: [f64; 2],
    /// The radius: constant offsets, or a law.
    pub radius: RadiusRecord,
    /// The section's order n: 0 the chord (a chamfer), 1 the ball's circle, 2 to 4 a G^n
    /// section.
    pub order: u32,
    /// The thumbweight w for n >= 2 (the equal area rule's marker, or a value below 1);
    /// 0 for n = 1.
    pub thumbweight: f64,
    /// The leader (centre line) the stations are solved in; it fixes s.
    pub leader: NurbsCurveRecord,
    /// The seeds: each foot's (u, v) on its support over s, the stations' Newton starts.
    pub seeds: [NurbsCurveRecord; 2],
    /// The certified bound ε: the net is within ε of S.
    pub bound: f64,
    /// The map from the net's parameters to the definition's.
    pub map: ParameterMapRecord,
    /// A chamfer's sizes (order 0): what its offsets were asked as.
    pub chamfer: Option<ChamferRecord>,
}

impl ::serde::Serialize for BlendDefinitionRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BlendDefinitionRecord", 9 + usize::from(!Option::is_none(&self.chamfer)))?;
        __state.serialize_field("supports", &self.supports)?;
        __state.serialize_field("sides", &self.sides)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("order", &self.order)?;
        __state.serialize_field("thumbweight", &self.thumbweight)?;
        __state.serialize_field("leader", &self.leader)?;
        __state.serialize_field("seeds", &self.seeds)?;
        __state.serialize_field("bound", &self.bound)?;
        __state.serialize_field("map", &self.map)?;
        if !Option::is_none(&self.chamfer) {
            __state.serialize_field("chamfer", &self.chamfer)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BlendDefinitionRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["supports", "sides", "radius", "order", "thumbweight", "leader", "seeds", "bound", "map", "chamfer"];
        let mut supports = None;
        let mut sides = None;
        let mut radius = None;
        let mut order = None;
        let mut thumbweight = None;
        let mut leader = None;
        let mut seeds = None;
        let mut bound = None;
        let mut map = None;
        let mut chamfer = None;
        for __entry in ::serde::de::fields(__content, "struct BlendDefinitionRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "supports" => ::serde::de::set(&mut supports, "supports", __value)?,
                "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "order" => ::serde::de::set(&mut order, "order", __value)?,
                "thumbweight" => ::serde::de::set(&mut thumbweight, "thumbweight", __value)?,
                "leader" => ::serde::de::set(&mut leader, "leader", __value)?,
                "seeds" => ::serde::de::set(&mut seeds, "seeds", __value)?,
                "bound" => ::serde::de::set(&mut bound, "bound", __value)?,
                "map" => ::serde::de::set(&mut map, "map", __value)?,
                "chamfer" => ::serde::de::set(&mut chamfer, "chamfer", __value)?,
                _ => {}
            }
        }
        Ok(BlendDefinitionRecord {
            supports: ::serde::de::required(supports, "supports")?,
            sides: ::serde::de::required(sides, "sides")?,
            radius: ::serde::de::required(radius, "radius")?,
            order: ::serde::de::required(order, "order")?,
            thumbweight: ::serde::de::required(thumbweight, "thumbweight")?,
            leader: ::serde::de::required(leader, "leader")?,
            seeds: ::serde::de::required(seeds, "seeds")?,
            bound: ::serde::de::required(bound, "bound")?,
            map: ::serde::de::required(map, "map")?,
            chamfer: chamfer.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["supports", "sides", "radius", "order", "thumbweight", "leader", "seeds", "bound", "map", "chamfer"]))
    }
}

/// A procedural blend: its definition S and its certified net B.
#[derive(Debug, Clone, PartialEq)]
pub struct ProceduralBlendRecord {
    /// The definition S.
    pub definition: BlendDefinitionRecord,
    /// The net B, within the definition's bound of S.
    pub net: NurbsSurfaceRecord,
}

impl ::serde::Serialize for ProceduralBlendRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ProceduralBlendRecord", 2)?;
        __state.serialize_field("definition", &self.definition)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ProceduralBlendRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["definition", "net"];
        let mut definition = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct ProceduralBlendRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "definition" => ::serde::de::set(&mut definition, "definition", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(ProceduralBlendRecord {
            definition: ::serde::de::required(definition, "definition")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["definition", "net"]))
    }
}

/// What a record's structural check refused: the field and why.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecordError {
    /// The field, as a path (`definition.leader.knots`).
    pub field: &'static str,
    /// What is wrong with it.
    pub reason: &'static str,
}

impl core::fmt::Display for RecordError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{}: {}", self.field, self.reason)
    }
}

impl std::error::Error for RecordError {}

const fn refuse(field: &'static str, reason: &'static str) -> RecordError {
    RecordError { field, reason }
}

fn all_finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

fn points_finite(points: &[[f64; 3]]) -> bool {
    points.iter().all(|p| all_finite(p))
}

fn revolution_finite(r: &RevolutionRecord) -> bool {
    points_finite(&[r.origin, r.x_axis, r.y_axis])
        && r.radius.is_finite()
        && r.semi_angle_deg.is_finite()
}

fn plane_finite(p: &PlaneSupportRecord) -> bool {
    points_finite(&[p.origin, p.x_axis, p.y_axis])
        && p.uv_scale[0].is_finite()
        && p.uv_scale[1].is_finite()
        && p.uv_scale[0] != 0.0
        && p.uv_scale[1] != 0.0
}

fn validate_support_form(
    form: &NurbsSurfaceRecord,
    revolution: Option<&RevolutionRecord>,
    plane: Option<&PlaneSupportRecord>,
    field: &'static str,
) -> Result<(), RecordError> {
    form.validate(field)?;
    if revolution.is_some_and(|r| !revolution_finite(r)) {
        return Err(refuse(field, "a cone or cylinder's numbers are finite"));
    }
    if plane.is_some_and(|p| !plane_finite(p)) {
        return Err(refuse(
            field,
            "a plane's numbers are finite with non-zero scales",
        ));
    }
    Ok(())
}

/// `count + degree + 1`, or `None` past `usize`.
fn knot_count(count: usize, degree: u32) -> Option<usize> {
    let degree = usize::try_from(degree).ok()?;
    count.checked_add(degree)?.checked_add(1)
}

impl NurbsCurveRecord {
    /// The structural check: a degree of at least 1, `points + degree + 1` knots, a weight
    /// per point when rational, a dimension of 2 or 3 (a 3D curve has 3D points), and
    /// every number finite.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met, naming `field`.
    pub fn validate(&self, field: &'static str) -> Result<(), RecordError> {
        if !(self.dim == 2 || self.dim == 3) || (self.dim == 3 && !self.points_3d) {
            return Err(refuse(field, "a curve's dimension is 2 or 3"));
        }
        if self.degree < 1 || self.points.len() <= self.degree as usize {
            return Err(refuse(
                field,
                "a curve has degree 1 or more and degree + 1 points",
            ));
        }
        if knot_count(self.points.len(), self.degree) != Some(self.knots.len()) {
            return Err(refuse(field, "a curve has points + degree + 1 knots"));
        }
        if let Some(w) = &self.weights {
            if w.len() != self.points.len() || !all_finite(w) {
                return Err(refuse(
                    field,
                    "a rational curve has a finite weight per point",
                ));
            }
        }
        if !all_finite(&self.knots) || !points_finite(&self.points) {
            return Err(refuse(field, "a curve's numbers are finite"));
        }
        Ok(())
    }
}

impl NurbsSurfaceRecord {
    /// The structural check: degrees of at least 1, `u_count * v_count` points, each
    /// direction's `count + degree + 1` knots, a weight per point when rational, and every
    /// number finite.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met, naming `field`.
    pub fn validate(&self, field: &'static str) -> Result<(), RecordError> {
        let (nu, nv) = (self.u_count as usize, self.v_count as usize);
        if self.u_degree < 1
            || self.v_degree < 1
            || nu <= self.u_degree as usize
            || nv <= self.v_degree as usize
        {
            return Err(refuse(
                field,
                "a surface has degree 1 or more and degree + 1 points each way",
            ));
        }
        if nu.checked_mul(nv) != Some(self.points.len()) {
            return Err(refuse(field, "a surface has u_count * v_count points"));
        }
        if knot_count(nu, self.u_degree) != Some(self.u_knots.len())
            || knot_count(nv, self.v_degree) != Some(self.v_knots.len())
        {
            return Err(refuse(
                field,
                "a surface has count + degree + 1 knots each way",
            ));
        }
        if let Some(w) = &self.weights {
            if w.len() != self.points.len() || !all_finite(w) {
                return Err(refuse(
                    field,
                    "a rational surface has a finite weight per point",
                ));
            }
        }
        if !all_finite(&self.u_knots) || !all_finite(&self.v_knots) || !points_finite(&self.points)
        {
            return Err(refuse(field, "a surface's numbers are finite"));
        }
        Ok(())
    }
}

impl ProceduralBlendRecord {
    /// The structural check of the whole record, nested supports included: every curve
    /// and surface as their own checks, the definition's numbers finite, and supports
    /// nested at most [`RECORD_MAX_DEPTH`] deep. The kernel's rebuild checks what the
    /// numbers mean (orders, sides, radii, the net against S).
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.validate_at(1)
    }

    /// [`Self::validate`] of a record `depth` definitions deep (1 at the top).
    fn validate_at(&self, depth: u32) -> Result<(), RecordError> {
        if depth > RECORD_MAX_DEPTH {
            return Err(refuse(
                "definition.supports",
                "blends nest at most 3 definitions deep",
            ));
        }
        let d = &self.definition;
        for support in &d.supports {
            match support {
                SupportRecord::Nurbs {
                    form,
                    revolution,
                    plane,
                    ..
                } => validate_support_form(
                    form,
                    revolution.as_ref(),
                    plane.as_ref(),
                    "definition.supports",
                )?,
                SupportRecord::Blend(b) => b.validate_at(depth + 1)?,
            }
        }
        let numbers = [
            d.sides[0],
            d.sides[1],
            d.thumbweight,
            d.bound,
            d.map.a[0],
            d.map.a[1],
            d.map.b[0],
            d.map.b[1],
        ];
        if !all_finite(&numbers) {
            return Err(refuse("definition", "a definition's numbers are finite"));
        }
        if let Some(c) = &d.chamfer {
            c.validate("definition.chamfer")?;
        }
        // a chamfer of setbacks has no ball, and only it has none
        let setbacks = d.chamfer.is_some_and(|c| c.is_setbacks());
        if setbacks != matches!(d.radius, RadiusRecord::Edge) || (setbacks && d.order != 0) {
            return Err(refuse(
                "definition.radius",
                "a chamfer of setbacks, of order 0, has the edge for its radius, and only it has",
            ));
        }
        match &d.radius {
            RadiusRecord::Constant { offsets } => {
                if !all_finite(offsets) {
                    return Err(refuse(
                        "definition.radius",
                        "a definition's numbers are finite",
                    ));
                }
            }
            RadiusRecord::Law(law) => law.validate("definition.radius")?,
            RadiusRecord::Edge => {}
            RadiusRecord::EqualSetback => {
                if d.order != 0
                    || !matches!(d.chamfer.as_ref().map(|c| (c.size, c.kind)),
                    Some((ChamferSizeRecord::Distances([a, b]), ChamferKindRecord::Offsets))
                        if a > 0.0 && b > 0.0)
                {
                    return Err(refuse(
                        "definition.radius",
                        "a local wedge needs a chamfer of two positive setbacks",
                    ));
                }
            }
        }
        d.leader.validate("definition.leader")?;
        for seed in &d.seeds {
            seed.validate("definition.seeds")?;
        }
        self.net.validate("net")
    }

    /// How deep definitions nest in this record: 1, or one more than its deepest blend
    /// support (bounded by [`RECORD_MAX_DEPTH`] + 1: it stops descending past that).
    #[must_use]
    pub fn depth(&self) -> u32 {
        self.depth_at(1)
    }

    fn depth_at(&self, depth: u32) -> u32 {
        if depth > RECORD_MAX_DEPTH {
            return depth;
        }
        let mut deepest = depth;
        for support in &self.definition.supports {
            if let SupportRecord::Blend(b) = support {
                deepest = deepest.max(b.depth_at(depth + 1));
            }
        }
        deepest
    }
}

/// The exact class of a round whose net is its definition (#2485).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExactClassRecord {
    /// A straight spine: the cylinder about it.
    Line,
    /// A circle about a common axis: the section turned about it.
    Circle,
    /// One point: a piece of the ball.
    Point,
    /// A chamfer between planes (#2486): the plane through the feet of its line spine.
    Chord,
    /// A conic spine.
    Conic,
    /// One of a pair of conics.
    ConicPair,
    /// A nodal quartic spine.
    NodalQuartic,
}

impl ::serde::Serialize for ExactClassRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ExactClassRecord::Line => __serializer.serialize_unit_variant("ExactClassRecord", 0, "Line"),
            ExactClassRecord::Circle => __serializer.serialize_unit_variant("ExactClassRecord", 1, "Circle"),
            ExactClassRecord::Point => __serializer.serialize_unit_variant("ExactClassRecord", 2, "Point"),
            ExactClassRecord::Chord => __serializer.serialize_unit_variant("ExactClassRecord", 3, "Chord"),
            ExactClassRecord::Conic => __serializer.serialize_unit_variant("ExactClassRecord", 4, "Conic"),
            ExactClassRecord::ConicPair => __serializer.serialize_unit_variant("ExactClassRecord", 5, "ConicPair"),
            ExactClassRecord::NodalQuartic => __serializer.serialize_unit_variant("ExactClassRecord", 6, "NodalQuartic"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ExactClassRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Line", "Circle", "Point", "Chord", "Conic", "ConicPair", "NodalQuartic"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Line" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::Line)
            }
            "Circle" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::Circle)
            }
            "Point" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::Point)
            }
            "Chord" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::Chord)
            }
            "Conic" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::Conic)
            }
            "ConicPair" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::ConicPair)
            }
            "NodalQuartic" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactClassRecord::NodalQuartic)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The analytic kind of an exact net, a label beside its NURBS form as a support's is
/// ([`SupportKindRecord`]): the kernel derives the analytic surface from the form.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExactNetKindRecord {
    /// A plane.
    Plane,
    /// A cylinder.
    Cylinder,
    /// A cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus.
    Torus,
    /// A surface of revolution: its first section turned about the axis of its circles.
    Revolution,
    /// A ball patch: a rational patch on its sphere.
    BallPatch,
    /// A B-spline surface, the form itself (the rational classes' exact surfaces).
    BSpline,
}

impl ::serde::Serialize for ExactNetKindRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            ExactNetKindRecord::Plane => __serializer.serialize_unit_variant("ExactNetKindRecord", 0, "Plane"),
            ExactNetKindRecord::Cylinder => __serializer.serialize_unit_variant("ExactNetKindRecord", 1, "Cylinder"),
            ExactNetKindRecord::Cone => __serializer.serialize_unit_variant("ExactNetKindRecord", 2, "Cone"),
            ExactNetKindRecord::Sphere => __serializer.serialize_unit_variant("ExactNetKindRecord", 3, "Sphere"),
            ExactNetKindRecord::Torus => __serializer.serialize_unit_variant("ExactNetKindRecord", 4, "Torus"),
            ExactNetKindRecord::Revolution => __serializer.serialize_unit_variant("ExactNetKindRecord", 5, "Revolution"),
            ExactNetKindRecord::BallPatch => __serializer.serialize_unit_variant("ExactNetKindRecord", 6, "BallPatch"),
            ExactNetKindRecord::BSpline => __serializer.serialize_unit_variant("ExactNetKindRecord", 7, "BSpline"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for ExactNetKindRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Plane", "Cylinder", "Cone", "Sphere", "Torus", "Revolution", "BallPatch", "BSpline"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Plane" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Plane)
            }
            "Cylinder" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Cylinder)
            }
            "Cone" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Cone)
            }
            "Sphere" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Sphere)
            }
            "Torus" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Torus)
            }
            "Revolution" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::Revolution)
            }
            "BallPatch" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::BallPatch)
            }
            "BSpline" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(ExactNetKindRecord::BSpline)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// An exact net: its analytic kind and its NURBS form, as stored.
#[derive(Debug, Clone, PartialEq)]
pub struct ExactNetRecord {
    /// The analytic kind.
    pub kind: ExactNetKindRecord,
    /// The NURBS form.
    pub form: NurbsSurfaceRecord,
}

impl ::serde::Serialize for ExactNetRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ExactNetRecord", 2)?;
        __state.serialize_field("kind", &self.kind)?;
        __state.serialize_field("form", &self.form)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ExactNetRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["kind", "form"];
        let mut kind = None;
        let mut form = None;
        for __entry in ::serde::de::fields(__content, "struct ExactNetRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                "form" => ::serde::de::set(&mut form, "form", __value)?,
                _ => {}
            }
        }
        Ok(ExactNetRecord {
            kind: ::serde::de::required(kind, "kind")?,
            form: ::serde::de::required(form, "form")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["kind", "form"]))
    }
}

/// What an exact round's class is read with beside its supports.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClassInputsRecord {
    /// The `(u, v)` each support's quadric is read at.
    pub uv: [[f64; 2]; 2],
    /// The signed offset of the ball's centre from each support along its normal.
    pub offsets: [f64; 2],
    /// The ball's centre the spine is classified at.
    pub centre: [f64; 3],
    /// The tolerance placements are decided within.
    pub tol: f64,
    /// Whether a collapsed offset crossed by the other is the ball's piece.
    pub ball_on_collapsed: bool,
    /// Whether the radii can change along the edge.
    pub radii_can_change: bool,
}

impl ::serde::Serialize for ClassInputsRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ClassInputsRecord", 6)?;
        __state.serialize_field("uv", &self.uv)?;
        __state.serialize_field("offsets", &self.offsets)?;
        __state.serialize_field("centre", &self.centre)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("ball_on_collapsed", &self.ball_on_collapsed)?;
        __state.serialize_field("radii_can_change", &self.radii_can_change)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ClassInputsRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["uv", "offsets", "centre", "tol", "ball_on_collapsed", "radii_can_change"];
        let mut uv = None;
        let mut offsets = None;
        let mut centre = None;
        let mut tol = None;
        let mut ball_on_collapsed = None;
        let mut radii_can_change = None;
        for __entry in ::serde::de::fields(__content, "struct ClassInputsRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "uv" => ::serde::de::set(&mut uv, "uv", __value)?,
                "offsets" => ::serde::de::set(&mut offsets, "offsets", __value)?,
                "centre" => ::serde::de::set(&mut centre, "centre", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "ball_on_collapsed" => ::serde::de::set(&mut ball_on_collapsed, "ball_on_collapsed", __value)?,
                "radii_can_change" => ::serde::de::set(&mut radii_can_change, "radii_can_change", __value)?,
                _ => {}
            }
        }
        Ok(ClassInputsRecord {
            uv: ::serde::de::required(uv, "uv")?,
            offsets: ::serde::de::required(offsets, "offsets")?,
            centre: ::serde::de::required(centre, "centre")?,
            tol: ::serde::de::required(tol, "tol")?,
            ball_on_collapsed: ::serde::de::required(ball_on_collapsed, "ball_on_collapsed")?,
            radii_can_change: ::serde::de::required(radii_can_change, "radii_can_change")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["uv", "offsets", "centre", "tol", "ball_on_collapsed", "radii_can_change"]))
    }
}

/// A round of an exact class (#2485): its definition (supports, ball, section, leader and
/// what its class is read with) and its net, the exact surface, at a bound of 0.
#[derive(Debug, Clone, PartialEq)]
pub struct ExactRoundRecord {
    /// The class.
    pub class: ExactClassRecord,
    /// The supports S1, S2, by value.
    pub supports: [SupportRecord; 2],
    /// The ball's radius (0 for the chord).
    pub radius: f64,
    /// The section's order: 1, the ball's circle; 0, the chord.
    pub order: u32,
    /// The leader (the centre line), where the class's construction makes one.
    pub leader: Option<NurbsCurveRecord>,
    /// What the class is read with beside the supports.
    pub inputs: ClassInputsRecord,
    /// A chamfer's sizes (the chord, #2486).
    pub chamfer: Option<ChamferRecord>,
    /// How the net's parameter runs along the leader: `a + b w`, `w` its u (or v).
    pub leader_map: LeaderMapRecord,
    /// The net, the exact surface.
    pub net: ExactNetRecord,
}

impl ::serde::Serialize for ExactRoundRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ExactRoundRecord", 8 + usize::from(!Option::is_none(&self.chamfer)))?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("supports", &self.supports)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("order", &self.order)?;
        __state.serialize_field("leader", &self.leader)?;
        __state.serialize_field("inputs", &self.inputs)?;
        if !Option::is_none(&self.chamfer) {
            __state.serialize_field("chamfer", &self.chamfer)?;
        }
        __state.serialize_field("leader_map", &self.leader_map)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ExactRoundRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["class", "supports", "radius", "order", "leader", "inputs", "chamfer", "leader_map", "net"];
        let mut class = None;
        let mut supports = None;
        let mut radius = None;
        let mut order = None;
        let mut leader = None;
        let mut inputs = None;
        let mut chamfer = None;
        let mut leader_map = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct ExactRoundRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "supports" => ::serde::de::set(&mut supports, "supports", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "order" => ::serde::de::set(&mut order, "order", __value)?,
                "leader" => ::serde::de::set(&mut leader, "leader", __value)?,
                "inputs" => ::serde::de::set(&mut inputs, "inputs", __value)?,
                "chamfer" => ::serde::de::set(&mut chamfer, "chamfer", __value)?,
                "leader_map" => ::serde::de::set(&mut leader_map, "leader_map", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(ExactRoundRecord {
            class: ::serde::de::required(class, "class")?,
            supports: ::serde::de::required(supports, "supports")?,
            radius: ::serde::de::required(radius, "radius")?,
            order: ::serde::de::required(order, "order")?,
            leader: ::serde::de::required(leader, "leader")?,
            inputs: ::serde::de::required(inputs, "inputs")?,
            chamfer: chamfer.unwrap_or_default(),
            leader_map: ::serde::de::required(leader_map, "leader_map")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["class", "supports", "radius", "order", "leader", "inputs", "chamfer", "leader_map", "net"]))
    }
}

/// How an exact round's net runs along its leader: the leader's parameter is `a + b w`,
/// `w` the net's u, or its v when `along_v`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeaderMapRecord {
    /// The offset a.
    pub a: f64,
    /// The scale b.
    pub b: f64,
    /// Whether the leader runs along the net's v.
    pub along_v: bool,
}

impl ::serde::Serialize for LeaderMapRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("LeaderMapRecord", 3)?;
        __state.serialize_field("a", &self.a)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("along_v", &self.along_v)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for LeaderMapRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["a", "b", "along_v"];
        let mut a = None;
        let mut b = None;
        let mut along_v = None;
        for __entry in ::serde::de::fields(__content, "struct LeaderMapRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "a" => ::serde::de::set(&mut a, "a", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "along_v" => ::serde::de::set(&mut along_v, "along_v", __value)?,
                _ => {}
            }
        }
        Ok(LeaderMapRecord {
            a: ::serde::de::required(a, "a")?,
            b: ::serde::de::required(b, "b")?,
            along_v: ::serde::de::required(along_v, "along_v")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["a", "b", "along_v"]))
    }
}

impl ExactRoundRecord {
    /// The structural check: every curve and surface as their own checks, the supports
    /// NURBS forms (an exact round's faces are never blends), its numbers finite, an
    /// order of 1 and a positive radius.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        for support in &self.supports {
            match support {
                SupportRecord::Nurbs {
                    form,
                    revolution,
                    plane,
                    ..
                } => validate_support_form(form, revolution.as_ref(), plane.as_ref(), "supports")?,
                SupportRecord::Blend(_) => {
                    return Err(refuse("supports", "an exact round's supports are faces"))
                }
            }
        }
        let i = &self.inputs;
        let numbers = [
            self.radius,
            i.uv[0][0],
            i.uv[0][1],
            i.uv[1][0],
            i.uv[1][1],
            i.offsets[0],
            i.offsets[1],
            i.centre[0],
            i.centre[1],
            i.centre[2],
            i.tol,
            self.leader_map.a,
            self.leader_map.b,
        ];
        if !all_finite(&numbers) {
            return Err(refuse("inputs", "an exact round's numbers are finite"));
        }
        if self.leader_map.b == 0.0 {
            return Err(refuse("leader_map", "the leader's map is singular"));
        }
        // the chord (#2486): order 0, no ball, its sizes; a round: the ball's circle
        if self.class == ExactClassRecord::Chord {
            let Some(c) = &self.chamfer else {
                return Err(refuse("chamfer", "a chord keeps its chamfer's sizes"));
            };
            if self.order != 0 || self.radius != 0.0 {
                return Err(refuse(
                    "order",
                    "a chord's section is of order 0, with no ball",
                ));
            }
            let sizes = match c.size {
                ChamferSizeRecord::Distances([a, b]) => [a, b, c.wedge],
                ChamferSizeRecord::DistanceAngle { distance, angle } => [distance, angle, c.wedge],
                ChamferSizeRecord::Chord(l) => [l, l, c.wedge],
            };
            if !all_finite(&sizes) {
                return Err(refuse("chamfer", "an exact round's numbers are finite"));
            }
            if c.is_setbacks() {
                return Err(refuse(
                    "chamfer",
                    "an exact round's chamfer is of offsets: one of setbacks has no exact class yet",
                ));
            }
        } else {
            if self.radius <= 0.0 {
                return Err(refuse("radius", "the ball's radius is positive"));
            }
            if self.order != 1 || self.chamfer.is_some() {
                return Err(refuse(
                    "order",
                    "an exact round's section is the ball's circle",
                ));
            }
        }
        if let Some(leader) = &self.leader {
            leader.validate("leader")?;
        }
        self.net.form.validate("net.form")
    }
}

/// A face's blend definition without its net, which is the face's surface: what a body's
/// record keeps of a procedural blend's face or of a round of an exact class's
/// (`solidcore-record`'s `brep::blend::BlendDefinition` holds the same fields, and
/// `solidcore-convert` copies them). [`super::convert::face_definition`] reads one off a face,
/// [`super::convert::adopt_definitions`] gives it back, rebuilt and re-certified.
#[derive(Debug, Clone, PartialEq)]
pub enum FaceDefinition {
    /// A procedural blend's definition S.
    Procedural(Box<BlendDefinitionRecord>),
    /// A round of an exact class's definition.
    ExactRound(Box<ExactRoundDefinition>),
    /// A certified offset sheet's definition `S + d n` (record version 5).
    Offset(Box<OffsetDefinitionRecord>),
    /// An offset of a procedural blend by its definition (record version 5).
    BlendOffset(Box<BlendOffsetRecord>),
}

impl ::serde::Serialize for FaceDefinition {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            FaceDefinition::Procedural(__field0) => __serializer.serialize_newtype_variant("FaceDefinition", 0, "Procedural", __field0),
            FaceDefinition::ExactRound(__field0) => __serializer.serialize_newtype_variant("FaceDefinition", 1, "ExactRound", __field0),
            FaceDefinition::Offset(__field0) => __serializer.serialize_newtype_variant("FaceDefinition", 2, "Offset", __field0),
            FaceDefinition::BlendOffset(__field0) => __serializer.serialize_newtype_variant("FaceDefinition", 3, "BlendOffset", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for FaceDefinition {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Procedural", "ExactRound", "Offset", "BlendOffset"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Procedural" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(FaceDefinition::Procedural(::serde::Deserialize::from_content(__content)?))
            }
            "ExactRound" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(FaceDefinition::ExactRound(::serde::Deserialize::from_content(__content)?))
            }
            "Offset" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(FaceDefinition::Offset(::serde::Deserialize::from_content(__content)?))
            }
            "BlendOffset" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(FaceDefinition::BlendOffset(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The definition a certified offset sheet keeps: its base `S`, the signed distance `d` along
/// the base's normal, the bound its net is certified within of `S + d n`, and the map from the
/// net's parameters to the base's. Its record is `solidcore-record`'s
/// `brep::blend::OffsetDefinitionRecord`, field for field.
#[derive(Debug, Clone, PartialEq)]
pub struct OffsetDefinitionRecord {
    /// The base S, as stored.
    pub base: NurbsSurfaceRecord,
    /// The signed distance d along the base's normal.
    pub distance: f64,
    /// The certified bound of the net from `S + d n` at the same parameters.
    pub bound: f64,
    /// The map from the net's (u, v) to the base's.
    pub map: ParameterMapRecord,
}

impl ::serde::Serialize for OffsetDefinitionRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("OffsetDefinitionRecord", 4)?;
        __state.serialize_field("base", &self.base)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.serialize_field("bound", &self.bound)?;
        __state.serialize_field("map", &self.map)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for OffsetDefinitionRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["base", "distance", "bound", "map"];
        let mut base = None;
        let mut distance = None;
        let mut bound = None;
        let mut map = None;
        for __entry in ::serde::de::fields(__content, "struct OffsetDefinitionRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "base" => ::serde::de::set(&mut base, "base", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                "bound" => ::serde::de::set(&mut bound, "bound", __value)?,
                "map" => ::serde::de::set(&mut map, "map", __value)?,
                _ => {}
            }
        }
        Ok(OffsetDefinitionRecord {
            base: ::serde::de::required(base, "base")?,
            distance: ::serde::de::required(distance, "distance")?,
            bound: ::serde::de::required(bound, "bound")?,
            map: ::serde::de::required(map, "map")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["base", "distance", "bound", "map"]))
    }
}

impl OffsetDefinitionRecord {
    /// The structural check: the base as its own check, and the distance, bound and map finite.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.base.validate("offset.base")?;
        let numbers = [
            self.distance,
            self.bound,
            self.map.a[0],
            self.map.a[1],
            self.map.b[0],
            self.map.b[1],
        ];
        if !all_finite(&numbers) {
            return Err(refuse("offset", "a definition's numbers are finite"));
        }
        Ok(())
    }
}

/// An offset of a procedural blend by its definition: the blend kept whole, the signed distance
/// along its definition's normal, and the bound its net is certified within. Its record is
/// `solidcore-record`'s `brep::blend::BlendOffsetRecord`, field for field.
#[derive(Debug, Clone, PartialEq)]
pub struct BlendOffsetRecord {
    /// The blend whose definition is offset: its definition S and its net B.
    pub blend: ProceduralBlendRecord,
    /// The signed distance d along S's normal.
    pub distance: f64,
    /// The bound G is certified within of `B + d n_B`, proved again on read.
    pub net_bound: f64,
}

impl ::serde::Serialize for BlendOffsetRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BlendOffsetRecord", 3)?;
        __state.serialize_field("blend", &self.blend)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.serialize_field("net_bound", &self.net_bound)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BlendOffsetRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["blend", "distance", "net_bound"];
        let mut blend = None;
        let mut distance = None;
        let mut net_bound = None;
        for __entry in ::serde::de::fields(__content, "struct BlendOffsetRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "blend" => ::serde::de::set(&mut blend, "blend", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                "net_bound" => ::serde::de::set(&mut net_bound, "net_bound", __value)?,
                _ => {}
            }
        }
        Ok(BlendOffsetRecord {
            blend: ::serde::de::required(blend, "blend")?,
            distance: ::serde::de::required(distance, "distance")?,
            net_bound: ::serde::de::required(net_bound, "net_bound")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["blend", "distance", "net_bound"]))
    }
}

impl BlendOffsetRecord {
    /// The structural check: the blend, the distance finite and not zero, the bound finite and
    /// not negative.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.blend.validate()?;
        if !(self.distance.is_finite() && self.distance != 0.0) {
            return Err(refuse(
                "blend_offset.distance",
                "an offset's distance is finite and not zero",
            ));
        }
        if !(self.net_bound.is_finite() && self.net_bound >= 0.0) {
            return Err(refuse(
                "blend_offset.net_bound",
                "a bound is finite and not negative",
            ));
        }
        Ok(())
    }
}

/// An [`ExactRoundRecord`] without its net's form, which is the face's surface: the definition
/// and the net's analytic kind.
#[derive(Debug, Clone, PartialEq)]
pub struct ExactRoundDefinition {
    /// The class.
    pub class: ExactClassRecord,
    /// The supports S1, S2, by value.
    pub supports: [SupportRecord; 2],
    /// The ball's radius (0 for the chord).
    pub radius: f64,
    /// The section's order: 1, the ball's circle; 0, the chord.
    pub order: u32,
    /// The leader (the centre line), where the class's construction makes one.
    pub leader: Option<NurbsCurveRecord>,
    /// What the class is read with beside the supports.
    pub inputs: ClassInputsRecord,
    /// A chamfer's sizes (the chord, #2486).
    pub chamfer: Option<ChamferRecord>,
    /// How the net's parameter runs along the leader.
    pub leader_map: LeaderMapRecord,
    /// The net's analytic kind.
    pub net_kind: ExactNetKindRecord,
}

impl ::serde::Serialize for ExactRoundDefinition {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("ExactRoundDefinition", 8 + usize::from(!Option::is_none(&self.chamfer)))?;
        __state.serialize_field("class", &self.class)?;
        __state.serialize_field("supports", &self.supports)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("order", &self.order)?;
        __state.serialize_field("leader", &self.leader)?;
        __state.serialize_field("inputs", &self.inputs)?;
        if !Option::is_none(&self.chamfer) {
            __state.serialize_field("chamfer", &self.chamfer)?;
        }
        __state.serialize_field("leader_map", &self.leader_map)?;
        __state.serialize_field("net_kind", &self.net_kind)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for ExactRoundDefinition {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["class", "supports", "radius", "order", "leader", "inputs", "chamfer", "leader_map", "net_kind"];
        let mut class = None;
        let mut supports = None;
        let mut radius = None;
        let mut order = None;
        let mut leader = None;
        let mut inputs = None;
        let mut chamfer = None;
        let mut leader_map = None;
        let mut net_kind = None;
        for __entry in ::serde::de::fields(__content, "struct ExactRoundDefinition", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "class" => ::serde::de::set(&mut class, "class", __value)?,
                "supports" => ::serde::de::set(&mut supports, "supports", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "order" => ::serde::de::set(&mut order, "order", __value)?,
                "leader" => ::serde::de::set(&mut leader, "leader", __value)?,
                "inputs" => ::serde::de::set(&mut inputs, "inputs", __value)?,
                "chamfer" => ::serde::de::set(&mut chamfer, "chamfer", __value)?,
                "leader_map" => ::serde::de::set(&mut leader_map, "leader_map", __value)?,
                "net_kind" => ::serde::de::set(&mut net_kind, "net_kind", __value)?,
                _ => {}
            }
        }
        Ok(ExactRoundDefinition {
            class: ::serde::de::required(class, "class")?,
            supports: ::serde::de::required(supports, "supports")?,
            radius: ::serde::de::required(radius, "radius")?,
            order: ::serde::de::required(order, "order")?,
            leader: ::serde::de::required(leader, "leader")?,
            inputs: ::serde::de::required(inputs, "inputs")?,
            chamfer: chamfer.unwrap_or_default(),
            leader_map: ::serde::de::required(leader_map, "leader_map")?,
            net_kind: ::serde::de::required(net_kind, "net_kind")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["class", "supports", "radius", "order", "leader", "inputs", "chamfer", "leader_map", "net_kind"]))
    }
}

/// A face of a blend corner's (#2488): its corner kind's definition and its net.
#[derive(Debug, Clone, PartialEq)]
pub enum CornerRecord {
    /// A Swept turn's torus.
    Swept(SweptCornerRecord),
    /// An End's patch on its support face.
    End(EndCornerRecord),
    /// A Setback's fill patch.
    Setback(SetbackCornerRecord),
    /// A Mixed corner's face.
    Mixed(Box<MixedCornerRecord>),
    /// A tight-corner bridge patch (#17346 / solidcore#2546).
    TightCorner(Box<TightCornerRecord>),
}

impl ::serde::Serialize for CornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CornerRecord::Swept(__field0) => __serializer.serialize_newtype_variant("CornerRecord", 0, "Swept", __field0),
            CornerRecord::End(__field0) => __serializer.serialize_newtype_variant("CornerRecord", 1, "End", __field0),
            CornerRecord::Setback(__field0) => __serializer.serialize_newtype_variant("CornerRecord", 2, "Setback", __field0),
            CornerRecord::Mixed(__field0) => __serializer.serialize_newtype_variant("CornerRecord", 3, "Mixed", __field0),
            CornerRecord::TightCorner(__field0) => __serializer.serialize_newtype_variant("CornerRecord", 4, "TightCorner", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Swept", "End", "Setback", "Mixed", "TightCorner"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Swept" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CornerRecord::Swept(::serde::Deserialize::from_content(__content)?))
            }
            "End" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CornerRecord::End(::serde::Deserialize::from_content(__content)?))
            }
            "Setback" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CornerRecord::Setback(::serde::Deserialize::from_content(__content)?))
            }
            "Mixed" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CornerRecord::Mixed(::serde::Deserialize::from_content(__content)?))
            }
            "TightCorner" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(CornerRecord::TightCorner(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A tight-corner bridge patch (#17346 / solidcore#2546): a round of radius `round_radius` (`R >= r`)
/// crossing a same-convexity vertical cylinder of radius `corner_radius` (`r`) between two
/// planar walls square to the base plane, its net the exact `3 x 3` rational biquadratic patch
/// derived from the four actual support faces (`base`, `cylinder`, `walls`).
#[derive(Debug, Clone, PartialEq)]
pub struct TightCornerRecord {
    /// The base plane face (floor / top plane `F`).
    pub base: SupportRecord,
    /// The vertical corner cylinder face `Cr` of radius `r`.
    pub cylinder: SupportRecord,
    /// The two flanking planar wall faces `[W1, W2]` in `u = 0, u = 1` order.
    pub walls: [SupportRecord; 2],
    /// Point `O_r` on the cylinder's axis, lying in the base plane.
    pub axis_origin: [f64; 3],
    /// Unit ball-side normal of the base plane.
    pub base_normal: [f64; 3],
    /// Unit ball-side normals `[n_1, n_2]` of the two flanking walls.
    pub wall_normals: [[f64; 3]; 2],
    /// Radius `r > 0` of the vertical corner cylinder.
    pub corner_radius: f64,
    /// Radius `R >= r` of the crossing round.
    pub round_radius: f64,
    /// The construction tolerance.
    pub tol: f64,
    /// The net, the exact `3 x 3` rational biquadratic patch.
    pub net: NurbsSurfaceRecord,
}

impl ::serde::Serialize for TightCornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("TightCornerRecord", 10)?;
        __state.serialize_field("base", &self.base)?;
        __state.serialize_field("cylinder", &self.cylinder)?;
        __state.serialize_field("walls", &self.walls)?;
        __state.serialize_field("axis_origin", &self.axis_origin)?;
        __state.serialize_field("base_normal", &self.base_normal)?;
        __state.serialize_field("wall_normals", &self.wall_normals)?;
        __state.serialize_field("corner_radius", &self.corner_radius)?;
        __state.serialize_field("round_radius", &self.round_radius)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for TightCornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["base", "cylinder", "walls", "axis_origin", "base_normal", "wall_normals", "corner_radius", "round_radius", "tol", "net"];
        let mut base = None;
        let mut cylinder = None;
        let mut walls = None;
        let mut axis_origin = None;
        let mut base_normal = None;
        let mut wall_normals = None;
        let mut corner_radius = None;
        let mut round_radius = None;
        let mut tol = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct TightCornerRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "base" => ::serde::de::set(&mut base, "base", __value)?,
                "cylinder" => ::serde::de::set(&mut cylinder, "cylinder", __value)?,
                "walls" => ::serde::de::set(&mut walls, "walls", __value)?,
                "axis_origin" => ::serde::de::set(&mut axis_origin, "axis_origin", __value)?,
                "base_normal" => ::serde::de::set(&mut base_normal, "base_normal", __value)?,
                "wall_normals" => ::serde::de::set(&mut wall_normals, "wall_normals", __value)?,
                "corner_radius" => ::serde::de::set(&mut corner_radius, "corner_radius", __value)?,
                "round_radius" => ::serde::de::set(&mut round_radius, "round_radius", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(TightCornerRecord {
            base: ::serde::de::required(base, "base")?,
            cylinder: ::serde::de::required(cylinder, "cylinder")?,
            walls: ::serde::de::required(walls, "walls")?,
            axis_origin: ::serde::de::required(axis_origin, "axis_origin")?,
            base_normal: ::serde::de::required(base_normal, "base_normal")?,
            wall_normals: ::serde::de::required(wall_normals, "wall_normals")?,
            corner_radius: ::serde::de::required(corner_radius, "corner_radius")?,
            round_radius: ::serde::de::required(round_radius, "round_radius")?,
            tol: ::serde::de::required(tol, "tol")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["base", "cylinder", "walls", "axis_origin", "base_normal", "wall_normals", "corner_radius", "round_radius", "tol", "net"]))
    }
}

/// A Swept turn (#2488): the end section of its two rounds revolved about the side edge,
/// its net the exact torus.
#[derive(Debug, Clone, PartialEq)]
pub struct SweptCornerRecord {
    /// The face both rounds meet, a plane.
    pub common: SupportRecord,
    /// A point of the side edge's line.
    pub axis_point: [f64; 3],
    /// The side edge's unit direction.
    pub axis: [f64; 3],
    /// The two rounds' balls' centres at the side vertex.
    pub centres: [[f64; 3]; 2],
    /// The balls' radius.
    pub radius: f64,
    /// The tolerance the construction decided the turn within.
    pub tol: f64,
    /// The net, the torus: its label and NURBS form.
    pub net: SupportRecord,
}

impl ::serde::Serialize for SweptCornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SweptCornerRecord", 7)?;
        __state.serialize_field("common", &self.common)?;
        __state.serialize_field("axis_point", &self.axis_point)?;
        __state.serialize_field("axis", &self.axis)?;
        __state.serialize_field("centres", &self.centres)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SweptCornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["common", "axis_point", "axis", "centres", "radius", "tol", "net"];
        let mut common = None;
        let mut axis_point = None;
        let mut axis = None;
        let mut centres = None;
        let mut radius = None;
        let mut tol = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct SweptCornerRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "common" => ::serde::de::set(&mut common, "common", __value)?,
                "axis_point" => ::serde::de::set(&mut axis_point, "axis_point", __value)?,
                "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                "centres" => ::serde::de::set(&mut centres, "centres", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(SweptCornerRecord {
            common: ::serde::de::required(common, "common")?,
            axis_point: ::serde::de::required(axis_point, "axis_point")?,
            axis: ::serde::de::required(axis, "axis")?,
            centres: ::serde::de::required(centres, "centres")?,
            radius: ::serde::de::required(radius, "radius")?,
            tol: ::serde::de::required(tol, "tol")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["common", "axis_point", "axis", "centres", "radius", "tol", "net"]))
    }
}

/// An End's patch (#2488): its support face's surface and the patch's boundary, its net
/// the support's surface.
#[derive(Debug, Clone, PartialEq)]
pub struct EndCornerRecord {
    /// The support face's surface.
    pub support: SupportRecord,
    /// The patch's loop's curves.
    pub boundary: Vec<NurbsCurveRecord>,
    /// The net: its label and NURBS form.
    pub net: SupportRecord,
}

impl ::serde::Serialize for EndCornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("EndCornerRecord", 3)?;
        __state.serialize_field("support", &self.support)?;
        __state.serialize_field("boundary", &self.boundary)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for EndCornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["support", "boundary", "net"];
        let mut support = None;
        let mut boundary = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct EndCornerRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "support" => ::serde::de::set(&mut support, "support", __value)?,
                "boundary" => ::serde::de::set(&mut boundary, "boundary", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(EndCornerRecord {
            support: ::serde::de::required(support, "support")?,
            boundary: ::serde::de::required(boundary, "boundary")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["support", "boundary", "net"]))
    }
}

/// A face at a Setback: its plane, its normal out of the material; or, beside a curved face
/// (#2343), the natural quadric it is (`quadric`), `point` then its axis point (a cone's
/// apex) or centre and `normal` its unit normal out of the material at the corner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneRecord {
    /// A point of the plane; a quadric's axis point or centre.
    pub point: [f64; 3],
    /// Its unit normal (a quadric's at the corner).
    pub normal: [f64; 3],
    /// The quadric, where the face is no plane.
    pub quadric: Option<QuadricRecord>,
}

impl ::serde::Serialize for PlaneRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("PlaneRecord", 2 + usize::from(!Option::is_none(&self.quadric)))?;
        __state.serialize_field("point", &self.point)?;
        __state.serialize_field("normal", &self.normal)?;
        if !Option::is_none(&self.quadric) {
            __state.serialize_field("quadric", &self.quadric)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for PlaneRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["point", "normal", "quadric"];
        let mut point = None;
        let mut normal = None;
        let mut quadric = None;
        for __entry in ::serde::de::fields(__content, "struct PlaneRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "point" => ::serde::de::set(&mut point, "point", __value)?,
                "normal" => ::serde::de::set(&mut normal, "normal", __value)?,
                "quadric" => ::serde::de::set(&mut quadric, "quadric", __value)?,
                _ => {}
            }
        }
        Ok(PlaneRecord {
            point: ::serde::de::required(point, "point")?,
            normal: ::serde::de::required(normal, "normal")?,
            quadric: quadric.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["point", "normal", "quadric"]))
    }
}

/// What a curved face at a Setback is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuadricKindRecord {
    /// A circular cylinder.
    Cylinder,
    /// A circular cone.
    Cone,
    /// A sphere.
    Sphere,
}

impl ::serde::Serialize for QuadricKindRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            QuadricKindRecord::Cylinder => __serializer.serialize_unit_variant("QuadricKindRecord", 0, "Cylinder"),
            QuadricKindRecord::Cone => __serializer.serialize_unit_variant("QuadricKindRecord", 1, "Cone"),
            QuadricKindRecord::Sphere => __serializer.serialize_unit_variant("QuadricKindRecord", 2, "Sphere"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for QuadricKindRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Cylinder", "Cone", "Sphere"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Cylinder" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(QuadricKindRecord::Cylinder)
            }
            "Cone" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(QuadricKindRecord::Cone)
            }
            "Sphere" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(QuadricKindRecord::Sphere)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A curved face at a Setback as its fill reads it (#2343): a cylinder or cone about the axis
/// through its record's point, of `radius` there and `radius + slope h` at `h` along the
/// axis, or a sphere about the point of `radius`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadricRecord {
    /// What it is.
    pub kind: QuadricKindRecord,
    /// A cylinder's or cone's unit axis.
    pub axis: [f64; 3],
    /// Its radius at the point (a cone's at its apex, 0).
    pub radius: f64,
    /// A cone's change of radius along its axis (a cylinder's and sphere's 0).
    pub slope: f64,
    /// `+1` where the material is inside it, `-1` outside.
    pub side: f64,
}

impl ::serde::Serialize for QuadricRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("QuadricRecord", 5)?;
        __state.serialize_field("kind", &self.kind)?;
        __state.serialize_field("axis", &self.axis)?;
        __state.serialize_field("radius", &self.radius)?;
        __state.serialize_field("slope", &self.slope)?;
        __state.serialize_field("side", &self.side)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for QuadricRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["kind", "axis", "radius", "slope", "side"];
        let mut kind = None;
        let mut axis = None;
        let mut radius = None;
        let mut slope = None;
        let mut side = None;
        for __entry in ::serde::de::fields(__content, "struct QuadricRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "kind" => ::serde::de::set(&mut kind, "kind", __value)?,
                "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                "radius" => ::serde::de::set(&mut radius, "radius", __value)?,
                "slope" => ::serde::de::set(&mut slope, "slope", __value)?,
                "side" => ::serde::de::set(&mut side, "side", __value)?,
                _ => {}
            }
        }
        Ok(QuadricRecord {
            kind: ::serde::de::required(kind, "kind")?,
            axis: ::serde::de::required(axis, "axis")?,
            radius: ::serde::de::required(radius, "radius")?,
            slope: ::serde::de::required(slope, "slope")?,
            side: ::serde::de::required(side, "side")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["kind", "axis", "radius", "slope", "side"]))
    }
}

/// A round at a Setback as its fill reads it.
#[derive(Debug, Clone, PartialEq)]
pub struct SetbackRoundRecord {
    /// Its surface: a NURBS form with its label, or a procedural blend.
    pub surface: SupportRecord,
    /// Whether its rails run along u (else along v).
    pub along_u: bool,
    /// The rail parameter of its end section.
    pub end: f64,
    /// Whether the corner lies at rail parameters above `end`.
    pub corner_above: bool,
}

impl ::serde::Serialize for SetbackRoundRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SetbackRoundRecord", 4)?;
        __state.serialize_field("surface", &self.surface)?;
        __state.serialize_field("along_u", &self.along_u)?;
        __state.serialize_field("end", &self.end)?;
        __state.serialize_field("corner_above", &self.corner_above)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SetbackRoundRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["surface", "along_u", "end", "corner_above"];
        let mut surface = None;
        let mut along_u = None;
        let mut end = None;
        let mut corner_above = None;
        for __entry in ::serde::de::fields(__content, "struct SetbackRoundRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "surface" => ::serde::de::set(&mut surface, "surface", __value)?,
                "along_u" => ::serde::de::set(&mut along_u, "along_u", __value)?,
                "end" => ::serde::de::set(&mut end, "end", __value)?,
                "corner_above" => ::serde::de::set(&mut corner_above, "corner_above", __value)?,
                _ => {}
            }
        }
        Ok(SetbackRoundRecord {
            surface: ::serde::de::required(surface, "surface")?,
            along_u: ::serde::de::required(along_u, "along_u")?,
            end: ::serde::de::required(end, "end")?,
            corner_above: ::serde::de::required(corner_above, "corner_above")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["surface", "along_u", "end", "corner_above"]))
    }
}

/// A Setback's fill patch (#2488): the fill's definition (the faces' planes, the rounds at
/// their end sections, the rule's order and tolerance, the corner's convexity and its
/// certified containment), the patch's index in the fill, and its net.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct SetbackCornerRecord {
    /// The faces' planes.
    pub faces: Vec<PlaneRecord>,
    /// The rounds, one per face.
    pub rounds: Vec<SetbackRoundRecord>,
    /// The fill's order: 1 (G1) or 2 (G2).
    pub order: u32,
    /// The length the faces and the rounds' ends are matched to.
    pub tol: f64,
    /// Whether the corner's edges are convex.
    pub convex: bool,
    /// The most the fill stands past a face, certified (at most `tol`).
    pub containment: f64,
    /// Whether the fill was built with the convexity certificate (#13775). Defaults in
    /// records saved before the field: their fills were not certified.
    pub certified: bool,
    /// The axial changes to the cylinder springs, one per face. Older records have none.
    pub(crate) spring_lifts: Vec<f64>,
    /// The patch's index: setback patches first, then the interior parts.
    pub patch: u32,
    /// The net, the patch.
    pub net: NurbsSurfaceRecord,
}

impl ::serde::Serialize for SetbackCornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SetbackCornerRecord", 9 + usize::from(!Vec::is_empty(&self.spring_lifts)))?;
        __state.serialize_field("faces", &self.faces)?;
        __state.serialize_field("rounds", &self.rounds)?;
        __state.serialize_field("order", &self.order)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("convex", &self.convex)?;
        __state.serialize_field("containment", &self.containment)?;
        __state.serialize_field("certified", &self.certified)?;
        if !Vec::is_empty(&self.spring_lifts) {
            __state.serialize_field("spring_lifts", &self.spring_lifts)?;
        }
        __state.serialize_field("patch", &self.patch)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SetbackCornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["faces", "rounds", "order", "tol", "convex", "containment", "certified", "spring_lifts", "patch", "net"];
        let mut faces = None;
        let mut rounds = None;
        let mut order = None;
        let mut tol = None;
        let mut convex = None;
        let mut containment = None;
        let mut certified = None;
        let mut spring_lifts = None;
        let mut patch = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct SetbackCornerRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "faces" => ::serde::de::set(&mut faces, "faces", __value)?,
                "rounds" => ::serde::de::set(&mut rounds, "rounds", __value)?,
                "order" => ::serde::de::set(&mut order, "order", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "convex" => ::serde::de::set(&mut convex, "convex", __value)?,
                "containment" => ::serde::de::set(&mut containment, "containment", __value)?,
                "certified" => ::serde::de::set(&mut certified, "certified", __value)?,
                "spring_lifts" => ::serde::de::set(&mut spring_lifts, "spring_lifts", __value)?,
                "patch" => ::serde::de::set(&mut patch, "patch", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(SetbackCornerRecord {
            faces: ::serde::de::required(faces, "faces")?,
            rounds: ::serde::de::required(rounds, "rounds")?,
            order: ::serde::de::required(order, "order")?,
            tol: ::serde::de::required(tol, "tol")?,
            convex: ::serde::de::required(convex, "convex")?,
            containment: ::serde::de::required(containment, "containment")?,
            certified: certified.unwrap_or_default(),
            spring_lifts: spring_lifts.unwrap_or_default(),
            patch: ::serde::de::required(patch, "patch")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["faces", "rounds", "order", "tol", "convex", "containment", "certified", "spring_lifts", "patch", "net"]))
    }
}

/// A piecewise Bezier curve in R^4 (homogeneous), segment s on `[brk[s], brk[s + 1]]`.
#[derive(Debug, Clone, PartialEq)]
pub struct BezierCurveRecord {
    /// The breaks.
    pub brk: Vec<f64>,
    /// The segments' control points, all of one degree.
    pub seg: Vec<Vec<[f64; 4]>>,
}

impl ::serde::Serialize for BezierCurveRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("BezierCurveRecord", 2)?;
        __state.serialize_field("brk", &self.brk)?;
        __state.serialize_field("seg", &self.seg)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for BezierCurveRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["brk", "seg"];
        let mut brk = None;
        let mut seg = None;
        for __entry in ::serde::de::fields(__content, "struct BezierCurveRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "brk" => ::serde::de::set(&mut brk, "brk", __value)?,
                "seg" => ::serde::de::set(&mut seg, "seg", __value)?,
                _ => {}
            }
        }
        Ok(BezierCurveRecord {
            brk: ::serde::de::required(brk, "brk")?,
            seg: ::serde::de::required(seg, "seg")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["brk", "seg"]))
    }
}

/// A side of a Mixed face and its ribbon, as the Coons rule reads it.
#[derive(Debug, Clone, PartialEq)]
pub struct MixedSideRecord {
    /// The side.
    pub c: BezierCurveRecord,
    /// Its transversal direction field.
    pub dir: BezierCurveRecord,
    /// Whether the field is the one shared along X-V.
    pub shared: bool,
    /// alpha, beta, gamma at its ends.
    pub val: [[f64; 3]; 2],
    /// Their derivatives.
    pub der: [[f64; 3]; 2],
    /// The field at its ends.
    pub dir_val: [[f64; 4]; 2],
    /// The field's derivative at its ends.
    pub dir_der: [[f64; 4]; 2],
    /// The derivative's part per unit of the inflection's rate at its ends.
    pub dir_k: [[f64; 4]; 2],
    /// The cross field in the side's tangent's place.
    pub t: BezierCurveRecord,
    /// Whether it has one.
    pub has_t: bool,
}

impl ::serde::Serialize for MixedSideRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("MixedSideRecord", 10)?;
        __state.serialize_field("c", &self.c)?;
        __state.serialize_field("dir", &self.dir)?;
        __state.serialize_field("shared", &self.shared)?;
        __state.serialize_field("val", &self.val)?;
        __state.serialize_field("der", &self.der)?;
        __state.serialize_field("dir_val", &self.dir_val)?;
        __state.serialize_field("dir_der", &self.dir_der)?;
        __state.serialize_field("dir_k", &self.dir_k)?;
        __state.serialize_field("t", &self.t)?;
        __state.serialize_field("has_t", &self.has_t)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for MixedSideRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["c", "dir", "shared", "val", "der", "dir_val", "dir_der", "dir_k", "t", "has_t"];
        let mut c = None;
        let mut dir = None;
        let mut shared = None;
        let mut val = None;
        let mut der = None;
        let mut dir_val = None;
        let mut dir_der = None;
        let mut dir_k = None;
        let mut t = None;
        let mut has_t = None;
        for __entry in ::serde::de::fields(__content, "struct MixedSideRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "c" => ::serde::de::set(&mut c, "c", __value)?,
                "dir" => ::serde::de::set(&mut dir, "dir", __value)?,
                "shared" => ::serde::de::set(&mut shared, "shared", __value)?,
                "val" => ::serde::de::set(&mut val, "val", __value)?,
                "der" => ::serde::de::set(&mut der, "der", __value)?,
                "dir_val" => ::serde::de::set(&mut dir_val, "dir_val", __value)?,
                "dir_der" => ::serde::de::set(&mut dir_der, "dir_der", __value)?,
                "dir_k" => ::serde::de::set(&mut dir_k, "dir_k", __value)?,
                "t" => ::serde::de::set(&mut t, "t", __value)?,
                "has_t" => ::serde::de::set(&mut has_t, "has_t", __value)?,
                _ => {}
            }
        }
        Ok(MixedSideRecord {
            c: ::serde::de::required(c, "c")?,
            dir: ::serde::de::required(dir, "dir")?,
            shared: ::serde::de::required(shared, "shared")?,
            val: ::serde::de::required(val, "val")?,
            der: ::serde::de::required(der, "der")?,
            dir_val: ::serde::de::required(dir_val, "dir_val")?,
            dir_der: ::serde::de::required(dir_der, "dir_der")?,
            dir_k: ::serde::de::required(dir_k, "dir_k")?,
            t: ::serde::de::required(t, "t")?,
            has_t: ::serde::de::required(has_t, "has_t")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["c", "dir", "shared", "val", "der", "dir_val", "dir_der", "dir_k", "t", "has_t"]))
    }
}

/// A Mixed corner's face (#2488): its rule (the Coons patch of its four sides, the chamfer's
/// for chamfers, turned or not), its supports (the two trimmed blends and T), its trimline's
/// blend, side and uv, its conic's side, the construction's tolerance and its net.
#[derive(Debug, Clone, PartialEq)]
pub struct MixedCornerRecord {
    /// The two blends B1, B2.
    pub blends: [SupportRecord; 2],
    /// T.
    pub common: SupportRecord,
    /// The four sides c0, c1, d0, d1.
    pub sides: Vec<MixedSideRecord>,
    /// Whether the rule is the chamfer's Coons patch (bilinear unless two sides lie in a
    /// plane wall).
    pub bilinear: bool,
    /// Whether the patch is turned.
    pub transposed: bool,
    /// The trimline's blend (0 or 1).
    pub blend: u32,
    /// The trimline's side.
    pub trim_side: u32,
    /// The trimline's uv on its blend.
    pub trim_uv: BezierCurveRecord,
    /// The conic's side.
    pub conic_side: u32,
    /// The construction's tolerance.
    pub tol: f64,
    /// The net.
    pub net: NurbsSurfaceRecord,
}

impl ::serde::Serialize for MixedCornerRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("MixedCornerRecord", 11)?;
        __state.serialize_field("blends", &self.blends)?;
        __state.serialize_field("common", &self.common)?;
        __state.serialize_field("sides", &self.sides)?;
        __state.serialize_field("bilinear", &self.bilinear)?;
        __state.serialize_field("transposed", &self.transposed)?;
        __state.serialize_field("blend", &self.blend)?;
        __state.serialize_field("trim_side", &self.trim_side)?;
        __state.serialize_field("trim_uv", &self.trim_uv)?;
        __state.serialize_field("conic_side", &self.conic_side)?;
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for MixedCornerRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["blends", "common", "sides", "bilinear", "transposed", "blend", "trim_side", "trim_uv", "conic_side", "tol", "net"];
        let mut blends = None;
        let mut common = None;
        let mut sides = None;
        let mut bilinear = None;
        let mut transposed = None;
        let mut blend = None;
        let mut trim_side = None;
        let mut trim_uv = None;
        let mut conic_side = None;
        let mut tol = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct MixedCornerRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "blends" => ::serde::de::set(&mut blends, "blends", __value)?,
                "common" => ::serde::de::set(&mut common, "common", __value)?,
                "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                "bilinear" => ::serde::de::set(&mut bilinear, "bilinear", __value)?,
                "transposed" => ::serde::de::set(&mut transposed, "transposed", __value)?,
                "blend" => ::serde::de::set(&mut blend, "blend", __value)?,
                "trim_side" => ::serde::de::set(&mut trim_side, "trim_side", __value)?,
                "trim_uv" => ::serde::de::set(&mut trim_uv, "trim_uv", __value)?,
                "conic_side" => ::serde::de::set(&mut conic_side, "conic_side", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(MixedCornerRecord {
            blends: ::serde::de::required(blends, "blends")?,
            common: ::serde::de::required(common, "common")?,
            sides: ::serde::de::required(sides, "sides")?,
            bilinear: ::serde::de::required(bilinear, "bilinear")?,
            transposed: ::serde::de::required(transposed, "transposed")?,
            blend: ::serde::de::required(blend, "blend")?,
            trim_side: ::serde::de::required(trim_side, "trim_side")?,
            trim_uv: ::serde::de::required(trim_uv, "trim_uv")?,
            conic_side: ::serde::de::required(conic_side, "conic_side")?,
            tol: ::serde::de::required(tol, "tol")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["blends", "common", "sides", "bilinear", "transposed", "blend", "trim_side", "trim_uv", "conic_side", "tol", "net"]))
    }
}

impl BezierCurveRecord {
    fn validate(&self, field: &'static str) -> Result<(), RecordError> {
        // (an empty curve is a field the rule does not read)
        if !(self.brk.is_empty() && self.seg.is_empty()) && self.brk.len() != self.seg.len() + 1 {
            return Err(refuse(field, "a curve has one break more than segments"));
        }
        let degree = self.seg.first().map_or(0, Vec::len);
        if self.seg.first().is_some_and(Vec::is_empty) {
            return Err(refuse(field, "a curve's segments have control points"));
        }
        if self.seg.iter().any(|s| s.len() != degree)
            || !all_finite(&self.brk)
            || self.seg.iter().flatten().any(|q| !all_finite(q))
        {
            return Err(refuse(
                field,
                "a curve's segments are of one degree and finite",
            ));
        }
        Ok(())
    }

    /// [`BezierCurveRecord::validate`], and a curve the rule reads: one segment or more
    /// (an empty curve is refused where the rule reads the field), its breaks strictly
    /// increasing from 0 to 1, no two closer than the rounding the algebra's union of breaks
    /// merges (`algebra::breaks_merge`). The kernel makes every Mixed side and trim curve on
    /// `[0, 1]` (the rule reads the sides' ends at 0 and 1), and its algebra refines two curves
    /// to the union of their breaks, so a curve over another range, or with breaks out of
    /// order, would leave the two with different segment counts.
    fn validate_read(&self, field: &'static str) -> Result<(), RecordError> {
        self.validate(field)?;
        if self.seg.is_empty() {
            return Err(refuse(field, "a curve the rule reads has a segment"));
        }
        if !self.brk.windows(2).all(|w| matches!(w, [a, b] if a < b)) {
            return Err(refuse(field, "a curve's breaks strictly increase"));
        }
        if self
            .brk
            .windows(2)
            .any(|w| matches!(w, [a, b] if crate::blend::blend_corner::mixed::algebra::breaks_merge(*a, *b)))
        {
            return Err(refuse(
                field,
                "a curve's breaks lie farther apart than the rounding its algebra merges",
            ));
        }
        if self.brk.first() != Some(&0.0) || self.brk.last() != Some(&1.0) {
            return Err(refuse(field, "a curve the rule reads runs from 0 to 1"));
        }
        Ok(())
    }
}

/// Whether two of the sorted `breaks` lie within the rounding the Mixed algebra's union
/// merges (`algebra::breaks_merge`) but are not one break to its refinement
/// (`algebra::breaks_coincide`).
///
/// The check is conservative: it may refuse a record the algebra would combine soundly, in
/// two cases. It pools the trim curve's breaks, though the rule only evaluates that curve and
/// never combines it with another; and it tests every pair within merging distance, though
/// `union` compares a break only with the last break it kept (with `x`, `y` coinciding,
/// `y`, `z` merging and `x`, `z` not merging, `union` drops `y`, keeps `z`, and never
/// compares `y` with `z`). Both need two breaks that merge but do not coincide: on `[0, 1]`
/// their gap `y - x` exceeds `1e-14·(1 + |y|) >= 1e-14` and is at most
/// `1e-13·(1 + |y|) <= 2e-13`. So only a record holding two breaks `1e-14` to `2e-13` apart
/// can be over-refused; the records the kernel writes for its own Mixed faces pass (the
/// round-trip tests rebuild each of them).
fn mixed_breaks_split(breaks: &[f64]) -> bool {
    use crate::blend::blend_corner::mixed::algebra::{breaks_coincide, breaks_merge};
    breaks.iter().enumerate().any(|(i, &x)| {
        breaks
            .iter()
            .skip(i + 1)
            .take_while(|&&y| breaks_merge(x, y))
            .any(|&y| y != x && !breaks_coincide(x, y))
    })
}

/// A support or net of a corner's: a NURBS form (corners' faces are not blends here).
fn corner_surface(s: &SupportRecord, field: &'static str) -> Result<(), RecordError> {
    match s {
        SupportRecord::Nurbs {
            form,
            revolution,
            plane,
            ..
        } => validate_support_form(form, revolution.as_ref(), plane.as_ref(), field),
        SupportRecord::Blend(_) => Err(refuse(field, "a corner's face is a NURBS form")),
    }
}

impl CornerRecord {
    /// The structural check: every curve and surface as their own checks, its numbers
    /// finite, a positive radius and tolerance, a torus label on a Swept turn's net, a
    /// bounded End.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        match self {
            Self::Swept(r) => {
                corner_surface(&r.common, "common")?;
                corner_surface(&r.net, "net")?;
                if !matches!(
                    r.net,
                    SupportRecord::Nurbs {
                        kind: SupportKindRecord::Torus,
                        ..
                    }
                ) {
                    return Err(refuse("net", "a swept turn's net is a torus"));
                }
                let [c0, c1] = r.centres;
                if !points_finite(&[r.axis_point, r.axis, c0, c1])
                    || !all_finite(&[r.radius, r.tol])
                {
                    return Err(refuse("swept", "a swept turn's numbers are finite"));
                }
                if !(r.radius > 0.0 && r.tol > 0.0) {
                    return Err(refuse(
                        "radius",
                        "a swept turn's radius and tolerance are positive",
                    ));
                }
                Ok(())
            }
            Self::End(r) => {
                corner_surface(&r.support, "support")?;
                corner_surface(&r.net, "net")?;
                if r.boundary.is_empty() {
                    return Err(refuse("boundary", "an end's patch is bounded"));
                }
                for c in &r.boundary {
                    c.validate("boundary")?;
                }
                Ok(())
            }
            Self::Setback(r) => {
                let n = r.rounds.len();
                if n < 3 || r.faces.len() != n {
                    return Err(refuse(
                        "rounds",
                        "a setback's fill has a round per face, three or more",
                    ));
                }
                if !r.spring_lifts.is_empty()
                    && (r.spring_lifts.len() != n
                        || r.spring_lifts.iter().zip(&r.faces).any(|(&lift, face)| {
                            !lift.is_finite()
                                || (lift != 0.0
                                    && face
                                        .quadric
                                        .is_none_or(|q| q.kind != QuadricKindRecord::Cylinder))
                        }))
                {
                    return Err(refuse(
                        "spring_lifts",
                        "a setback needs one finite spring lift per face, zero off cylinders",
                    ));
                }
                for round in &r.rounds {
                    match &round.surface {
                        SupportRecord::Nurbs {
                            form,
                            revolution,
                            plane,
                            ..
                        } => validate_support_form(
                            form,
                            revolution.as_ref(),
                            plane.as_ref(),
                            "rounds",
                        )?,
                        SupportRecord::Blend(b) => b.validate()?,
                    }
                    if !round.end.is_finite() {
                        return Err(refuse("rounds", "a round's end is finite"));
                    }
                }
                for f in &r.faces {
                    if !points_finite(&[f.point, f.normal]) {
                        return Err(refuse("faces", "a face's plane is finite"));
                    }
                    if let Some(q) = &f.quadric {
                        let radius_ok = match q.kind {
                            QuadricKindRecord::Cone => q.radius >= 0.0 && q.slope > 0.0,
                            QuadricKindRecord::Cylinder | QuadricKindRecord::Sphere => {
                                q.radius > 0.0 && q.slope == 0.0
                            }
                        };
                        let valid = points_finite(&[q.axis])
                            && q.radius.is_finite()
                            && q.slope.is_finite()
                            && radius_ok
                            && (q.side == 1.0 || q.side == -1.0);
                        if !valid {
                            return Err(refuse(
                                "faces",
                                "a curved face is a cylinder or sphere of positive radius or a cone opening along its axis, with a side of +1 or -1",
                            ));
                        }
                    }
                }
                if !(r.order == 1 || r.order == 2) {
                    return Err(refuse("order", "a setback's fill is G1 or G2"));
                }
                if !(r.tol.is_finite() && r.tol > 0.0 && r.containment.is_finite()) {
                    return Err(refuse(
                        "tol",
                        "a setback's tolerance is finite and positive",
                    ));
                }
                if (r.patch as usize) >= 2 * n {
                    return Err(refuse(
                        "patch",
                        "a setback's fill has two patches per round",
                    ));
                }
                r.net.validate("net")
            }
            Self::Mixed(r) => {
                for b in &r.blends {
                    match b {
                        SupportRecord::Nurbs {
                            form,
                            revolution,
                            plane,
                            ..
                        } => validate_support_form(
                            form,
                            revolution.as_ref(),
                            plane.as_ref(),
                            "blends",
                        )?,
                        SupportRecord::Blend(b) => b.validate()?,
                    }
                }
                corner_surface(&r.common, "common")?;
                if r.sides.len() != 4 || r.blend > 1 || r.trim_side > 3 || r.conic_side > 3 {
                    return Err(refuse("sides", "a mixed face has four sides on two blends"));
                }
                // the rule reads every side, and the Coons rule (not the chamfer's) its
                // field and, where it has one, its cross field too
                for side in &r.sides {
                    side.c.validate_read("sides")?;
                    if r.bilinear {
                        side.dir.validate("sides")?;
                    } else {
                        side.dir.validate_read("sides")?;
                    }
                    if side.has_t && !r.bilinear {
                        side.t.validate_read("sides")?;
                    } else {
                        side.t.validate("sides")?;
                    }
                    let numbers = side.val.iter().chain(&side.der).flatten();
                    let fields = side
                        .dir_val
                        .iter()
                        .chain(&side.dir_der)
                        .chain(&side.dir_k)
                        .flatten();
                    if !numbers.chain(fields).all(|x| x.is_finite()) {
                        return Err(refuse("sides", "a side's numbers are finite"));
                    }
                }
                r.trim_uv.validate_read("trim_uv")?;
                // the algebra refines the curves it combines to the union of their breaks:
                // two breaks of different curves the union merges must be one break to the
                // refinement too, or the two curves keep different segment counts
                let mut breaks: Vec<f64> = r.trim_uv.brk.clone();
                for side in &r.sides {
                    breaks.extend_from_slice(&side.c.brk);
                    if !r.bilinear {
                        breaks.extend_from_slice(&side.dir.brk);
                        if side.has_t {
                            breaks.extend_from_slice(&side.t.brk);
                        }
                    }
                }
                breaks.sort_by(f64::total_cmp);
                if mixed_breaks_split(&breaks) {
                    return Err(refuse(
                        "sides",
                        "breaks of two curves the algebra merges are one break to its refinement",
                    ));
                }
                if !(r.tol.is_finite() && r.tol > 0.0) {
                    return Err(refuse(
                        "tol",
                        "a mixed face's tolerance is finite and positive",
                    ));
                }
                r.net.validate("net")
            }
            Self::TightCorner(r) => {
                corner_surface(&r.base, "base")?;
                corner_surface(&r.cylinder, "cylinder")?;
                corner_surface(&r.walls[0], "walls")?;
                corner_surface(&r.walls[1], "walls")?;
                let [n0, n1] = r.wall_normals;
                if !points_finite(&[r.axis_origin, r.base_normal, n0, n1])
                    || !all_finite(&[r.corner_radius, r.round_radius, r.tol])
                {
                    return Err(refuse(
                        "tight_corner",
                        "a tight corner's numbers are finite",
                    ));
                }
                if !(r.corner_radius > 0.0 && r.round_radius >= r.corner_radius && r.tol > 0.0) {
                    return Err(refuse(
                        "radius",
                        "a tight corner requires 0 < corner_radius <= round_radius and positive tol",
                    ));
                }
                r.net.validate("net")
            }
        }
    }
}

/// A drafted face's surface (`offset::draft`): the face's surface before the draft, the
/// sense of its outer faceuse and the draft, its net the drafted plane or cone.
#[derive(Debug, Clone, PartialEq)]
pub struct DraftRecord {
    /// The face's surface before the draft: its label and NURBS form.
    pub source: SupportRecord,
    /// Whether the face's outer faceuse runs with the surface's normal.
    pub outward: bool,
    /// The neutral plane's origin.
    pub neutral_origin: [f64; 3],
    /// The neutral plane's unit normal.
    pub neutral_normal: [f64; 3],
    /// The unit pull.
    pub pull: [f64; 3],
    /// The draft angle, radians.
    pub angle: f64,
    /// The net, the drafted plane or cone: its label and NURBS form.
    pub net: SupportRecord,
}

impl ::serde::Serialize for DraftRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("DraftRecord", 7)?;
        __state.serialize_field("source", &self.source)?;
        __state.serialize_field("outward", &self.outward)?;
        __state.serialize_field("neutral_origin", &self.neutral_origin)?;
        __state.serialize_field("neutral_normal", &self.neutral_normal)?;
        __state.serialize_field("pull", &self.pull)?;
        __state.serialize_field("angle", &self.angle)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for DraftRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["source", "outward", "neutral_origin", "neutral_normal", "pull", "angle", "net"];
        let mut source = None;
        let mut outward = None;
        let mut neutral_origin = None;
        let mut neutral_normal = None;
        let mut pull = None;
        let mut angle = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct DraftRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "source" => ::serde::de::set(&mut source, "source", __value)?,
                "outward" => ::serde::de::set(&mut outward, "outward", __value)?,
                "neutral_origin" => ::serde::de::set(&mut neutral_origin, "neutral_origin", __value)?,
                "neutral_normal" => ::serde::de::set(&mut neutral_normal, "neutral_normal", __value)?,
                "pull" => ::serde::de::set(&mut pull, "pull", __value)?,
                "angle" => ::serde::de::set(&mut angle, "angle", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(DraftRecord {
            source: ::serde::de::required(source, "source")?,
            outward: ::serde::de::required(outward, "outward")?,
            neutral_origin: ::serde::de::required(neutral_origin, "neutral_origin")?,
            neutral_normal: ::serde::de::required(neutral_normal, "neutral_normal")?,
            pull: ::serde::de::required(pull, "pull")?,
            angle: ::serde::de::required(angle, "angle")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["source", "outward", "neutral_origin", "neutral_normal", "pull", "angle", "net"]))
    }
}

impl DraftRecord {
    /// The structural check: the two surfaces NURBS forms with a plane, cylinder or cone
    /// label (the net a plane or a cone), every number finite.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        corner_surface(&self.source, "source")?;
        corner_surface(&self.net, "net")?;
        let kind = |s: &SupportRecord| match s {
            SupportRecord::Nurbs { kind, .. } => Some(*kind),
            SupportRecord::Blend(_) => None,
        };
        let (Some(source), Some(net)) = (kind(&self.source), kind(&self.net)) else {
            return Err(refuse("source", "a draft's surfaces are NURBS forms"));
        };
        let drafted = matches!(
            (source, net),
            (SupportKindRecord::Plane, SupportKindRecord::Plane)
                | (
                    SupportKindRecord::Cylinder | SupportKindRecord::Cone,
                    SupportKindRecord::Cone
                )
        );
        if !drafted {
            return Err(refuse(
                "net",
                "a drafted plane is a plane, a drafted cone a cone",
            ));
        }
        if !points_finite(&[self.neutral_origin, self.neutral_normal, self.pull])
            || !self.angle.is_finite()
        {
            return Err(refuse("draft", "a draft's numbers are finite"));
        }
        Ok(())
    }
}

/// One station of a multi-section blend's cross-section (`sweep::section_blend`): its point
/// and how the blend leaves it.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionFrameRecord {
    /// The point.
    pub p: [f64; 3],
    /// The direction the blend leaves in.
    pub leave: [f64; 3],
    /// The curvature vector along `leave`.
    pub bend: [f64; 3],
    /// The arc-length derivative of `bend` along `leave`.
    pub bend_change: [f64; 3],
}

impl ::serde::Serialize for SectionFrameRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SectionFrameRecord", 4)?;
        __state.serialize_field("p", &self.p)?;
        __state.serialize_field("leave", &self.leave)?;
        __state.serialize_field("bend", &self.bend)?;
        __state.serialize_field("bend_change", &self.bend_change)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SectionFrameRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["p", "leave", "bend", "bend_change"];
        let mut p = None;
        let mut leave = None;
        let mut bend = None;
        let mut bend_change = None;
        for __entry in ::serde::de::fields(__content, "struct SectionFrameRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "p" => ::serde::de::set(&mut p, "p", __value)?,
                "leave" => ::serde::de::set(&mut leave, "leave", __value)?,
                "bend" => ::serde::de::set(&mut bend, "bend", __value)?,
                "bend_change" => ::serde::de::set(&mut bend_change, "bend_change", __value)?,
                _ => {}
            }
        }
        Ok(SectionFrameRecord {
            p: ::serde::de::required(p, "p")?,
            leave: ::serde::de::required(leave, "leave")?,
            bend: ::serde::de::required(bend, "bend")?,
            bend_change: ::serde::de::required(bend_change, "bend_change")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["p", "leave", "bend", "bend_change"]))
    }
}

/// The continuity a multi-section blend holds at an end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EndOrderRecord {
    /// Position.
    G0,
    /// And tangent direction.
    G1,
    /// And curvature.
    G2,
    /// And change of curvature.
    G3,
}

impl ::serde::Serialize for EndOrderRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            EndOrderRecord::G0 => __serializer.serialize_unit_variant("EndOrderRecord", 0, "G0"),
            EndOrderRecord::G1 => __serializer.serialize_unit_variant("EndOrderRecord", 1, "G1"),
            EndOrderRecord::G2 => __serializer.serialize_unit_variant("EndOrderRecord", 2, "G2"),
            EndOrderRecord::G3 => __serializer.serialize_unit_variant("EndOrderRecord", 3, "G3"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for EndOrderRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["G0", "G1", "G2", "G3"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "G0" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(EndOrderRecord::G0)
            }
            "G1" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(EndOrderRecord::G1)
            }
            "G2" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(EndOrderRecord::G2)
            }
            "G3" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(EndOrderRecord::G3)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A motion a net took (`Transform`'s arguments): the placement's origin and axes as
/// stored, and the scale applied first.
#[derive(Debug, Clone, PartialEq)]
pub struct MotionRecord {
    /// The placement's origin.
    pub origin: [f64; 3],
    /// The placement's x axis.
    pub x_axis: [f64; 3],
    /// The placement's y axis.
    pub y_axis: [f64; 3],
    /// The scale, when given.
    pub scale: Option<[f64; 3]>,
}

impl ::serde::Serialize for MotionRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("MotionRecord", 4)?;
        __state.serialize_field("origin", &self.origin)?;
        __state.serialize_field("x_axis", &self.x_axis)?;
        __state.serialize_field("y_axis", &self.y_axis)?;
        __state.serialize_field("scale", &self.scale)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for MotionRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["origin", "x_axis", "y_axis", "scale"];
        let mut origin = None;
        let mut x_axis = None;
        let mut y_axis = None;
        let mut scale = None;
        for __entry in ::serde::de::fields(__content, "struct MotionRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                "x_axis" => ::serde::de::set(&mut x_axis, "x_axis", __value)?,
                "y_axis" => ::serde::de::set(&mut y_axis, "y_axis", __value)?,
                "scale" => ::serde::de::set(&mut scale, "scale", __value)?,
                _ => {}
            }
        }
        Ok(MotionRecord {
            origin: ::serde::de::required(origin, "origin")?,
            x_axis: ::serde::de::required(x_axis, "x_axis")?,
            y_axis: ::serde::de::required(y_axis, "y_axis")?,
            scale: ::serde::de::required(scale, "scale")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["origin", "x_axis", "y_axis", "scale"]))
    }
}

/// A multi-section blend's surface (`sweep::section_blend`, #3140): its cross-sections, end
/// orders and crowns, the motions its net took since it was made, and the net.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionBlendRecord {
    /// The cross-sections in order, each its stations.
    pub sections: Vec<Vec<SectionFrameRecord>>,
    /// The continuity at the first and the last section.
    pub orders: [EndOrderRecord; 2],
    /// The crowns at the first and the last section.
    pub crown: [f64; 2],
    /// The motions, in order.
    pub motions: Vec<MotionRecord>,
    /// The net.
    pub net: NurbsSurfaceRecord,
}

impl ::serde::Serialize for SectionBlendRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SectionBlendRecord", 5)?;
        __state.serialize_field("sections", &self.sections)?;
        __state.serialize_field("orders", &self.orders)?;
        __state.serialize_field("crown", &self.crown)?;
        __state.serialize_field("motions", &self.motions)?;
        __state.serialize_field("net", &self.net)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SectionBlendRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["sections", "orders", "crown", "motions", "net"];
        let mut sections = None;
        let mut orders = None;
        let mut crown = None;
        let mut motions = None;
        let mut net = None;
        for __entry in ::serde::de::fields(__content, "struct SectionBlendRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "sections" => ::serde::de::set(&mut sections, "sections", __value)?,
                "orders" => ::serde::de::set(&mut orders, "orders", __value)?,
                "crown" => ::serde::de::set(&mut crown, "crown", __value)?,
                "motions" => ::serde::de::set(&mut motions, "motions", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                _ => {}
            }
        }
        Ok(SectionBlendRecord {
            sections: ::serde::de::required(sections, "sections")?,
            orders: ::serde::de::required(orders, "orders")?,
            crown: ::serde::de::required(crown, "crown")?,
            motions: ::serde::de::required(motions, "motions")?,
            net: ::serde::de::required(net, "net")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["sections", "orders", "crown", "motions", "net"]))
    }
}

impl SectionBlendRecord {
    /// The structural check: the net a NURBS form, every number finite. What the blend
    /// itself refuses (counts, crowns, coincident sections) its rebuild refuses.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.net.validate("net")?;
        let frames_finite = self
            .sections
            .iter()
            .flatten()
            .all(|f| points_finite(&[f.p, f.leave, f.bend, f.bend_change]));
        if !frames_finite {
            return Err(refuse("sections", "a section's numbers are finite"));
        }
        if !all_finite(&self.crown) {
            return Err(refuse("crown", "a crown is finite"));
        }
        let motions_finite = self.motions.iter().all(|m| {
            points_finite(&[m.origin, m.x_axis, m.y_axis]) && m.scale.is_none_or(|s| all_finite(&s))
        });
        if !motions_finite {
            return Err(refuse("motions", "a motion's numbers are finite"));
        }
        Ok(())
    }
}

/// How a weld bead's span ends (`blend::weld_bead::BeadEnd`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeadEndRecord {
    /// Cut off square to the joint, in the station's plane.
    Square,
    /// A 45-degree ramp down to the end's point on the joint.
    Taper,
    /// Rounded within one bead reach.
    Round,
}

impl ::serde::Serialize for BeadEndRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            BeadEndRecord::Square => __serializer.serialize_unit_variant("BeadEndRecord", 0, "Square"),
            BeadEndRecord::Taper => __serializer.serialize_unit_variant("BeadEndRecord", 1, "Taper"),
            BeadEndRecord::Round => __serializer.serialize_unit_variant("BeadEndRecord", 2, "Round"),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for BeadEndRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["Square", "Taper", "Round"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "Square" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(BeadEndRecord::Square)
            }
            "Taper" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(BeadEndRecord::Taper)
            }
            "Round" => {
                ::serde::de::unit_variant(__payload)?;
                Ok(BeadEndRecord::Round)
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// A shaped end's leg law (`blend::foot_blend::FootRamp`): the face's piece is the end's zone,
/// from `full` (the whole section) to `tip` (the root alone), the legs and the sagitta the
/// weld's times the shape's share between.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FootRampRecord {
    /// Where the whole section stands, the leader's parameter.
    pub full: f64,
    /// Where the bead ends in a point on the root, the leader's parameter.
    pub tip: f64,
    /// The shape: `Taper` or `Round`.
    pub end: BeadEndRecord,
}

impl ::serde::Serialize for FootRampRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FootRampRecord", 3)?;
        __state.serialize_field("full", &self.full)?;
        __state.serialize_field("tip", &self.tip)?;
        __state.serialize_field("end", &self.end)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FootRampRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["full", "tip", "end"];
        let mut full = None;
        let mut tip = None;
        let mut end = None;
        for __entry in ::serde::de::fields(__content, "struct FootRampRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "full" => ::serde::de::set(&mut full, "full", __value)?,
                "tip" => ::serde::de::set(&mut tip, "tip", __value)?,
                "end" => ::serde::de::set(&mut end, "end", __value)?,
                _ => {}
            }
        }
        Ok(FootRampRecord {
            full: ::serde::de::required(full, "full")?,
            tip: ::serde::de::required(tip, "tip")?,
            end: ::serde::de::required(end, "end")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["full", "tip", "end"]))
    }
}

/// A foot blend's section face (`blend::foot_blend`, a weld bead's, #15129): its definition
/// (the supports and the face's side on each, the leader and the face's piece of it, the legs,
/// the sagitta (and the second half's, for a face of two halves), the weld's spans and end
/// shapes, the face's leg law at a shaped end, the fit
/// tolerance and the motions its net took) and its net. A kind of its own, so no reader that
/// predates it can read a bead as another kind. A face of two halves is fields added to it
/// (`second_half`, `half`): a reader older than the halves ignores them and reads a half's face
/// as one arc over the whole chord at that half's sagitta. Recertifying a curved half's net
/// against that arc refuses it; a flat half between two planes is not refused, since the whole
/// chord lies in the same plane and the plane's check does not compare the half's extent with
/// the chord's. Such a reader keeps that face with a whole-chord definition.
#[derive(Debug, Clone, PartialEq)]
pub struct FootBlendRecord {
    /// The supports S1, S2, by value (faces: NURBS forms with their kinds).
    pub supports: [SupportRecord; 2],
    /// Each face's side, `+1` or `-1`: the face leaves the root along `side (n x e')`, `n` the
    /// support's own normal there and `e'` the leader's tangent.
    pub sides: [f64; 2],
    /// The leader: the joint edge's curve as its B-spline form.
    pub leader: NurbsCurveRecord,
    /// The face's piece of the leader's parameter, `a < b`.
    pub interval: [f64; 2],
    /// The legs on S1 and S2, straight from the root to the toe.
    pub legs: [f64; 2],
    /// The arc's height over the chord: `> 0` convex, `< 0` concave, 0 the chord. For a face of
    /// two halves (`second_half` present), the first half's over its half-chord.
    pub sagitta: f64,
    /// The second half's height over its half-chord, where the face is two halves meeting on
    /// the chord's middle ([`crate::surface::procedural_blend::bead::BeadFace::Halves`]`([sagitta,
    /// second_half])`); absent (and not written) for one arc, so such a record reads and writes
    /// as it did before the halves.
    pub second_half: Option<f64>,
    /// Which half of a face of two halves this face is (each half is a face of its own, the
    /// ridge between them an edge): 0 from foot 1 (S1's toe) to the chord's middle, 1 from the
    /// middle to foot 2. Present exactly where `second_half` is; absent for one arc's face.
    pub half: Option<u8>,
    /// The weld's spans along the leader, as its parameters, ascending and not overlapping
    /// ([`crate::surface::procedural_blend::bead::BeadSpan::along`] joins two that touch); the face's
    /// piece lies in one of them.
    pub spans: Vec<[f64; 2]>,
    /// The end shape at each span's start and end.
    pub ends: [BeadEndRecord; 2],
    /// The face's leg law, where its piece is a shaped end's zone; absent elsewhere.
    pub ramp: Option<FootRampRecord>,
    /// The fit tolerance the net was made to (checked at samples, not proved).
    pub tol: f64,
    /// The motions, in order.
    pub motions: Vec<MotionRecord>,
    /// The net: a B-spline surface, or the NURBS form of the plane that carries the face
    /// (`net_kind`).
    pub net: NurbsSurfaceRecord,
    /// The net's kind, a label beside its form: [`SupportKindRecord::Free`], a B-spline
    /// surface, or [`SupportKindRecord::Plane`], the plane a copy of a flat bead's face is
    /// (the definition's net is proved to lie in it). Absent (and not written) for a
    /// B-spline net, so such a record reads and writes as it did before the kind.
    pub net_kind: SupportKindRecord,
}

impl ::serde::Serialize for FootBlendRecord {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("FootBlendRecord", 11 + usize::from(!Option::is_none(&self.second_half)) + usize::from(!Option::is_none(&self.half)) + usize::from(!Option::is_none(&self.ramp)) + usize::from(!SupportKindRecord::is_free(&self.net_kind)))?;
        __state.serialize_field("supports", &self.supports)?;
        __state.serialize_field("sides", &self.sides)?;
        __state.serialize_field("leader", &self.leader)?;
        __state.serialize_field("interval", &self.interval)?;
        __state.serialize_field("legs", &self.legs)?;
        __state.serialize_field("sagitta", &self.sagitta)?;
        if !Option::is_none(&self.second_half) {
            __state.serialize_field("second_half", &self.second_half)?;
        }
        if !Option::is_none(&self.half) {
            __state.serialize_field("half", &self.half)?;
        }
        __state.serialize_field("spans", &self.spans)?;
        __state.serialize_field("ends", &self.ends)?;
        if !Option::is_none(&self.ramp) {
            __state.serialize_field("ramp", &self.ramp)?;
        }
        __state.serialize_field("tol", &self.tol)?;
        __state.serialize_field("motions", &self.motions)?;
        __state.serialize_field("net", &self.net)?;
        if !SupportKindRecord::is_free(&self.net_kind) {
            __state.serialize_field("net_kind", &self.net_kind)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for FootBlendRecord {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["supports", "sides", "leader", "interval", "legs", "sagitta", "second_half", "half", "spans", "ends", "ramp", "tol", "motions", "net", "net_kind"];
        let mut supports = None;
        let mut sides = None;
        let mut leader = None;
        let mut interval = None;
        let mut legs = None;
        let mut sagitta = None;
        let mut second_half = None;
        let mut half = None;
        let mut spans = None;
        let mut ends = None;
        let mut ramp = None;
        let mut tol = None;
        let mut motions = None;
        let mut net = None;
        let mut net_kind = None;
        for __entry in ::serde::de::fields(__content, "struct FootBlendRecord", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "supports" => ::serde::de::set(&mut supports, "supports", __value)?,
                "sides" => ::serde::de::set(&mut sides, "sides", __value)?,
                "leader" => ::serde::de::set(&mut leader, "leader", __value)?,
                "interval" => ::serde::de::set(&mut interval, "interval", __value)?,
                "legs" => ::serde::de::set(&mut legs, "legs", __value)?,
                "sagitta" => ::serde::de::set(&mut sagitta, "sagitta", __value)?,
                "second_half" => ::serde::de::set(&mut second_half, "second_half", __value)?,
                "half" => ::serde::de::set(&mut half, "half", __value)?,
                "spans" => ::serde::de::set(&mut spans, "spans", __value)?,
                "ends" => ::serde::de::set(&mut ends, "ends", __value)?,
                "ramp" => ::serde::de::set(&mut ramp, "ramp", __value)?,
                "tol" => ::serde::de::set(&mut tol, "tol", __value)?,
                "motions" => ::serde::de::set(&mut motions, "motions", __value)?,
                "net" => ::serde::de::set(&mut net, "net", __value)?,
                "net_kind" => ::serde::de::set(&mut net_kind, "net_kind", __value)?,
                _ => {}
            }
        }
        Ok(FootBlendRecord {
            supports: ::serde::de::required(supports, "supports")?,
            sides: ::serde::de::required(sides, "sides")?,
            leader: ::serde::de::required(leader, "leader")?,
            interval: ::serde::de::required(interval, "interval")?,
            legs: ::serde::de::required(legs, "legs")?,
            sagitta: ::serde::de::required(sagitta, "sagitta")?,
            second_half: second_half.unwrap_or_default(),
            half: half.unwrap_or_default(),
            spans: ::serde::de::required(spans, "spans")?,
            ends: ::serde::de::required(ends, "ends")?,
            ramp: ramp.unwrap_or_default(),
            tol: ::serde::de::required(tol, "tol")?,
            motions: ::serde::de::required(motions, "motions")?,
            net: ::serde::de::required(net, "net")?,
            net_kind: net_kind.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["supports", "sides", "leader", "interval", "legs", "sagitta", "second_half", "half", "spans", "ends", "ramp", "tol", "motions", "net", "net_kind"]))
    }
}

impl FootBlendRecord {
    /// The structural check: the supports NURBS forms (a foot blend runs on faces), the leader
    /// and the net as their own checks, the net's kind free or a plane, the sides `+1` or `-1`, the legs and the tolerance
    /// finite and positive, the sagitta (and a second half's) finite, a half named (0 or 1)
    /// exactly where there is a second half, the piece and the spans finite, each `a < b`,
    /// the spans ascending and not overlapping (they may touch) and the piece inside one of
    /// them, a leg law's ends the piece's (its tip one of them) and its shape tapered or
    /// rounded, and the motions' numbers finite. The rebuild checks what the numbers mean (the piece on the leader, the feet, the
    /// net against its rebuild).
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        for support in &self.supports {
            match support {
                SupportRecord::Nurbs {
                    form,
                    revolution,
                    plane,
                    ..
                } => validate_support_form(form, revolution.as_ref(), plane.as_ref(), "supports")?,
                SupportRecord::Blend(_) => {
                    return Err(refuse("supports", "a foot blend's supports are faces"))
                }
            }
        }
        self.leader.validate("leader")?;
        self.net.validate("net")?;
        if !matches!(
            self.net_kind,
            SupportKindRecord::Free | SupportKindRecord::Plane
        ) {
            return Err(refuse(
                "net_kind",
                "a foot blend's net is a B-spline surface or a plane",
            ));
        }
        if !self.sides.iter().all(|s| *s == 1.0 || *s == -1.0) {
            return Err(refuse("sides", "a side is +1 or -1"));
        }
        if !self.legs.iter().all(|z| z.is_finite() && *z > 0.0) {
            return Err(refuse("legs", "a leg is finite and positive"));
        }
        if !(self.tol.is_finite() && self.tol > 0.0) {
            return Err(refuse("tol", "the tolerance is finite and positive"));
        }
        if !self.sagitta.is_finite() {
            return Err(refuse("sagitta", "the sagitta is finite"));
        }
        if self.second_half.is_some_and(|s| !s.is_finite()) {
            return Err(refuse("second_half", "the second half's sagitta is finite"));
        }
        if self.half.is_some() != self.second_half.is_some() {
            return Err(refuse(
                "half",
                "a face of two halves names its half, and only such a face does",
            ));
        }
        if self.half.is_some_and(|h| h > 1) {
            return Err(refuse("half", "a half is 0 or 1"));
        }
        let piece = |[a, b]: [f64; 2]| a.is_finite() && b.is_finite() && a < b;
        if !piece(self.interval) {
            return Err(refuse("interval", "a piece is finite with a < b"));
        }
        if !self.spans.iter().all(|s| piece(*s))
            || !self
                .spans
                .windows(2)
                .all(|w| matches!(w, [[_, end], [start, _]] if end <= start))
        {
            return Err(refuse(
                "spans",
                "spans are finite, a < b, ascending and not overlapping (they may touch)",
            ));
        }
        let [a, b] = self.interval;
        if !self.spans.iter().any(|[s, t]| *s <= a && b <= *t) {
            return Err(refuse("interval", "the piece lies in one of the spans"));
        }
        if let Some(r) = self.ramp {
            let ends = [r.full.min(r.tip), r.full.max(r.tip)];
            if ends != [a, b] || r.end == BeadEndRecord::Square {
                return Err(refuse(
                    "ramp",
                    "a leg law runs over its face's piece, tapered or rounded",
                ));
            }
        }
        let motions_finite = self.motions.iter().all(|m| {
            points_finite(&[m.origin, m.x_axis, m.y_axis]) && m.scale.is_none_or(|s| all_finite(&s))
        });
        if !motions_finite {
            return Err(refuse("motions", "a motion's numbers are finite"));
        }
        Ok(())
    }
}
