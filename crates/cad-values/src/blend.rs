// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A blend by its definition, as plain data: what a record face's `Surface::Blend` holds.
//! A procedural blend's definition S (docs/definitions-and-certificates.md: its supports,
//! ball, section, leader and seeds, its certified bound ε and the map from the net's parameters to
//! S's), or a round of an exact class's (its supports, ball, section, leader and what its class is
//! read with). The face's `nurbs` is the net B, certified within ε of S (an exact round's net is S,
//! ε = 0), stored once there; a support that is itself a blend is no face, and keeps its whole
//! record, net included.
//!
//! The kernel holds the same records as its values (`surface::procedural_blend::record`), and
//! `solidcore-convert` copies the fields from one to the other; the kernel's rebuild makes the
//! definition exactly and certifies the net again before it is an operand. Nothing here
//! evaluates, measures or compares geometry: the checks are structural ([`BlendDefinition::validate`]).
//!
//! Recursion: [`BlendDefinitionRecord::validate`] walks nested supports at most
//! [`RECORD_MAX_DEPTH`] deep and refuses deeper records before descending.


/// The most definitions a record nests (a round on a round on a round).
pub const RECORD_MAX_DEPTH: u32 = 3;

/// A face's blend definition: a procedural blend's, or a round of an exact class's. The face's
/// `nurbs` is its net.
#[derive(Debug, Clone, PartialEq)]
pub enum BlendDefinition {
    /// A procedural blend: its net within the definition's bound of S.
    Procedural(Box<BlendDefinitionRecord>),
    /// A round of an exact class: its net is S.
    ExactRound(Box<ExactRoundDefinition>),
    /// A certified offset sheet's definition: its net within the definition's bound of
    /// `S + d n` (record version 5).
    Offset(Box<OffsetDefinitionRecord>),
    /// An offset of a procedural blend by its definition, `S + d n_S` (record version 5): its
    /// net within a bound the kernel computes on read.
    BlendOffset(Box<BlendOffsetRecord>),
}

impl ::serde::Serialize for BlendDefinition {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            BlendDefinition::Procedural(__field0) => __serializer.serialize_newtype_variant("BlendDefinition", 0, "procedural", __field0),
            BlendDefinition::ExactRound(__field0) => __serializer.serialize_newtype_variant("BlendDefinition", 1, "exact_round", __field0),
            BlendDefinition::Offset(__field0) => __serializer.serialize_newtype_variant("BlendDefinition", 2, "offset", __field0),
            BlendDefinition::BlendOffset(__field0) => __serializer.serialize_newtype_variant("BlendDefinition", 3, "blend_offset", __field0),
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for BlendDefinition {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["procedural", "exact_round", "offset", "blend_offset"];
        let (__variant, __payload, __end) = ::serde::de::variant(__content)?;
        let __value = (move || match __variant.as_str() {
            "procedural" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(BlendDefinition::Procedural(::serde::Deserialize::from_content(__content)?))
            }
            "exact_round" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(BlendDefinition::ExactRound(::serde::Deserialize::from_content(__content)?))
            }
            "offset" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(BlendDefinition::Offset(::serde::Deserialize::from_content(__content)?))
            }
            "blend_offset" => {
                let __content = ::serde::de::payload(__payload, "newtype variant")?;
                Ok(BlendDefinition::BlendOffset(::serde::Deserialize::from_content(__content)?))
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        let __value = __value?;
        __end?;
        Ok(__value)
    }
}

/// The definition a certified offset sheet keeps: `O = S + d n` of its base `S` (`n` the base's
/// NURB normal `S_u x S_v / |S_u x S_v|`), the bound `bound` its net is certified within, and the
/// map from the net's parameters to the base's. The face's `nurbs` is the net.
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
    /// The structural check: the base as its own check, and the distance, bound and map
    /// finite (the kernel's rebuild checks what they mean and certifies the net again).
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

    /// How many numbers it holds, for the record's item budget.
    pub fn items(&self) -> usize {
        self.base.items()
    }
}

/// An offset of a procedural blend by its definition: `O = S + d n_S` of the blend's definition
/// S (`n_S` its unit normal), the blend kept whole (its definition and its net B), and the bound
/// `net_bound` the face's net G is certified within of `B + d n_B`. The face's `nurbs` is G.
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
    /// The structural check: the blend as a nested blend's (its supports nested at most
    /// [`RECORD_MAX_DEPTH`] deep with it), the distance finite and not zero (the offset by zero
    /// is the blend itself), and the bound finite and not negative.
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

    /// How many numbers it holds, the blend's definition and net included, for the record's
    /// item budget.
    pub fn items(&self) -> usize {
        self.blend
            .definition
            .items()
            .saturating_add(self.blend.net.items())
    }
}

/// A NURBS curve of a definition (the leader, a seed, a radius law), as stored.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsCurveRecord {
    /// The curve's image dimension: 2 or 3.
    pub dim: u32,
    /// Whether the control points carry a z.
    pub points_3d: bool,
    /// The degree p.
    pub degree: u32,
    /// The full knot vector, `points.len() + degree + 1` knots.
    pub knots: Vec<f64>,
    /// The control points as stored: `(w x, w y, w z)` when rational, else `(x, y, z)`; z is 0
    /// when `points_3d` is false.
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

/// A NURBS surface (a support, or a nested blend's net), as stored.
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
    /// The control points u-major (`points[i * v_count + j]`), as stored: weighted when rational.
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

/// The analytic kind of a support, a label beside its NURBS form, which is the support's one
/// geometric truth.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportKindRecord {
    /// No analytic kind: a B-spline surface.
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

/// A surface the ball rolls on: a NURBS form with its analytic kind, or itself a blend by its
/// definition.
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
    /// A procedural blend, definition and net (nested, at most [`RECORD_MAX_DEPTH`] deep in all).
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
        /// The offsets from S1 and S2.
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

/// How a chamfer's size was asked for.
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
    /// the plane square to the edge. Its radius is [`RadiusRecord::Edge`] and its `wedge` is 0,
    /// which no chamfer of offsets has, so a reader that does not know the kind refuses the
    /// wedge rather than read offsets. Its sizes are two distances or a chord (a distance and
    /// an angle under it is reserved, not defined yet, and refused). Nothing builds one yet:
    /// the kernel refuses it when read.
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

/// A chamfer's sizes and the wedge angle they were converted to offsets at, or setbacks held
/// at every station.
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
    /// The section's order n: 0 the chord (a chamfer), 1 the ball's circle, 2 to 4 a G^n section.
    pub order: u32,
    /// The thumbweight w for n >= 2; 0 for n = 1.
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

/// A procedural blend: its definition S and its certified net B. A face's blend keeps its net as
/// the face's `nurbs`; this whole record is a nested support's.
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

/// The exact class of a round whose net is its definition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExactClassRecord {
    /// A straight spine: the cylinder about it.
    Line,
    /// A circle about a common axis: the section turned about it.
    Circle,
    /// One point: a piece of the ball.
    Point,
    /// A chamfer between planes: the plane through the feet of its line spine.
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

/// The analytic kind of an exact net, a label beside its NURBS form (the face's `nurbs`).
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

/// How an exact round's net runs along its leader: the leader's parameter is `a + b w`, `w` the
/// net's u, or its v when `along_v`.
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

/// A round of an exact class by its definition (supports, ball, section, leader and what its
/// class is read with) and its net's analytic kind: the kernel's `ExactRoundRecord` without the
/// net's form, which is the face's `nurbs`.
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
    /// A chamfer's sizes (the chord).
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

/// What a definition's structural check refused: the field and why.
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
    /// The structural check: a degree of at least 1, `points + degree + 1` knots, a weight per
    /// point when rational, a dimension of 2 or 3 (a 3D curve has 3D points), and every number
    /// finite.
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
        if let Some(w) = &self.weights
            && (w.len() != self.points.len() || !all_finite(w))
        {
            return Err(refuse(
                field,
                "a rational curve has a finite weight per point",
            ));
        }
        if !all_finite(&self.knots) || !points_finite(&self.points) {
            return Err(refuse(field, "a curve's numbers are finite"));
        }
        Ok(())
    }

    /// How many numbers it holds, for the record's item budget.
    pub fn items(&self) -> usize {
        self.knots
            .len()
            .saturating_add(self.points.len())
            .saturating_add(self.weights.as_ref().map_or(0, Vec::len))
    }
}

impl NurbsSurfaceRecord {
    /// The structural check: degrees of at least 1, `u_count * v_count` points, each direction's
    /// `count + degree + 1` knots, a weight per point when rational, and every number finite.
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
        if let Some(w) = &self.weights
            && (w.len() != self.points.len() || !all_finite(w))
        {
            return Err(refuse(
                field,
                "a rational surface has a finite weight per point",
            ));
        }
        if !all_finite(&self.u_knots) || !all_finite(&self.v_knots) || !points_finite(&self.points)
        {
            return Err(refuse(field, "a surface's numbers are finite"));
        }
        Ok(())
    }

    /// How many numbers it holds, for the record's item budget.
    pub fn items(&self) -> usize {
        self.u_knots
            .len()
            .saturating_add(self.v_knots.len())
            .saturating_add(self.points.len())
            .saturating_add(self.weights.as_ref().map_or(0, Vec::len))
    }
}

impl SupportRecord {
    fn validate_at(&self, depth: u32, field: &'static str) -> Result<(), RecordError> {
        match self {
            SupportRecord::Nurbs {
                form,
                revolution,
                plane,
                ..
            } => validate_support_form(form, revolution.as_ref(), plane.as_ref(), field),
            SupportRecord::Blend(b) => b.validate_at(depth + 1),
        }
    }

    /// How many numbers it holds, nested blends included (call on a validated record: they nest
    /// at most [`RECORD_MAX_DEPTH`] deep).
    pub fn items(&self) -> usize {
        match self {
            SupportRecord::Nurbs { form, .. } => form.items(),
            SupportRecord::Blend(b) => b.definition.items().saturating_add(b.net.items()),
        }
    }
}

fn chamfer_finite(c: &ChamferRecord) -> bool {
    let sizes = match c.size {
        ChamferSizeRecord::Distances([a, b]) => [a, b, c.wedge],
        ChamferSizeRecord::DistanceAngle { distance, angle } => [distance, angle, c.wedge],
        ChamferSizeRecord::Chord(l) => [l, l, c.wedge],
    };
    all_finite(&sizes)
}

/// Why a chamfer of setbacks is not well formed: a size not positive, its wedge not 0, or its
/// sizes a distance and an angle (not defined yet).
fn setbacks_refused(c: &ChamferRecord) -> Option<&'static str> {
    let sizes = match c.size {
        ChamferSizeRecord::Distances([a, b]) => [a, b],
        ChamferSizeRecord::DistanceAngle { distance, angle } => [distance, angle],
        ChamferSizeRecord::Chord(l) => [l, l],
    };
    if c.kind != ChamferKindRecord::Setbacks {
        None
    } else if !sizes.iter().all(|&x| x > 0.0) {
        Some("a chamfer of setbacks has positive sizes")
    } else if c.wedge != 0.0 {
        Some("a chamfer of setbacks has no wedge: it is 0")
    } else if matches!(c.size, ChamferSizeRecord::DistanceAngle { .. }) {
        Some("a chamfer of setbacks by a distance and an angle is not defined yet")
    } else {
        None
    }
}

impl BlendDefinitionRecord {
    /// The structural check of the definition, nested supports included: every curve and
    /// surface as their own checks, the definition's numbers finite, and supports nested at most
    /// [`RECORD_MAX_DEPTH`] deep. The kernel's rebuild checks what the numbers mean.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.validate_at(1)
    }

    fn validate_at(&self, depth: u32) -> Result<(), RecordError> {
        if depth > RECORD_MAX_DEPTH {
            return Err(refuse(
                "definition.supports",
                "blends nest at most 3 definitions deep",
            ));
        }
        for support in &self.supports {
            support.validate_at(depth, "definition.supports")?;
        }
        let numbers = [
            self.sides[0],
            self.sides[1],
            self.thumbweight,
            self.bound,
            self.map.a[0],
            self.map.a[1],
            self.map.b[0],
            self.map.b[1],
        ];
        if !all_finite(&numbers) {
            return Err(refuse("definition", "a definition's numbers are finite"));
        }
        if self.chamfer.as_ref().is_some_and(|c| !chamfer_finite(c)) {
            return Err(refuse(
                "definition.chamfer",
                "a definition's numbers are finite",
            ));
        }
        if let Some(reason) = self.chamfer.as_ref().and_then(setbacks_refused) {
            return Err(refuse("definition.chamfer", reason));
        }
        // a chamfer of setbacks has no ball, and only it has none
        let setbacks = self
            .chamfer
            .is_some_and(|c| c.kind == ChamferKindRecord::Setbacks);
        if setbacks != matches!(self.radius, RadiusRecord::Edge) || (setbacks && self.order != 0) {
            return Err(refuse(
                "definition.radius",
                "a chamfer of setbacks, of order 0, has the edge for its radius, and only it has",
            ));
        }
        match &self.radius {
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
                if self.order != 0
                    || !matches!(self.chamfer.as_ref().map(|c| (c.size, c.kind)),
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
        self.leader.validate("definition.leader")?;
        for seed in &self.seeds {
            seed.validate("definition.seeds")?;
        }
        Ok(())
    }

    /// How many numbers it holds, nested supports included (call on a validated record).
    pub fn items(&self) -> usize {
        let law = match &self.radius {
            RadiusRecord::Constant { .. } | RadiusRecord::Edge | RadiusRecord::EqualSetback => 0,
            RadiusRecord::Law(law) => law.items(),
        };
        self.supports
            .iter()
            .map(SupportRecord::items)
            .chain([law, self.leader.items()])
            .chain(self.seeds.iter().map(NurbsCurveRecord::items))
            .fold(0usize, usize::saturating_add)
    }
}

impl ProceduralBlendRecord {
    /// The structural check of a nested blend: its definition's and its net's.
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        self.validate_at(1)
    }

    fn validate_at(&self, depth: u32) -> Result<(), RecordError> {
        self.definition.validate_at(depth)?;
        self.net.validate("net")
    }
}

impl ExactRoundDefinition {
    /// The structural check: every curve and surface as their own checks, the supports NURBS
    /// forms (an exact round's supports are faces, never blends), its numbers finite, and for the
    /// chord its sizes and order 0, for any other class order 1 and a positive radius.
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
                    return Err(refuse("supports", "an exact round's supports are faces"));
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
            if !chamfer_finite(c) {
                return Err(refuse("chamfer", "an exact round's numbers are finite"));
            }
            if c.kind == ChamferKindRecord::Setbacks {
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
        Ok(())
    }

    /// How many numbers it holds.
    pub fn items(&self) -> usize {
        self.supports
            .iter()
            .map(SupportRecord::items)
            .chain([self.leader.as_ref().map_or(0, NurbsCurveRecord::items)])
            .fold(0usize, usize::saturating_add)
    }
}

impl BlendDefinition {
    /// The structural check of the definition ([`BlendDefinitionRecord::validate`],
    /// [`ExactRoundDefinition::validate`]).
    ///
    /// # Errors
    ///
    /// The first [`RecordError`] met.
    pub fn validate(&self) -> Result<(), RecordError> {
        match self {
            BlendDefinition::Procedural(d) => d.validate(),
            BlendDefinition::ExactRound(r) => r.validate(),
            BlendDefinition::Offset(o) => o.validate(),
            BlendDefinition::BlendOffset(o) => o.validate(),
        }
    }

    /// How many numbers it holds, for the record's item budget (call on a validated record).
    pub fn items(&self) -> usize {
        match self {
            BlendDefinition::Procedural(d) => d.items(),
            BlendDefinition::ExactRound(r) => r.items(),
            BlendDefinition::Offset(o) => o.items(),
            BlendDefinition::BlendOffset(o) => o.items(),
        }
    }
}
