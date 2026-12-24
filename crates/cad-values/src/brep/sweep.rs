// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A screw-swept wall by its definition, as plain data: what a face's
//! [`Surface::Sweep`](super::Surface) holds (SolidCraft's docs/design/screw-surface-record.md).
//! A profile curve carried by a screw motion about an axis (a thread's flank, a coil), the
//! stations and half angles that fix the face's parameters across the turns, and the map from the
//! face's `(u, v)` to the definition's `(w, t)`, and the net's distance from it as the kernel
//! held it. The face's `nurbs` is the wall's net, stored once there.
//!
//! The kernel holds the same fields (`surface::procedural_sweep::ProceduralSweep` with a screw
//! motion) and `solidcore-convert` copies them; the kernel certifies the bound again before the
//! face is an operand, and never works to a smaller one than it proves. Nothing here evaluates, measures or compares
//! geometry: the checks are structural ([`SweepDefinition::validate`]).
//!
//! **The definition.** At `(w, t)`, on the span `[t_i, t_i+1]` of the stations, with
//! `s = 2 (t - t_i) / (t_i+1 - t_i) - 1` and `tau_i = tan(h_i / 2)` (`h_i` the span's half
//! angle), `theta = (t_i + t_i+1) / 2 + 2 atan(tau_i s)` and
//!
//! `S(w, t) = o + R_k(theta) (P(w) - o + e delta(theta)) + k pitch theta / (2 pi)`,
//!
//! `P` the profile, `R_k` the right-handed turn about the unit axis `k` through `o`, and `e`,
//! `delta` the radial law's direction and offset (none: `delta = 0`). Handedness is the sign of
//! the pitch about the right-handed axis: positive is a right-hand screw.


use super::{Budget, Curve, Invalid, Result, knots, numbers, require, weights};

/// The most stations of one wall: `solidcore::sweep::screw::MAX_STATIONS` spans, and one more.
pub const MAX_STATIONS: usize = 12_001;
/// The most `(angle, offset)` pairs of a radial law (`solidcore::sweep::screw::MAX_LAW`).
pub const MAX_LAW: usize = 1024;
/// The widest half angle of a span: an eighth of a turn's span turns at most `pi / 8`
/// (`solidcore::surface::procedural_sweep::MAX_HALF_ANGLE`).
pub const MAX_HALF_ANGLE: f64 = std::f64::consts::TAU / 16.0;

/// A swept wall's definition. The face's `nurbs` is its net.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepDefinition {
    /// The profile `P(w)`: a 3D [`Curve::Spline`] or [`Curve::RationalSpline`].
    pub profile: Curve,
    /// How the profile is carried.
    pub motion: SweepMotion,
    /// The stations across the turns, radians, strictly ascending, at least two: the net's knots
    /// across the turns, and the wall's turn range.
    pub stations: Vec<f64>,
    /// Each span's half angle, one per span of `stations`, each in `(0, MAX_HALF_ANGLE]`.
    pub half_angles: Vec<f64>,
    /// From the face's `(u, v)` to the definition's `(w, t)`.
    pub map: SweepMap,
    /// The net's distance from the definition as the kernel held it, mm: its certified bound,
    /// with the rounding of any motion of the net since. A reader never takes it as proof: the
    /// kernel certifies the net again and keeps the larger of the two.
    pub bound: f64,
    /// The exact affine source, when `profile` is a fit of its normal offset.
    pub normal_offset: Option<NormalOffset>,
}

impl ::serde::Serialize for SweepDefinition {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SweepDefinition", 6 + usize::from(!Option::is_none(&self.normal_offset)))?;
        __state.serialize_field("profile", &self.profile)?;
        __state.serialize_field("motion", &self.motion)?;
        __state.serialize_field("stations", &self.stations)?;
        __state.serialize_field("half_angles", &self.half_angles)?;
        __state.serialize_field("map", &self.map)?;
        __state.serialize_field("bound", &self.bound)?;
        if !Option::is_none(&self.normal_offset) {
            __state.serialize_field("normal_offset", &self.normal_offset)?;
        }
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SweepDefinition {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["profile", "motion", "stations", "half_angles", "map", "bound", "normal_offset"];
        let mut profile = None;
        let mut motion = None;
        let mut stations = None;
        let mut half_angles = None;
        let mut map = None;
        let mut bound = None;
        let mut normal_offset = None;
        for __entry in ::serde::de::fields(__content, "struct SweepDefinition", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "profile" => ::serde::de::set(&mut profile, "profile", __value)?,
                "motion" => ::serde::de::set(&mut motion, "motion", __value)?,
                "stations" => ::serde::de::set(&mut stations, "stations", __value)?,
                "half_angles" => ::serde::de::set(&mut half_angles, "half_angles", __value)?,
                "map" => ::serde::de::set(&mut map, "map", __value)?,
                "bound" => ::serde::de::set(&mut bound, "bound", __value)?,
                "normal_offset" => ::serde::de::set(&mut normal_offset, "normal_offset", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(SweepDefinition {
            profile: ::serde::de::required(profile, "profile")?,
            motion: ::serde::de::required(motion, "motion")?,
            stations: ::serde::de::required(stations, "stations")?,
            half_angles: ::serde::de::required(half_angles, "half_angles")?,
            map: ::serde::de::required(map, "map")?,
            bound: ::serde::de::required(bound, "bound")?,
            normal_offset: normal_offset.unwrap_or_default(),
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["profile", "motion", "stations", "half_angles", "map", "bound", "normal_offset"]))
    }
}

/// Exact source of a fitted normal-offset screw profile in its original parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NormalOffset {
    /// Original line endpoints in world coordinates.
    pub points: [[f64; 3]; 2],
    /// Profile parameter at each endpoint, strictly ascending.
    pub parameters: [f64; 2],
    /// Signed normal displacement in the source orientation.
    pub distance: f64,
}

impl ::serde::Serialize for NormalOffset {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("NormalOffset", 3)?;
        __state.serialize_field("points", &self.points)?;
        __state.serialize_field("parameters", &self.parameters)?;
        __state.serialize_field("distance", &self.distance)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for NormalOffset {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["points", "parameters", "distance"];
        let mut points = None;
        let mut parameters = None;
        let mut distance = None;
        for __entry in ::serde::de::fields(__content, "struct NormalOffset", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "points" => ::serde::de::set(&mut points, "points", __value)?,
                "parameters" => ::serde::de::set(&mut parameters, "parameters", __value)?,
                "distance" => ::serde::de::set(&mut distance, "distance", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(NormalOffset {
            points: ::serde::de::required(points, "points")?,
            parameters: ::serde::de::required(parameters, "parameters")?,
            distance: ::serde::de::required(distance, "distance")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["points", "parameters", "distance"]))
    }
}

/// How a sweep carries its profile.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepMotion {
    /// About the axis through `origin` along the unit `axis`, rising `pitch` per turn (signed:
    /// positive is right-handed about `axis`), first moved by the radial `law`, if any.
    Screw {
        origin: [f64; 3],
        axis: [f64; 3],
        pitch: f64,
        law: Option<RadialLaw>,
    },
}

impl ::serde::Serialize for SweepMotion {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            SweepMotion::Screw { origin, axis, pitch, law } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("SweepMotion", 4 + usize::from(!Option::is_none(law)))?;
                __state.serialize_field("kind", &"screw")?;
                __state.serialize_field("origin", origin)?;
                __state.serialize_field("axis", axis)?;
                __state.serialize_field("pitch", pitch)?;
                if !Option::is_none(law) {
                    __state.serialize_field("law", law)?;
                }
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for SweepMotion {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["screw"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum SweepMotion", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "screw" => {
                const __FIELDS: &[&str] = &["origin", "axis", "pitch", "law"];
                let mut origin = None;
                let mut axis = None;
                let mut pitch = None;
                let mut law = None;
                for __entry in ::serde::de::fields(__content, "struct variant SweepMotion::Screw", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "origin" => ::serde::de::set(&mut origin, "origin", __value)?,
                        "axis" => ::serde::de::set(&mut axis, "axis", __value)?,
                        "pitch" => ::serde::de::set(&mut pitch, "pitch", __value)?,
                        "law" => ::serde::de::set(&mut law, "law", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(SweepMotion::Screw {
                    origin: ::serde::de::required(origin, "origin")?,
                    axis: ::serde::de::required(axis, "axis")?,
                    pitch: ::serde::de::required(pitch, "pitch")?,
                    law: law.unwrap_or_default(),
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

/// The offset `delta(theta)` along the unit `direction`, square to the axis, piecewise linear
/// through (`angles`, `offsets`) (radians of turn, strictly ascending) and held at its first and
/// last offsets beyond them: a taper, or a run-out.
#[derive(Clone, Debug, PartialEq)]
pub struct RadialLaw {
    pub direction: [f64; 3],
    pub angles: Vec<f64>,
    pub offsets: Vec<f64>,
}

impl ::serde::Serialize for RadialLaw {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("RadialLaw", 3)?;
        __state.serialize_field("direction", &self.direction)?;
        __state.serialize_field("angles", &self.angles)?;
        __state.serialize_field("offsets", &self.offsets)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for RadialLaw {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["direction", "angles", "offsets"];
        let mut direction = None;
        let mut angles = None;
        let mut offsets = None;
        for __entry in ::serde::de::fields(__content, "struct RadialLaw", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "direction" => ::serde::de::set(&mut direction, "direction", __value)?,
                "angles" => ::serde::de::set(&mut angles, "angles", __value)?,
                "offsets" => ::serde::de::set(&mut offsets, "offsets", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(RadialLaw {
            direction: ::serde::de::required(direction, "direction")?,
            angles: ::serde::de::required(angles, "angles")?,
            offsets: ::serde::de::required(offsets, "offsets")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["direction", "angles", "offsets"]))
    }
}

/// `(w, t) = (a[0] + b[0] p, a[1] + b[1] q)`, `(p, q)` the face's `(u, v)`, or `(v, u)` when
/// `swapped`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepMap {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub swapped: bool,
}

impl ::serde::Serialize for SweepMap {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        use ::serde::ser::SerializeStruct as _;
        let mut __state = __serializer.serialize_struct("SweepMap", 3)?;
        __state.serialize_field("a", &self.a)?;
        __state.serialize_field("b", &self.b)?;
        __state.serialize_field("swapped", &self.swapped)?;
        __state.end()
    }
}

impl<'de> ::serde::Deserialize<'de> for SweepMap {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __FIELDS: &[&str] = &["a", "b", "swapped"];
        let mut a = None;
        let mut b = None;
        let mut swapped = None;
        for __entry in ::serde::de::fields(__content, "struct SweepMap", __FIELDS)? {
            let (__key, __value) = __entry?;
            match __key.as_str() {
                "a" => ::serde::de::set(&mut a, "a", __value)?,
                "b" => ::serde::de::set(&mut b, "b", __value)?,
                "swapped" => ::serde::de::set(&mut swapped, "swapped", __value)?,
                _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
            }
        }
        Ok(SweepMap {
            a: ::serde::de::required(a, "a")?,
            b: ::serde::de::required(b, "b")?,
            swapped: ::serde::de::required(swapped, "swapped")?,
        })
    }

    fn from_flat(__entries: &mut Vec<(String, ::serde::de::Content)>) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        Self::from_content(::serde::de::take_named(__entries, &["a", "b", "swapped"]))
    }
}

impl Default for SweepMap {
    fn default() -> Self {
        Self {
            a: [0.0, 0.0],
            b: [1.0, 1.0],
            swapped: false,
        }
    }
}

/// Of length 1 within 10⁻⁹ (its squared length within `2·10⁻⁹` of 1: the record takes no roots).
fn unit(v: [f64; 3]) -> bool {
    (dot(v, v) - 1.0).abs() <= 2e-9
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(&b).map(|(x, y)| x * y).sum()
}

impl SweepDefinition {
    /// The definition's structure, counted against `budget`: a 3D spline or rational spline
    /// profile; a unit axis, and a law's unit direction square to it, within 10⁻⁹; a finite,
    /// non-zero pitch; at least two and at most [`MAX_STATIONS`] stations, strictly ascending;
    /// one half angle per span in `(0, MAX_HALF_ANGLE]`; a bound in `[0, 10³]`; a law of one to [`MAX_LAW`] strictly
    /// ascending angles with an offset each; a map of finite terms and non-zero scales; every
    /// number finite and within 10¹².
    ///
    /// # Errors
    ///
    /// [`Invalid`] naming the first check that fails.
    pub fn validate(&self, budget: &mut Budget) -> Result<()> {
        budget.add(1)?;
        match &self.profile {
            Curve::Spline { knots: k, points } => {
                knots(k, points.len(), budget)?;
                super::points(points, budget)?;
            }
            Curve::RationalSpline {
                knots: k,
                homogeneous,
            } => {
                knots(k, homogeneous.len(), budget)?;
                super::points(homogeneous, budget)?;
                weights(homogeneous)?;
            }
            _ => return Err(Invalid("a sweep's profile is a spline")),
        }
        match &self.motion {
            SweepMotion::Screw {
                origin,
                axis,
                pitch,
                law,
            } => {
                super::points(&[*origin, *axis], budget)?;
                numbers([*pitch])?;
                require(unit(*axis), "a sweep's axis is a unit vector")?;
                require(*pitch != 0.0, "a screw's pitch is not zero")?;
                if let Some(normal) = self.normal_offset {
                    budget.add(1)?;
                    super::points(&normal.points, budget)?;
                    numbers(normal.parameters.into_iter().chain([normal.distance]))?;
                    let [lo, hi] = normal.parameters;
                    require(lo < hi, "a normal screw source has increasing parameters")?;
                    require(law.is_none(), "a normal screw source has no radial law")?;
                }
                if let Some(l) = law {
                    require(
                        !l.angles.is_empty()
                            && l.angles.len() <= MAX_LAW
                            && l.angles.len() == l.offsets.len(),
                        "a radial law has an offset at each of its angles",
                    )?;
                    budget.add(l.angles.len() + l.offsets.len())?;
                    super::points(&[l.direction], budget)?;
                    numbers(l.angles.iter().chain(&l.offsets).copied())?;
                    require(
                        l.angles.windows(2).all(|w| w.first() < w.get(1)),
                        "a radial law's angles ascend strictly",
                    )?;
                    require(
                        unit(l.direction) && dot(l.direction, *axis).abs() <= 1e-9,
                        "a radial law's direction is a unit vector square to the axis",
                    )?;
                }
            }
        }
        let n = self.stations.len();
        require(
            (2..=MAX_STATIONS).contains(&n),
            "a sweep has two to MAX_STATIONS stations",
        )?;
        require(
            self.half_angles.len() + 1 == n,
            "a sweep has one half angle per span",
        )?;
        budget.add(n + self.half_angles.len())?;
        numbers(self.stations.iter().copied())?;
        require(
            self.stations.windows(2).all(|w| w.first() < w.get(1)),
            "a sweep's stations ascend strictly",
        )?;
        require(
            self.half_angles
                .iter()
                .all(|&h| h > 0.0 && h <= MAX_HALF_ANGLE),
            "a sweep's spans turn more than nothing and at most an eighth of a turn",
        )?;
        require(
            self.bound.is_finite() && (0.0..=1e3).contains(&self.bound),
            "a sweep's bound",
        )?;
        let SweepMap { a, b, .. } = self.map;
        numbers(a.into_iter().chain(b))?;
        require(
            b.iter().all(|&x| x != 0.0),
            "a sweep's map has non-zero scales",
        )
    }
}
