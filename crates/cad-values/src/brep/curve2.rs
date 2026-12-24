// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Pcurves: an edge in its face's surface parameters, (u, v). 2D B-splines only, as SMLib keeps
//! its UV trim curves (`SmBSplineCurve`); 2D lines and arcs are exact as degree-1 and rational
//! quadratic splines. Evaluating one is the kernel's.

use super::{Budget, Result, knots, numbers, require};

#[derive(Clone, Debug, PartialEq)]
pub enum Curve2 {
    Spline {
        knots: Vec<f64>,
        points: Vec<[f64; 2]>,
    },
    /// Homogeneous `[u*w, v*w, w]` coefficients.
    RationalSpline {
        knots: Vec<f64>,
        homogeneous: Vec<[f64; 3]>,
    },
}

impl ::serde::Serialize for Curve2 {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            Curve2::Spline { knots, points } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve2", 3)?;
                __state.serialize_field("kind", &"spline")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("points", points)?;
                __state.end()
            }
            Curve2::RationalSpline { knots, homogeneous } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("Curve2", 3)?;
                __state.serialize_field("kind", &"rational_spline")?;
                __state.serialize_field("knots", knots)?;
                __state.serialize_field("homogeneous", homogeneous)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for Curve2 {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["spline", "rational_spline"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum Curve2", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "spline" => {
                const __FIELDS: &[&str] = &["knots", "points"];
                let mut knots = None;
                let mut points = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve2::Spline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "points" => ::serde::de::set(&mut points, "points", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve2::Spline {
                    knots: ::serde::de::required(knots, "knots")?,
                    points: ::serde::de::required(points, "points")?,
                })
            }
            "rational_spline" => {
                const __FIELDS: &[&str] = &["knots", "homogeneous"];
                let mut knots = None;
                let mut homogeneous = None;
                for __entry in ::serde::de::fields(__content, "struct variant Curve2::RationalSpline", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "knots" => ::serde::de::set(&mut knots, "knots", __value)?,
                        "homogeneous" => ::serde::de::set(&mut homogeneous, "homogeneous", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(Curve2::RationalSpline {
                    knots: ::serde::de::required(knots, "knots")?,
                    homogeneous: ::serde::de::required(homogeneous, "homogeneous")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

impl Curve2 {
    /// The active parameter interval `[knots[degree], knots[count]]`.
    pub fn interval(&self) -> Option<[f64; 2]> {
        let (k, count) = match self {
            Curve2::Spline { knots, points } => (knots, points.len()),
            Curve2::RationalSpline { knots, homogeneous } => (knots, homogeneous.len()),
        };
        let degree = k.len().checked_sub(count.checked_add(1)?)?;
        Some([*k.get(degree)?, *k.get(count)?])
    }
}

pub(super) fn curve2(c: &Curve2, budget: &mut Budget) -> Result<()> {
    budget.add(1)?;
    match c {
        Curve2::Spline { knots: k, points } => {
            knots(k, points.len(), budget)?;
            budget.add(points.len())?;
            numbers(points.iter().flatten().copied())
        }
        Curve2::RationalSpline {
            knots: k,
            homogeneous,
        } => {
            knots(k, homogeneous.len(), budget)?;
            budget.add(homogeneous.len())?;
            numbers(homogeneous.iter().flatten().copied())?;
            require(
                homogeneous.iter().all(|p| p[2] >= 1e-12),
                "non-positive rational weight",
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcurves_validate_and_round_trip() {
        let line = Curve2::Spline {
            knots: vec![0., 0., 1., 1.],
            points: vec![[0., 0.], [1., 2.]],
        };
        curve2(&line, &mut Budget::input()).unwrap();
        assert_eq!(line.interval(), Some([0., 1.]));
        assert_eq!(
            serde_json::from_str::<Curve2>(&serde_json::to_string(&line).unwrap()).unwrap(),
            line
        );
        let bad = Curve2::RationalSpline {
            knots: vec![0., 0., 1., 1.],
            homogeneous: vec![[0., 0., 1.], [1., 2., 0.]],
        };
        assert!(curve2(&bad, &mut Budget::input()).is_err());
        let nan = Curve2::Spline {
            knots: vec![0., 0., 1., 1.],
            points: vec![[0., f64::NAN], [1., 2.]],
        };
        assert!(curve2(&nan, &mut Budget::input()).is_err());
    }
}
