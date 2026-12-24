// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! How exactly a drawn curve stands for its source: the accuracy a drawing or section carries
//! with each curve, as data. Scaling it with a view is a kernel's.


/// How exactly a drawn curve stands for its source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurveAccuracy {
    /// An analytic representation without fitting; not a certificate about the source or
    /// topology.
    Analytic,
    /// A producer-established bound, not merely a requested fitting tolerance.
    Bounded {
        /// The bound (mm).
        max_deviation_mm: f64,
    },
    /// A deviation measured at samples only, with no bound between them. Zero remains sampled.
    Sampled {
        /// The largest deviation measured (mm).
        max_sample_deviation_mm: f64,
    },
}

impl ::serde::Serialize for CurveAccuracy {
    fn serialize<__S: ::serde::Serializer>(&self, __serializer: __S) -> ::std::result::Result<__S::Ok, __S::Error> {
        match self {
            CurveAccuracy::Analytic => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CurveAccuracy", 1)?;
                __state.serialize_field("kind", &"analytic")?;
                __state.end()
            }
            CurveAccuracy::Bounded { max_deviation_mm } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CurveAccuracy", 2)?;
                __state.serialize_field("kind", &"bounded")?;
                __state.serialize_field("max_deviation_mm", max_deviation_mm)?;
                __state.end()
            }
            CurveAccuracy::Sampled { max_sample_deviation_mm } => {
                use ::serde::ser::SerializeStruct as _;
                let mut __state = __serializer.serialize_struct("CurveAccuracy", 2)?;
                __state.serialize_field("kind", &"sampled")?;
                __state.serialize_field("max_sample_deviation_mm", max_sample_deviation_mm)?;
                __state.end()
            }
        }
    }
}

impl<'de> ::serde::Deserialize<'de> for CurveAccuracy {
    fn from_content(__content: ::serde::de::Content) -> ::std::result::Result<Self, ::serde::de::ContentError> {
        const __VARIANTS: &[&str] = &["analytic", "bounded", "sampled"];
        let (__variant, __content) = ::serde::de::tagged(__content, "kind", "internally tagged enum CurveAccuracy", __VARIANTS)?;
        let __value = (move || match __variant.as_str() {
            "analytic" => Ok(CurveAccuracy::Analytic),
            "bounded" => {
                const __FIELDS: &[&str] = &["max_deviation_mm"];
                let mut max_deviation_mm = None;
                for __entry in ::serde::de::fields(__content, "struct variant CurveAccuracy::Bounded", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "max_deviation_mm" => ::serde::de::set(&mut max_deviation_mm, "max_deviation_mm", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(CurveAccuracy::Bounded {
                    max_deviation_mm: ::serde::de::required(max_deviation_mm, "max_deviation_mm")?,
                })
            }
            "sampled" => {
                const __FIELDS: &[&str] = &["max_sample_deviation_mm"];
                let mut max_sample_deviation_mm = None;
                for __entry in ::serde::de::fields(__content, "struct variant CurveAccuracy::Sampled", __FIELDS)? {
                    let (__key, __value) = __entry?;
                    match __key.as_str() {
                        "max_sample_deviation_mm" => ::serde::de::set(&mut max_sample_deviation_mm, "max_sample_deviation_mm", __value)?,
                        _ => return Err(::serde::de::unknown_field(&__key, __FIELDS)),
                    }
                }
                Ok(CurveAccuracy::Sampled {
                    max_sample_deviation_mm: ::serde::de::required(max_sample_deviation_mm, "max_sample_deviation_mm")?,
                })
            }
            _ => Err(::serde::de::unknown_variant(&__variant, __VARIANTS)),
        })();
        __value.map_err(::serde::de::ContentError::buffered)
    }
}

#[cfg(test)]
mod tests {
    use super::CurveAccuracy;

    /// The serde form: a `kind` tag in snake case, the fields by name, nothing else accepted.
    #[test]
    fn the_serde_form_is_tagged_by_kind() {
        let cases = [
            (CurveAccuracy::Analytic, r#"{"kind":"analytic"}"#),
            (
                CurveAccuracy::Bounded {
                    max_deviation_mm: 0.5,
                },
                r#"{"kind":"bounded","max_deviation_mm":0.5}"#,
            ),
            (
                CurveAccuracy::Sampled {
                    max_sample_deviation_mm: 0.0,
                },
                r#"{"kind":"sampled","max_sample_deviation_mm":0.0}"#,
            ),
        ];
        for (accuracy, json) in cases {
            assert_eq!(serde_json::to_string(&accuracy).unwrap(), json);
            assert_eq!(
                serde_json::from_str::<CurveAccuracy>(json).unwrap(),
                accuracy
            );
        }
        for bad in [
            r#"{"kind":"exact"}"#,
            r#"{"kind":"bounded","max_deviation_mm":0.1,"exact":true}"#,
            r#"{"max_deviation_mm":0.1}"#,
        ] {
            assert!(serde_json::from_str::<CurveAccuracy>(bad).is_err(), "{bad}");
        }
    }
}
