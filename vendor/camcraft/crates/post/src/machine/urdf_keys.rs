//! Preserve repeated URDF joint-map keys before JSON object conversion.
//! Provenance: our machine-file grammar and serde's public visitor API.

use std::collections::HashSet;
use std::fmt;

use serde::de::{DeserializeSeed, Error, IgnoredAny, MapAccess, SeqAccess, Visitor};

use super::urdf::Refusals;

/// Scan only the effective URDF joint map. Like `Value`, each parent
/// object uses its last occurrence of a key. Joint-map keys are decoded
/// by serde, so an escaped letter and its literal spelling are equal.
pub(super) fn refusals(text: &str) -> Result<Refusals, serde_json::Error> {
    let mut deserializer = serde_json::Deserializer::from_str(text);
    let out = At(&["kinematics", "default", "urdf", "joints"]).deserialize(&mut deserializer)?;
    deserializer.end()?;
    Ok(out)
}

struct At(&'static [&'static str]);

impl<'de> DeserializeSeed<'de> for At {
    type Value = Refusals;

    fn deserialize<D: serde::Deserializer<'de>>(
        self,
        deserializer: D,
    ) -> Result<Refusals, D::Error> {
        deserializer.deserialize_any(self)
    }
}

impl<'de> Visitor<'de> for At {
    type Value = Refusals;

    fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str("a JSON value")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Refusals, A::Error> {
        let mut out = Vec::new();
        let mut seen = HashSet::new();
        while let Some(key) = map.next_key::<String>()? {
            if let Some((next, rest)) = self.0.split_first() {
                if key == *next {
                    out = map.next_value_seed(At(rest))?;
                } else {
                    map.next_value::<IgnoredAny>()?;
                }
            } else {
                if !seen.insert(key.clone()) {
                    out.push((
                        format!("urdf.joints {key}"),
                        "is stated twice (a letter is read without its case)".to_owned(),
                    ));
                }
                map.next_value::<IgnoredAny>()?;
            }
        }
        Ok(out)
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Refusals, A::Error> {
        while seq.next_element::<IgnoredAny>()?.is_some() {}
        Ok(Vec::new())
    }

    fn visit_bool<E: Error>(self, _: bool) -> Result<Refusals, E> {
        Ok(Vec::new())
    }

    fn visit_i64<E: Error>(self, _: i64) -> Result<Refusals, E> {
        Ok(Vec::new())
    }

    fn visit_u64<E: Error>(self, _: u64) -> Result<Refusals, E> {
        Ok(Vec::new())
    }

    fn visit_f64<E: Error>(self, _: f64) -> Result<Refusals, E> {
        Ok(Vec::new())
    }

    fn visit_str<E: Error>(self, _: &str) -> Result<Refusals, E> {
        Ok(Vec::new())
    }

    fn visit_unit<E: Error>(self) -> Result<Refusals, E> {
        Ok(Vec::new())
    }
}
