//! The one reader of a stated `travel`, shared by the flat `.mch` reader and
//! the part-tree reader: a stated range with `max <= min` is refused by axis
//! name instead of reading as "not stated" (#4681).
//! Provenance: our own parser rule; the Prime Directive (refuse by name).

use serde_json::Value;

/// `travel` of one axis or part. A missing `travel`, or a `min` or `max` that
/// is not a number, reads `None` (not stated). Two finite numbers with
/// `max > min` read `Some`. Two numbers with `max <= min` (`0..0` or an
/// inverted range) are a refusal that names `who`, because a stated limit
/// that the checks skip would pass a move beyond it.
pub(super) fn stated_travel(who: &str, t: Option<&Value>, scale: f64) -> Result<Option<(f64, f64)>, String> {
    let Some(t) = t else { return Ok(None) };
    let (Some(lo), Some(hi)) = (t.get("min").and_then(Value::as_f64), t.get("max").and_then(Value::as_f64)) else {
        return Ok(None);
    };
    if !lo.is_finite() || !hi.is_finite() {
        return Ok(None);
    }
    if hi <= lo {
        return Err(format!(
            "machine file: axis {who} travel {lo}..{hi} is not a range: max must be greater than min"
        ));
    }
    Ok(Some((lo * scale, hi * scale)))
}

/// `stroke` of one linear axis (#5767): the physical slide length. Missing
/// or not a number reads `None`. A finite number above zero reads `Some`
/// (scaled to mm). Zero, a negative or a non-finite number is a refusal that
/// names `who`: a stated limit that the checks skip would pass a program
/// that the slide cannot reach.
pub(super) fn stated_stroke(who: &str, s: Option<&Value>, scale: f64) -> Result<Option<f64>, String> {
    let Some(v) = s.filter(|v| !v.is_null()) else { return Ok(None) };
    match v.as_f64() {
        Some(x) if x.is_finite() && x > 0.0 => Ok(Some(x * scale)),
        _ => Err(format!("machine file: axis {who} stroke {v} must be a number above zero")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::parse_mch;
    use serde_json::json;

    fn flat(lo: f64, hi: f64) -> String {
        json!({
            "general": { "model": "Travel test" },
            "kinematics": { "default": {
                "units": { "length": "mm", "angle": "degrees" },
                "parts": [
                    { "id": "x", "name": "X", "type": "linear", "travel": { "min": lo, "max": hi } },
                    { "id": "y", "name": "Y", "type": "linear", "travel": { "min": 0.0, "max": 300.0 } },
                    { "id": "z", "name": "Z", "type": "linear", "travel": { "min": -200.0, "max": 0.0 } }
                ]
            } }
        })
        .to_string()
    }

    #[test]
    fn a_zero_or_inverted_travel_is_refused_and_names_the_axis() {
        for (lo, hi) in [(0.0, 0.0), (400.0, 0.0), (5.0, 5.0)] {
            let e = parse_mch(&flat(lo, hi)).expect_err("a travel with max <= min must be refused");
            assert!(e.contains("axis X") && e.contains("not a range"), "{lo}..{hi}: {e}");
        }
    }

    #[test]
    fn a_proper_or_unstated_travel_still_reads() {
        let m = parse_mch(&flat(0.0, 400.0)).expect("a proper travel parses");
        assert_eq!(m.axis(0).and_then(|a| a.travel), Some((0.0, 400.0)));
        assert_eq!(stated_travel("X", None, 1.0), Ok(None));
        assert_eq!(stated_travel("X", Some(&json!({ "min": 1.0 })), 1.0), Ok(None));
        assert_eq!(stated_travel("X", Some(&json!({ "min": 0.0, "max": 2.0 })), 25.4), Ok(Some((0.0, 50.8))));
    }

    #[test]
    fn the_part_tree_reader_refuses_the_same_travel() {
        let e = crate::machine::tree::parse_mch_tree(&flat(0.0, 0.0)).expect_err("tree reader must refuse");
        assert!(e.contains("axis x") && e.contains("not a range"), "{e}");
    }

    #[test]
    fn a_stroke_reads_scaled_and_a_bad_one_is_refused_by_axis_name() {
        assert_eq!(stated_stroke("X", None, 1.0), Ok(None));
        assert_eq!(stated_stroke("X", Some(&json!(null)), 1.0), Ok(None));
        assert_eq!(stated_stroke("X", Some(&json!(20.0)), 25.4), Ok(Some(508.0)));
        for bad in [json!(0.0), json!(-5.0), json!("long")] {
            let e = stated_stroke("Y", Some(&bad), 1.0).expect_err("a bad stroke must be refused");
            assert!(e.contains("axis Y") && e.contains("stroke"), "{bad}: {e}");
        }
    }
}
