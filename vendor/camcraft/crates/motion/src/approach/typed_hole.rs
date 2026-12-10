//! A typed pre-drilled entry point (#1449): a hole the user states by its
//! centre, its diameter and the Z it is open to at full diameter, with no
//! drilling operation of the program behind it. Nothing in the program
//! proves such a hole, so it is refused by name unless the user sets the
//! explicit choice "the hole exists" ([`TypedHole::exists`]). With the
//! choice, the hole gets the checks of a drilled hole: wide enough for
//! the tool plus a clearance on each side, and open to the deepest cut.
//! A check that fails refuses the operation with the numbers.
//!
//! The centre and the depth are world coordinates (the model's frame), not
//! the work coordinates of the setup: the posted program shows the point
//! shifted by the WCS origin. The depth is an absolute world Z, not a
//! length: a length needs a datum, and a wrong datum is a plunge into
//! solid. A drill-point cone does not count: the user states the Z to
//! which the hole has its full diameter.
//!
//! Provenance: machine-tool handbook practice (a start hole drilled
//! oversize for the end mill that plunges down it); the consent rule and
//! the refusal texts are our own design. No vendor material consulted.

use crate::geo2d::Point2;

/// The name of the choice in each refusal that asks for it.
pub const HOLE_EXISTS: &str = "the hole exists";

/// The largest coordinate or diameter (mm) a typed hole may state.
const MAX_ABS: f64 = 1.0e6;

/// Height slack: a hole open exactly to the deepest cut serves it.
const Z_EPS: f64 = 1e-6;

/// One typed entry hole. See the module law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TypedHole {
    /// The hole centre (mm, world coordinates; not shifted by the WCS).
    pub x: f64,
    pub y: f64,
    /// The hole's diameter (mm).
    pub diameter: f64,
    /// The Z (mm, world coordinates) to which the hole is open at its
    /// full diameter. A drill-point cone below it does not count.
    pub bottom_z: f64,
    /// The user's explicit choice "the hole exists". `false` refuses the
    /// operation: no drilling operation proves this hole.
    pub exists: bool,
}

impl TypedHole {
    /// The hole centre.
    #[must_use]
    pub fn at(&self) -> Point2 {
        Point2::new(self.x, self.y)
    }

    /// The refusal that needs no tool and no region: a number that is not
    /// usable, or the choice "the hole exists" not set.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        let coord = |v: f64| v.is_finite() && v.abs() <= MAX_ABS;
        if !(coord(self.x) && coord(self.y) && coord(self.bottom_z)) {
            return Some(format!(
                "the typed entry point must have finite X, Y and bottom Z within {MAX_ABS:.0} mm - got X {}, Y {}, bottom Z {}",
                self.x, self.y, self.bottom_z
            ));
        }
        if !(self.diameter.is_finite() && self.diameter > 0.0 && self.diameter <= MAX_ABS) {
            return Some(format!(
                "the typed entry point at ({:.3}, {:.3}) must have a diameter above 0 mm - got {}",
                self.x, self.y, self.diameter
            ));
        }
        (!self.exists).then(|| {
            format!(
                "the typed entry point at ({:.3}, {:.3}) has no drilling operation behind it - set \"{HOLE_EXISTS}\" (hole_exists) only if the hole is really there, or remove the point",
                self.x, self.y
            )
        })
    }

    /// The refusal of a hole too narrow for a tool of diameter `tool_d`
    /// with `clearance` (mm) on each side.
    #[must_use]
    pub fn fit_refusal(&self, tool_d: f64, clearance: f64) -> Option<String> {
        let need = tool_d + 2.0 * clearance;
        (!(need.is_finite() && self.diameter >= need - 1e-9)).then(|| {
            format!(
                "the typed entry point at ({:.3}, {:.3}) is {:.3} mm across - under the {need:.3} mm the {tool_d:.3} mm tool needs with {clearance:.3} mm clearance a side",
                self.x, self.y, self.diameter
            )
        })
    }

    /// The refusal of a hole that ends above `lowest_cut` (the Z of the
    /// deepest cut of the operation).
    #[must_use]
    pub fn depth_refusal(&self, lowest_cut: f64) -> Option<String> {
        (!(lowest_cut.is_finite() && self.bottom_z <= lowest_cut + Z_EPS)).then(|| {
            format!(
                "the typed entry point at ({:.3}, {:.3}) is open only to Z {:.3} - above the deepest cut at Z {lowest_cut:.3}",
                self.x, self.y, self.bottom_z
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hole() -> TypedHole {
        TypedHole { x: 1.0, y: -2.0, diameter: 6.0, bottom_z: 10.0, exists: true }
    }

    #[test]
    fn a_typed_hole_without_the_choice_is_refused_by_name() {
        let why = TypedHole { exists: false, ..hole() }.refusal().unwrap_or_default();
        assert!(why.contains("(1.000, -2.000) has no drilling operation behind it"), "{why}");
        assert!(why.contains(HOLE_EXISTS), "{why}");
        assert_eq!(hole().refusal(), None);
    }

    #[test]
    fn a_number_that_is_not_usable_is_refused_before_the_choice_is_read() {
        for bad in [
            TypedHole { x: f64::NAN, ..hole() },
            TypedHole { y: f64::INFINITY, ..hole() },
            TypedHole { bottom_z: 2.0e6, ..hole() },
        ] {
            let why = bad.refusal().unwrap_or_default();
            assert!(why.contains("finite X, Y and bottom Z"), "{why}");
        }
        for d in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let why = TypedHole { diameter: d, ..hole() }.refusal().unwrap_or_default();
            assert!(why.contains("must have a diameter above 0 mm"), "{d}: {why}");
        }
    }

    #[test]
    fn a_hole_too_narrow_is_refused_with_the_numbers() {
        let why = TypedHole { diameter: 4.1, ..hole() }.fit_refusal(4.0, 0.1).unwrap_or_default();
        assert!(why.contains("is 4.100 mm across - under the 4.200 mm the 4.000 mm tool needs with 0.100 mm clearance a side"), "{why}");
        assert_eq!(TypedHole { diameter: 4.2, ..hole() }.fit_refusal(4.0, 0.1), None);
        assert!(hole().fit_refusal(f64::NAN, 0.1).is_some(), "a tool that is not a number fits no hole");
    }

    #[test]
    fn a_hole_too_shallow_is_refused_with_the_numbers() {
        let why = hole().depth_refusal(8.0).unwrap_or_default();
        assert!(why.contains("is open only to Z 10.000 - above the deepest cut at Z 8.000"), "{why}");
        assert_eq!(hole().depth_refusal(10.0), None);
        assert_eq!(hole().depth_refusal(12.0), None);
        assert!(hole().depth_refusal(f64::NAN).is_some());
    }
}
