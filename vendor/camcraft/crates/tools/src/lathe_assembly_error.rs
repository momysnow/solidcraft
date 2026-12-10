//! #3643: why a lathe tool assembly is refused. Each refusal names the
//! component, or the value, that it is about. Our own wording.

use crate::lathe_holder::LatheBodyError;
use crate::tool_assembly::AssemblyError;

/// Why a lathe assembly is refused.
#[derive(Clone, Debug, PartialEq)]
pub enum LatheAssemblyError {
    /// A refusal of the component chain (fits, frames, ports, cycles).
    Assembly(AssemblyError),
    NotInsert {
        name: String,
    },
    NoSeat {
        name: String,
    },
    NoNose {
        name: String,
        code: String,
    },
    Orientation {
        q: u8,
    },
    NeedOrientation {
        name: String,
        coupling: String,
    },
    /// A VDI sleeve whose bore `port` does not run along the sleeve's
    /// own +Z: the bar's station is not stated.
    OffAxisBore {
        name: String,
        port: String,
    },
    /// The bar or adapter `name` in the bore `port` of `holder` (a
    /// sleeve or an adapter) has no seat (`why`): no stated bore stop and
    /// no stated overhang, or a seat so deep that the cutting point sits
    /// in the bore.
    SleeveSeat {
        name: String,
        holder: String,
        port: String,
        why: &'static str,
    },
    /// The stated overhang `overhang` mm of `name` in the bore `port` of
    /// `holder` is refused (`why`).
    BarOverhang {
        name: String,
        holder: String,
        port: String,
        overhang: f64,
        why: &'static str,
    },
    /// The insert's parent `name` does not run along the axis of the
    /// root `root` (a sleeve, or an adapter between them turns it across).
    OffAxisBar {
        name: String,
        root: String,
    },
    /// The cutting point of the insert `name` stands `side` mm off the
    /// axis of its bar `bar` along the turning +X, on the side that the
    /// orientation `q` does not cut toward (a bar turned half a turn).
    CutSide {
        name: String,
        bar: String,
        side: f64,
        q: u8,
    },
    /// The cutting point of the insert `name` stands `off` mm off the
    /// turning plane (centre height).
    OffCentre {
        name: String,
        off: f64,
    },
    Station(LatheBodyError),
    SpunBody {
        name: String,
    },
    /// A component with no lathe body in a stack where another component
    /// states one: its steel would go into no clearance band.
    NoBody {
        name: String,
    },
    /// A body point stands `reach` mm along the cutting direction on
    /// `axis`, past the insert's cutting line at `nose` mm.
    BodyPastEdge {
        name: String,
        axis: char,
        reach: f64,
        nose: f64,
    },
    Clearance(LatheBodyError),
}

impl core::fmt::Display for LatheAssemblyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Assembly(e) => write!(f, "{e}"),
            Self::NotInsert { name } => {
                write!(f, "the cutting item '{name}' is not an insert - a lathe assembly cuts with an insert in a seat")
            }
            Self::NoSeat { name } => write!(f, "the insert '{name}' does not sit in an insert seat"),
            Self::NoNose { name, code } => write!(
                f,
                "the insert '{name}' ({code}) states no nose radius - a turning insert needs a corner radius more than 0 mm"
            ),
            Self::Orientation { q } => write!(f, "the lathe orientation {q} is not valid - it takes 1 to 8"),
            Self::NeedOrientation { name, coupling } => write!(
                f,
                "the orientation of '{name}' cannot be derived from its coupling {coupling} - state the orientation (1 to 8)"
            ),
            Self::OffAxisBore { name, port } => write!(
                f,
                "the bore '{port}' of the sleeve '{name}' does not run along the sleeve's axis - a boring-bar sleeve \
                 holds its bar along the spindle, and no other lathe station is stated yet"
            ),
            Self::SleeveSeat { name, holder, port, why } => {
                write!(f, "'{name}' in the bore '{port}' of '{holder}' has no seat: {why}")
            }
            Self::BarOverhang { name, holder, port, overhang, why } => write!(
                f,
                "the overhang {overhang:.3} mm of '{name}' in the bore '{port}' of '{holder}' is refused: {why}"
            ),
            Self::OffAxisBar { name, root } => write!(
                f,
                "'{name}' does not run along the axis of '{root}' - a bar in a sleeve or a bore runs \
                 along the spindle, and no other lathe station is stated yet"
            ),
            Self::CutSide { name, bar, side, q } => write!(
                f,
                "the cutting point of the insert '{name}' stands {side:.3} mm from the axis of '{bar}' in X, on the \
                 side that orientation {q} does not cut toward - check the turn of the bar in its bore (half a turn \
                 mirrors it), the seat frame or the orientation"
            ),
            Self::OffCentre { name, off } => write!(
                f,
                "the cutting point of the insert '{name}' stands {off:.3} mm off centre height (the turning plane; \
                 at most {tol} mm) - check the turn of the bar in its bore, the seat frame or the station",
                off = off.abs(),
                tol = super::CENTRE_TOL
            ),
            Self::Station(e) => write!(f, "the lathe station is refused: {e}"),
            Self::SpunBody { name } => write!(
                f,
                "'{name}' has a revolved body - a lathe component's body is a box or a mesh, because it does not turn"
            ),
            Self::NoBody { name } => write!(
                f,
                "'{name}' has no lathe body, but another component of the stack has one - the clearance is read on \
                 every body of the stack together, so give '{name}' a body (or remove the bodies of all components)"
            ),
            Self::BodyPastEdge { name, axis, reach, nose } => write!(
                f,
                "the body of '{name}' reaches {reach:.3} mm from the nose centre along the cutting direction in {axis}, \
                 past the insert's cutting line at {nose:.3} mm - check the hand, the orientation or the seat frame"
            ),
            Self::Clearance(e) => write!(f, "the lathe assembly's body is refused: {e}"),
        }
    }
}

impl std::error::Error for LatheAssemblyError {}

impl From<AssemblyError> for LatheAssemblyError {
    fn from(e: AssemblyError) -> Self {
        Self::Assembly(e)
    }
}
