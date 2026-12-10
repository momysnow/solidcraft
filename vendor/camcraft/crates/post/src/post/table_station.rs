//! A part-in-spindle section on a mill (#4486): the mill spindle holds
//! the stock and turns it, and the section's tool stands on the table at
//! its own work offset. Provenance: our own design (#2580's research) over
//! the public G-code standards (RS-274 / NIST RS274NGC, ISO 6983) and
//! ISO 841's axis convention; the mirror is `invert`'s plane geometry.
//! No vendor material consulted.
//!
//! The stream states the mode with three PARAMs before the section
//! ([`state`]): `PartInSpindle` (the stock's length-offset register, the
//! `H` of `G43 H`), `TableStationSide` (`-X` or `+X`) and
//! `TableStationSpindle` (`M3` or `M4`). `WorkOffset` is then the
//! station's own offset, and the script writes no tool change.
//!
//! The X word. A turning path lies in one meridian half-plane of the
//! spindle axis (the world Z line through the work origin): its radius
//! runs along world X or world Y, whichever way the axis fit pointed. A
//! lathe post reads that radius and writes it as its X; a mill control
//! reads X and Y as they come. So each section is first laid onto the XZ
//! meridian: every point becomes `(origin X + r, origin Y, Z)` with `r`
//! its signed radius, and a YZ arc becomes the XZ arc of the same shape
//! (seen from the plane normal's positive end it runs the other way, so
//! its sense reverses).
//!
//! The control moves the spindle (the part) relative to the table (the
//! tool), so the programmed X is the part's position seen from the tool.
//! A tool on the `-X` side of the part reads the radius as `X = +r`; a
//! tool on the `+X` side reads `X = -r`. So a `+X` section is then
//! mirrored in X about its work origin: coordinates and arc centres
//! negate and an XZ arc reverses. Z is the same on each side.
//!
//! Refused by name, never guessed: a script that does not declare
//! `partInSpindle = true` (it would post the turning work as milling), a
//! malformed register, side or spindle word, a section that does not
//! state its own origin and start point, a flipped or rotated work
//! offset, a constant-surface-speed ask (the mill posts a fixed speed), a
//! threading cycle (no synchronized spindle is written), a point off the
//! meridian, a section that turns from one meridian plane to the other
//! (its radius along X, then along Y), an arc about the spindle axis, a tilted move, probing, a
//! canned cycle off the spindle axis, and everything the mirror refuses.

use serde_json::{Value, json};

use super::PostError;
use super::cnc::Record;
use super::invert::{Flip, Rules, translate_rules};
use super::js::{Script, is_true};
use super::wcs_rotate::chunk_bounds;
use crate::cl::ArcPlane;

/// The PARAM that states the mode: the stock's length-offset register.
pub const MODE: &str = "PartInSpindle";
/// The PARAM that states the station's approach side, `-X` or `+X`.
pub const SIDE: &str = "TableStationSide";
/// The PARAM that states the station's spindle word, `M3` or `M4`.
pub const SPINDLE: &str = "TableStationSpindle";
/// The highest length-offset register the stream may state.
pub const MAX_H_REGISTER: u32 = 9999;
/// Half a micron, the stream's own lattice: a point this near the
/// meridian plane is on it.
const EPS: f64 = 0.0005;

/// State the mode on one operation's records, before its section opens:
/// the stock's register, the station's side word and its spindle word.
/// The words are checked when the stream is posted ([`apply`]).
pub fn state(records: &mut Vec<Record>, h_register: u32, side: &str, spindle: &str) {
    let at = records.iter().position(|r| matches!(r, Record::Section { begin: true })).unwrap_or(records.len());
    let params = [(MODE, json!(f64::from(h_register))), (SIDE, json!(side)), (SPINDLE, json!(spindle))];
    for (k, (name, value)) in params.into_iter().enumerate() {
        records.insert(at.saturating_add(k), Record::Param { name: name.into(), value });
    }
}

/// What one section states, read before anything is changed.
#[derive(Default)]
struct Stated {
    mode: Option<Value>,
    side: Option<Value>,
    spindle: Option<Value>,
    op: String,
    /// `OriginX`, `OriginY`, `StartX`, `StartY`, each when stated finite.
    frame: [Option<f64>; 4],
    motion: bool,
    /// What the mode does not post yet, in the refusal's own words.
    unsupported: Option<&'static str>,
}

const FRAME: [&str; 4] = ["OriginX", "OriginY", "StartX", "StartY"];

fn read(chunk: &[Record]) -> Stated {
    let mut st = Stated::default();
    for r in chunk {
        match r {
            Record::Param { name, value } => match name.as_str() {
                MODE => st.mode = Some(value.clone()),
                SIDE => st.side = Some(value.clone()),
                SPINDLE => st.spindle = Some(value.clone()),
                "OperationName" => st.op = value.as_str().unwrap_or("").to_owned(),
                "WcsFlip" => st.unsupported = Some("a flipped work offset axis cannot be read for a table station - clear the flip on the WCS page"),
                "WcsYaw" => st.unsupported = Some("a rotated work offset cannot be read for a table station - square the WCS to the machine"),
                "SurfaceSpeed" => {
                    st.unsupported = Some(
                        "constant surface speed (G96) is not posted for a part in the mill spindle, which runs at a fixed speed - clear the tool's turning data (its surface speed) and state its rpm",
                    );
                }
                other => {
                    if let Some(k) = FRAME.iter().position(|n| *n == other)
                        && let Some(slot) = st.frame.get_mut(k)
                    {
                        *slot = value.as_f64().filter(|v| v.is_finite());
                    }
                }
            },
            Record::Thread(_) => {
                st.unsupported =
                    Some("a threading cycle needs a spindle-synchronized feed, which is not posted for a part in the mill spindle yet");
            }
            Record::Touch(_) | Record::Guard(_) | Record::Retreat(_) | Record::Found(_) => {
                st.unsupported = Some("probing is not posted with the part in the mill spindle");
                st.motion = true;
            }
            Record::Move(_) | Record::Cycle(_) => st.motion = true,
            _ => {}
        }
    }
    st
}

fn word<'a>(value: Option<&'a Value>, allowed: [&'static str; 2], name: &str, who: &str) -> Result<&'a str, PostError> {
    match value.and_then(Value::as_str) {
        Some(w) if allowed.contains(&w) => Ok(w),
        _ => Err(PostError::Refused(format!(
            "{who}a part-in-spindle section must state {name} as {} or {}, got {}",
            allowed[0],
            allowed[1],
            value.map_or_else(|| "nothing".to_owned(), Value::to_string)
        ))),
    }
}

/// The meridian plane of a section: the radius along world X (the XZ
/// plane) or along world Y (the YZ plane).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Lie {
    Xz,
    Yz,
}

/// Lay one section onto the XZ meridian of the spindle axis through
/// `(ox, oy)`: each point at its signed radius along X, Y on the axis.
/// The whole section lies in ONE meridian plane, fixed by its first point
/// off the axis: a later point in the other plane is a move around the
/// axis, which the laying would fold onto X and so collapse.
fn meridian(chunk: Vec<Record>, [ox, oy, sx, sy]: [f64; 4], who: &str) -> Result<Vec<Record>, PostError> {
    let refuse = |what: &str| PostError::Refused(format!("{who}the part is held in the mill spindle (part-in-spindle mode): {what}"));
    let mut lie: Option<Lie> = None;
    let mut radius = |x: f64, y: f64, what: &str| {
        let (dx, dy) = (x - ox, y - oy);
        let (here, r) = match (dx.abs() <= EPS, dy.abs() <= EPS) {
            (true, true) => return Ok(0.0),
            (true, false) => (Lie::Yz, dy),
            (false, true) => (Lie::Xz, dx),
            (false, false) => {
                return Err(refuse(&format!(
                    "{what} stands off the spindle axis meridian (X and Y both leave the axis) - that is milling work, not turning"
                )));
            }
        };
        match lie {
            Some(l) if l != here => Err(refuse(&format!(
                "{what} leaves the section's meridian plane for the other one (the radius turns between X and Y) - a section lies in one meridian plane of the spindle axis"
            ))),
            _ => {
                lie = Some(here);
                Ok(r)
            }
        }
    };
    let start = radius(sx, sy, "the section's start point")?;
    let mut out = Vec::with_capacity(chunk.len());
    for r in chunk {
        out.push(match r {
            Record::Param { name, .. } if name == "StartX" => Record::Param { name, value: json!(ox + start) },
            Record::Param { name, .. } if name == "StartY" => Record::Param { name, value: json!(oy) },
            Record::Move(mut m) => {
                if m.abc.is_some() {
                    return Err(refuse("a tilted (A/B/C rotary) move is not turning work"));
                }
                if m.center.is_some() {
                    match m.plane {
                        ArcPlane::Xz if (m.y - oy).abs() <= EPS => {}
                        ArcPlane::Yz if (m.x - ox).abs() <= EPS => {}
                        ArcPlane::Xy => return Err(refuse("an arc about the spindle axis is not turning work in the meridian plane")),
                        _ => return Err(refuse("an arc stands off the spindle axis meridian")),
                    }
                }
                let r = radius(m.x, m.y, "a move")?;
                if let Some((a, b)) = m.center {
                    // The centre lies in the section's meridian plane too.
                    if m.plane == ArcPlane::Yz {
                        radius(ox, a, "an arc centre")?;
                        m.center = Some((ox + (a - oy), b));
                        m.ccw = !m.ccw;
                        m.plane = ArcPlane::Xz;
                    } else {
                        radius(a, oy, "an arc centre")?;
                    }
                }
                m.x = ox + r;
                m.y = oy;
                Record::Move(m)
            }
            Record::Cycle(c) if (c.x - ox).abs() > EPS || (c.y - oy).abs() > EPS => {
                return Err(refuse("a canned cycle off the spindle axis would cut a ring into the turning part"));
            }
            other => other,
        });
    }
    Ok(out)
}

/// Check every part-in-spindle section, lay it onto the XZ meridian and
/// mirror each `+X` one about its work origin, or refuse by name. One
/// record out for each record in, so the viewer's move indices hold. A
/// stream that states no mode returns untouched.
pub fn apply(records: Vec<Record>, s: &mut Script) -> Result<Vec<Record>, PostError> {
    let named = |r: &Record| matches!(r, Record::Param { name, .. } if [MODE, SIDE, SPINDLE].contains(&name.as_str()));
    if !records.iter().any(named) {
        return Ok(records);
    }
    let voices = is_true(&s.eval_src("typeof partInSpindle !== 'undefined' && partInSpindle === true")?);
    let spans = chunk_bounds(&records);
    let mut out: Vec<Record> = Vec::with_capacity(records.len());
    let mut it = records.into_iter();
    for (start, end) in spans {
        let chunk: Vec<Record> = it.by_ref().take(end.saturating_sub(start)).collect();
        let st = read(&chunk);
        let who = if st.op.is_empty() { String::new() } else { format!("operation {}: ", st.op) };
        let Some(mode) = &st.mode else {
            if st.side.is_some() || st.spindle.is_some() {
                return Err(PostError::Refused(format!(
                    "{who}the section states a table station but not {MODE} - the stock's length offset register is missing"
                )));
            }
            out.extend(chunk);
            continue;
        };
        let register = mode.as_f64().filter(|h| h.fract() == 0.0 && *h >= 1.0 && *h <= f64::from(MAX_H_REGISTER));
        if register.is_none() {
            return Err(PostError::Refused(format!(
                "{who}the stock's length offset register ({MODE}) must be a whole number from 1 to {MAX_H_REGISTER}, got {mode}"
            )));
        }
        let side = word(st.side.as_ref(), ["-X", "+X"], SIDE, &who)?;
        word(st.spindle.as_ref(), ["M3", "M4"], SPINDLE, &who)?;
        if !voices {
            return Err(PostError::Refused(format!(
                "{who}the part is held in the mill spindle (part-in-spindle mode), but this post script does not declare partInSpindle - it would post the turning work as milling, with a tool change and no table station; use a mill post that writes the stock's G43 H and the stations"
            )));
        }
        if let Some(why) = st.unsupported {
            return Err(PostError::Refused(format!("{who}the part is held in the mill spindle (part-in-spindle mode): {why}")));
        }
        if !st.motion {
            out.extend(chunk);
            continue;
        }
        let frame = match st.frame {
            [Some(ox), Some(oy), Some(sx), Some(sy)] => [ox, oy, sx, sy],
            f => {
                let missing = FRAME.iter().zip(f).find(|(_, v)| v.is_none()).map_or("its frame", |(n, _)| n);
                return Err(PostError::Refused(format!(
                    "{who}a part-in-spindle section must state its own origin and start point, and it does not state {missing}"
                )));
            }
        };
        let laid = meridian(chunk, frame, &who)?;
        if side != "+X" {
            out.extend(laid);
            continue;
        }
        let rules = Rules { probing: false, helix: false, cause: "a +X table station" };
        let mirrored = translate_rules(laid, Flip { x: true, y: false, z: false }, rules)
            .map_err(|why| PostError::Refused(why.join("; ")))?;
        out.extend(mirrored);
    }
    out.extend(it);
    Ok(out)
}

#[cfg(test)]
#[path = "table_station_tests.rs"]
mod tests;
