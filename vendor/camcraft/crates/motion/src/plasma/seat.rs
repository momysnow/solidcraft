//! The seat of a plasma cut on a regular closed contour (#670, #3334,
//! #4586): where the cut starts on the kerf ring - a start pick, an
//! outside corner, the point nearest the plate edge, or the middle of
//! the longest edge - and the lead-in, the ride and the lead-out laid
//! from it, with the programmed contour under G41/G42, and the corner
//! loops and the overcut of the contour (#4584).
//!
//! Provenance: moved out of `plasma::emit` (the leads and the G41/G42
//! entry rule, see the module head of `super`); the lead styles, the
//! corner start and the edge start are `crate::sheet::lead` and
//! `crate::sheet::start` (#4586); the corner loops and the overcut are
//! `crate::sheet::corner` (#4584). Our own code.

use crate::cl::{CompSide, ContourRole};
use crate::geo2d::{Point2, Region};
use crate::machining2d::GenError;
use crate::path_picks::PickRole;
use crate::sheet::corner::{self, overcut_tail, ride_looped_spans, Detour};
use crate::sheet::lead::{cross, lead, ride, LeadAsk, Piece, LEAD_TRIES};
use crate::sheet::lead_plan::ContourLeads;
use crate::sheet::nest::Contour;
use crate::sheet::ring::{dist, longest_mid, nearest, unit, walk_from};
use crate::sheet::start::{corner_seats, edge_lead, edge_seat, CORNER_MIN_TURN};
use crate::sheet::Voice;

use super::picks::{length, run_on, Ask};
use super::PlasmaParams;

/// What a lead must stay clear of, and the plate that an edge start
/// leaves: the part grown by the kerf radius, and the plate outline.
#[derive(Clone, Copy)]
pub(super) struct Ground<'a> {
    pub forbidden: Option<&'a Region>,
    pub plate: Option<&'a Region>,
}

/// One closed contour to seat: its kerf `ring`, its leads and its picks.
pub(super) struct Seat<'a> {
    pub c: &'a Contour,
    pub ring: &'a [Point2],
    pub p: &'a PlasmaParams,
    pub leads: ContourLeads,
    pub ask: Ask,
    pub ground: Ground<'a>,
    pub label: &'a str,
}

/// A seated cut: the pierce, the lit pieces (the lead-in, the ride, the
/// lead-out), the programmed contour under control compensation, and
/// how many pieces each lead is.
pub(super) struct Seated {
    pub pierce: Point2,
    pub lit: Vec<Piece>,
    pub comp: Option<(CompSide, Vec<Piece>)>,
    pub n_in: usize,
    pub n_out: usize,
    /// The corner loops of the ride (#4584), from the start of the ride.
    pub detours: Vec<Detour>,
}

fn invalid(why: String) -> GenError {
    Voice::PLASMA.invalid(why)
}

/// Why a seat gives no cut: no room for a lead there - another start
/// can still have room - or a law of the contour's finish (#4584: the
/// overcut, the corner loops, an exit inside the overcut), which a
/// corner start never steps round in silence.
enum Miss {
    Room(GenError),
    Law(GenError),
}

impl From<Miss> for GenError {
    fn from(m: Miss) -> Self {
        match m {
            Miss::Room(e) | Miss::Law(e) => e,
        }
    }
}

impl Seat<'_> {
    fn ccw(&self) -> bool {
        (self.c.role == ContourRole::Inner) != self.p.reversed
    }

    /// Choose the start and lay the cut. A pick is never moved. A corner
    /// start falls back to the automatic start, with a note, when no
    /// outside corner has room. An edge start with no clear path from the
    /// plate edge is refused by name.
    pub(super) fn lay(&self, notes: &mut Vec<String>) -> Result<Seated, GenError> {
        let label = self.label;
        if self.p.leads.edge_start {
            return self.lay_from_edge(notes);
        }
        if let Some(q) = self.ask.start {
            let (seg, s) = nearest(self.ring, q.foot);
            return self.at(seg, s, None, notes);
        }
        if self.leads.corner_start {
            let seats = corner_seats(self.c, self.ring, self.p.kerf * 0.5, self.ccw());
            for (seg, s) in &seats {
                let mut own = Vec::new();
                match self.try_at(*seg, *s, None, &mut own) {
                    Ok(done) => {
                        notes.extend(own);
                        notes.push(format!(
                            "plasma: {label} starts at its outside corner near X{:.3} Y{:.3} - the pierce mark stands in the scrap beside the corner",
                            s.x, s.y
                        ));
                        return Ok(done);
                    }
                    // #4584: a law of the finish is refused by name, not
                    // stepped round to another start.
                    Err(Miss::Law(e)) => return Err(e),
                    Err(Miss::Room(_)) => {}
                }
            }
            notes.push(if seats.is_empty() {
                format!("plasma: {label} has no outside corner of {CORNER_MIN_TURN:.0} degrees or more - it keeps the automatic start")
            } else {
                format!("plasma: {label} has no outside corner with room for its leads - it keeps the automatic start")
            });
        }
        let (seg, s) = longest_mid(self.ring);
        self.at(seg, s, None, notes)
    }

    /// The plate outline that an edge start reads - refused by name when
    /// the setup gives none, never a guessed edge.
    fn plate(&self) -> Result<&Region, GenError> {
        self.ground.plate.ok_or_else(|| {
            invalid(format!(
                "{}: an edge start needs the outline of the plate, and the setup gives no stock to read it from - define the stock, or clear the edge start",
                self.label
            ))
        })
    }

    /// The waste side of travel `t`: the ring's interior is on the left
    /// of a CCW walk; a hole's waste is its interior, an outline's its
    /// exterior.
    fn waste(&self, t: Point2) -> Point2 {
        if (self.c.role == ContourRole::Inner) == self.ccw() { Point2::new(-t.y, t.x) } else { Point2::new(t.y, -t.x) }
    }

    /// The one entry rule of a closed cut (#4586, #4585), for a whole
    /// contour and for each stretch of a tabbed one: the pierce and the
    /// lead-in onto `ask.s`. `edge` is the pierce point of an edge start -
    /// the lead-in is then the straight line from off the plate, already
    /// judged for room. `None` when the lead finds no room.
    fn enter(&self, ask: LeadAsk, edge: Option<Point2>, tries: u32, notes: &mut Vec<String>, label: &str) -> Option<(Point2, Vec<Piece>)> {
        match edge {
            // A start that stands off the plate already needs no lead.
            Some(pierce) if dist(pierce, ask.s) <= 1e-9 => Some((ask.s, Vec::new())),
            Some(pierce) => Some((pierce, vec![Piece::Line(ask.s)])),
            None => lead(ask, self.ground.forbidden, tries, notes, ("plasma", label)),
        }
    }

    /// One stretch of a tabbed contour (#4585), `run` in the direction of
    /// travel, through the entry rule of each closed contour: the leads
    /// of `self.leads` (the contour's override applied), and under an
    /// edge start a straight lead from off the plate onto the start of
    /// the stretch - refused by name when the plate is not known or no
    /// clear path reaches that start. `here` names the stretch.
    pub(super) fn stretch(&self, run: &[Point2], here: &str, notes: &mut Vec<String>) -> Result<Seated, GenError> {
        let (leads, forbidden) = (self.leads, self.ground.forbidden);
        let (&[s, after, ..], &[.., before, e]) = (run, run) else {
            return Err(invalid(format!("{here} lays down no cut")));
        };
        let edge = if self.p.leads.edge_start {
            let plate = self.plate()?;
            Some(edge_lead(s, plate, forbidden, self.p.kerf * 0.5).ok_or_else(|| {
                invalid(format!(
                    "{here}: the edge start finds no clear straight path from the plate edge to the start of this stretch - each stretch between two tabs starts off the plate on its own; move the tab, take the tabs off this contour, or clear the edge start"
                ))
            })?)
        } else {
            None
        };
        let (t_in, t_out) = (unit(s, after), unit(before, e));
        let ask_in = LeadAsk { s, t: t_in, n: self.waste(t_in), len: leads.lead_in, style: leads.style_in, entry: true };
        let ask_out = LeadAsk { s: e, t: t_out, n: self.waste(t_out), len: leads.lead_out, style: leads.style_out, entry: false };
        let refuse = |end: &str| invalid(format!("{here}: the lead-{end} beside a tab finds no room - move the tab, or shorten the lead"));
        let (pierce, lead_in) = self.enter(ask_in, edge, LEAD_TRIES, notes, here).ok_or_else(|| refuse("in"))?;
        let (_, lead_out) = lead(ask_out, forbidden, LEAD_TRIES, notes, ("plasma", here)).ok_or_else(|| refuse("out"))?;
        let (n_in, n_out) = (lead_in.len(), lead_out.len());
        let mut lit = lead_in;
        lit.extend(ride(run));
        lit.extend(lead_out);
        Ok(Seated { pierce, lit, comp: None, n_in, n_out, detours: Vec::new() })
    }

    /// The edge start: a straight lead from off the plate to the start
    /// pick, or to the point of the ring with the shortest clear lead.
    fn lay_from_edge(&self, notes: &mut Vec<String>) -> Result<Seated, GenError> {
        let (label, r) = (self.label, self.p.kerf * 0.5);
        let plate = self.plate()?;
        let (seg, s, pierce) = if let Some(q) = self.ask.start {
            let (seg, s) = nearest(self.ring, q.foot);
            let pierce = edge_lead(s, plate, self.ground.forbidden, r).ok_or_else(|| {
                invalid(format!(
                    "{}: the edge start of {label} finds no clear straight path from the plate edge to this point - pick a point that faces the plate edge, or clear the start point",
                    q.at(PickRole::Start)
                ))
            })?;
            (seg, s, pierce)
        } else {
            edge_seat(self.ring, plate, self.ground.forbidden, r).ok_or_else(|| {
                invalid(format!(
                    "{label}: the edge start finds no clear straight path from the plate edge onto this contour - a part or the plate itself stands in the way; move the contour to the plate edge, or clear the edge start"
                ))
            })?
        };
        let done = self.at(seg, s, Some(pierce), notes)?;
        notes.push(if dist(pierce, s) <= 1e-9 {
            format!(
                "plasma: {label} starts off the plate edge at X{:.3} Y{:.3}, where its cut stands off the plate - no lead-in and no pierce through the plate",
                s.x, s.y
            )
        } else {
            format!(
                "plasma: {label} starts off the plate edge at X{:.3} Y{:.3} - a straight lead-in of {:.3} mm onto the contour, with no pierce through the plate",
                pierce.x,
                pierce.y,
                dist(pierce, s)
            )
        });
        Ok(done)
    }

    /// Lay the cut from `s` on edge `seg` of the ring. `edge` is the
    /// pierce point of an edge start: the lead-in is then the straight
    /// line from it, already judged for room.
    fn at(&self, seg: usize, s: Point2, edge: Option<Point2>, notes: &mut Vec<String>) -> Result<Seated, GenError> {
        self.try_at(seg, s, edge, notes).map_err(GenError::from)
    }

    /// [`Self::at`], with the kind of each refusal kept apart.
    fn try_at(&self, seg: usize, s: Point2, edge: Option<Point2>, notes: &mut Vec<String>) -> Result<Seated, Miss> {
        let Seat { c, ring, p, leads, ask, label, .. } = self;
        let (ask, forbidden) = (*ask, self.ground.forbidden);
        let ccw = self.ccw();
        let walk = walk_from(ring, seg, s, ccw);
        // #3334: the cut runs on past its start to the exit pick; `e` is
        // where it leaves the ring (the start itself with no exit pick).
        // #4584: with no exit pick the overcut is that run-on; an exit pick
        // stands at or past the overcut, the small hole's overburn law.
        let ext = match ask.exit {
            None => overcut_tail(&walk, p.finish.overcut, Voice::PLASMA, label).map_err(Miss::Law)?,
            Some(q) => run_on(&walk, nearest(ring, q.foot).1),
        };
        if let Some(q) = ask.exit
            && length(s, &ext) + 1e-9 < p.finish.overcut
        {
            return Err(Miss::Law(invalid(format!(
                "{}: the exit stands {:.3} mm past the start of {label}, inside its {:.3} mm overcut - move the exit point farther along the cut, shorten the overcut, or clear the exit point",
                q.at(PickRole::Exit),
                length(s, &ext),
                p.finish.overcut
            ))));
        }
        let e = ext.last().copied().unwrap_or(s);
        let before_e = if ext.len() >= 2 { ext[ext.len() - 2] } else { s };
        let t_in = unit(s, walk.get(1).copied().unwrap_or(s));
        let t_out = if ext.is_empty() { unit(walk[walk.len().saturating_sub(2)], s) } else { unit(before_e, e) };
        let (n_in, n_out) = (self.waste(t_in), self.waste(t_out));
        // A pick is never moved: a lead with no room at a picked point is
        // refused in the pick's name. The automatic seam keeps its words.
        let refuse = |end: &str| {
            let start = ask.start.map(|q| (q.at(PickRole::Start), "start"));
            let exit = ask.exit.map(|q| (q.at(PickRole::Exit), "exit"));
            match if end == "in" { start } else { exit.or(start) } {
                Some((at, what)) if end == "in" => invalid(format!(
                    "{at}: the lead-in of {label} finds no room beside the part there - the pierce would fall on the part; pick another point on the profile, shorten the lead-in, or clear the {what} point"
                )),
                Some((at, what)) => invalid(format!(
                    "{at}: the lead-out of {label} finds no room beside the part there - the torch would go off over the part; pick another point on the profile, shorten the lead-out, or clear the {what} point"
                )),
                None => invalid(format!(
                    "{label}: the lead-{end} finds no room beside the part - shorten it, or cut this contour with the leads off"
                )),
            }
        };
        // Under G41/G42 each lead is a straight line, tried one time: its
        // length is the entry rule's.
        let (style_in, style_out, tries) = if p.control_comp {
            (leads.style_in.straightened(), leads.style_out.straightened(), 1)
        } else {
            (leads.style_in, leads.style_out, LEAD_TRIES)
        };
        let ask_in = LeadAsk { s, t: t_in, n: n_in, len: leads.lead_in, style: style_in, entry: true };
        let ask_out = LeadAsk { s: e, t: t_out, n: n_out, len: leads.lead_out, style: style_out, entry: false };
        let (pierce, lead_in) = self.enter(ask_in, edge, tries, notes, label).ok_or_else(|| Miss::Room(refuse("in")))?;
        let (_, lead_out) = lead(ask_out, forbidden, tries, notes, ("plasma", label)).ok_or_else(|| Miss::Room(refuse("out")))?;
        let mut lit = lead_in.clone();
        // #4584: the ride with a loop at each sharp outside corner, then
        // the overcut (or the run-on to the exit pick).
        let looped = corner::Seat { c, r: p.kerf * 0.5, ccw, forbidden, voice: Voice::PLASMA, label };
        let (ridden, detours) = ride_looped_spans(&walk, p.finish.corner_loops.as_ref(), looped, notes).map_err(Miss::Law)?;
        lit.extend(ridden);
        lit.extend(ext.iter().copied().map(Piece::Line));
        if ask.exit.is_none() && !ext.is_empty() {
            notes.push(format!("plasma: {label} is cut on {:.3} mm past its start (overcut)", p.finish.overcut));
        }
        lit.extend(lead_out.iter().copied());
        if let Some(q) = ask.start {
            notes.push(format!("plasma: {label} starts at the {} - the lead-in lands on its projection on the profile", q.at(PickRole::Start)));
        }
        if let Some(q) = ask.exit {
            notes.push(format!(
                "plasma: {label} runs on {:.3} mm past its start to the {} - the lead-out and the torch off are there",
                length(s, &ext),
                q.at(PickRole::Exit)
            ));
        }
        let comp = if p.control_comp {
            // G41/G42: the control offsets the PART contour; the engage and
            // cancel blocks are the straight leads to and from it.
            let (nseg, s_nom) = nearest(&c.pts, s);
            let nominal = walk_from(&c.pts, nseg, s_nom, ccw);
            let far = lead_out.last().map_or(s, |q| q.to());
            let mut prog = vec![Piece::Line(s_nom)];
            prog.extend(ride(&nominal));
            prog.push(Piece::Line(far));
            let left = cross(t_in, n_in) > 0.0;
            Some((if left { CompSide::Left } else { CompSide::Right }, prog))
        } else {
            None
        };
        Ok(Seated { pierce, lit, comp, n_in: lead_in.len(), n_out: lead_out.len(), detours })
    }
}
