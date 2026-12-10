//! #5730: a stand-in axial dive into the stock on a planar ladder that is
//! not start-side - the asked entry (Helix, Ramp at an angle, the level
//! transition Ramp, Arc) does not fit at a level - is one operation warning
//! that names the stand-in plunge, never a note only; the motion is kept.
//! Provenance: our own rule (#5730, after #3884) and the Prime Directive.
//! Gate map: covers camcraft_motion::machining2d (entry_warn, descent, descent_dive).

use camcraft_motion::cl::Toolpath;
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::{Approach, Links};
use camcraft_motion::machining2d::{PocketParams, PocketStrategy, entry_warnings, is_stand_in_dive, pocket};
use camcraft_motion::verify::Warning;

fn rect(w: f64, h: f64) -> Region {
    Region::new(vec![
        Loop::new(vec![Point2::new(0.0, 0.0), Point2::new(w, 0.0), Point2::new(w, h), Point2::new(0.0, h)]).unwrap(),
    ])
    .unwrap()
}

fn params(entry: Entry3D, links: Links) -> PocketParams {
    PocketParams {
        blend_radius: None,
        links,
        tool_diameter: 6.0,
        stepover: 3.0,
        stock_to_leave: 0.0,
        clearance_z: 5.0,
        retract_z: None,
        top_z: 0.0,
        bottom_z: -4.0,
        stepdown: 2.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy: PocketStrategy::Zigzag,
        entry,
        helix_radius: 2.0,
        optimal_load: camcraft_motion::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
    }
}

fn run(w: f64, h: f64, entry: Entry3D, links: Links) -> Toolpath {
    pocket(&rect(w, h), &params(entry, links)).expect("a legal pocket")
}

/// The stand-in dive warnings of `t`, each with its text.
fn dive_warnings(t: &Toolpath) -> Vec<(usize, String)> {
    entry_warnings(t, false)
        .into_iter()
        .filter_map(|w| match w {
            Warning::StandInDive { dives, .. } => {
                assert!(!w.blocks_post(), "advisory: the dive is legal for a centre-cutting tool");
                Some((dives, w.to_string()))
            }
            _ => None,
        })
        .collect()
}

/// One warning that counts the named dives and names the stand-in plunge.
fn assert_warned(case: &str, t: &Toolpath, why: &str) {
    let named = t.notes.iter().filter(|n| is_stand_in_dive(n)).count();
    assert!(named >= 1 && t.notes.iter().any(|n| n.contains(why) && is_stand_in_dive(n)), "{case}: the dive is named: {:?}", t.notes);
    let w = dive_warnings(t);
    assert_eq!(w.len(), 1, "{case}: one stand-in dive warning, not a note only: {:?}", t.notes);
    let (dives, text) = &w[0];
    assert_eq!(*dives, named, "{case}: the warning counts each named dive");
    assert!(text.contains("stand-in axial plunge") && text.contains("plunge feed"), "{case}: {text}");
    assert!(t.is_chained() && t.all_finite(), "{case}: the motion is kept");
}

fn angled() -> Links {
    Links { approach: Approach { ramp_angle: 2.0, ..Approach::DEFAULT }, ..Links::PLANAR }
}

/// Case 1: Helix where no helix and no 3 deg ramp along the first cut fit.
#[test]
fn a_helix_that_fits_nowhere_warns_of_its_stand_in_dive() {
    let t = run(6.05, 6.05, Entry3D::Helix, Links::PLANAR);
    assert_warned("helix", &t, "the widened disc fits nowhere at this level");
}

/// Case 2: Ramp at a set angle on a first cut too short for it.
#[test]
fn an_angled_ramp_on_a_short_first_cut_warns_of_its_stand_in_dive() {
    let t = run(6.2, 6.2, Entry3D::Ramp, angled());
    assert_warned("ramp", &t, "the first cut is too short for the entry ramp's angle and length");
}

/// Case 3: the level-transition Ramp on a first cut too short for it (the
/// first level's selected Plunge fits and is not a stand-in).
#[test]
fn a_transition_ramp_on_a_short_first_cut_warns_of_its_stand_in_dive() {
    let trans = Links { transition: Some(Entry3D::Ramp), ramp_angle: 1.0, ..Links::PLANAR };
    let t = run(6.2, 6.2, Entry3D::Plunge, trans);
    assert_warned("transition ramp", &t, "the first cut is too short to ramp at the angle");
}

/// Case 4: an Arc lead that does not fit.
#[test]
fn an_arc_lead_that_does_not_fit_warns_of_its_stand_in_dive() {
    let t = run(6.5, 6.5, Entry3D::Arc, Links::PLANAR);
    assert_warned("arc", &t, "the arc's lead room is blocked");
}

/// Control: where the asked entry fits, no dive is named and no warning
/// is posted.
#[test]
fn an_entry_that_fits_posts_no_stand_in_dive_warning() {
    for (case, t) in [
        ("helix", run(40.0, 30.0, Entry3D::Helix, Links::PLANAR)),
        ("angled ramp", run(6.5, 6.5, Entry3D::Ramp, angled())),
        ("plunge", run(40.0, 30.0, Entry3D::Plunge, Links::PLANAR)),
    ] {
        assert!(!t.notes.iter().any(|n| is_stand_in_dive(n)), "{case}: {:?}", t.notes);
        assert_eq!(dive_warnings(&t), Vec::new(), "{case}: no stand-in dive warning");
    }
}
