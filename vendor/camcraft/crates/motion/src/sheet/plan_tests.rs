//! The lead plan's door and the manual cut sequence (#4586), each check
//! pinned on its own: the zero numbers and the per-contour angle at the
//! door, the open-run release order, and the sheet order law as the
//! second reading of the sequence.
//!
//! Provenance: our own tests over our own fixtures.

use super::lead::LeadStyle;
use super::lead_plan::{ContourLead, LeadPlan};
use super::nest;
use super::order::resolve;
use super::Voice;
use crate::geo2d::{Loop, Point2, Region};

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

fn door(plan: LeadPlan) -> String {
    plan.door(Voice::PLASMA, None).expect_err("the door must refuse the plan").to_string()
}

#[test]
fn the_lead_plan_door_refuses_zero_numbers_and_a_bad_override_angle_by_name() {
    let own = |c: ContourLead| LeadPlan { contours: vec![c], ..Default::default() };
    let why = door(own(ContourLead { contour: 0, ..Default::default() }));
    assert!(why.contains("lead override 1: contour numbers start at 1 (it names 0)"), "{why}");
    let why = door(LeadPlan { order: vec![2, 0, 1], ..Default::default() });
    assert!(why.contains("the cut sequence: contour numbers start at 1 (it names 0)"), "{why}");
    for bad in [0.0, 180.0, f64::NAN] {
        let why = door(own(ContourLead { contour: 2, style_out: Some(LeadStyle::Angled(bad)), ..Default::default() }));
        assert!(why.contains("the lead override of contour 2: the angle of an angled lead-out"), "{why}");
    }
    own(ContourLead { contour: 2, style_out: Some(LeadStyle::Angled(45.0)), ..Default::default() })
        .door(Voice::PLASMA, None)
        .expect("a good override angle passes the door");
}

/// A 100 x 60 slab with a 20 x 20 hole: contours 1 and 2.
fn slab_with_hole() -> (Vec<Loop>, Region) {
    let loops = vec![rect(0.0, 0.0, 100.0, 60.0), rect(40.0, 20.0, 60.0, 40.0)];
    (loops.clone(), Region::new(loops).unwrap())
}

#[test]
fn a_sequence_that_cuts_a_ring_before_an_open_run_that_enters_it_is_refused_by_name() {
    let part = Region::new(vec![rect(0.0, 0.0, 100.0, 60.0)]).unwrap();
    // The run enters the slab from above: no ring stands around all of it.
    let run = vec![vec![Point2::new(20.0, 80.0), Point2::new(20.0, 50.0), Point2::new(20.0, 30.0)]];
    let cs = nest::contours(&[rect(0.0, 0.0, 100.0, 60.0)], &run, &part, Voice::PLASMA).unwrap();
    assert!(cs[1].parent.is_none(), "the run has no parent ring");
    let why = resolve(&cs, &[1, 2], Voice::PLASMA).unwrap_err().to_string();
    assert!(
        why.contains("the cut sequence cuts contour 1 (picked contour 1) before contour 2 (open run 1), which lies inside it or touches it"),
        "{why}"
    );
}

#[test]
fn the_sheet_order_law_reads_the_sequence_again_by_its_own_nesting() {
    let (loops, part) = slab_with_hole();
    let mut cs = nest::contours(&loops, &[], &part, Voice::PLASMA).unwrap();
    assert_eq!(cs[1].parent, Some(0));
    // Lose the parent link: the nesting check of the sequence sees no
    // ring around the hole. The sheet order law reads the geometry.
    cs[1].parent = None;
    let why = resolve(&cs, &[1, 2], Voice::PLASMA).unwrap_err().to_string();
    assert!(why.contains("the cut sequence is refused by the sheet order law"), "{why}");
    assert_eq!(resolve(&cs, &[2, 1], Voice::PLASMA).unwrap(), vec![1, 0]);
}
