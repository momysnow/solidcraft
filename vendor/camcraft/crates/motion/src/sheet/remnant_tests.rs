//! The final phase of a sheet cut (#4588): the crop cut and the
//! skeleton chops ride after every part cut, each lit move keeps its
//! kerf off the parts, and a plasma path lights its torch over them.
//!
//! Provenance: our own tests over our own fixtures.

use camcraft_geometry::nesting::remnant::{
    CropSpec, CropStyle, FinalCut, FinalCutKind, RemnantPlan, RemnantRequest, RemnantSide, SkeletonGrid, kerf_region,
    plan_remnant,
};
use camcraft_geometry::nesting::{ClearanceMode, PartInput, RotationMode, SheetInput, SheetPlacement, nest};

use super::remnant::{FinalPhase, append_final_phase};
use super::Voice;
use crate::cl::{ContourRole, MoveKind, Toolpath};
use crate::geo2d::{Loop, Point2, Region};
use crate::machining2d::GenError;
use crate::plasma::{PlasmaParams, SMALL_HOLE_DIA, SMALL_HOLE_FEED, plasma_profile};
use crate::waterjet::{LeadShape, OpenSide, WaterjetParams, waterjet_profile};

const KERF: f64 = 1.5;
const CLEARANCE: f64 = 3.0;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)]).unwrap()
}

/// Five plates nested on a 300 x 200 sheet, and the remnant plan: a
/// 40 mm skeleton grid, then a two-step crop cut.
fn nested() -> (SheetPlacement, RemnantPlan, Vec<Loop>, Region) {
    let sheet = SheetInput {
        width: 300.0,
        height: 200.0,
        edge_margin: 8.0,
        cut_width: KERF,
        part_gap: 12.0,
        allow_parts_in_holes: false,
        clearance_mode: ClearanceMode::SeparateCuts,
    };
    let parts = vec![
        PartInput::closed("plate", 3, rect(0.0, 0.0, 60.0, 50.0), vec![]).with_rotation(RotationMode::Locked),
        PartInput::closed("bar", 2, rect(0.0, 0.0, 90.0, 25.0), vec![]).with_rotation(RotationMode::Locked),
    ];
    let report = nest(&sheet, &parts).unwrap().strict().unwrap();
    assert_eq!(report.sheet_count, 1);
    let placement = report.sheets.into_iter().next().unwrap();
    let req = RemnantRequest {
        kerf: KERF,
        clearance: CLEARANCE,
        crop: Some(CropSpec { side: RemnantSide::Right, style: CropStyle::Stepped { steps: 2 }, min_width: 10.0 }),
        skeleton: Some(SkeletonGrid { cell_x: 40.0, cell_y: 40.0, min_cut: 4.0 }),
    };
    let plan = plan_remnant(&sheet, &placement, &req).unwrap();
    let loops: Vec<Loop> = placement.placements.iter().filter_map(|p| p.outer.clone()).collect();
    assert_eq!(loops.len(), 5);
    let part = Region::new(loops.clone()).unwrap();
    (placement, plan, loops, part)
}

fn jet() -> WaterjetParams {
    WaterjetParams {
        kerf: KERF,
        control_comp: false,
        reversed: false,
        lead_shape: LeadShape::Straight,
        lead_in: 3.0,
        lead_out: 0.0,
        open_side: OpenSide::Center,
        tabs: None,
        pierce_time: 1.0,
        abrasive_delay: 0.5,
        linearize: None,
        feed: 300.0,
        clearance_z: 10.0,
        cut_z: 0.0,
        model_excess: 0.0,
        voice: Voice::WATERJET,
        finish: Default::default(),
    }
}

fn torch() -> PlasmaParams {
    PlasmaParams {
        kerf: KERF,
        control_comp: false,
        reversed: false,
        lead_in: 3.0,
        lead_out: 0.0,
        small_hole_dia: SMALL_HOLE_DIA,
        small_hole_feed: SMALL_HOLE_FEED,
        overburn: 2.0,
        thickness: 6.0,
        feed: Some(2500.0),
        clearance_z: 10.0,
        cut_z: 0.0,
        pierce_height: None,
        cut_height: None,
        pierce_delay: None,
        model_excess: 0.0,
        file_tolerance: false,
        rules: Default::default(),
        tabs: None,
        leads: Default::default(),
        finish: Default::default(),
    }
}

fn phase(voice: Voice, feed: Option<f64>) -> FinalPhase {
    FinalPhase { kerf: KERF, feed, clearance_z: 10.0, cut_z: 0.0, model_excess: 0.0, voice }
}

fn refused(r: Result<super::remnant::Sequenced, GenError>) -> String {
    match r {
        Err(e) => e.to_string(),
        Ok(_) => panic!("expected a refusal"),
    }
}

/// The lit moves of one span, read back as a cut: the Region proof
/// judges what the path cuts, not what the plan asked.
fn cut_of(path: &Toolpath, on: usize, off: usize, kind: FinalCutKind) -> FinalCut {
    let mut points = vec![Point2::new(path.moves[on].from.x, path.moves[on].from.y)];
    points.extend(path.moves[on..=off].iter().map(|m| Point2::new(m.to.x, m.to.y)));
    FinalCut { kind, points }
}

#[test]
fn the_final_phase_rides_after_each_part_cut_and_never_enters_a_part() {
    let (placement, plan, loops, part) = nested();
    let parts = waterjet_profile(&loops, &[], &part, &jet()).unwrap();
    let n = parts.moves.len();
    let out = append_final_phase(parts.clone(), &plan.cuts, &part, &phase(Voice::WATERJET, Some(300.0))).unwrap();

    // After the part cuts: the part moves are the unchanged head.
    assert_eq!(&out.path.moves[..n], &parts.moves[..]);
    assert!(out.path.is_chained() && out.path.all_finite());
    assert_eq!(out.spans.len(), plan.cuts.len());
    assert!(out.spans.iter().all(|s| s.on >= n && s.on <= s.off));
    let last_part_feed = parts.moves.iter().rposition(|m| m.kind != MoveKind::Rapid).unwrap();
    assert!(out.spans.iter().all(|s| s.on > last_part_feed));

    // The chops first, the crop cut last, and both are present.
    let first_crop = out.spans.iter().position(|s| s.kind == FinalCutKind::Crop).unwrap();
    assert!(first_crop > 0);
    assert!(out.spans[..first_crop].iter().all(|s| s.kind == FinalCutKind::SkeletonChop));
    assert!(out.spans[first_crop..].iter().all(|s| s.kind == FinalCutKind::Crop));

    // Each span is pierced from a rapid and is lit at the cut plane only.
    for s in &out.spans {
        assert_eq!(out.path.moves[s.on - 1].kind, MoveKind::Rapid);
        assert!(out.path.moves[s.on..=s.off].iter().all(|m| m.kind == MoveKind::Feed && m.to.z == 0.0 && m.feed == Some(300.0)));
    }
    assert_eq!(out.path.moves.last().unwrap().to.z, 10.0, "the path ends at the clearance plane");

    // The Region proof over the moves: zero kerf incursion into any
    // placed part, and none into the severed remnant.
    let cuts: Vec<FinalCut> = out.spans.iter().map(|s| cut_of(&out.path, s.on, s.off, s.kind)).collect();
    let kerf = kerf_region(&cuts, KERF).unwrap();
    assert!(kerf.area() > 0.0);
    for p in &placement.placements {
        let hit = kerf.intersect(&p.cut_footprint).unwrap();
        assert!(hit.is_empty(), "the kerf enters {}#{}: {} mm2", p.part_id, p.instance_index, hit.area());
    }
    assert!(kerf.intersect(&part.offset(CLEARANCE).unwrap()).unwrap().is_empty());
    assert!(kerf.intersect(&plan.remnant).unwrap().is_empty());
    assert!(!plan.remnant.is_empty());
    assert!(out.path.notes.iter().any(|n| n.contains("final phase")), "{:?}", out.path.notes);
}

#[test]
fn a_plasma_path_lights_the_torch_over_each_final_cut() {
    let (_, plan, loops, part) = nested();
    let parts = plasma_profile(&loops, &[], &part, &torch()).unwrap();
    let before = parts.plasma.clone().unwrap();
    let out = append_final_phase(parts, &plan.cuts, &part, &phase(Voice::PLASMA, Some(2500.0))).unwrap();
    let rec = out.path.plasma.as_ref().unwrap();
    assert!(rec.is_sane(&out.path.moves));
    assert_eq!(rec.torches.len(), before.torches.len() + plan.cuts.len());
    assert_eq!(&rec.torches[..before.torches.len()], &before.torches[..]);
    let last_part = before.torches.iter().map(|t| t.off).max().unwrap();
    for (t, s) in rec.torches[before.torches.len()..].iter().zip(&out.spans) {
        assert_eq!((t.role, t.parent, t.small), (ContourRole::Open, None, None));
        assert_eq!((t.on, t.off), (s.on, s.off));
        assert!(t.on > last_part, "a final cut is lit before the last part cut ends");
    }
    // Each lit feed of the path is inside a torch span: none is cut dark.
    for (i, m) in out.path.moves.iter().enumerate() {
        if m.kind != MoveKind::Rapid {
            assert!(rec.torches.iter().any(|t| (t.on..=t.off).contains(&i)), "move {i} is a feed with the torch off");
        }
    }
}

#[test]
fn a_final_cut_that_would_reach_a_part_is_refused_by_name() {
    let (placement, _, loops, part) = nested();
    let parts = waterjet_profile(&loops, &[], &part, &jet()).unwrap();
    let (lo, hi) = placement.placements[0].cut_footprint.bounds().unwrap();
    let y = (lo.y + hi.y) * 0.5;
    // A chop straight through the first part.
    let through = FinalCut { kind: FinalCutKind::SkeletonChop, points: vec![Point2::new(lo.x - 5.0, y), Point2::new(hi.x + 5.0, y)] };
    let msg = refused(append_final_phase(parts.clone(), &[through], &part, &phase(Voice::WATERJET, Some(300.0))));
    assert!(msg.contains("skeleton chop 1") && msg.contains("kerf into a part"), "{msg}");
    // A crop cut whose kerf edge grazes a part: its centre line stands
    // less than the kerf radius off the edge.
    let x = hi.x + KERF * 0.25;
    let graze = FinalCut { kind: FinalCutKind::Crop, points: vec![Point2::new(x, 0.0), Point2::new(x, 200.0)] };
    let msg = refused(append_final_phase(parts, &[graze], &part, &phase(Voice::WATERJET, Some(300.0))));
    assert!(msg.contains("crop cut 1") && msg.contains("kerf into a part"), "{msg}");
}

/// One part cut by a waterjet of kerf `kerf`, and the part silhouette.
fn one_part(kerf: f64, r: Loop) -> (Toolpath, Region) {
    let part = Region::new(vec![r.clone()]).unwrap();
    let path = waterjet_profile(&[r], &[], &part, &WaterjetParams { kerf, lead_in: 0.2, ..jet() }).unwrap();
    (path, part)
}

#[test]
fn a_final_cut_across_a_part_narrower_than_a_sample_step_is_refused() {
    // The pre-review case: a 0.1 mm part strip that a cut crosses
    // between two samples 0.25 mm apart. The law reads the whole chord.
    let kerf = 0.1;
    let (parts, part) = one_part(kerf, rect(0.075, -1.0, 0.175, 1.0));
    let across = FinalCut { kind: FinalCutKind::SkeletonChop, points: vec![Point2::new(0.0, 0.0), Point2::new(1.0, 0.0)] };
    let p = FinalPhase { kerf, ..phase(Voice::WATERJET, Some(300.0)) };
    let msg = refused(append_final_phase(parts.clone(), &[across], &part, &p));
    assert!(msg.contains("skeleton chop 1") && msg.contains("kerf into a part"), "{msg}");
    // The same chop, clear of the strip by more than the kerf radius, is laid.
    let clear = FinalCut { kind: FinalCutKind::SkeletonChop, points: vec![Point2::new(0.0, 1.2), Point2::new(1.0, 1.2)] };
    assert!(append_final_phase(parts, &[clear], &part, &p).is_ok());
}

#[test]
fn a_model_excess_that_uses_up_the_kerf_tolerance_is_refused() {
    // The pre-review case: kerf 1 mm, a crop cut 0.49 mm off the part
    // edge, so its kerf reaches 0.01 mm into the part.
    let kerf = 1.0;
    let (parts, part) = one_part(kerf, rect(0.0, 0.0, 1.0, 1.0));
    let crop = [FinalCut { kind: FinalCutKind::Crop, points: vec![Point2::new(1.49, 0.0), Point2::new(1.49, 1.0)] }];
    let at = |excess: f64| FinalPhase { kerf, model_excess: excess, ..phase(Voice::WATERJET, Some(300.0)) };
    // Some tolerance is left: the law judges, and refuses the incursion.
    let msg = refused(append_final_phase(parts.clone(), &crop, &part, &at(0.024)));
    assert!(msg.contains("crop cut 1") && msg.contains("kerf into a part"), "{msg}");
    // No tolerance is left: refused by name, never judged at the full tolerance.
    for excess in [0.025, 0.1] {
        let msg = refused(append_final_phase(parts.clone(), &crop, &part, &at(excess)));
        assert!(msg.contains("coarser than promised"), "{excess}: {msg}");
    }
}

#[test]
fn a_final_cut_outside_the_coordinate_range_is_refused() {
    let kerf = 1.0;
    let (parts, part) = one_part(kerf, rect(0.0, 0.0, 1.0, 1.0));
    let p = FinalPhase {
        kerf,
        ..phase(Voice::WATERJET, Some(300.0))
    };
    // The pre-review crossing overflowed squared distances despite finite points.
    let across = FinalCut {
        kind: FinalCutKind::Crop,
        points: vec![Point2::new(-1e155, 0.0), Point2::new(1e155, 0.0)],
    };
    let msg = refused(append_final_phase(parts.clone(), &[across], &part, &p));
    assert!(
        msg.contains("crop cut 1") && msg.contains("out-of-range point"),
        "{msg}"
    );
    // Both signs and axes use the same exclusive limit as geometry loops.
    for q in [
        Point2::new(-1e12, 2.0),
        Point2::new(1e12, 2.0),
        Point2::new(2.0, -1e12),
        Point2::new(2.0, 1e12),
    ] {
        for points in [
            vec![q, Point2::new(2.0, 2.0)],
            vec![Point2::new(2.0, 2.0), q],
        ] {
            let cut = FinalCut {
                kind: FinalCutKind::SkeletonChop,
                points,
            };
            let msg = refused(append_final_phase(parts.clone(), &[cut], &part, &p));
            assert!(
                msg.contains("skeleton chop 1") && msg.contains("out-of-range point"),
                "{msg}"
            );
        }
    }
    let clear = FinalCut {
        kind: FinalCutKind::Crop,
        points: vec![Point2::new(-2.0, -2.0), Point2::new(2.0, -2.0)],
    };
    assert!(append_final_phase(parts, &[clear], &part, &p).is_ok());
}

#[test]
fn bad_final_phase_input_is_refused_by_name() {
    let (_, plan, loops, part) = nested();
    let parts = waterjet_profile(&loops, &[], &part, &jet()).unwrap();
    let ok = phase(Voice::WATERJET, Some(300.0));
    let run = |path: Toolpath, cuts: &[FinalCut], part: &Region, p: &FinalPhase| refused(append_final_phase(path, cuts, part, p));

    assert!(run(Toolpath::default(), &plan.cuts, &part, &ok).contains("no part cut"));
    assert!(run(parts.clone(), &[], &part, &ok).contains("no final cut"));
    assert!(run(parts.clone(), &plan.cuts, &Region::empty(), &ok).contains("no part silhouette"));
    assert!(run(parts.clone(), &plan.cuts, &part, &FinalPhase { kerf: 0.0, ..ok }).contains("kerf width"));
    assert!(run(parts.clone(), &plan.cuts, &part, &FinalPhase { feed: None, ..ok }).contains("cut feed"));
    assert!(run(parts.clone(), &plan.cuts, &part, &FinalPhase { feed: Some(-1.0), ..ok }).contains("cut feed"));
    assert!(run(parts.clone(), &plan.cuts, &part, &FinalPhase { clearance_z: -1.0, ..ok }).contains("clearance plane"));
    let short = FinalCut { kind: FinalCutKind::Crop, points: vec![Point2::new(290.0, 0.0)] };
    assert!(run(parts.clone(), &[short], &part, &ok).contains("no length"));
    let nan = FinalCut { kind: FinalCutKind::Crop, points: vec![Point2::new(290.0, 0.0), Point2::new(f64::NAN, 9.0)] };
    assert!(run(parts, &[nan], &part, &ok).contains("non-finite"));

    // A plasma path cut with one kerf is not followed with a different one.
    let plasma = plasma_profile(&loops, &[], &part, &torch()).unwrap();
    let wide = FinalPhase { kerf: 3.0, ..phase(Voice::PLASMA, Some(2500.0)) };
    assert!(run(plasma, &plan.cuts, &part, &wide).contains("kerf of the part cuts"));
}
