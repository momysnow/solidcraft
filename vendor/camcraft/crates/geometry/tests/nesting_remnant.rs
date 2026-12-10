//! Remnant crop cuts and skeleton cut-up over a nested sheet (#4588):
//! the cuts stand off every placed part, the severed remnant is whole,
//! and bad input is refused by name.
//!
//! Gate map: covers camcraft_geometry::nesting::remnant.

use camcraft_geometry::geo2d::{Loop, Point2, Region};
use camcraft_geometry::nesting::remnant::{
    CropSpec, CropStyle, FinalCut, FinalCutKind, RemnantRequest, RemnantSide, SkeletonGrid,
    kerf_region, plan_remnant,
};
use camcraft_geometry::nesting::{
    ClearanceMode, NestError, PartInput, RotationMode, SheetInput, SheetPlacement, nest,
};

const KERF: f64 = 2.0;
const CLEARANCE: f64 = 3.0;

fn rect_loop(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    Loop::new(vec![
        Point2::new(x0, y0),
        Point2::new(x1, y0),
        Point2::new(x1, y1),
        Point2::new(x0, y1),
    ])
    .expect("valid rectangle loop")
}

fn sheet() -> SheetInput {
    SheetInput {
        width: 400.0,
        height: 200.0,
        edge_margin: 5.0,
        cut_width: KERF,
        part_gap: 4.0,
        allow_parts_in_holes: true,
        clearance_mode: ClearanceMode::SeparateCuts,
    }
}

/// One sheet with a frame (a hole in it), plates and an L bracket.
fn nested() -> (SheetInput, SheetPlacement) {
    let sheet = sheet();
    let l_shape = Loop::new(vec![
        Point2::new(0.0, 0.0),
        Point2::new(60.0, 0.0),
        Point2::new(60.0, 20.0),
        Point2::new(20.0, 20.0),
        Point2::new(20.0, 70.0),
        Point2::new(0.0, 70.0),
    ])
    .expect("valid L loop");
    let parts = vec![
        PartInput::closed(
            "frame",
            1,
            rect_loop(0.0, 0.0, 90.0, 90.0),
            vec![rect_loop(25.0, 25.0, 65.0, 65.0)],
        )
        .with_rotation(RotationMode::Locked),
        PartInput::closed("plate", 3, rect_loop(0.0, 0.0, 50.0, 40.0), vec![])
            .with_rotation(RotationMode::Locked),
        PartInput::closed("bracket", 2, l_shape, vec![]).with_rotation(RotationMode::Locked),
    ];
    let report = nest(&sheet, &parts).expect("nest").strict().expect("all placed");
    assert_eq!(report.sheet_count, 1, "the fixture fits one sheet");
    let placement = report.sheets.into_iter().next().expect("one sheet");
    (sheet, placement)
}

fn request(crop: Option<CropSpec>, skeleton: Option<SkeletonGrid>) -> RemnantRequest {
    RemnantRequest { kerf: KERF, clearance: CLEARANCE, crop, skeleton }
}

fn crop(style: CropStyle) -> CropSpec {
    CropSpec { side: RemnantSide::Right, style, min_width: 20.0 }
}

fn grid() -> SkeletonGrid {
    SkeletonGrid { cell_x: 45.0, cell_y: 45.0, min_cut: 3.0 }
}

/// The part material of the sheet: each placed footprint and outline.
fn part_union(p: &SheetPlacement) -> Region {
    let mut all = Region::empty();
    for part in &p.placements {
        all = all.union(&part.cut_footprint).expect("union footprint");
        if let Some(outer) = &part.outer {
            let r = Region::new(vec![outer.clone()]).expect("outline region");
            all = all.union(&r).expect("union outline");
        }
    }
    all
}

/// The Region proof: the kerf of the cuts shares no area with a part,
/// and none with the part grown by the stated clearance.
fn assert_no_incursion(cuts: &[FinalCut], p: &SheetPlacement) {
    assert!(!cuts.is_empty(), "the plan must hold cuts");
    let kerf = kerf_region(cuts, KERF).expect("kerf region");
    assert!(kerf.area() > 0.0, "the kerf must have area");
    let parts = part_union(p);
    let hit = kerf.intersect(&parts).expect("kerf against parts");
    assert!(hit.is_empty(), "the kerf enters a part: {} mm2", hit.area());
    let grown = parts.offset(CLEARANCE).expect("grow parts");
    let near = kerf.intersect(&grown).expect("kerf against clearance");
    assert!(near.is_empty(), "the kerf enters the clearance band: {} mm2", near.area());
}

fn length(c: &FinalCut) -> f64 {
    c.points.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum()
}

#[test]
fn straight_crop_cut_parts_the_sheet_beside_the_parts() {
    let (sheet, placement) = nested();
    let plan = plan_remnant(&sheet, &placement, &request(Some(crop(CropStyle::Straight)), None))
        .expect("plan");
    assert_eq!(plan.cuts.len(), 1, "one parting cut");
    let cut = &plan.cuts[0];
    assert_eq!(cut.kind, FinalCutKind::Crop);
    assert_eq!(cut.points.len(), 2, "a straight cut is one segment");
    let x = cut.points[0].x;
    assert!((cut.points[1].x - x).abs() < 1e-9, "the cut is vertical");
    assert!(cut.points[0].y.min(cut.points[1].y) <= 1e-9, "the cut starts on the sheet edge");
    assert!(cut.points[0].y.max(cut.points[1].y) >= sheet.height - 1e-9, "the cut ends on the sheet edge");
    let used = part_union(&placement).bounds().expect("parts").1.x;
    assert!(x >= used + CLEARANCE + KERF * 0.5, "the cut line is {x}, the parts end at {used}");
    assert!(x < used + CLEARANCE + KERF * 0.5 + 0.5, "the cut line wastes material: {x} against {used}");
    assert_no_incursion(&plan.cuts, &placement);

    // The severed remnant: one clean rectangle, clear of the kerf.
    assert_eq!(plan.remnant.loops().len(), 1, "one outline");
    assert_eq!(plan.remnant.loops()[0].points().len(), 4, "a rectangle");
    let (lo, hi) = plan.remnant.bounds().expect("remnant bounds");
    assert!(lo.x >= x + KERF * 0.5 && lo.x < x + KERF * 0.5 + 0.1, "remnant edge {} for cut {x}", lo.x);
    assert!((hi.x - sheet.width).abs() < 1e-6 && lo.y.abs() < 1e-6 && (hi.y - sheet.height).abs() < 1e-6);
    let kerf = kerf_region(&plan.cuts, KERF).expect("kerf region");
    assert!(kerf.intersect(&plan.remnant).expect("kerf against remnant").is_empty());
    assert!(plan.remnant.intersect(&part_union(&placement)).expect("remnant against parts").is_empty());
}

#[test]
fn stepped_crop_cut_follows_the_parts_and_keeps_more_remnant() {
    let (sheet, placement) = nested();
    let straight = plan_remnant(&sheet, &placement, &request(Some(crop(CropStyle::Straight)), None))
        .expect("straight plan");
    let stepped = plan_remnant(
        &sheet,
        &placement,
        &request(Some(crop(CropStyle::Stepped { steps: 4 })), None),
    )
    .expect("stepped plan");
    assert!(stepped.cuts.iter().all(|c| c.kind == FinalCutKind::Crop));
    assert!(
        stepped.cuts.iter().any(|c| c.points.len() > 2),
        "a stepped cut has a step: {:?}",
        stepped.cuts
    );
    for c in &stepped.cuts {
        for w in c.points.windows(2) {
            let (dx, dy) = ((w[1].x - w[0].x).abs(), (w[1].y - w[0].y).abs());
            assert!(dx < 1e-9 || dy < 1e-9, "each step is axis-parallel: {w:?}");
            // The round corner of a part's stand-off gives no sliver step.
            assert!(dx.max(dy) >= KERF, "a step smaller than the kerf: {w:?}");
        }
    }
    assert_no_incursion(&stepped.cuts, &placement);
    assert!(
        stepped.remnant.area() > straight.remnant.area() + 100.0,
        "stepped {} against straight {}",
        stepped.remnant.area(),
        straight.remnant.area()
    );
    let kerf = kerf_region(&stepped.cuts, KERF).expect("kerf region");
    assert!(kerf.intersect(&stepped.remnant).expect("kerf against remnant").is_empty());
    assert!(stepped.remnant.intersect(&part_union(&placement)).expect("remnant against parts").is_empty());
}

#[test]
fn top_remnant_crop_cut_runs_across_the_sheet() {
    let (sheet, placement) = nested();
    let spec = CropSpec { side: RemnantSide::Top, style: CropStyle::Straight, min_width: 5.0 };
    let plan = plan_remnant(&sheet, &placement, &request(Some(spec), None)).expect("plan");
    let cut = &plan.cuts[0];
    assert!((cut.points[0].y - cut.points[1].y).abs() < 1e-9, "the cut is horizontal");
    let used = part_union(&placement).bounds().expect("parts").1.y;
    assert!(cut.points[0].y >= used + CLEARANCE + KERF * 0.5);
    assert_no_incursion(&plan.cuts, &placement);
    let (lo, _) = plan.remnant.bounds().expect("remnant bounds");
    assert!(lo.y >= cut.points[0].y + KERF * 0.5);
}

#[test]
fn skeleton_grid_chops_the_scrap_and_never_a_part() {
    let (sheet, placement) = nested();
    let plan = plan_remnant(&sheet, &placement, &request(None, Some(grid()))).expect("plan");
    assert!(plan.cuts.len() >= 8, "a grid over the scrap: {} cut(s)", plan.cuts.len());
    assert!(plan.cuts.iter().all(|c| c.kind == FinalCutKind::SkeletonChop));
    assert!(plan.remnant.is_empty(), "no crop, no remnant");
    for c in &plan.cuts {
        assert_eq!(c.points.len(), 2, "a chop is one open segment");
        assert!(length(c) >= 3.0, "a chop shorter than the minimum: {c:?}");
        let on_x = (c.points[0].x / 45.0).round() * 45.0;
        let on_y = (c.points[0].y / 45.0).round() * 45.0;
        let vertical = (c.points[0].x - c.points[1].x).abs() < 1e-9;
        if vertical {
            assert!((c.points[0].x - on_x).abs() < 1e-9, "off the grid: {c:?}");
        } else {
            assert!((c.points[0].y - c.points[1].y).abs() < 1e-9, "a chop is axis-parallel: {c:?}");
            assert!((c.points[0].y - on_y).abs() < 1e-9, "off the grid: {c:?}");
        }
    }
    // The grid lines that cross the parts are trimmed, not dropped whole.
    let whole = plan.cuts.iter().filter(|c| length(c) > sheet.height - 1e-6).count();
    assert!(whole < plan.cuts.len(), "each line ran untrimmed");
    assert_no_incursion(&plan.cuts, &placement);
    // No chop stands inside the hole of the frame: its slug is gone.
    let frame = placement.placements.iter().find(|p| p.part_id == "frame").expect("frame");
    let hole = Region::new(vec![frame.holes[0].clone()]).expect("hole region");
    let kerf = kerf_region(&plan.cuts, KERF).expect("kerf region");
    assert!(kerf.intersect(&hole).expect("kerf against hole").is_empty());
}

#[test]
fn skeleton_chops_come_before_the_crop_cut_and_leave_the_remnant_whole() {
    let (sheet, placement) = nested();
    let plan = plan_remnant(
        &sheet,
        &placement,
        &request(Some(crop(CropStyle::Stepped { steps: 2 })), Some(grid())),
    )
    .expect("plan");
    let first_crop = plan.cuts.iter().position(|c| c.kind == FinalCutKind::Crop).expect("a crop cut");
    assert!(first_crop > 0, "the chops come first");
    assert!(plan.cuts[..first_crop].iter().all(|c| c.kind == FinalCutKind::SkeletonChop));
    assert!(plan.cuts[first_crop..].iter().all(|c| c.kind == FinalCutKind::Crop));
    assert_no_incursion(&plan.cuts, &placement);
    let kerf = kerf_region(&plan.cuts, KERF).expect("kerf region");
    let hit = kerf.intersect(&plan.remnant).expect("kerf against remnant");
    assert!(hit.is_empty(), "a cut enters the remnant: {} mm2", hit.area());
    // The remnant and the skeleton are disjoint parts of the waste.
    assert!(plan.remnant.intersect(&plan.skeleton).expect("remnant against skeleton").is_empty());
    assert!(plan.remnant.difference(&placement.waste_region).expect("remnant in waste").area() < 1e-6);
}

#[test]
fn the_plan_is_deterministic() {
    let (sheet, placement) = nested();
    let req = request(Some(crop(CropStyle::Stepped { steps: 3 })), Some(grid()));
    let a = plan_remnant(&sheet, &placement, &req).expect("plan a");
    let b = plan_remnant(&sheet, &placement, &req).expect("plan b");
    assert_eq!(a, b);
}

fn refusal(req: &RemnantRequest) -> String {
    let (sheet, placement) = nested();
    match plan_remnant(&sheet, &placement, req) {
        Err(NestError::InvalidInput(m) | NestError::OutOfRange(m)) => m,
        other => panic!("expected a named refusal, got {other:?}"),
    }
}

#[test]
fn bad_input_is_refused_by_name() {
    assert!(refusal(&request(None, None)).contains("no crop cut and no skeleton grid"));
    let mut req = request(Some(crop(CropStyle::Straight)), None);
    req.kerf = f64::NAN;
    assert!(refusal(&req).contains("kerf width"));
    let mut req = request(Some(crop(CropStyle::Straight)), None);
    req.clearance = -1.0;
    assert!(refusal(&req).contains("safety clearance"));
    assert!(refusal(&request(Some(crop(CropStyle::Stepped { steps: 0 })), None)).contains("step count"));
    assert!(refusal(&request(Some(crop(CropStyle::Stepped { steps: 100_000 })), None)).contains("step count"));
    let tiny = SkeletonGrid { cell_x: 0.001, cell_y: 45.0, min_cut: 3.0 };
    assert!(refusal(&request(None, Some(tiny))).contains("grid cell"));
    let bad = SkeletonGrid { cell_x: 45.0, cell_y: f64::INFINITY, min_cut: 3.0 };
    assert!(refusal(&request(None, Some(bad))).contains("grid cell"));
    // A remnant narrower than the stated minimum is not worth a cut.
    let wide = CropSpec { side: RemnantSide::Right, style: CropStyle::Straight, min_width: 390.0 };
    let msg = refusal(&request(Some(wide), None));
    assert!(msg.contains("remnant") && msg.contains("minimum"), "{msg}");
}

#[test]
fn a_sheet_with_no_part_is_refused() {
    let sheet = sheet();
    let (_, mut placement) = nested();
    placement.placements.clear();
    let err = plan_remnant(&sheet, &placement, &request(Some(crop(CropStyle::Straight)), None));
    match err {
        Err(NestError::InvalidInput(m)) => assert!(m.contains("no placed part"), "{m}"),
        other => panic!("expected a named refusal, got {other:?}"),
    }
}
