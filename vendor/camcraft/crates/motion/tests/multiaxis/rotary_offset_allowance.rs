//! #4620: Rotary Offset keeps the radial stock allowance at the model skin.
//! Gate map: covers camcraft_motion::multiaxis::rotary_offset (the wrap
//! ladder's radial level law) with the crate's own revolved-bar fixtures.
//! Provenance: original closed cylinder meshes and tip-radius measurements;
//! no vendor material consulted.

use camcraft_motion::cl::MoveKind;
use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_motion::links::Links;
use camcraft_motion::load::DEFAULT_OPTIMAL_LOAD;
use camcraft_motion::machining2d::PocketStrategy;
use camcraft_motion::machining3d::{Entry3D, Pocket3DParams};
use camcraft_motion::multiaxis::{AxisControl, RadialHeights, rotary_offset_in, rotary_offset_radial};

const TAU: f64 = std::f64::consts::TAU;
const SKIN: f64 = 10.0;
const NECK: f64 = 6.15;
const STOCK: f64 = 11.0;
const LEAVE: f64 = 0.3;
const TOL: f64 = 0.05;

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A closed cylinder about Z: a meridian swept at `n` sectors, with the
/// diagonal split the rotary fixtures use so no wall patch folds.
fn cylinder(radius: f64, n: usize) -> Vec<Triangle> {
    let v = |j: usize, z: f64| {
        let th = TAU * j as f64 / n as f64;
        p3(radius * th.cos(), radius * th.sin(), z)
    };
    let mut t = Vec::new();
    for j in 0..n {
        let (a, b, c, d) = (v(j, 0.0), v(j + 1, 0.0), v(j, 20.0), v(j + 1, 20.0));
        t.push(Triangle::new(a, b, d));
        t.push(Triangle::new(a, d, c));
        t.push(Triangle::new(p3(0.0, 0.0, 0.0), b, a));
        t.push(Triangle::new(p3(0.0, 0.0, 20.0), c, d));
    }
    t
}

/// A stepped meridian about Z: the r10 skin over the lower stations,
/// the r6.15 neck over the upper ones, capped at both ends. The neck
/// sits 0.15 under a ladder plane, inside the leave band. An island
/// read one leave below that plane is the only law that keeps the
/// cutter from taking a 0.15 mm standoff on the neck.
fn stepped(n: usize) -> Vec<Triangle> {
    let v = |radius: f64, j: usize, z: f64| {
        let th = TAU * j as f64 / n as f64;
        p3(radius * th.cos(), radius * th.sin(), z)
    };
    let mut t = Vec::new();
    for j in 0..n {
        let (a, b, c, d) =
            (v(SKIN, j, 0.0), v(SKIN, j + 1, 0.0), v(SKIN, j, 10.0), v(SKIN, j + 1, 10.0));
        t.push(Triangle::new(a, b, d));
        t.push(Triangle::new(a, d, c));
        let (e, f, g, h) =
            (v(NECK, j, 10.0), v(NECK, j + 1, 10.0), v(NECK, j, 20.0), v(NECK, j + 1, 20.0));
        t.push(Triangle::new(e, f, h));
        t.push(Triangle::new(e, h, g));
        // The shoulder at z=10 faces up: skin below, neck above.
        t.push(Triangle::new(e, c, d));
        t.push(Triangle::new(e, d, f));
        t.push(Triangle::new(p3(0.0, 0.0, 0.0), b, a));
        t.push(Triangle::new(p3(0.0, 0.0, 20.0), g, h));
    }
    t
}

fn params() -> Pocket3DParams {
    Pocket3DParams {
        pass_start: Default::default(),
        links: Links::ROUGH3D,
        tool_diameter: 6.0,
        stepover: 2.0,
        stock_to_leave: LEAVE,
        clearance_z: 20.0,
        top_z: 20.0,
        bottom_z: 0.0,
        stepdown: 1.0,
        feed: 600.0,
        plunge_feed: 150.0,
        climb: true,
        strategy: PocketStrategy::Zigzag,
        retract_z: None,
        entry: Entry3D::Plunge,
        helix_radius: 1.0,
        optimal_load: DEFAULT_OPTIMAL_LOAD,
    }
}

/// The tip radius of a cut move, straight from the posted position (the
/// M13 pivot law posts the tip; the ball center is one radius further out).
fn tip_radius(q: Point3) -> f64 {
    (q.x * q.x + q.y * q.y).sqrt()
}

#[test]
fn a_skin_level_keeps_the_radial_stock_allowance() {
    let part = cylinder(SKIN, 36);
    let stock = cylinder(STOCK, 36);
    let path = rotary_offset_in(
        &part,
        Some(&stock),
        &params(),
        &AxisControl { lead_deg: 0.0, lag_deg: 0.0, max_tilt_deg: None },
    )
    .expect("the fatter stock and the part's skin make a wrap ladder");

    // The skin level is the slice of cut radii around the part's own skin.
    // A seam curtain can cut further in at its own station, and deeper
    // levels sit a whole stepdown below, so neither belongs to this band.
    let skin_cuts: Vec<f64> = path
        .moves
        .iter()
        .filter(|m| m.kind != MoveKind::Rapid && m.to.z >= 2.0 && m.to.z <= 18.0)
        .map(|m| tip_radius(m.to))
        .filter(|r| *r >= SKIN - 0.1 && *r <= SKIN + 0.75)
        .collect();
    assert!(skin_cuts.len() > 100, "the skin has too few cuts: {}", skin_cuts.len());
    let wanted = SKIN + LEAVE;
    let deepest = skin_cuts.iter().fold(f64::INFINITY, |a, b| a.min(*b));
    let highest = skin_cuts.iter().fold(0.0f64, |a, b| a.max(*b));
    assert!(
        (deepest - wanted).abs() <= TOL,
        "a skin cut dips to {deepest}, expected {wanted} +- {TOL}"
    );
    assert!(
        (highest - wanted).abs() <= TOL,
        "the highest skin cut stands off at {highest}, expected {wanted} +- {TOL}"
    );
}

#[test]
fn a_stair_neck_never_keeps_less_than_the_leave() {
    let part = stepped(36);
    let stock = cylinder(STOCK, 36);
    let path = rotary_offset_in(
        &part,
        Some(&stock),
        &params(),
        &AxisControl { lead_deg: 0.0, lag_deg: 0.0, max_tilt_deg: None },
    )
    .expect("the stepped part and its bar make a wrap ladder");

    let cuts_in = |lo_z: f64, hi_z: f64| -> Vec<f64> {
        path.moves
            .iter()
            .filter(|m| m.kind != MoveKind::Rapid && m.to.z >= lo_z && m.to.z <= hi_z)
            .map(|m| tip_radius(m.to))
            .collect()
    };
    let skin = cuts_in(2.0, 8.0);
    let neck = cuts_in(12.0, 18.0);
    assert!(skin.len() > 20, "the skin has too few cuts: {}", skin.len());
    assert!(neck.len() > 20, "the neck has too few cuts: {}", neck.len());

    let wanted_skin = SKIN + LEAVE;
    let skin_deep = skin.iter().fold(f64::INFINITY, |a, b| a.min(*b));
    let skin_high = skin.iter().fold(0.0f64, |a, b| a.max(*b));
    assert!(
        (skin_deep - wanted_skin).abs() <= TOL && (skin_high - wanted_skin).abs() <= TOL,
        "the skin band is {skin_deep}..{skin_high}, expected {wanted_skin} +- {TOL}"
    );

    // The ladder planes sit at ... 8.3, 7.3, 6.3. Reading islands at
    // z - leave makes 6.3 a solid neck column, so the lowest neck cut
    // is the 7.3 plane: its standoff is 1.15, never less than the
    // requested 0.3. Without the leave read it cuts at 6.3, taking
    // only 0.15 mm off the neck.
    let neck_low = neck.iter().fold(f64::INFINITY, |a, b| a.min(*b));
    assert!(
        neck_low >= NECK + LEAVE - TOL,
        "the neck cut at {neck_low} keeps less than the leave {}",
        NECK + LEAVE
    );
    assert!(
        neck_low <= NECK + LEAVE + 1.0 + TOL,
        "the neck cut at {neck_low} skipped the whole staircase"
    );
}

/// #2774 as merged with #4620/#4975 (decision: candidate (b), see
/// `docs/decisions/2774-rotary-heights.md`): a stated band can only
/// NARROW the allowance-shifted ladder, and its floor never pulls a
/// plane under the part skin plus the leave. The discriminating fixture
/// is the axis-touching work: the caps' vertices sit on the axis, so the
/// wrap is open at the bottom (no down-facing face hangs there) and a
/// plane under `rho_min + leave` reads its islands as air and cuts the
/// whole cover - the seam curtain included - toward the axis. The
/// stated Bottom of R0 (the field's valid default) stands under that
/// floor, so the merged rule floors the ladder back up at skin + leave
/// and the deepest cut over ALL moves stays there. A rule that floors
/// at the stated band (candidate (a)), or at the bare skin without the
/// leave, generates that plane and dips to the axis. A closed tube
/// cannot pin this rule: its bore face is a down-facing face whose
/// hanging shadow already covers every column, so planes under the mesh
/// cut nothing there.
#[test]
fn a_stated_band_narrows_the_ladder_but_never_dips_under_the_skin_plus_leave() {
    let part = cylinder(SKIN, 36);
    let stock = cylinder(STOCK, 36);
    // The stated band floor (R0) stands under the skin plus the leave
    // (10.3). The merged rule floors the ladder at 10.3's read either
    // way; a rule that floors at the band (R0) or at the bare skin
    // (R0.0, the leave lost) runs the last plane one leave under the
    // mesh and reads it as air.
    let radial = RadialHeights { clearance: None, retract: None, top: None, bottom: Some(0.0) };
    let path = rotary_offset_radial(
        &part,
        Some(&stock),
        &params(),
        &AxisControl { lead_deg: 0.0, lag_deg: 0.0, max_tilt_deg: None },
        radial,
    )
    .expect("the banded wrap ladder generates");

    // Every cut, the seam-curtain stations included: the danger plane
    // cuts the whole cover toward the axis, not only the interior.
    let cuts: Vec<f64> = path
        .moves
        .iter()
        .filter(|m| m.kind != MoveKind::Rapid)
        .map(|m| tip_radius(m.to))
        .collect();
    assert!(cuts.len() > 100, "the band ladder has too few cuts: {}", cuts.len());
    let wanted = SKIN + LEAVE;
    let deepest = cuts.iter().fold(f64::INFINITY, |a, b| a.min(*b));
    assert!(
        (deepest - wanted).abs() <= TOL,
        "the banded ladder floors at {deepest}, the merged rule floors at the skin plus the leave {wanted}"
    );
}
