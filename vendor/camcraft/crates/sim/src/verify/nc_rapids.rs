//! Program-order rapid-vs-stock probing over a [`Dexel`] stock grid (#5770).
//! Provenance: CamCraft's own dexel column model (`stock_sim::Dexel`) and
//! cutter-footprint rapid law (`verify::rapids`, `verify::probe::Cutter`);
//! no vendor material consulted.

use super::probe::Cutter;
use super::types::Warning;
use crate::cl::{Move, MoveKind};
use crate::geo2d::Point2;
use crate::stock_sim::{check_ops, subtract_moves, Dexel, SimOp, StockError, POSED_REFUSAL};

/// Maximum 3D stations sampled along one rapid segment before failing closed,
/// matching `verify::rapids::MAX_STATIONS`.
const MAX_STATIONS: usize = 1 << 18;

/// Smallest station spacing along a rapid segment, mm.
const MIN_STEP: f64 = 0.01;

/// One section's cutting op and judged cutter geometry for [`simulate_and_check_rapids`].
pub struct StockRapidSection<'a> {
    pub op: SimOp<'a>,
    pub cutter: Cutter,
}

/// Simulate every section's cuts into `dex` in program order while checking
/// each `MoveKind::Rapid` against the stock standing immediately before it.
///
/// Validates all ops upfront before mutating `dex`, matching `stock_sim::simulate`.
/// Uses lazy slice flushing per section: since cutting only lowers `dex`, a
/// rapid already clear before pending cuts stays clear after them; only a rapid
/// that hits before flushing triggers a flush of prior cuts in the section and
/// a re-probe on the exact up-to-date grid.
///
/// Operates on column heights only (`Dexel` top array) and clears `dex.history`
/// as subtractions lower columns (does not run side-on `carry_history`).
/// Refuses any posed move (cutting moves and rapids alike) with [`POSED_REFUSAL`].
pub fn simulate_and_check_rapids(
    dex: &mut Dexel,
    sections: &[StockRapidSection<'_>],
    tol: f64,
    z_tol: f64,
) -> Result<Vec<(usize, Vec<Warning>)>, StockError> {
    let ops: Vec<SimOp<'_>> = sections.iter().map(|s| s.op).collect();
    check_ops(&ops)?;
    for (i, op) in ops.iter().enumerate() {
        if let Some(k) = first_non_upright(op.moves) {
            return Err(StockError::Invalid(format!("op {i} move {k}: {POSED_REFUSAL}")));
        }
    }

    let chord_tol = (dex.cell * 0.25).max(1e-9);
    let mut out = Vec::with_capacity(sections.len());
    for (sec_idx, section) in sections.iter().enumerate() {
        let moves = section.op.moves;
        let mut pending_start = 0usize;
        let mut warns = Vec::new();
        for (i, m) in moves.iter().enumerate() {
            if m.kind != MoveKind::Rapid {
                continue;
            }
            let mut hit = rapid_hits_dex(dex, m, &section.cutter, tol, z_tol);
            if hit && pending_start < i {
                subtract_moves(dex, &section.op, &moves[pending_start..i], chord_tol);
                pending_start = i + 1;
                hit = rapid_hits_dex(dex, m, &section.cutter, tol, z_tol);
            } else if pending_start == i {
                pending_start = i + 1;
            }
            if hit {
                warns.push(Warning::RapidInStock { at: i });
            }
        }
        if pending_start < moves.len() {
            subtract_moves(dex, &section.op, &moves[pending_start..], chord_tol);
        }
        if !warns.is_empty() {
            out.push((sec_idx, warns));
        }
    }
    Ok(out)
}

fn first_non_upright(moves: &[Move]) -> Option<usize> {
    moves.iter().position(|m| {
        m.axis.is_some_and(|a| !(a[0] == 0.0 && a[1] == 0.0 && a[2].is_finite() && a[2] > 0.0))
    })
}

fn rapid_hits_dex(dex: &Dexel, m: &Move, cutter: &Cutter, tol: f64, z_tol: f64) -> bool {
    if !(m.from.is_finite()
        && m.to.is_finite()
        && cutter.radius.is_finite()
        && cutter.radius > 0.0
        && dex.stock_z.is_finite()
        && dex.cell.is_finite()
        && dex.cell > 0.0
        && tol.is_finite()
        && tol >= 0.0
        && z_tol.is_finite()
        && z_tol >= 0.0)
    {
        return true;
    }
    let d = (cutter.radius - tol.max(dex.cell * 0.25)).max(0.0);
    let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
    if m.arc.is_none() && dx * dx + dy * dy <= z_tol * z_tol {
        if m.to.z >= m.from.z - z_tol {
            return false;
        }
        return m.to.z < dex.stock_z - z_tol
            && disc_hits_dex(dex, Point2::new(m.to.x, m.to.y), m.to.z, d, cutter, z_tol);
    }

    let seg_tol = tol.min(dex.cell * 0.25).max(1e-4);
    let step = (d / 8.0).min(dex.cell).max(MIN_STEP);
    for (p0, p1) in m.segments3(seg_tol) {
        if p0.z.min(p1.z) >= dex.stock_z - z_tol {
            continue;
        }
        let sdx = p1.x - p0.x;
        let sdy = p1.y - p0.y;
        let sdz = p1.z - p0.z;
        let len_xy = sdx.hypot(sdy);
        let len_3d = len_xy.max(sdz.abs());
        if !len_3d.is_finite() {
            return true;
        }
        let n = (len_3d / step).ceil();
        if n > MAX_STATIONS as f64 {
            return true;
        }
        let n = (n as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let z = p0.z + sdz * t;
            if z < dex.stock_z - z_tol {
                let c = Point2::new(p0.x + sdx * t, p0.y + sdy * t);
                if disc_hits_dex(dex, c, z, d, cutter, z_tol) {
                    return true;
                }
            }
        }
    }
    false
}

fn disc_hits_dex(dex: &Dexel, q: Point2, z: f64, d: f64, cutter: &Cutter, z_tol: f64) -> bool {
    if !(q.x.is_finite()
        && q.y.is_finite()
        && z.is_finite()
        && d.is_finite()
        && d >= 0.0
        && cutter.radius.is_finite()
        && cutter.radius > 0.0
        && dex.cell.is_finite()
        && dex.cell > 0.0)
    {
        return true;
    }
    let cell = dex.cell;
    let rr = d + cell * 0.5;
    let lo = |v: f64, o: f64| ((v - rr - o) / cell).floor().max(0.0) as usize;
    let hi = |v: f64, o: f64, n: usize| ((v + rr - o) / cell).ceil().min(n as f64) as usize;
    let (ix0, ix1) = (lo(q.x, dex.x0), hi(q.x, dex.x0, dex.nx));
    let (iy0, iy1) = (lo(q.y, dex.y0), hi(q.y, dex.y0, dex.ny));

    let hits_col = |top: f64, rho: f64| top.is_nan() || z + cutter.lift_at(rho) < top - z_tol;

    if let Some(k) = dex.col(q) {
        let c = dex.center(k % dex.nx, k / dex.nx);
        let dist = (c.x - q.x).hypot(c.y - q.y);
        let rho = if dist <= cutter.radius { dist } else { 0.0 };
        if hits_col(dex.top_at(k), rho) {
            return true;
        }
    }
    let d2 = d * d;
    for iy in iy0..iy1 {
        for ix in ix0..ix1 {
            let c = dex.center(ix, iy);
            let (ex, ey) = (c.x - q.x, c.y - q.y);
            let dist2 = ex * ex + ey * ey;
            if dist2 <= d2 && hits_col(dex.top_at(ix + iy * dex.nx), dist2.sqrt()) {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point3;
    use crate::tools::ToolGeom;

    fn geom(radius: f64) -> ToolGeom {
        ToolGeom {
            radius,
            nose_radius: 0.0,
            flute_len: 25.0,
            shank_radius: radius,
            shank_len: 20.0,
            holder_radius: 10.0,
            holder_len: 30.0,
        }
    }

    fn flat_cutter(radius: f64) -> Cutter {
        Cutter::flat(&geom(radius))
    }

    fn run_one(dex: &mut Dexel, op: SimOp<'_>, cutter: Cutter) -> Result<Vec<(usize, Vec<Warning>)>, StockError> {
        simulate_and_check_rapids(dex, &[StockRapidSection { op, cutter }], 0.02, 1e-6)
    }

    #[test]
    fn vertical_down_into_uncut_stock_convicts_and_upward_retract_clears() {
        let mut dex = Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.25).expect("block");
        let moves = vec![
            Move::new(MoveKind::Rapid, Point3::new(0.0, 0.0, 25.0), Point3::new(0.0, 0.0, 12.0), None),
            Move::new(MoveKind::Feed, Point3::new(0.0, 0.0, 12.0), Point3::new(0.0, 0.0, 8.0), Some(300.0)),
            Move::new(MoveKind::Rapid, Point3::new(0.0, 0.0, 8.0), Point3::new(0.0, 0.0, 25.0), None),
        ];
        let op = SimOp { moves: &moves, radius: 2.0, ball: false, cone: None, corner: None };
        let res = run_one(&mut dex, op, flat_cutter(2.0)).expect("sim");
        assert_eq!(res, vec![(0, vec![Warning::RapidInStock { at: 0 }])]);
    }

    #[test]
    fn outside_cylinder_stock_is_air_and_inside_uncut_cylinder_convicts() {
        let mut dex = Dexel::from_shape(&crate::stock::StockShape::Cylinder { diameter: 20.0, height: 20.0 }, 0.25).expect("cyl");
        let moves = vec![
            Move::new(MoveKind::Rapid, Point3::new(-15.0, 0.0, 25.0), Point3::new(-15.0, 0.0, 10.0), None),
            Move::new(MoveKind::Rapid, Point3::new(-15.0, 0.0, 10.0), Point3::new(15.0, 0.0, 10.0), None),
        ];
        let op = SimOp { moves: &moves, radius: 2.0, ball: false, cone: None, corner: None };
        let res = run_one(&mut dex, op, flat_cutter(2.0)).expect("sim");
        assert_eq!(res, vec![(0, vec![Warning::RapidInStock { at: 1 }])]);
    }

    #[test]
    fn ball_nose_lift_clears_step_where_flat_cutter_hits() {
        let mut dex_flat = Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.25).expect("block");
        let mut dex_ball = dex_flat.clone();
        let moves = vec![
            Move::new(MoveKind::Rapid, Point3::new(0.0, -25.0, 25.0), Point3::new(0.0, -25.0, 10.0), None),
            Move::new(MoveKind::Feed, Point3::new(0.0, -25.0, 10.0), Point3::new(0.0, 25.0, 10.0), Some(300.0)),
            Move::new(MoveKind::Rapid, Point3::new(0.0, 25.0, 10.0), Point3::new(0.0, 25.0, 25.0), None),
            Move::new(MoveKind::Rapid, Point3::new(0.0, 0.0, 25.0), Point3::new(0.0, 0.0, 19.6), None),
        ];
        let ball = Cutter { corner_r: 4.0, ..flat_cutter(4.0) };
        let op = SimOp { moves: &moves, radius: 2.0, ball: false, cone: None, corner: None };
        assert_eq!(run_one(&mut dex_flat, op, flat_cutter(4.0)).expect("flat"), vec![(0, vec![Warning::RapidInStock { at: 3 }])]);
        let res_ball = run_one(&mut dex_ball, op, ball).expect("ball");
        assert!(res_ball.is_empty(), "ball lift clears the Z=20 rim at rho >= 2: {res_ball:?}");
    }

    #[test]
    fn self_cleared_ball_and_drill_passages_stay_clean_while_deeper_rapid_convicts() {
        let ball = Cutter { corner_r: 4.0, ..flat_cutter(4.0) };
        let mut dex = Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.25).expect("block");
        let ball_clear = vec![
            Move::new(MoveKind::Rapid, Point3::new(0.0, -25.0, 25.0), Point3::new(0.0, -25.0, 10.0), None),
            Move::new(MoveKind::Feed, Point3::new(0.0, -25.0, 10.0), Point3::new(0.0, 25.0, 10.0), Some(300.0)),
            Move::new(MoveKind::Rapid, Point3::new(0.0, 25.0, 10.0), Point3::new(0.0, 25.0, 10.1), None),
            Move::new(MoveKind::Rapid, Point3::new(0.0, 25.0, 10.1), Point3::new(0.0, -25.0, 10.1), None),
        ];
        let res = run_one(&mut dex, SimOp { moves: &ball_clear, radius: 4.0, ball: true, cone: None, corner: None }, ball).expect("ball");
        assert!(res.is_empty(), "ball rapid 0.1 mm above its own slot must stay clean: {res:?}");

        let drill = Cutter { tip_angle: 90.0, ..flat_cutter(5.0) };
        let drill_moves = |z_reenter: f64| {
            vec![
                Move::new(MoveKind::Rapid, Point3::new(0.2, 0.2, 25.0), Point3::new(0.2, 0.2, 20.5), None),
                Move::new(MoveKind::Feed, Point3::new(0.2, 0.2, 20.5), Point3::new(0.2, 0.2, 10.0), Some(200.0)),
                Move::new(MoveKind::Rapid, Point3::new(0.2, 0.2, 10.0), Point3::new(0.2, 0.2, 25.0), None),
                Move::new(MoveKind::Rapid, Point3::new(0.2, 0.2, 25.0), Point3::new(0.2, 0.2, z_reenter), None),
            ]
        };
        let mut dex_clear = Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.625).expect("block");
        let clear = drill_moves(10.2);
        let res_clear = run_one(&mut dex_clear, SimOp { moves: &clear, radius: 5.0, ball: false, cone: Some(1.0), corner: None }, drill).expect("clear");
        assert!(res_clear.is_empty(), "90-deg drill rapid 0.2 mm above its own bore must stay clean: {res_clear:?}");

        let mut dex_hit = Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.625).expect("block");
        let hit = drill_moves(9.8);
        let res_hit = run_one(&mut dex_hit, SimOp { moves: &hit, radius: 5.0, ball: false, cone: Some(1.0), corner: None }, drill).expect("hit");
        assert_eq!(res_hit, vec![(0, vec![Warning::RapidInStock { at: 3 }])]);
    }

    #[test]
    fn posed_rapid_is_refused_and_nan_cutter_fails_closed() {
        let mut dex = Dexel::block(-10.0, -10.0, 10.0, 10.0, 20.0, 0.5).expect("block");
        let mut posed = Move::new(MoveKind::Rapid, Point3::new(0.0, 0.0, 25.0), Point3::new(5.0, 0.0, 25.0), None);
        posed.axis = Some([1.0, 0.0, 0.0]);
        let err = run_one(&mut dex, SimOp { moves: &[posed], radius: 2.0, ball: false, cone: None, corner: None }, flat_cutter(2.0))
            .expect_err("posed rapid must be refused");
        assert!(err.to_string().contains(POSED_REFUSAL), "{err}");

        let bad_cutter = Cutter { radius: f64::NAN, ..flat_cutter(2.0) };
        let air_rapid = [Move::new(MoveKind::Rapid, Point3::new(0.0, 0.0, 30.0), Point3::new(5.0, 0.0, 30.0), None)];
        let res = run_one(&mut dex, SimOp { moves: &air_rapid, radius: 2.0, ball: false, cone: None, corner: None }, bad_cutter)
            .expect("nan cutter fails closed");
        assert_eq!(res, vec![(0, vec![Warning::RapidInStock { at: 0 }])]);
    }
}
