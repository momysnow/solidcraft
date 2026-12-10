use camcraft_motion::geometry::{Point3, Triangle};
use camcraft_sim::stock_sim::{Dexel, SimOp, Stock, credit_breaks};

use super::*;

#[test]
fn an_open_chain_offsets_on_its_named_air_side_and_keeps_its_break() {
    let run = vec![Point2::new(-20.0, 20.0), Point2::new(20.0, 20.0)];
    let section = |_| Ok(Some(rect(-20.0, -20.0, 20.0, 20.0)));
    let p = params(2.0, Side::Outside);
    let path =
        chamfer_open_runs(std::slice::from_ref(&run), &p, &section).expect("open air offset");
    let cut: Vec<_> = path
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed && (m.to.z - 17.0).abs() < 1e-12)
        .collect();
    assert_eq!(
        cut.len(),
        1,
        "one constant-depth feed runs the interior offset band: {cut:?}"
    );
    assert!(
        cut.iter().any(|m| (m.to.y - 22.0).abs() < 1e-6),
        "the selected run stands 2 mm into air: {cut:?}"
    );
    assert!(
        path.moves
            .iter()
            .filter(|m| m.kind == MoveKind::Feed)
            .all(|m| (m.to.z - m.from.z).abs() < 1e-12),
        "tip-plane changes are rapids, never feeds that descend into the part: {:?}",
        path.moves
    );
    for end in [Point2::new(-20.0, 20.0), Point2::new(20.0, 20.0)] {
        assert!(
            path.moves.iter().any(|m| {
                m.kind == MoveKind::Plunge
                    && (m.to.x - end.x).abs() < 1e-6
                    && (m.to.y - end.y).abs() < 1e-6
                    && (m.to.z - p.corner_z()).abs() < 1e-12
            }),
            "the cone plunges on the zero-radius end cap at {end:?}: {:?}",
            path.moves
        );
    }
    let feeds: Vec<_> = path
        .moves
        .iter()
        .filter(|m| m.kind == MoveKind::Feed)
        .collect();
    let cap_feeds: Vec<_> = feeds
        .iter()
        .filter(|m| (m.to.z - p.corner_z()).abs() < 1e-12)
        .copied()
        .collect();
    assert_eq!(
        cap_feeds.len(),
        2,
        "both endpoint caps feed along the original run: {cap_feeds:?}"
    );
    let blend = (p.width * (p.width + 2.0 * p.minimum_cone_radius)).sqrt() - p.width;
    for end in [Point2::new(-20.0, 20.0), Point2::new(20.0, 20.0)] {
        let feed = cap_feeds
            .iter()
            .find(|feed| (feed.from.x - end.x).abs() < 1e-6 && (feed.from.y - end.y).abs() < 1e-6)
            .unwrap_or_else(|| panic!("no cap feed starts at {end:?}: {cap_feeds:?}"));
        assert!(
            (feed.to.y - end.y).abs() < 1e-6,
            "a cap feed starts at its selected endpoint and stays on the original run: {feed:?}"
        );
        let feed_length = (feed.to.x - feed.from.x).hypot(feed.to.y - feed.from.y);
        assert!(
            (feed_length - blend).abs() < 1e-9,
            "each cap reaches through one blend: {feed:?}"
        );
    }
    assert!(
        feeds.iter().all(|m| {
            (m.to.z - p.corner_z()).abs() < 1e-12 || (m.to.z - p.tip_z()).abs() < 1e-12
        }),
        "feeds stay on the corner plane or on the interior tip plane: {feeds:?}"
    );
    assert_eq!(
        path.breaks[0].edge,
        run.iter()
            .map(|q| camcraft_motion::geometry::Point3::new(q.x, q.y, 20.0))
            .collect::<Vec<_>>(),
        "the offset does not grant credit beyond the picked chain"
    );
    let wrong = refusal(chamfer_open_runs(
        std::slice::from_ref(&run),
        &params(2.0, Side::Inside),
        &section,
    ));
    assert!(
        wrong.contains("wrong class") && wrong.contains("Side Inside"),
        "{wrong}"
    );

    let blocked = Region::new(vec![
        rect(-20.0, -20.0, 20.0, 20.0).loops()[0].clone(),
        rect(-10.0, 21.0, 10.0, 25.0).loops()[0].clone(),
    ])
    .expect("wall and air-side material");
    let blocked = refusal(chamfer_open_runs(std::slice::from_ref(&run), &p, &|_| {
        Ok(Some(blocked.clone()))
    }));
    assert!(
        blocked.contains("air side") && blocked.contains("smaller offset"),
        "{blocked}"
    );

    let hole = Region::new(vec![
        Loop::new(vec![
            Point2::new(-30.0, -30.0),
            Point2::new(30.0, -30.0),
            Point2::new(30.0, 30.0),
            Point2::new(-30.0, 30.0),
        ])
        .expect("outer"),
        Loop::new(vec![
            Point2::new(0.0, 0.0),
            Point2::new(0.0, 20.0),
            Point2::new(20.0, 20.0),
            Point2::new(20.0, 0.0),
        ])
        .expect("hole"),
    ])
    .expect("holed section");
    let hole_run = vec![Point2::new(5.0, 20.0), Point2::new(15.0, 20.0)];
    let hole_path = chamfer_open_runs(
        std::slice::from_ref(&hole_run),
        &params(2.0, Side::Inside),
        &|_| Ok(Some(hole.clone())),
    )
    .expect("an inside wall");
    assert!(
        feed_xy(&hole_path)
            .iter()
            .any(|q| (q.y - 18.0).abs() < 1e-6),
        "Inside offsets a clear interior span toward the bounded air of the hole: {:?}",
        feed_xy(&hole_path)
    );
}

#[test]
fn a_small_tip_offset_keeps_the_open_run_end_caps_safe_on_a_fine_grid() {
    let run = vec![Point2::new(-10.0, 20.0), Point2::new(10.0, 20.0)];
    let section = |_| Ok(Some(rect(-20.0, -20.0, 20.0, 20.0)));
    let mut p = params(0.1, Side::Outside);
    p.width = 0.5;
    let path =
        chamfer_open_runs(std::slice::from_ref(&run), &p, &section).expect("offset end caps");
    let facets = [
        Triangle::new(
            Point3::new(-20.0, -20.0, 20.0),
            Point3::new(20.0, -20.0, 20.0),
            Point3::new(20.0, 20.0, 20.0),
        ),
        Triangle::new(
            Point3::new(-20.0, -20.0, 20.0),
            Point3::new(20.0, 20.0, 20.0),
            Point3::new(-20.0, 20.0, 20.0),
        ),
    ];
    let mut stock =
        Stock::Column(Dexel::block(-20.0, -20.0, 20.0, 20.0, 20.0, 0.02).expect("fine stock"));
    stock
        .simulate(&[SimOp {
            moves: &path.moves,
            radius: 5.0,
            ball: false,
            cone: Some(1.0),
            corner: None,
        }])
        .expect("fine cone sweep");
    let mut deviation = stock.deviate(&facets, 0.01).expect("model deviation");
    credit_breaks(
        &mut deviation,
        stock.column().expect("column stock"),
        &facets,
        &path.breaks,
    );
    assert_eq!(
        deviation.gouge_cells,
        0,
        "the translated cone stays on the declared end cap: {:?}",
        (deviation.max_gouge, deviation.max_gouge_at)
    );
}

#[test]
fn raw_stock_has_no_ridge_through_both_caps_and_the_offset_band() {
    let run = vec![Point2::new(-10.0, 20.0), Point2::new(10.0, 20.0)];
    let section = |_| Ok(Some(rect(-20.0, -20.0, 20.0, 20.0)));
    let mut p = params(2.0, Side::Outside);
    p.width = 0.5;
    let path =
        chamfer_open_runs(std::slice::from_ref(&run), &p, &section).expect("offset end caps");
    let mut stock =
        Stock::Column(Dexel::block(-11.0, 19.0, 11.0, 20.0, 20.0, 0.02).expect("fine stock"));
    stock
        .simulate(&[SimOp {
            moves: &path.moves,
            radius: 5.0,
            ball: false,
            cone: Some(1.0),
            corner: None,
        }])
        .expect("fine cone sweep");

    let expected = p.corner_z() + 0.01;
    for (place, x) in [
        ("entry cap", -9.51),
        ("entry cap-band transition", -9.01),
        ("entry band", -8.99),
        ("interior band", 0.01),
        ("exit band", 8.99),
        ("exit band-cap transition", 9.01),
        ("exit cap", 9.51),
    ] {
        let top = stock.top(x, 19.99);
        assert!(
            (top - expected).abs() < 1e-9,
            "{place} leaves a raw-stock ridge or gouge: top {top}, expected {expected}"
        );
    }
}

#[test]
fn a_short_run_refuses_before_any_partial_end_cap_path_is_emitted() {
    let run = vec![Point2::new(-0.75, 20.0), Point2::new(0.75, 20.0)];
    let section = |_| Ok(Some(rect(-20.0, -20.0, 20.0, 20.0)));
    let mut p = params(2.0, Side::Outside);
    p.width = 0.5;
    let why = refusal(chamfer_open_runs(std::slice::from_ref(&run), &p, &section));
    assert_eq!(
        why,
        "invalid machining parameters: the tip offset of 2 mm has no room to join the end caps of this chamfer run; pick a longer edge or a smaller offset"
    );
}
