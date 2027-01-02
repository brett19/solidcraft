use super::*;

fn opened(fixture: &str) -> Session {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(fixture);
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    s
}

#[track_caller]
fn holds(s: &mut Session, when: &str, want: f64) {
    let got = volume(s);
    assert!((got - want).abs() < 1e-5, "{when}: {got} against {want}");
}

fn failed(s: &Session) -> Vec<&str> {
    s.model.results.iter().filter(|r| r.error.is_some()).map(|r| r.name.as_str()).collect()
}

/// The plate of #45289 with a chamfer of `size`, by hand. Its outline is y = 0 from (32, 0) to the
/// origin, x = 0 up to the edge, an arc of radius 3 about (2.5, h) and one of radius 20 about (12, 0),
/// which join smoothly. The chamfer's foot on the wall is `size` below the edge. The other is `size`
/// round the side from it, over the small arc (1.176433 long) and on along the large one. The plate is 6
/// thick, and its area is the large arc's up to that foot and the flat's, by Green's theorem.
fn chamfered_by(size: f64) -> f64 {
    let h = (17.0_f64 * 17.0 - 9.5 * 9.5).sqrt();
    let rise = (3.0_f64 * 3.0 - 2.5 * 2.5).sqrt();
    let joint = solidcraft_math::det::atan2(h, -9.5);
    let small = 3.0 * (solidcraft_math::det::atan2(rise, -2.5) - joint);
    assert!(size > small, "{size} ends on the small arc");
    let turn = joint - (size - small) / 20.0;
    let (x, large) = (12.0 + 20.0 * turn.det_cos(), 0.5 * (400.0 * turn + 240.0 * turn.det_sin()));
    6.0 * (large + 0.5 * x * (h + rise - size))
}

/// #45289: `chamfer-past-a-short-round-0.78.0.sc`, saved by SolidCraft 0.78.0, is the plate of the
/// issue with a chamfer of 4, which took 9.14 off the flat side, and a hole of radius 2 after it.
/// It opens as saved and the note says so. Undo shows the chamfer of 4 ([`chamfered_by`]) less the hole.
///
/// Test change: main's test wants 3156.433092 less the hole. Main puts the chamfer's foot a straight 4
/// from the edge on the circle of the small arc, carried on past the arc's end, and runs the flat on to
/// the large arc, where it ends 6.457 round the side from the edge. Here the foot is 4 round the side,
/// over the smooth joint onto the large arc (decision 99).
#[test]
fn a_chamfer_0_78_0_made_too_deep_past_a_short_round_gets_its_size() {
    let mut s = opened("chamfer-past-a-short-round-0.78.0.sc");
    let saved = 2_602.360_415_012_142;
    holds(&mut s, "shown as saved", saved);
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("B came out differently"), "{said}");
    holds(&mut s, "kept as saved", saved);
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(failed(&s), [""; 0], "{:?}", s.model.results);
    holds(&mut s, "rebuilt", chamfered_by(4.0) - 24.0 * PI);
}

/// #45289: `chamfer-in-a-corner-on-a-round-0.78.0.sc`, saved by SolidCraft 0.78.0, has a chamfer of
/// 4.3221 in the corner between a wall and a round of radius 4.808 that a flat side follows, and a
/// hole of radius 2 after it. 0.78.0 filled 2014.887.
///
/// The design opens as saved and the note says so, and a further hole goes into the body as saved. After
/// Undo of both the chamfer is built at its size, with the first hole still there: the block less the
/// outline (its polygon and the arc's segment, 59.92 degrees) and the hole, 60619.029935867, and what
/// the chamfer fills. That is the triangle of the edge and the chamfer's two feet and the arc's segment
/// up to the foot on it, times the height. One foot is 4.3221 down the wall, the other 4.3221 round
/// the arc, which is 5.028 long.
///
/// Test change: main refuses the chamfer as too large for the round face. scx builds it, with the distance
/// round the arc (decision 99): it fills 196.308849.
#[test]
fn a_chamfer_0_78_0_made_wrong_on_a_round_and_refused_now_opens_as_saved() {
    let mut s = opened("chamfer-in-a-corner-on-a-round-0.78.0.sc");
    let (saved, height) = (62_633.958_472_730, 20.659_484_517_2);
    holds(&mut s, "shown as saved", saved);
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("K came out differently"), "{said}");
    holds(&mut s, "kept as saved", saved);
    let hole = json!({"base": [20, -15, -1], "axis": [0, 0, 1], "radius": 1, "height": 60, "operation": "cut", "targets": ["K"]});
    run(&mut s, "solid.cylinder", hole);
    holds(&mut s, "a hole in the body as saved", saved - PI * height);
    run(&mut s, "edit.undo", json!({}));
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(failed(&s), [""; 0], "{:?}", s.model.results);
    full_check_clean(&s);
    let (size, edge, centre) = (4.3221, [0.0_f64, 34.008_394_695_748_954], [3.742_979_447_854_54_f64, 30.990_651_250_962_55]);
    let (out, up) = (edge[0] - centre[0], edge[1] - centre[1]);
    let r = (out * out + up * up).sqrt();
    let turn = size / r;
    // the foot on the arc, clockwise from the edge; the other foot is straight below the edge
    let foot = centre[0] + out * turn.det_cos() + up * turn.det_sin();
    let filled = height * (0.5 * size * foot + 0.5 * r * r * (turn - turn.det_sin()));
    let (got, right) = (sound_volume(&s, "K"), 60_619.029_935_867 + filled);
    assert!((got - right).abs() < 1e-4, "rebuilt: {got} against {right}");
}
