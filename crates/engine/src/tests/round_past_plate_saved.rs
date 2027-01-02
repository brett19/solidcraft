use super::*;

/// #34106's plate: 60 x 40 x 1.1 (Plate), its four upright corners rounded 8, and its front top
/// edge alone rounded `r`, more than the plate is thick (Front).
fn plate_rounded(s: &mut Session, r: f64) {
    run(s, "solid.box", json!({"corner": [-30, -20, 0], "length": 60, "width": 40, "height": 1.1, "body_name": "Plate"}));
    run(s, "solid.fillet", json!({"edges": [[-30, -20, 0.55], [30, -20, 0.55], [30, 20, 0.55], [-30, 20, 0.55]], "radius": 8}));
    run(s, "solid.fillet", json!({"edges": [[0, -20, 1.1]], "radius": r, "tangent_chain": false, "name": "Front"}));
}

/// Half a disc of radius 25 and height 10 about (100, 0), y >= 0 (Disc), its top rim chamfered 1,
/// and the upright edge at (125, 0), where the flat side meets the round one, chamfered 2, past
/// the rim's chamfer.
fn split_disc_chamfered(s: &mut Session) {
    run(s, "solid.cylinder", json!({"base": [100, 0, 0], "radius": 25, "height": 10, "body_name": "Disc"}));
    run(s, "solid.chamfer", json!({"edges": [[100, 25, 10]], "distance": 1}));
    let half = json!({"corner": [70, -30, -1], "length": 60, "width": 30, "height": 12, "operation": "cut", "targets": ["Disc"]});
    run(s, "solid.box", half);
    run(s, "solid.chamfer", json!({"edges": [[125, 0, 4.5]], "distance": 2}));
}

/// The plate's volume with its front edge rounded `r` as scx builds it. Keep Edges holds the plate's
/// bottom edge, so the round touches the top and goes through that edge: its axis is `r` below the
/// top and `back = sqrt(r^2 - (r - 1.1)^2)` behind the front. Of the section it takes the strip
/// `back` wide and 1.1 high less the circle's part over that height. Tangent Chain is off, so it ends
/// square where the picked edge ends, and that edge is 44 long between the rounded corners.
fn plate_left(r: f64) -> f64 {
    let under = |u: f64| 0.5 * (u * (r * r - u * u).max(0.0).sqrt() + r * r * (u / r).det_asin());
    let back = (r * r - (r - 1.1) * (r - 1.1)).sqrt();
    let section = 1.1 * back - (under(r) - under(r - 1.1));
    1.1 * (2400.0 - (4.0 - PI) * 64.0) - 44.0 * section
}

/// The plate as SolidCraft's main and 0.69.0 build it, the round past the bottom edge and on into the
/// rounded corners: `1.1 (2400 - (4 - pi) 64)` less what the
/// round takes. Its axis is `r` behind the front and `r` below the top. At the turn `a` of its arc,
/// from `asin((r - 1.1) / r)` at the bottom to `pi / 2` at the top, it leaves the plate behind
/// y = -20 + d, `d = r (1 - cos a)`, over a height of `r cos a da`. The plate in front of that is
/// 44 wide between the corners, and `depth(d)` in each corner's quarter disc of radius 8. Summed
/// by Simpson's rule.
fn plate_rolled_past(r: f64) -> f64 {
    let quarter = |u: f64| 0.5 * (u * (64.0 - u * u).max(0.0).sqrt() + 64.0 * (u / 8.0).det_asin());
    let depth = |d: f64| quarter(d - 8.0) - quarter(-8.0);
    let taken = |a: f64| {
        let d = r * (1.0 - a.det_cos());
        (44.0 * d + 2.0 * depth(d)) * r * a.det_cos()
    };
    let (from, n) = (((r - 1.1) / r).det_asin(), 4000);
    let step = (PI / 2.0 - from) / f64::from(n);
    let inner: f64 = (1..n).map(|i| if i % 2 == 0 { 2.0 } else { 4.0 } * taken(from + f64::from(i) * step)).sum();
    1.1 * (2400.0 - (4.0 - PI) * 64.0) - (taken(from) + inner + taken(PI / 2.0)) * step / 3.0
}

/// The half disc's volume: `pi 25^2 10 / 2`, less the rim's chamfer, half the ring of the triangle
/// of legs 1 whose centroid is at the radius `25 - 1/3`, less the chamfer of the upright edge.
/// That one's flat goes from (23, 0) to the point of the round side `turn` round from the edge, and on
/// through the rim's cone. At each height it takes what the half disc there, of radius 25 up to
/// z = 9 and 1 less at the top, holds beyond the flat. Summed over the cone by Simpson's rule.
fn disc_left(turn: f64) -> f64 {
    let (u, v) = (25.0 * turn.det_cos() - 23.0, 25.0 * turn.det_sin());
    let beyond = |radius: f64| {
        let (uu, b) = (u * u + v * v, 23.0 * u);
        let along = (-b + (b * b - uu * (23.0 * 23.0 - radius * radius)).sqrt()) / uu;
        0.5 * (radius * radius * (along * v / radius).det_asin() - 23.0 * along * v)
    };
    let n = 400;
    let inner: f64 = (1..n).map(|i| if i % 2 == 0 { 2.0 } else { 4.0 } * beyond(25.0 - f64::from(i) / f64::from(n))).sum();
    let cone = (beyond(25.0) + inner + beyond(24.0)) / (3.0 * f64::from(n));
    PI * 3125.0 - PI * 0.5 * (25.0 - 1.0 / 3.0) - 9.0 * beyond(25.0) - cone
}

/// [`disc_left`] with the chamfer's foot 2 from the edge along the round side (decision 99).
fn disc_chamfered() -> f64 {
    disc_left(2.0 / 25.0)
}

/// [`disc_left`] as 0.69.0 made it, the foot a straight 2 from the edge: the chamfer takes 19.4128554116,
/// the closed form of `a_split_disc_edge_blend_runs_past_the_rim_cones_at_its_ends` (solidcore-ops
/// tests/blend.rs).
fn disc_saved() -> f64 {
    disc_left(2.0 * (2.0_f64 / 50.0).det_asin())
}

fn body_volume(s: &mut Session, body: &str) -> f64 {
    run(s, "inspect.measure", json!({"bodies": [body]}))["bodies"][0]["volume_mm3"].as_f64().unwrap()
}

/// #34106: SolidCraft 0.69.0 saved `round-past-plate-and-split-disc-0.69.0.sc` from the plate
/// rounded 2 and the half disc above. Both blends run past their edge's end, where this build
/// carries on the end face from that end's corners alone (the blend family's pending result
/// version, `blend-open-end-continuation-local-corners.txt`), so both are rebuilt once on open.
///
/// Test change: main builds both as 0.69.0 did and says nothing. Here the round keeps the plate's
/// bottom edge and ends square at the picked edge's ends (decisions 48, 154 and 214), so it takes
/// 24.654368 where the saved one took 38.953735. The disc's chamfer has its foot 2 round the
/// side, not a straight 2 from the edge (decision 99), and takes 0.0053 less. So the design opens as
/// saved, the rebuild says that both came out differently and keeps them, and Undo shows them rebuilt.
#[test]
fn blends_past_their_edges_ends_saved_by_0_69_0_reopen_as_saved() {
    let near = |s: &mut Session, what: &str, plate: f64, disc: f64| {
        for (body, want) in [("Plate", plate), ("Disc", disc)] {
            let got = body_volume(s, body);
            assert!((got - want).abs() < 1e-5, "{body} {what}: {got} against {want}");
        }
    };
    let mut fresh = Session::default();
    plate_rounded(&mut fresh, 2.0);
    split_disc_chamfered(&mut fresh);
    near(&mut fresh, "built here", plate_left(2.0), disc_chamfered());

    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/round-past-plate-and-split-disc-0.69.0.sc");
    let mut opened = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut opened, "doc.open", json!({"path": path}));
    near(&mut opened, "as 0.69.0 saved it", plate_rolled_past(2.0), disc_saved());
    let said = opened.settle_recheck(true).join(" ");
    assert!(said.contains("came out differently") && said.contains("Plate") && said.contains("Disc"), "{said}");
    near(&mut opened, "kept as saved", plate_rolled_past(2.0), disc_saved());
    run(&mut opened, "edit.undo", json!({}));
    assert!(opened.model.results.iter().all(|r| r.error.is_none()), "{:?}", opened.model.results);
    near(&mut opened, "rebuilt", plate_left(2.0), disc_chamfered());
}

/// #34106: 0.69.0 refused that plate's front edge at 1.2 ("it builds at a radius of 1.099"), and
/// saved `round-past-plate-refused-0.69.0.sc` with the round failed and the plate's edge sharp.
/// This build makes the round, so opened, the plate is shown as saved first; once rebuilt it says
/// Front failed when saved and Plate is shown as rebuilt (rounded), and Undo brings back the sharp
/// saved plate.
///
/// Test change: main's round goes past the plate's bottom edge and on into the rounded corners, and takes
/// 14.732232. Here it keeps that edge, as the feature's Keep Edges says, and ends square at the picked
/// edge's ends (decisions 48, 154 and 214): 44 times its section of 0.304296, 13.389037 ([`plate_left`]).
#[test]
fn a_round_past_a_plate_refused_by_0_69_0_builds_when_opened() {
    let sharp = 1.1 * (2400.0 - (4.0 - PI) * 64.0);
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/round-past-plate-refused-0.69.0.sc");
    let mut opened = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut opened, "doc.open", json!({"path": path}));
    let saved = body_volume(&mut opened, "Plate");
    assert!((saved - sharp).abs() < 1e-8, "as 0.69.0 saved it: {saved} against {sharp}");
    let said = opened.settle_recheck(true).join(" ");
    assert!(
        said.contains("Front failed when this design was saved") && said.contains("Plate is shown as rebuilt") && said.contains("Undo"),
        "{said}"
    );
    let (rebuilt, want) = (body_volume(&mut opened, "Plate"), plate_left(1.2));
    assert!((rebuilt - want).abs() < 1e-8, "shown as rebuilt: {rebuilt} against {want}");
    assert!(opened.model.results.iter().all(|r| r.error.is_none()), "{:?}", opened.model.results);
    run(&mut opened, "edit.undo", json!({}));
    let kept = body_volume(&mut opened, "Plate");
    assert!((kept - sharp).abs() < 1e-8, "Undo back to saved: {kept} against {sharp}");
}
