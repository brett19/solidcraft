use super::*;

/// `bore-offset-thickened-scx-round-60.sc`, saved by the port's round 60: a block 80 x 80 x 40 with a bore
/// of radius 20, the bore's face offset 1 into it (`Liner face`, radius 19) and that thickened by 1
/// (`Liner`). Round 60 had the offset facing back at the block, so its liner fills 19 to 20,
/// 40π (20² − 19²) mm³. It opens as saved and stays so once the rebuild is there, which says that the
/// liner came out differently, and through an edit elsewhere. Undo shows the rebuild, 18 to 19,
/// 40π (19² − 18²).
#[test]
fn a_liner_round_60_grew_back_to_the_block_stays_as_saved_and_undo_shows_it_in_the_bore() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/bore-offset-thickened-scx-round-60.sc");
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let of = |s: &mut Session, name: &str| {
        let all = run(s, "inspect.measure", json!({}));
        let found: Vec<f64> =
            all["bodies"].as_array().unwrap().iter().filter(|b| b["name"] == name).filter_map(|b| b["volume_mm3"].as_f64()).collect();
        assert_eq!(found.len(), 1, "one {name}: {all}");
        found[0]
    };
    let ring = |from: f64, to: f64| 40.0 * std::f64::consts::PI * (to * to - from * from);
    let is_saved = |s: &mut Session, when: &str| {
        let liner = of(s, "Liner");
        assert!(rel(liner, ring(19.0, 20.0)) < 1e-9, "{when}: {liner}");
    };
    is_saved(&mut s, "as saved");
    let said = s.settle_recheck(true).join(" ");
    assert!(said.contains("Liner came out differently"), "{said}");
    is_saved(&mut s, "kept once rebuilt");
    run(&mut s, "solid.box", json!({"corner": [100, 0, 0], "length": 10, "width": 10, "height": 5, "body_name": "Beside"}));
    assert!(rel(of(&mut s, "Beside"), 500.0) < 1e-9, "the block beside it is built");
    is_saved(&mut s, "kept through an edit elsewhere");
    run(&mut s, "edit.undo", json!({}));
    is_saved(&mut s, "kept with that edit undone");
    run(&mut s, "edit.undo", json!({}));
    let liner = of(&mut s, "Liner");
    assert!(rel(liner, ring(18.0, 19.0)) < 1e-9, "the rebuild: {liner}; {said}");
}
