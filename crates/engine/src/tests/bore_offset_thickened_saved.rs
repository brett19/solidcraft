use super::*;

/// `bore-offset-thickened-scx-round-60.sc`, saved by the port's round 60: a block 80 x 80 x 40 with a bore
/// of radius 20, the bore's face offset 1 into it (`Liner face`, radius 19) and that thickened by 1
/// (`Liner`). Round 60 had the offset facing back at the block, so its liner fills 19 to 20,
/// 40π (20² − 19²) mm³. It opens as saved, and the rebuild gives 18 to 19, 40π (19² − 18²), and says so.
#[test]
fn a_liner_round_60_grew_back_to_the_block_is_rebuilt_into_the_bore_and_says_so() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/bore-offset-thickened-scx-round-60.sc");
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    let liner = |s: &mut Session| {
        let m = run(s, "inspect.measure", json!({}));
        m["bodies"].as_array().unwrap().iter().find(|b| b["name"] == "Liner").and_then(|b| b["volume_mm3"].as_f64()).unwrap()
    };
    let ring = |from: f64, to: f64| 40.0 * std::f64::consts::PI * (to * to - from * from);
    let saved = liner(&mut s);
    assert!(rel(saved, ring(19.0, 20.0)) < 1e-9, "as saved: {saved}");
    let said = s.settle_recheck(true).join(" ");
    let built = liner(&mut s);
    assert!(rel(built, ring(18.0, 19.0)) < 1e-9, "rebuilt: {built}; {said}");
    assert!(said.contains("came out differently") && said.contains("Liner"), "{said}");
}
