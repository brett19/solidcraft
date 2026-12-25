use std::f64::consts::TAU;

use solidcraft_math::det;

use super::*;

fn m(deg: f64, through: bool, start: f64, reach: f64) -> Member {
    let a = deg.to_radians();
    Member { dir: Vec2::new(det::cos(a), det::sin(a)), side: 0.0, width: 100.0, flat: 80.0, through, start, ends: None, reach }
}

const STRAIGHT: OutlineSpec = OutlineSpec { edges: Edges::Straight, setback: 0.0, cutback: 0.0 };

fn corners(l: &Loop2) -> Vec<(f64, f64)> {
    l.segs
        .iter()
        .map(|s| {
            let p = s.start();
            (p.x, p.y)
        })
        .collect()
}

fn k() -> Vec<Member> {
    vec![m(0.0, true, 0.0, 260.0), m(45.0, false, 0.0, 260.0), m(135.0, false, 0.0, 260.0)]
}

/// A member that runs past the plate both ways.
const FAR: (f64, f64) = (-5000.0, 5000.0);

fn polygon(corners: &[(f64, f64)]) -> Loop2 {
    let at = |&(x, y): &(f64, f64)| Point2::new(x, y);
    Loop2 { segs: corners.iter().zip(corners.iter().cycle().skip(1)).map(|(a, b)| Seg2::Line { a: at(a), b: at(b) }).collect() }
}

fn assert_corners(l: &Loop2, want: &[(f64, f64)]) {
    let got = corners(l);
    assert_eq!(got.len(), want.len(), "{got:?} vs {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g.0 - w.0).abs() < 1e-3 && (g.1 - w.1).abs() < 1e-3, "{got:?} vs {want:?}");
    }
}

fn area(l: &Loop2) -> f64 {
    l.signed_area()
}

#[test]
fn k_joint_is_the_trapezoid() {
    let a = 260.0 / 2f64.sqrt();
    let o = outline(&k(), &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(260.0, -50.0), (a, a), (-a, a), (-260.0, -50.0)]);
    let s = area(&o.boundary);
    assert!((s - 103792.8066).abs() < 1e-3, "{s} vs 103792.8066");
    assert!(o.notes.is_empty());
}

#[test]
fn l_corner_is_a_triangle() {
    let ms = [m(0.0, false, -50.0, 260.0), m(90.0, false, -50.0, 260.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(260.0, -50.0), (-50.0, 260.0), (-50.0, -50.0)]);
    let s = area(&o.boundary);
    assert!((s - 48050.0).abs() < 1e-3, "{s} vs 48050");
}

#[test]
fn t_joint_is_a_triangle() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, false, 0.0, 260.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(260.0, -50.0), (0.0, 260.0), (-260.0, -50.0)]);
}

#[test]
fn cross_is_a_square_on_the_centrelines() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(260.0, 0.0), (0.0, 260.0), (-260.0, 0.0), (0.0, -260.0)]);
}

#[test]
fn a_sideways_axis_moves_its_corners() {
    let mut ms = k();
    if let Some(chord) = ms.first_mut() {
        chord.side = 10.0;
    }
    let o = outline(&ms, &STRAIGHT).unwrap();
    let c = corners(&o.boundary);
    let (first, last) = (c[0], c[c.len() - 1]);
    assert!((first.0 - 260.0).abs() < 1e-3 && (first.1 + 40.0).abs() < 1e-3, "{c:?}");
    assert!((last.0 + 260.0).abs() < 1e-3 && (last.1 + 40.0).abs() < 1e-3, "{c:?}");
}

#[test]
fn members_pointing_the_same_way_are_refused() {
    let ms = [m(0.0, true, 0.0, 260.0), m(0.5, false, 0.0, 260.0)];
    assert!(outline(&ms, &STRAIGHT).is_err());
}

#[test]
fn hostile_numbers_are_refused() {
    let with = |f: &dyn Fn(&mut Member)| {
        let mut ms = k();
        f(&mut ms[1]);
        ms
    };
    let cases: Vec<Vec<Member>> = vec![
        with(&|x| x.width = f64::NAN),
        with(&|x| x.width = 0.0),
        with(&|x| x.width = -1.0),
        with(&|x| x.reach = f64::INFINITY),
        with(&|x| x.reach = MAX_REACH + 1.0),
        with(&|x| x.dir = Vec2::new(0.8, 0.8)),
        vec![m(0.0, true, 0.0, 260.0)],
        (0..7).map(|i| m(f64::from(i) * 50.0, false, 0.0, 260.0)).collect(),
    ];
    for ms in &cases {
        assert!(outline(ms, &STRAIGHT).is_err(), "{ms:?}");
    }
}

const ARC: OutlineSpec = OutlineSpec { edges: Edges::Arc, ..STRAIGHT };

/// Each segment's kind: `Some((centre, radius))` for an arc, `None` for a line.
fn kinds(l: &Loop2) -> Vec<Option<(Point2, f64)>> {
    l.segs
        .iter()
        .map(|s| match *s {
            Seg2::Arc { center, radius, .. } => Some((center, radius)),
            _ => None,
        })
        .collect()
}

fn assert_arc(s: Option<&Seg2>, center: (f64, f64), radius: f64, from: (f64, f64), to: (f64, f64)) {
    let Some(&Seg2::Arc { center: c, radius: r, sweep, .. }) = s else {
        panic!("{s:?} is not an arc");
    };
    let (a, b) = (s.unwrap().start(), s.unwrap().end());
    assert!(sweep > 0.0, "{s:?}");
    for (g, w) in [(c.x, center.0), (c.y, center.1), (r, radius), (a.x, from.0), (a.y, from.1), (b.x, to.0), (b.y, to.1)] {
        assert!((g - w).abs() < 1e-3, "{g} vs {w} in {s:?}");
    }
}

#[test]
fn l_arc_is_a_quarter_disc_on_the_outer_corner() {
    let ms = [m(0.0, false, -50.0, 260.0), m(90.0, false, -50.0, 260.0)];
    let o = outline(&ms, &ARC).unwrap();
    assert_arc(o.boundary.segs.first(), (-50.0, -50.0), 310.0, (260.0, -50.0), (-50.0, 260.0));
    let k = kinds(&o.boundary);
    assert_eq!(k.len(), 3, "{k:?}");
    assert!(k[1].is_none() && k[2].is_none(), "{k:?}");
    let s = area(&o.boundary);
    let want = PI * 310.0 * 310.0 / 4.0;
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    assert!((s - 75476.76).abs() < 1e-2, "{s} vs 75476.76");
    assert!(o.notes.is_empty());
}

#[test]
fn t_arc_is_one_circle_through_three_corners() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, false, 0.0, 260.0)];
    let o = outline(&ms, &ARC).unwrap();
    let c = (0.0, -125.0 / 31.0);
    let r: f64 = 8185.0 / 31.0;
    assert!((r - 264.0323).abs() < 1e-4);
    assert_eq!(o.boundary.segs.len(), 3, "{:?}", o.boundary);
    assert_arc(o.boundary.segs.first(), c, r, (260.0, -50.0), (0.0, 260.0));
    assert_arc(o.boundary.segs.get(1), c, r, (0.0, 260.0), (-260.0, -50.0));
    assert!(kinds(&o.boundary)[2].is_none());
    let theta = TAU - 2.0 * det::asin(260.0 / r);
    let want = r * r / 2.0 * (theta - det::sin(theta));
    let s = area(&o.boundary);
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    assert!(o.notes.is_empty());
}

#[test]
fn cross_arc_is_a_full_circle() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let o = outline(&ms, &ARC).unwrap();
    let k = kinds(&o.boundary);
    assert_eq!(k.len(), 4, "{k:?}");
    for (c, r) in k.iter().map(|x| x.unwrap()) {
        assert!(c.x.abs() < 1e-3 && c.y.abs() < 1e-3 && (r - 260.0).abs() < 1e-3);
    }
    let s = area(&o.boundary);
    let want = PI * 260.0 * 260.0;
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    assert!(o.notes.is_empty());
}

#[test]
fn corners_off_one_circle_refuse_the_arc() {
    let ms = [m(0.0, true, 0.0, 260.0), m(45.0, false, 0.0, 200.0), m(135.0, false, 0.0, 260.0)];
    let o = outline(&ms, &ARC).unwrap();
    assert_eq!(o.notes, [Note::ArcRefused]);
    assert_eq!(o.boundary, outline(&ms, &STRAIGHT).unwrap().boundary);
}

#[test]
fn k_trapezoid_is_cyclic_so_it_takes_an_arc() {
    let o = outline(&k(), &ARC).unwrap();
    assert!(o.notes.is_empty());
    let k = kinds(&o.boundary);
    assert_eq!(k.len(), 4, "{k:?}");
    assert!(k[..3].iter().all(Option::is_some) && k[3].is_none(), "{k:?}");
    let a = 260.0 / 2f64.sqrt();
    assert_corners(&o.boundary, &[(260.0, -50.0), (a, a), (-a, a), (-260.0, -50.0)]);
    // The circle through the trapezoid's corners: centre (0, y0) on its axis.
    let y0 = -2500.0 / (100.0 + 2.0 * a);
    let r = (det::powi(260.0, 2) + det::powi(50.0 + y0, 2)).sqrt();
    let segment = |chord: f64| {
        let theta = 2.0 * det::asin(chord / (2.0 * r));
        r * r / 2.0 * (theta - det::sin(theta))
    };
    let side = (det::powi(260.0 - a, 2) + det::powi(a + 50.0, 2)).sqrt();
    let want = 103792.8066 + 2.0 * segment(side) + segment(2.0 * a);
    let s = area(&o.boundary);
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
}

#[test]
fn arcs_that_would_wind_round_twice_are_refused() {
    // The chord's corners sit 1 mm above the branch's: the three corners go round Kåsa's
    // circle (centre (0, 33900.5)) clockwise, so counter-clockwise arcs would wind twice.
    let mut ms = vec![m(0.0, true, 0.0, 260.0), m(90.0, false, 0.0, 100.0)];
    ms[0].side = 151.0;
    let straight = outline(&ms, &STRAIGHT);
    assert!(straight.is_err(), "{straight:?}");
    assert_eq!(outline(&ms, &ARC), straight);
}

/// The reason `outline` refuses `ms` with.
fn refusal(ms: &[Member]) -> &'static str {
    match outline(ms, &STRAIGHT) {
        Err(Refused { reason, .. }) => reason,
        other => panic!("{other:?}"),
    }
}

#[test]
fn each_width_check_refuses_on_its_own() {
    let with = |f: &dyn Fn(&mut Member)| {
        let mut ms = k();
        f(&mut ms[1]);
        ms
    };
    let width = "a member width that is not positive";
    let flat = "a flat width outside 0 to the member width";
    for (ms, want) in [
        (
            with(&|x| {
                x.width = 0.0;
                x.flat = 0.0;
            }),
            width,
        ),
        (with(&|x| x.flat = 100.5), flat),
        (with(&|x| x.flat = -1.0), flat),
    ] {
        assert_eq!(refusal(&ms), want, "{ms:?}");
    }
}

#[test]
fn a_side_past_the_largest_reach_is_refused() {
    let mut ms = k();
    ms[0].side = -(MAX_REACH + 1.0);
    assert_eq!(refusal(&ms), "a side or start past 1500 mm from J");
}

#[test]
fn a_start_past_the_largest_reach_is_refused() {
    let mut ms = k();
    ms[1].start = MAX_REACH + 1.0;
    assert_eq!(refusal(&ms), "a side or start past 1500 mm from J");
}

fn l() -> Vec<Member> {
    vec![m(0.0, false, -50.0, 260.0), m(90.0, false, -50.0, 260.0)]
}

#[test]
fn k_setback_and_cutback() {
    let spec = OutlineSpec { setback: 8.0, cutback: 15.0, ..STRAIGHT };
    let o = outline(&k(), &spec).unwrap();
    assert_corners(
        &o.boundary,
        &[
            (238.8582, -42.0),
            (251.6551, -24.3744),
            (191.7533, 159.5714),
            (158.3167, 183.8478),
            (-158.3167, 183.8478),
            (-191.7533, 159.5714),
            (-251.6551, -24.3744),
            (-238.8582, -42.0),
        ],
    );
    let s = area(&o.boundary);
    assert!((s - 98707.1291).abs() < 1e-3, "{s} vs 98707.1291");
    assert!(o.notes.is_empty());
}

#[test]
fn cutback_is_limited_with_a_note() {
    let spec = OutlineSpec { cutback: 400.0, ..STRAIGHT };
    let o = outline(&l(), &spec).unwrap();
    assert_eq!(o.notes, [Note::CutbackLimited]);
    let s = area(&o.boundary);
    assert!((s - 24559.4003).abs() < 1e-3, "{s} vs 24559.4003");
    assert_corners(&o.boundary, &[(120.5, -50.0), (161.3586, 48.6414), (48.6414, 161.3586), (-50.0, 120.5), (-50.0, 89.5), (89.5, -50.0)]);
}

#[test]
fn setback_trims_an_arc_exactly() {
    let spec = OutlineSpec { setback: 8.0, ..ARC };
    let o = outline(&l(), &spec).unwrap();
    let x = -50.0 + (det::powi(310.0, 2) - 64.0).sqrt();
    assert!((x - 259.8968).abs() < 1e-4, "{x}");
    let arc = o.boundary.segs.iter().find(|s| matches!(s, Seg2::Arc { .. }));
    assert_arc(arc, (-50.0, -50.0), 310.0, (x, -42.0), (-42.0, x));
}

#[test]
fn a_setback_that_would_swallow_the_plate_is_refused() {
    let with = |setback, cutback| OutlineSpec { setback, cutback, ..STRAIGHT };
    for spec in
        [with(50.0, 0.0), with(60.0, 0.0), with(-1.0, 0.0), with(f64::NAN, 0.0), with(0.0, -1.0), with(0.0, f64::NAN), with(0.0, f64::INFINITY)]
    {
        assert!(outline(&k(), &spec).is_err(), "{spec:?}");
    }
    assert!(outline(&k(), &with(49.0, 0.0)).is_ok());
}

const HOLES: HoleSpec = HoleSpec { d0: 22.0, edge: 30.0, pitch: 60.0, end_clear: 30.0, lines: Lines::One, band: Band::Flat };

/// The holes of `spec` on `ms` laid out by `outline_spec`, as (member, along, across).
fn hole_list(ms: &[Member], outline_spec: &OutlineSpec, spec: &HoleSpec) -> Vec<(usize, f64, f64)> {
    let o = outline(ms, outline_spec).unwrap();
    holes(ms, &o.plate, spec).unwrap().iter().map(|h| (h.member, h.along, h.across)).collect()
}

fn assert_holes(got: &[(usize, f64, f64)], want: &[(usize, f64, f64)]) {
    assert_eq!(got.len(), want.len(), "{got:?} vs {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!(g.0 == w.0 && (g.1 - w.1).abs() < 1e-3 && (g.2 - w.2).abs() < 1e-3, "{got:?} vs {want:?}");
    }
}

/// `alongs` on `member`'s axis.
fn on_axis(member: usize, alongs: &[f64]) -> Vec<(usize, f64, f64)> {
    alongs.iter().map(|&a| (member, a, 0.0)).collect()
}

#[test]
fn k_one_line() {
    let ms = k();
    let got = hole_list(&ms, &STRAIGHT, &HOLES);
    let mut want = on_axis(0, &[-210.0, -150.0, -90.0, -30.0, 30.0, 90.0, 150.0, 210.0]);
    want.extend(on_axis(1, &[217.5, 157.5]));
    want.extend(on_axis(2, &[217.5, 157.5]));
    assert_holes(&got, &want);
    let o = outline(&ms, &STRAIGHT).unwrap();
    let hs = holes(&ms, &o.plate, &HOLES).unwrap();
    let h = hs.iter().find(|h| h.member == 1).unwrap();
    assert!((h.at.x - 153.7957).abs() < 1e-3, "{h:?}");
    assert!((h.at.y - 153.7957).abs() < 1e-3, "{h:?}");
}

#[test]
fn k_one_line_with_setback_and_cutback() {
    let spec = OutlineSpec { setback: 8.0, cutback: 15.0, ..STRAIGHT };
    let got = hole_list(&k(), &spec, &HOLES);
    let mut want = on_axis(0, &[-210.0, -150.0, -90.0, -30.0, 30.0, 90.0, 150.0, 210.0]);
    want.extend(on_axis(1, &[214.0, 154.0]));
    want.extend(on_axis(2, &[214.0, 154.0]));
    assert_holes(&got, &want);
}

fn two_lines(staggered: bool) -> HoleSpec {
    HoleSpec { lines: Lines::Two { gauge: 55.0, staggered }, ..HOLES }
}

#[test]
fn k_two_lines_staggered() {
    let got = hole_list(&k(), &STRAIGHT, &two_lines(true));
    let mut want: Vec<(usize, f64, f64)> = [-180.0, -120.0, -60.0, 0.0, 60.0, 120.0, 180.0].iter().map(|&a| (0, a, 27.5)).collect();
    want.extend([
        (1, 212.0, -27.5),
        (1, 152.0, -27.5),
        (1, 122.0, 27.5),
        (1, 182.0, 27.5),
        (2, 212.0, 27.5),
        (2, 152.0, 27.5),
        (2, 122.0, -27.5),
        (2, 182.0, -27.5),
    ]);
    assert_holes(&got, &want);
}

#[test]
fn k_two_lines_opposite() {
    let got = hole_list(&k(), &STRAIGHT, &two_lines(false));
    assert_holes(&got, &[(1, 190.0, 27.5), (1, 130.0, 27.5), (1, 190.0, -27.5), (2, 190.0, 27.5), (2, 190.0, -27.5), (2, 130.0, -27.5)]);
}

#[test]
fn a_band_narrower_than_the_hole_gives_no_holes() {
    let mut ms = k();
    ms[0].flat = 20.0;
    let got = hole_list(&ms, &STRAIGHT, &HOLES);
    assert!(got.iter().all(|h| h.0 != 0), "{got:?}");
}

#[test]
fn hostile_hole_numbers_are_refused() {
    let ms = k();
    let o = outline(&ms, &STRAIGHT).unwrap();
    for spec in [
        HoleSpec { pitch: 0.0, ..HOLES },
        HoleSpec { pitch: -1.0, ..HOLES },
        HoleSpec { pitch: f64::NAN, ..HOLES },
        HoleSpec { d0: f64::NAN, ..HOLES },
        HoleSpec { edge: f64::INFINITY, ..HOLES },
        HoleSpec { lines: Lines::Two { gauge: 0.0, staggered: true }, ..HOLES },
        HoleSpec { pitch: 5e-324, ..HOLES },
        HoleSpec { pitch: 10.0, ..HOLES },
        HoleSpec { d0: 0.5, ..HOLES },
    ] {
        assert!(holes(&ms, &o.plate, &spec).is_err(), "{spec:?}");
    }
}

#[test]
fn holes_follow_a_sideways_axis() {
    let mut ms = k();
    ms[0].side = 10.0;
    let o = outline(&ms, &STRAIGHT).unwrap();
    let spec = HoleSpec { pitch: 50.0, ..HOLES };
    let hs = holes(&ms, &o.plate, &spec).unwrap();
    // Clear of the chord moved 10 mm up, each brace's run starts past 117.5 (so a sign error
    // in the chord's side would add a hole there).
    for i in [1, 2] {
        let alongs: Vec<f64> = hs.iter().filter(|h| h.member == i).map(|h| h.along).collect();
        assert_reaches(&alongs, &[217.5, 167.5]);
    }
    let (chord, braces): (Vec<&Hole>, Vec<&Hole>) = hs.iter().partition(|h| h.member == 0);
    assert!(!chord.is_empty() && !braces.is_empty(), "{hs:?}");
    for h in chord {
        assert!(h.across.abs() < 1e-9 && (h.at.y - 10.0).abs() < 1e-9, "{h:?}");
    }
    // Clear of the moved chord's body: half its width plus end_clear.
    for h in braces {
        assert!((h.at.y - 10.0).abs() >= 80.0 - 1e-9, "{h:?}");
    }
}

#[test]
fn holes_keep_clear_of_an_arc_edge() {
    // A full r = 260 circle: on y = 0 the run is |x| <= 230 (edge 30) and |x| >= 80 (clear of
    // the other member's half width 50 by 30), so [80, 230] each side, 3 holes centred in each.
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let got = hole_list(&ms, &ARC, &HOLES);
    let alongs = [-215.0, -155.0, -95.0, 95.0, 155.0, 215.0];
    let mut want = on_axis(0, &alongs);
    want.extend(on_axis(1, &alongs));
    assert_holes(&got, &want);
}

#[test]
fn a_run_takes_at_most_its_cap() {
    let ms = [m(0.0, true, 0.0, 1500.0), m(90.0, false, 0.0, 260.0)];
    let spec = HoleSpec { d0: 1.0, edge: 1.0, pitch: 1.0, end_clear: 1.0, ..HOLES };
    let got = hole_list(&ms, &STRAIGHT, &spec);
    let chord: Vec<f64> = got.iter().filter(|h| h.0 == 0).map(|h| h.1).collect();
    assert_eq!(chord.len(), MAX_HOLES_PER_RUN, "{chord:?}");
    assert!(chord.iter().all(|a| a.is_finite()), "{chord:?}");
    // The run is symmetric about J, and so are its capped holes.
    let (lo, hi) = (chord[0], chord[chord.len() - 1]);
    assert!((lo + hi).abs() < 1e-9, "{chord:?}");
}

#[test]
fn staggered_lines_on_a_cross_place_each_centre_once() {
    // Each line has a run either side of the other member, [-190, -80] and [80, 190]: every
    // source run's phase used to be applied to every run of the other line. At pitch 90 the
    // source holes are -180/-90 and 90/180, the two stagger bases -135 and 135 are three pitches
    // apart, and -135 and 135 came out twice; at pitch 60 the bases are half a pitch out of step,
    // and holes came out 30 mm apart.
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    for pitch in [90.0, 60.0] {
        let hs = holes(&ms, &o.plate, &HoleSpec { pitch, ..two_lines(true) }).unwrap();
        assert!(hs.iter().any(|h| h.along < 0.0) && hs.iter().any(|h| h.along > 0.0), "{hs:?}");
        // Every centre distinct, and along one line a pitch or more from any other.
        for (i, a) in hs.iter().enumerate() {
            for b in &hs[i + 1..] {
                assert!(a.member != b.member || a.at.distance(b.at) > 1e-6, "{a:?} twice in {hs:?}");
                let same_line = a.member == b.member && (a.across - b.across).abs() < 1e-9;
                assert!(!same_line || (a.along - b.along).abs() >= pitch - 1e-9, "{a:?} and {b:?} in {hs:?}");
            }
        }
    }
}

#[test]
fn a_notch_across_one_staggered_line_keeps_the_other_line_out_of_step() {
    // A notch from the top across the upper line only: the upper line has two runs whose holes
    // are out of step (-30 and 40 apart from a pitch multiple), the lower line one run beside
    // both, taking the left run's phase. Beside the right run its holes would come 20 mm along
    // from the upper ones (and used to).
    let pts = [(-300.0, -60.0), (300.0, -60.0), (300.0, 60.0), (20.0, 60.0), (20.0, 10.0), (0.0, 10.0), (0.0, 60.0), (-300.0, 60.0)];
    let boundary = Loop2 {
        segs: pts
            .iter()
            .zip(pts.iter().cycle().skip(1))
            .map(|(&(ax, ay), &(bx, by))| Seg2::Line { a: Point2::new(ax, ay), b: Point2::new(bx, by) })
            .collect(),
    };
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let spec = HoleSpec { edge: 5.0, end_clear: 0.0, ..two_lines(true) };
    let hs = holes(&ms, &Plate::new(&boundary).unwrap(), &spec).unwrap();
    let line = |across: f64| -> Vec<f64> { hs.iter().filter(|h| h.member == 0 && (h.across - across).abs() < 1e-9).map(|h| h.along).collect() };
    let (upper, lower) = (line(27.5), line(-27.5));
    assert!(upper.iter().any(|&a| a < 0.0) && upper.iter().any(|&a| a > 20.0), "{upper:?}");
    // The lower line keeps its holes beside the left run; beside the right one, out of step by
    // 10 mm, every one of them would come within half a pitch, so none is left there.
    assert!(lower.iter().any(|&a| a < 0.0), "{lower:?}");
    for b in &lower {
        for a in &upper {
            assert!((a - b).abs() >= 30.0 - 1e-9, "{b} beside {a}: {upper:?} {lower:?}");
        }
    }
}

#[test]
fn a_branch_starting_past_j_keeps_its_holes_on_its_body() {
    // The branch's body starts 250 mm up: its holes keep the edge distance from its end.
    let ms = [m(0.0, true, 0.0, 600.0), m(90.0, false, 250.0, 600.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    let hs = holes(&ms, &o.plate, &HOLES).unwrap();
    let branch: Vec<&Hole> = hs.iter().filter(|h| h.member == 1).collect();
    assert!(!branch.is_empty(), "{hs:?}");
    for h in branch {
        assert!(h.along >= 250.0 + HOLES.edge - 1e-9, "{h:?}");
    }
    // A branch starting past its search's far end gets no holes, and no huge loop.
    let far = [m(0.0, true, 0.0, 260.0), m(90.0, false, 1500.0, 260.0)];
    let o = outline(&t(260.0), &STRAIGHT).unwrap();
    assert!(holes(&far, &o.plate, &HOLES).unwrap().iter().all(|h| h.member == 0));
}

/// From `p` to the nearest point of a line or an arc, worked out here: what lays the holes out
/// (scx, through `Plate`) is not asked.
fn distance_to(seg: &Seg2, p: Point2) -> f64 {
    match *seg {
        Seg2::Line { a, b } => {
            let along = b - a;
            let t = (p - a).dot(along) / along.dot(along);
            p.distance(a + along * t.clamp(0.0, 1.0))
        }
        Seg2::Arc { center, radius, start, sweep } => {
            let out = p - center;
            // How far round the arc's own way `p` lies from its start.
            let on = (det::atan2(out.y, out.x) - start) * sweep.signum();
            if on.rem_euclid(TAU) <= sweep.abs() { (out.len() - radius).abs() } else { p.distance(seg.start()).min(p.distance(seg.end())) }
        }
        _ => panic!("a plate's edge is lines and arcs: {seg:?}"),
    }
}

#[test]
fn the_tests_distance_to_a_line_and_an_arc() {
    let p = |x, y| Point2::new(x, y);
    let line = Seg2::Line { a: p(0.0, 0.0), b: p(10.0, 0.0) };
    // A half circle over the x axis, each way round.
    let half = |start, sweep| Seg2::Arc { center: p(0.0, 0.0), radius: 10.0, start, sweep };
    let (left, right) = (half(0.0, PI), half(PI, -PI));
    for (seg, at, want) in [
        (&line, p(5.0, 3.0), 3.0),
        (&line, p(13.0, 4.0), 5.0),
        (&line, p(-3.0, -4.0), 5.0),
        (&left, p(0.0, 14.0), 4.0),
        (&left, p(3.0, 4.0), 5.0),
        (&left, p(10.0, -5.0), 5.0),
        (&right, p(0.0, 14.0), 4.0),
        (&right, p(-10.0, -5.0), 5.0),
    ] {
        assert!((distance_to(seg, at) - want).abs() < 1e-12, "{seg:?} {at:?}: {}", distance_to(seg, at));
    }
}

#[test]
fn a_notch_between_two_samples_holds_no_hole() {
    // A 600 mm plate with a 0.3 mm notch from its top down across the chord's hole line, between
    // the samples at 150 and 150.5. The run on y = 0 is [-299.5, 300] and its centres sit at
    // 30.25 + 60 i: one at 150.25, in the notch.
    let p = |x, y| Point2::new(x, y);
    let (a, b) = (150.1, 150.4);
    let pts = [p(-299.75, -60.0), p(300.25, -60.0), p(300.25, 60.0), p(b, 60.0), p(b, -30.0), p(a, -30.0), p(a, 60.0), p(-299.75, 60.0)];
    let boundary = Loop2 { segs: pts.iter().zip(pts.iter().cycle().skip(1)).map(|(&a, &b)| Seg2::Line { a, b }).collect() };
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let spec = HoleSpec { edge: 0.05, end_clear: 0.0, ..HOLES };
    let hs = holes(&ms, &Plate::new(&boundary).unwrap(), &spec).unwrap();
    let chord: Vec<&Hole> = hs.iter().filter(|h| h.member == 0).collect();
    assert_eq!(chord.len(), 9, "{chord:?}");
    // Every hole passes the containment and edge test (end_clear is 0), and none is in the notch.
    for h in &hs {
        assert!(!(a..=b).contains(&h.at.x), "{h:?} in the notch");
        let edge = boundary.segs.iter().map(|s| distance_to(s, h.at)).fold(f64::INFINITY, f64::min);
        assert!(boundary.contains(h.at) && edge >= spec.edge - 1e-9, "{h:?}: {edge}");
    }
}

const FIT_OUTLINE: OutlineSpec = OutlineSpec { setback: 8.0, cutback: 15.0, ..STRAIGHT };

fn assert_reaches(got: &[f64], want: &[f64]) {
    assert_eq!(got.len(), want.len(), "{got:?} vs {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() < 1e-3, "{got:?} vs {want:?}");
    }
}

#[test]
fn k_fit_two_three_four() {
    for (n, want) in [(2, [100.0, 240.0, 240.0]), (3, [100.0, 320.0, 320.0]), (4, [105.0, 400.0, 400.0])] {
        let fit = fit_reaches(&k(), &FIT_OUTLINE, &HOLES, &[n; 3]).unwrap();
        assert_reaches(&fit.reaches, &want);
        assert!(fit.short.is_empty(), "{fit:?}");
    }
}

#[test]
fn an_impossible_count_is_reported_short() {
    // At 1500 mm the chord takes 3 holes at this pitch and each branch 2. (At pitch 600 the
    // chord gets its 4 at 925 mm once the branches reach 1500 mm, so only they'd be short.)
    let spec = HoleSpec { pitch: 1000.0, ..HOLES };
    let fit = fit_reaches(&k(), &FIT_OUTLINE, &spec, &[4; 3]).unwrap();
    assert_eq!(fit.short, [0, 1, 2]);
    assert_reaches(&fit.reaches, &[MAX_REACH; 3]);
}

#[test]
fn counts_must_match_members() {
    assert!(fit_reaches(&k(), &FIT_OUTLINE, &HOLES, &[2, 2]).is_err());
    assert!(fit_reaches(&k(), &FIT_OUTLINE, &HOLES, &[2; 4]).is_err());
    let over = MAX_HOLES_PER_RUN + 1;
    assert!(fit_reaches(&k(), &FIT_OUTLINE, &HOLES, &[2, over, 2]).is_err());
}

#[test]
fn every_member_not_short_has_its_count_on_the_fitted_plate() {
    // On a T at pitch 50, the branch's climb after the chord's moves the chord's edges: the chord
    // once kept its 3 holes on the climb but had 2 on the plate returned.
    let ms = t(260.0);
    let spec = HoleSpec { pitch: 50.0, ..HOLES };
    let counts = [3, 1];
    let fit = fit_reaches(&ms, &FIT_OUTLINE, &spec, &counts).unwrap();
    let mut fitted = ms.clone();
    for (m, &r) in fitted.iter_mut().zip(&fit.reaches) {
        m.reach = r;
    }
    let o = outline(&fitted, &FIT_OUTLINE).unwrap();
    let hs = holes(&fitted, &o.plate, &spec).unwrap();
    for (i, &n) in counts.iter().enumerate() {
        let got = hs.iter().filter(|h| h.member == i).count();
        assert_eq!(got < n, fit.short.contains(&i), "member {i}: {got} of {n} in {fit:?}");
    }
    assert!(fit.short.is_empty(), "{fit:?}");
}

fn t(reach: f64) -> Vec<Member> {
    vec![m(0.0, true, 0.0, reach), m(90.0, false, 0.0, reach)]
}

#[test]
fn edge_runs_on_a_t_plate() {
    let r = 32500f64.sqrt();
    let ms = t(100.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(100.0, -50.0), (0.0, 100.0), (-100.0, -50.0)]);
    let e = edge_runs(&ms, &o.plate).unwrap();
    assert_eq!(e.runs.len(), 1, "{e:?}");
    let run = &e.runs[0];
    assert!(run.closed, "{run:?}");
    let want = 200.0 + 2.0 * r;
    assert!((run.length - want).abs() < 1e-3, "{} vs {want}", run.length);
    assert!((want - 560.5551).abs() < 1e-4);
    let segs = Loop2 { segs: run.segs.clone() };
    assert!(segs.is_closed(1e-9), "{run:?}");
    let per = [200.0 + 4.0 / 3.0 * r, 2.0 / 3.0 * r];
    assert!((per[0] - 440.3701).abs() < 1e-4 && (per[1] - 120.1850).abs() < 1e-4);
    assert_reaches(&e.per_member, &per);
}

#[test]
fn overhang_runs_on_a_t_plate() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    let runs = overhang_runs(&ms, &o.plate).unwrap();
    let of = |i: usize| -> Vec<&OverhangRun> { runs.iter().filter(|r| r.member == i).collect() };
    let chord: f64 = 260.0 * 210.0 / 310.0 - 50.0;
    let branch: f64 = 260.0 - 310.0 * 50.0 / 260.0 - 50.0;
    assert!((chord - 126.1290).abs() < 1e-4 && (branch - 150.3846).abs() < 1e-4);
    for (i, want) in [(0, chord), (1, branch)] {
        let got = of(i);
        assert_eq!(got.len(), 2, "{runs:?}");
        for r in got {
            let seg_len = r.seg.start().distance(r.seg.end());
            assert!((r.length - want).abs() < 1e-3, "{} vs {want}", r.length);
            assert!((seg_len - want).abs() < 1e-3, "{seg_len} vs {want}");
        }
    }
    // The chord's bottom side lies on the plate's edge.
    for r in of(0) {
        for p in [r.seg.start(), r.seg.end()] {
            assert!((p.y - 50.0).abs() < 1e-9, "{r:?}");
        }
    }
}

#[test]
fn contact_areas_on_a_t_plate() {
    let ms = t(100.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    for (i, want) in [(0, 13333.3333), (1, 6250.0)] {
        let s = contact_area(&ms, i, &o.plate).unwrap();
        assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    }
    assert!(contact_area(&ms, 2, &o.plate).is_err());
}

#[test]
fn contact_area_on_an_arc() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let o = outline(&ms, &ARC).unwrap();
    let r: f64 = 260.0;
    let want = 2.0 * (50.0 * (r * r - 2500.0).sqrt() + r * r * det::asin(50.0 / r));
    for i in 0..2 {
        let s = contact_area(&ms, i, &o.plate).unwrap();
        assert!(((s - want) / want).abs() < 1e-6, "{s} vs {want}");
    }
}

#[test]
fn branch_packer_stops_at_the_chord() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    let y50: f64 = -50.0 + 310.0 * 210.0 / 260.0;
    assert!((y50 - 200.3846).abs() < 1e-4);
    let want = 100.0 * (y50 - 50.0) + 2.0 * (0.5 * 50.0 * (260.0 - y50));
    assert!((want - 18019.23).abs() < 1e-2);
    let ps = packer_region(&ms, 1, &[0.0, 10.0], FAR, &o.plate).unwrap();
    assert_eq!(ps.len(), 1, "{ps:?}");
    let p = &ps[0];
    let s = area(p);
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    for (x, y) in corners(p) {
        assert!(x.abs() <= 50.0 + 1e-9 && y >= 50.0 - 1e-9, "{p:?}");
    }
    let has = |cx: f64, cy: f64| corners(p).iter().any(|&(x, y)| (x - cx).abs() < 1e-3 && (y - cy).abs() < 1e-3);
    for (cx, cy) in [(50.0, 50.0), (50.0, y50), (0.0, 260.0), (-50.0, y50), (-50.0, 50.0)] {
        assert!(has(cx, cy), "{p:?}");
    }
    assert!(packer_region(&ms, 0, &[0.0, 10.0], FAR, &o.plate).unwrap().is_empty());
}

#[test]
fn chord_packer_goes_round_a_deeper_branch() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    let band: f64 = 52000.0 - 2.0 * (260.0 / 310.0) * 5000.0;
    assert!((band - 43612.9032).abs() < 1e-4);
    let want = band - 5000.0;
    let ps = packer_region(&ms, 0, &[10.0, 0.0], FAR, &o.plate).unwrap();
    assert_eq!(ps.len(), 3, "{ps:?}");
    let areas: Vec<f64> = ps.iter().map(area).collect();
    let total: f64 = areas.iter().sum();
    assert!((total - want).abs() < 1e-3, "{total} vs {want}");
    // Left of the branch, right of it, and its band behind its start.
    assert!((areas[0] - areas[1]).abs() < 1e-3, "{areas:?}");
    assert!((areas[2] - 5000.0).abs() < 1e-3, "{areas:?}");
    for (x, y) in corners(&ps[2]) {
        assert!(x.abs() <= 50.0 + 1e-9 && (-50.0 - 1e-9..=1e-9).contains(&y), "{ps:?}");
    }
}

#[test]
fn crossing_chords_split_into_two() {
    let ms = [m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)];
    let o = outline(&ms, &STRAIGHT).unwrap();
    // The diamond's width at height y is 2 (260 - |y|).
    let want = 2.0 * 2.0 * (260.0 * 50.0 - 0.5 * 50.0 * 50.0) - 100.0 * 100.0;
    let ps = packer_region(&ms, 0, &[10.0, 0.0], FAR, &o.plate).unwrap();
    assert_eq!(ps.len(), 2, "{ps:?}");
    let total: f64 = ps.iter().map(area).sum();
    assert!((total - want).abs() < 1e-3, "{total} vs {want}");
    let a = corners(&ps[0]);
    let b = corners(&ps[1]);
    assert_eq!(a.len(), b.len(), "{ps:?}");
    for &(x, y) in &a {
        let mirrored = b.iter().any(|&(bx, by)| (bx + x).abs() < 1e-3 && (by - y).abs() < 1e-3);
        assert!(mirrored, "{ps:?}");
    }
}

#[test]
fn equal_gaps_go_to_the_lower_member() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    // The chord keeps its whole band.
    let ps = packer_region(&ms, 0, &[10.0, 10.0], FAR, &o.plate).unwrap();
    assert_eq!(ps.len(), 1, "{ps:?}");
    let want = contact_area(&ms, 0, &o.plate).unwrap();
    let s = area(&ps[0]);
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    // The branch loses the 100 x 50 of its band on the chord.
    let ps = packer_region(&ms, 1, &[10.0, 10.0], FAR, &o.plate).unwrap();
    assert_eq!(ps.len(), 1, "{ps:?}");
    let want = contact_area(&ms, 1, &o.plate).unwrap() - 5000.0;
    let s = area(&ps[0]);
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
    for (_, y) in corners(&ps[0]) {
        assert!(y >= 50.0 - 1e-9, "{ps:?}");
    }
}

#[test]
fn thin_gaps_get_no_packer() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert!(packer_region(&ms, 1, &[0.0, 0.4], FAR, &o.plate).unwrap().is_empty());
}

#[test]
fn gaps_must_match_members() {
    let ms = t(260.0);
    let o = outline(&ms, &STRAIGHT).unwrap();
    for gaps in [&[10.0][..], &[0.0, 10.0, 10.0], &[-1.0, 10.0], &[0.0, f64::NAN], &[0.0, f64::INFINITY]] {
        assert!(packer_region(&ms, 1, gaps, FAR, &o.plate).is_err(), "{gaps:?}");
    }
    assert!(packer_region(&ms, 2, &[0.0, 10.0], FAR, &o.plate).is_err());
}

#[test]
fn plate_region_has_a_hole_per_hole() {
    let ms = k();
    let o = outline(&ms, &STRAIGHT).unwrap();
    let hs = holes(&ms, &o.plate, &HOLES).unwrap();
    assert_eq!(hs.len(), 12);
    let r = plate_region(&o.plate, &hs, 22.0).unwrap();
    assert_eq!(r.outer, o.boundary);
    assert_eq!(r.holes.len(), 12);
    for (l, h) in r.holes.iter().zip(&hs) {
        match l.segs[..] {
            [Seg2::Arc { center, radius, sweep, .. }] => {
                assert_eq!(center, h.at);
                assert!((radius - 11.0).abs() < 1e-12, "{l:?}");
                assert!((sweep + TAU).abs() < 1e-12, "{l:?}");
            }
            _ => panic!("{l:?}"),
        }
    }
    assert_eq!(hole_loops(&hs, 22.0).unwrap(), r.holes);
    let s = r.outer.signed_area() + r.holes.iter().map(|h| h.signed_area()).sum::<f64>();
    let want = 103792.8066 - 12.0 * PI * 11.0 * 11.0;
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
}

/// A hole at `(x, y)` on member 0.
fn hole_at(x: f64, y: f64) -> Hole {
    Hole { at: Vec2::new(x, y), member: 0, along: x, across: y }
}

/// The reason `plate_region` refuses `holes` on `boundary` with, at d0 22.
fn region_refusal(plate: &Plate, holes: &[Hole]) -> &'static str {
    match plate_region(plate, holes, 22.0) {
        Err(Refused { reason, .. }) => reason,
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_hole_off_the_edge_is_refused() {
    let o = outline(&k(), &STRAIGHT).unwrap();
    let edge = "edge distance must be more than half the hole";
    // 10 mm from the bottom edge, under the 11 mm radius.
    assert_eq!(region_refusal(&o.plate, &[hole_at(0.0, -40.0)]), edge);
    // Exactly the radius from it: the circle touches the edge.
    assert_eq!(region_refusal(&o.plate, &[hole_at(0.0, -39.0)]), edge);
    assert_eq!(region_refusal(&o.plate, &[hole_at(0.0, -100.0)]), "a hole centre outside the plate");
}

/// A Ø22 hole keeps more than 11.000001 mm from the edge, with none of the 1e-9 mm the search for
/// centres allows.
#[test]
fn a_holes_edge_clearance_has_no_slack() {
    let corners = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)].map(|(x, y)| Vec2::new(x, y));
    let plate = Plate::new(&Loop2::polygon(&corners)).unwrap();
    let least = 11.0 + HOLE_CLEAR;
    let edge = "edge distance must be more than half the hole";
    for x in [11.000_000_999_5, least.next_down(), least] {
        // The search takes all three.
        assert_eq!(plate.hole_fits(Vec2::new(x, 50.0), &HoleRoom { edge: least, clear: 0.0, others: &[] }), Ok(true), "{x}");
        assert_eq!(region_refusal(&plate, &[hole_at(x, 50.0)]), edge, "{x}");
    }
    assert_eq!(plate_region(&plate, &[hole_at(least.next_up(), 50.0)], 22.0).unwrap().holes.len(), 1);
}

#[test]
fn an_outline_whose_area_overflows_is_refused() {
    // Finite corners whose area overflows to a NaN: refused, not taken as a plate.
    let c = 1e308;
    let corners = [Point2::new(-c, -c), Point2::new(c, -c), Point2::new(c, c), Point2::new(-c, c)];
    let square = Loop2 { segs: corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&a, &b)| Seg2::Line { a, b }).collect() };
    assert!(square.signed_area().is_nan());
    assert_eq!(Plate::new(&square), None);
}

#[test]
fn holes_that_touch_or_overlap_are_refused() {
    let ms = k();
    let o = outline(&ms, &STRAIGHT).unwrap();
    let touching = HoleSpec { pitch: 22.0, ..HOLES };
    let overlapping = HoleSpec { lines: Lines::Two { gauge: 10.0, staggered: false }, ..HOLES };
    for spec in [touching, overlapping] {
        let hs = holes(&ms, &o.plate, &spec).unwrap();
        assert_eq!(region_refusal(&o.plate, &hs), "holes that overlap or touch", "{spec:?}");
    }
}

#[test]
fn hole_numbers_past_1e6_are_refused() {
    let hs = [hole_at(0.0, 0.0)];
    assert!(hole_loops(&hs, 1e300).is_err());
    assert!(hole_loops(&[hole_at(1e7, 0.0)], 22.0).is_err());
    assert!(hole_loops(&[hole_at(0.0, -1e7)], 22.0).is_err());
    assert!(hole_loops(&hs, 22.0).is_ok());
}

#[test]
fn open_side_corners_slide_onto_the_arc_along_their_edge() {
    // Kåsa's circle sits 0.334 mm off these corners: the chord's corners keep to its bottom
    // edge, y = -50, so the whole bottom edge is a weld run on the chord.
    let mut ms = k();
    ms[1].reach = 261.0;
    let o = outline(&ms, &ARC).unwrap();
    assert!(o.notes.is_empty(), "{o:?}");
    let c = corners(&o.boundary);
    let (first, last) = (c[0], c[c.len() - 1]);
    assert!((first.1 + 50.0).abs() < 1e-9 && (last.1 + 50.0).abs() < 1e-9, "{c:?}");
    let bottom = o.boundary.segs.last().unwrap();
    assert!(matches!(bottom, Seg2::Line { .. }), "{bottom:?}");
    let bottom_len = first.0 - last.0;
    // Each chord corner's arc up to the chord's top side edge, y = 50.
    let (right, left) = match (o.boundary.segs.first(), o.boundary.segs.get(2)) {
        (Some(&Seg2::Arc { center, radius, start, .. }), Some(&Seg2::Arc { start: s2, sweep: w2, .. })) => {
            let a50 = det::asin((50.0 - center.y) / radius);
            (radius * (a50 - start), radius * (s2 + w2 - (PI - a50)))
        }
        other => panic!("{other:?}"),
    };
    let e = edge_runs(&ms, &o.plate).unwrap();
    let want = bottom_len + right + left;
    let got = e.per_member[0];
    assert!((got - want).abs() < 1e-3, "{got} vs {want}");
}

#[test]
fn a_far_meeting_point_across_an_open_gap_is_a_straight_edge() {
    // The outside edges of the 0° and 179.9° members meet near (11459, -50): too far, so the
    // edge across the gap runs straight from one corner to the other.
    let mut ms = vec![m(0.0, false, 0.0, 260.0), m(90.0, false, 0.0, 260.0), m(179.9, false, 0.0, 260.0)];
    ms[2].width = 60.0;
    ms[2].flat = 40.0;
    let o = outline(&ms, &STRAIGHT).unwrap();
    for (x, y) in corners(&o.boundary) {
        assert!(det::hypot(x, y) <= MAX_REACH + 100.0, "{:?}", o.boundary);
    }
    assert_eq!(o.boundary.segs.len(), 3, "{:?}", o.boundary);
    let a = 179.9f64.to_radians();
    let b = Point2::new(260.0 * det::cos(a), 260.0 * det::sin(a)) + Vec2::new(-det::sin(a), det::cos(a)) * 30.0;
    match o.boundary.segs.last() {
        Some(&Seg2::Line { a: p, b: q }) => {
            assert!(p.distance(b) < 1e-9 && q.distance(Point2::new(260.0, -50.0)) < 1e-9);
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_capped_run_stays_centred() {
    let got = centred((-700.0, 300.0), 1.0);
    assert_eq!(got.len(), MAX_HOLES_PER_RUN, "{got:?}");
    let (lo, hi) = (got[0], got[got.len() - 1]);
    assert!((lo + hi + 400.0).abs() < 1e-9, "{lo} {hi}");
}

#[test]
fn contact_area_follows_a_sideways_axis() {
    // The triangle (100, -40), (0, 100), (-100, -40) is 200 (100 - y) / 140 wide at height y;
    // the chord's band is -40 <= y <= 60.
    let mut ms = t(100.0);
    ms[0].side = 10.0;
    let o = outline(&ms, &STRAIGHT).unwrap();
    assert_corners(&o.boundary, &[(100.0, -40.0), (0.0, 100.0), (-100.0, -40.0)]);
    let want: f64 = 200.0 / 140.0 * 9000.0;
    assert!((want - 12857.1429).abs() < 1e-4);
    let s = contact_area(&ms, 0, &o.plate).unwrap();
    assert!((s - want).abs() < 1e-3, "{s} vs {want}");
}

#[test]
fn cutback_cuts_an_arc_corner_along_the_arc() {
    let spec = OutlineSpec { cutback: 15.0, ..ARC };
    let o = outline(&l(), &spec).unwrap();
    assert!(o.notes.is_empty(), "{o:?}");
    assert!(o.boundary.is_closed(1e-9), "{:?}", o.boundary);
    let d = 15.0 * 2f64.sqrt();
    assert!((d - 21.2132).abs() < 1e-4);
    let a = d / 310.0;
    let on_arc = Point2::new(-50.0 + 310.0 * det::cos(a), -50.0 + 310.0 * det::sin(a));
    let cut = o.boundary.segs.iter().find_map(|s| match *s {
        Seg2::Line { a: p, b: q } if p.distance(Point2::new(260.0 - d, -50.0)) < 1e-3 => Some(q),
        _ => None,
    });
    let q = cut.unwrap_or_else(|| panic!("{:?}", o.boundary));
    assert!(q.distance(on_arc) < 1e-3, "{q:?} vs {on_arc:?}");
}

/// Whether `l` is simple: flattened to chords, no two that aren't neighbours touch or cross.
fn is_simple(l: &Loop2) -> bool {
    let pts: Vec<Point2> = l.segs.iter().flat_map(|s| s.polyline(1e-2).into_iter().skip(1)).collect();
    let n = pts.len();
    let chord = |i: usize| (pts[i], pts[(i + 1) % n]);
    let on = |p: Point2, (a, b): (Point2, Point2)| Seg2::Line { a, b }.distance_to(p) <= 1e-9;
    (0..n).all(|i| {
        (i + 2..n).filter(|&j| (j + 1) % n != i).all(|j| {
            let (a, b) = chord(i);
            let (c, d) = chord(j);
            let crossing = plate_layout::lines_meet(a, b - a, c, d - c).is_some_and(|x| {
                let inside = |(p, q): (Point2, Point2)| (x - p).dot(q - p) > 0.0 && (x - q).dot(p - q) > 0.0;
                inside((a, b)) && inside((c, d))
            });
            !crossing && !on(a, chord(j)) && !on(b, chord(j)) && !on(c, chord(i)) && !on(d, chord(i))
        })
    })
}

#[test]
fn a_cutback_under_the_crossing_tolerance_cuts_nothing() {
    let tiny = outline(&k(), &OutlineSpec { cutback: 1e-7, ..STRAIGHT }).unwrap();
    assert_eq!(tiny.boundary, outline(&k(), &STRAIGHT).unwrap().boundary);
}

const CROSSES: &str = "members offset so far from J that the plate crosses itself";

#[test]
fn a_branch_far_off_j_is_refused_rather_than_crossing() {
    // The 45° branch's corner moves to (1032.5, -665): the edge from it to the 135° corner would
    // cross the chord's bottom edge near x = 152.
    let mut ms = k();
    ms[1].side = -1200.0;
    assert_eq!(refusal(&ms), CROSSES);
}

#[test]
fn outlines_are_simple_loops() {
    // Every layout and outline spec the outline tests build: the plate functions take a boundary
    // as `outline` gives it, and don't check it for self-crossing.
    let mut sideways = k();
    sideways[0].side = 10.0;
    let mut open_side = k();
    open_side[1].reach = 261.0;
    let mut far = vec![m(0.0, false, 0.0, 260.0), m(90.0, false, 0.0, 260.0), m(179.9, false, 0.0, 260.0)];
    far[2].width = 60.0;
    far[2].flat = 40.0;
    let mut t_sideways = t(100.0);
    t_sideways[0].side = 10.0;
    let mut layouts =
        vec![k(), l(), t(100.0), t(260.0), vec![m(0.0, true, 0.0, 260.0), m(90.0, true, 0.0, 260.0)], sideways, open_side, far, t_sideways];
    // Axes far off J, on the chord and on a branch: `outline` refuses those that would cross.
    for base in [k(), t(260.0)] {
        for i in [0, 1] {
            for side in [-1500.0, -1200.0, -600.0, 600.0, 1200.0, 1500.0] {
                let mut ms = base.clone();
                ms[i].side = side;
                layouts.push(ms);
            }
        }
    }
    let with = |setback, cutback| OutlineSpec { setback, cutback, ..STRAIGHT };
    let specs = [
        STRAIGHT,
        ARC,
        with(8.0, 15.0),
        with(0.0, 400.0),
        with(49.0, 0.0),
        OutlineSpec { setback: 8.0, ..ARC },
        OutlineSpec { cutback: 15.0, ..ARC },
    ];
    let (mut checked, mut crossing) = (0, 0);
    for ms in &layouts {
        for spec in &specs {
            // Some combinations are refused (a set-back of half a member's width, an outline
            // that would cross itself).
            match outline(ms, spec) {
                Ok(o) => {
                    assert!(is_simple(&o.boundary), "{ms:?} {spec:?}: {:?}", o.boundary);
                    checked += 1;
                }
                Err(e) => crossing += usize::from(e.reason == CROSSES),
            }
        }
    }
    assert!(checked >= 100 && crossing >= 1, "{checked} {crossing}");
}

#[test]
fn edge_runs_wrap_past_the_loop_start() {
    let ms = l();
    let o = outline(&ms, &STRAIGHT).unwrap();
    let e = edge_runs(&ms, &o.plate).unwrap();
    let h = 100.0 * 2f64.sqrt();
    assert_eq!(e.runs.len(), 1, "{e:?}");
    let run = &e.runs[0];
    assert!(!run.closed, "{run:?}");
    let want: f64 = 620.0 + 2.0 * h;
    assert!((want - 902.8427).abs() < 1e-4);
    assert!((run.length - want).abs() < 1e-3, "{} vs {want}", run.length);
    // The 100 x 100 square both members cover counts for member 0.
    assert_reaches(&e.per_member, &[410.0 + h, 210.0 + h]);
}

/// The plane z = 50, x = (1, 0, 0), y = (0, 1, 0).
fn face() -> Frame {
    Frame { origin: [0.0, 0.0, 50.0], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }
}

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn chord() -> (Point3, Point3) {
    (p3(-500.0, 0.0, 0.0), p3(500.0, 0.0, 0.0))
}

/// The chord and two braces from `(0, y0, 0)` at 45° and 135°.
fn k_lines(y0: f64) -> Vec<(Point3, Point3)> {
    vec![chord(), (p3(0.0, y0, 0.0), p3(300.0, y0 + 300.0, 0.0)), (p3(0.0, y0, 0.0), p3(-300.0, y0 + 300.0, 0.0))]
}

/// `p` through `m` as `transform_matrix` applies it: column-major, translation in `m[3]`.
fn apply(m: &[[f64; 4]; 4], p: Point3) -> Point3 {
    let r = |i: usize| m[0][i] * p.x + m[1][i] * p.y + m[2][i] * p.z + m[3][i];
    p3(r(0), r(1), r(2))
}

#[test]
fn joint_frame_meets_at_the_lines() {
    let j = joint_frame(&face(), &k_lines(0.0)).unwrap();
    assert_eq!(j.frame.origin, [0.0, 0.0, 50.0]);
    assert_eq!(j.frame.x_axis, [1.0, 0.0, 0.0]);
    assert_eq!(j.frame.y_axis, [0.0, 1.0, 0.0]);
    let z = j.frame.to_plane().normal();
    assert!(z.distance(Vec3::new(0.0, 0.0, 1.0)) < 1e-12, "{z:?}");
    // J would be the mean (0, 2/3), 0.67 off the chord.
    assert!(joint_frame(&face(), &k_lines(2.0)).is_err());
    let j = joint_frame(&face(), &k_lines(0.4)).unwrap();
    let o = Point3::from_array(j.frame.origin);
    assert!(o.distance(p3(0.0, 0.0, 50.0)) <= 0.4, "{o:?}");
    assert!((o.z - 50.0).abs() < 1e-12, "{o:?}");
}

#[test]
fn axes_tell_through_from_branch() {
    let lines = k_lines(0.0);
    let j = joint_frame(&face(), &lines).unwrap();
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let a: Vec<Axes> = lines.iter().map(|&l| axes(&j, l).unwrap()).collect();
    assert!(a[0].through);
    assert!((a[0].dir.x.abs() - 1.0).abs() < 1e-12 && a[0].dir.y.abs() < 1e-12);
    for (ax, want) in a[1..].iter().zip([Vec2::new(c, c), Vec2::new(-c, c)]) {
        assert!(!ax.through, "{ax:?}");
        assert!(ax.dir.distance(want) < 1e-12, "{ax:?}");
    }
    let p = p3(300.0 * c, 300.0 * c, 50.0);
    let q = apply(&a[1].to_local, p);
    assert!(q.distance(p3(300.0, 0.0, 0.0)) < 1e-9, "{q:?}");
    // Its y is the left normal in the plate, its z the plate normal.
    let q = apply(&a[1].to_local, p3(-c, c, 51.0));
    assert!(q.distance(p3(0.0, 1.0, 1.0)) < 1e-12, "{q:?}");
}

#[test]
fn laid_reads_the_body_bounds() {
    let j = joint_frame(&face(), &k_lines(0.0)).unwrap();
    let a = axes(&j, chord()).unwrap();
    let l = laid(&a, p3(-500.0, -50.0, -100.0), p3(500.0, 50.0, 0.0), [100.0, 100.0], 10.0, 260.0).unwrap();
    assert_eq!(l.member.side, 0.0);
    assert_eq!(l.member.width, 100.0);
    assert_eq!(l.member.flat, 80.0);
    assert_eq!(l.member.reach, 260.0);
    assert!(l.member.through);
    assert_eq!(l.member.dir, a.dir);
    assert_eq!((l.top, l.bottom), (0.0, -100.0));
    let l = laid(&a, p3(-500.0, -40.0, -100.0), p3(500.0, 60.0, 0.0), [100.0, 100.0], 10.0, 260.0).unwrap();
    assert_eq!(l.member.side, 10.0);
    // A branch starts where its body does.
    let b = axes(&j, k_lines(0.0)[1]).unwrap();
    let l = laid(&b, p3(-35.0, -50.0, -100.0), p3(420.0, 50.0, 0.0), [100.0, 100.0], 10.0, 260.0).unwrap();
    assert_eq!(l.member.start, -35.0);
    // Corners wider than the member, and numbers that are not finite.
    assert!(laid(&a, p3(-500.0, -50.0, -100.0), p3(500.0, 50.0, 0.0), [100.0, 100.0], 51.0, 260.0).is_err());
    assert!(laid(&a, p3(-500.0, f64::NAN, -100.0), p3(500.0, 50.0, 0.0), [100.0, 100.0], 10.0, 260.0).is_err());
}

#[test]
fn laid_refuses_a_member_turned_off_square() {
    let j = joint_frame(&face(), &k_lines(0.0)).unwrap();
    let a = axes(&j, chord()).unwrap();
    let at = |y: f64, z: f64, section: [f64; 2]| laid(&a, p3(-500.0, -0.5 * y, -z), p3(500.0, 0.5 * y, 0.0), section, 5.0, 260.0);
    // A 100 x 200 tube on its side, and spans off by bound noise, are square to the plate.
    let l = at(200.0, 100.0, [100.0, 200.0]).unwrap();
    assert_eq!((l.member.width, l.member.flat), (200.0, 190.0));
    assert!(at(100.0 * (1.0 + 1e-9), 100.0, [100.0, 100.0]).is_ok());
    // Turned 45° or 3° about its axis, its bounds are wider than the tube.
    let turned = "not supported yet: a member turned off square to the plate";
    for y in [141.42, 105.2, 100.001] {
        let e = at(y, y, [100.0, 100.0]).unwrap_err();
        assert!(e.to_string().contains(turned), "{y}: {e}");
    }
    // A section that is not a size.
    for bad in [[0.0, 100.0], [-100.0, 100.0], [f64::NAN, 100.0], [100.0, 2e6]] {
        assert!(at(100.0, 100.0, bad).is_err(), "{bad:?}");
    }
}

#[test]
fn thin_gaps_are_those_too_thin_for_a_packer() {
    let gaps = [0.0, 1e-9, 2e-6, 0.3, 0.4999, MIN_PACKER, 10.0];
    assert_eq!(thin_gaps(&gaps), [(2, 2e-6), (3, 0.3), (4, 0.4999)]);
    assert!(thin_gaps(&[]).is_empty());
}

#[test]
fn members_off_the_plate_or_the_joint_are_refused() {
    let j = joint_frame(&face(), &k_lines(0.0)).unwrap();
    // Rising 1 mm in z over its length.
    let rising = (p3(0.0, 0.0, 0.0), p3(300.0, 300.0, 1.0));
    assert!(joint_frame(&face(), &[chord(), rising]).is_err());
    assert!(axes(&j, rising).is_err());
    // Ending 5 mm short of J.
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let short = (p3(5.0 * c, 5.0 * c, 0.0), p3(300.0, 300.0, 0.0));
    assert!(axes(&j, short).is_err());
    // Passing 5 mm beside J.
    assert!(axes(&j, (p3(-500.0, 5.0, 0.0), p3(500.0, 5.0, 0.0))).is_err());
    // A single line, too many, and numbers that are not finite.
    assert!(joint_frame(&face(), &[chord()]).is_err());
    assert!(joint_frame(&face(), &[chord(); MAX_MEMBERS + 1]).is_err());
    let nan = (p3(f64::NAN, 0.0, 0.0), p3(300.0, 300.0, 0.0));
    assert!(joint_frame(&face(), &[chord(), nan]).is_err());
}

#[test]
fn lifted_moves_the_frame_along_its_normal() {
    let up = lifted(&face(), 10.0).unwrap();
    assert_eq!(up.origin, [0.0, 0.0, 60.0]);
    assert_eq!((up.x_axis, up.y_axis), (face().x_axis, face().y_axis));
    // x × y = (0, -1, 0) here.
    let wall = Frame { y_axis: [0.0, 0.0, 1.0], ..face() };
    let out = lifted(&wall, -5.0).unwrap();
    assert!(Point3::from_array(out.origin).distance(p3(0.0, 5.0, 50.0)) < 1e-12, "{out:?}");
    assert!(lifted(&face(), f64::NAN).is_err());
    assert!(lifted(&face(), 2e6).is_err());
    let skew = Frame { y_axis: [1.0, 0.0, 0.0], ..face() };
    assert!(lifted(&skew, 1.0).is_err());
}

#[test]
fn levels_stack_the_plates_and_gaps() {
    let tb = [(0.0, -100.0), (-10.0, -90.0), (-10.0, -95.0)];
    let ls: Vec<Laid> = k().into_iter().zip(tb).map(|(member, (top, bottom))| Laid { member, along: (0.0, 0.0), top, bottom }).collect();
    let l = levels(&ls, 10.0).unwrap();
    assert_eq!((l.top, l.bottom), (0.0, -100.0));
    assert_eq!((l.near_plate, l.far_plate), ((0.0, 10.0), (-10.0, 0.0)));
    assert_eq!(l.near_gaps, [0.0, 10.0, 10.0]);
    assert_eq!(l.far_gaps, [0.0, 10.0, 5.0]);
    for t in [0.0, -1.0, f64::NAN, 2e6] {
        assert!(levels(&ls, t).is_err(), "{t}");
    }
    assert!(levels(&ls[..1], 10.0).is_err());
    let mut bad = ls.clone();
    bad[1].top = f64::INFINITY;
    assert!(levels(&bad, 10.0).is_err());
}

#[test]
fn hostile_boundaries_make_no_plate() {
    let mut nan_end = polygon(&[(-100.0, -50.0), (100.0, -50.0), (0.0, 100.0)]);
    assert!(Plate::new(&nan_end).is_some());
    nan_end.segs[0] = Seg2::Line { a: Point2::new(f64::NAN, -50.0), b: Point2::new(0.0, 100.0) };
    let arc = |radius: f64, sweep: f64| Loop2 { segs: vec![Seg2::Arc { center: Point2::new(0.0, 0.0), radius, start: 0.0, sweep }] };
    let bow_tie = polygon(&[(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)]);
    for b in [nan_end, arc(0.0, TAU), arc(-100.0, TAU), arc(f64::INFINITY, TAU), arc(100.0, 2.0 * TAU), bow_tie, Loop2::default()] {
        assert_eq!(Plate::new(&b), None, "{b:?}");
    }
}

/// The band of a member 100 wide on a 600 by 100 plate: 100 mm² for each mm of its body.
#[test]
fn a_packer_stops_where_its_member_does() {
    let plate = Plate::new(&polygon(&[(-300.0, -50.0), (300.0, -50.0), (300.0, 50.0), (-300.0, 50.0)])).unwrap();
    let areas = |through: bool, start: f64, along: (f64, f64)| -> Vec<f64> {
        let ms = [m(0.0, through, start, 260.0), m(90.0, true, 0.0, 260.0)];
        packer_region(&ms, 0, &[10.0, 20.0], along, &plate).unwrap().iter().map(area).collect()
    };
    for (through, start, along, want) in
        [(false, 50.0, (50.0, 170.0), 12_000.0), (true, 0.0, (-120.0, 170.0), 29_000.0), (false, -400.0, (-400.0, 500.0), 60_000.0)]
    {
        let got = areas(through, start, along);
        assert!(got.len() == 1 && (got[0] - want).abs() < 1e-6, "{got:?} vs {want}");
    }
    assert!(areas(true, 0.0, (400.0, 500.0)).is_empty());
}

/// A plate 600 by 200 with a notch from its top, x 100 to 200 and down to y = -60. The chord's packer
/// is two pieces, one either side of the nearer member across it, and both are laid. The notch cuts the
/// right one in two, which is refused, unless the chord ends before the notch's far side.
#[test]
fn a_member_keeps_its_two_packers_and_one_the_notch_splits_is_refused() {
    let notched =
        [(-300.0, -100.0), (300.0, -100.0), (300.0, 100.0), (200.0, 100.0), (200.0, -60.0), (100.0, -60.0), (100.0, 100.0), (-300.0, 100.0)];
    let plate = Plate::new(&polygon(&notched)).unwrap();
    let ms = [m(0.0, true, 0.0, 260.0), Member { width: 40.0, flat: 20.0, ..m(90.0, true, 0.0, 260.0) }];
    let pieces = |along: (f64, f64)| packer_region(&ms, 0, &[10.0, 0.0], along, &plate);
    let whole = pieces((-300.0, 150.0)).unwrap();
    let areas: Vec<f64> = whole.iter().map(area).collect();
    assert!(areas.len() == 2 && (areas[0] - 28_000.0).abs() < 1e-6 && (areas[1] - 8_000.0).abs() < 1e-6, "{areas:?}");
    assert_eq!(pieces((-300.0, 250.0)).unwrap_err().reason, "not supported yet: a packer in two parts");
}
