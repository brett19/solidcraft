//! Main's tests of the operations it makes of others (`crates/kernel/src/unrouted.rs` there): shapes
//! whose volume or area and faces are worked out by hand. Main runs them once on solidcore and once
//! more on a second kernel that holds the bodies; here scx makes them all.

use solidcraft_geom::prelude::*;
use solidcraft_kernel_api::{HeldKernel, RailFit, TrimKeep};
use solidcraft_math::det::DetMath as _;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::bridge::Frame;
use crate::*;

/// The flat sheet from `a` to `b` at height `z`.
fn flat(a: [f64; 2], b: [f64; 2], z: f64) -> Body {
    let at = |x: f64, y: f64| Vec2::new(x, y);
    let outer = Loop2::polygon(&[at(a[0], a[1]), at(b[0], a[1]), at(b[0], b[1]), at(a[0], b[1])]);
    patch_region(&Plane::XY.offset(z), &Region2 { outer, holes: vec![] }).expect("a flat sheet")
}

/// A body of ours as another kernel holds it: given in the neutral model alone.
#[derive(Debug)]
struct InTheModel(Body);

impl solidcraft_kernel_api::HeldBody for InTheModel {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("in the model")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<std::result::Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        self.0.held_body()?.to_neutral()
    }
}

/// `body` as another kernel gives it ([`InTheModel`]).
pub(crate) fn in_the_model(body: Body) -> Body {
    Body::held(std::sync::Arc::new(InTheModel(body)))
}

/// The flat face of `b` facing along `n`.
fn facing(b: &Body, n: Vec3) -> usize {
    (0..b.face_count()).find(|f| b.planar_face(*f).is_some_and(|p| p.normal().dot(n) > 0.99)).expect("a face that way")
}

/// The operations made of routed ones, each with its name, the volume (a
/// solid) or area (a sheet) it has by hand, its faces and what was made, `of` handing the bodies over.
fn made_of_routed(of: impl Fn(Body) -> Body) -> Vec<(&'static str, f64, usize, Body)> {
    use std::f64::consts::PI;
    let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let given = |make: &dyn Fn() -> Body| of(make());
    let boxed = |a: Vec3, b: Vec3| given(&|| crate::box_solid(a, b).expect("a box"));
    let without = |b: &Body, n: Vec3| crate::remove_faces(b, &[facing(b, n)]).expect("a face taken off");
    let (up, down) = (v(0.0, 0.0, 1.0), v(0.0, 0.0, -1.0));
    let block = boxed(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0));
    let mut out = Vec::new();

    // A round section of radius 2, 10 long, inside the block.
    let disc = Region2 { outer: Loop2::circle(Vec2::new(5.0, 9.0), 2.0), holes: vec![] };
    out.push(("intersect_prism", 40.0 * PI, 3, intersect_prism(&block, &Plane::XY, &disc, 5.0, 15.0).expect("met").expect("something")));
    // 1 to each side of a 10 x 20 sheet.
    let sheet = given(&|| flat([0.0, 0.0], [10.0, 20.0], 0.0));
    let wall = thicken_opposite_sides(&sheet, 2.0).expect("thickened").0;
    out.push(("thicken_opposite_sides", 400.0, wall.face_count(), wall));
    // Two sheets of 100 and 50 with one edge between them.
    let (left, right) = (given(&|| flat([0.0, 0.0], [10.0, 10.0], 0.0)), given(&|| flat([10.0, 0.0], [15.0, 10.0], 0.0)));
    out.push(("boundary_join", 150.0, 2, boundary_join(&left, &right).expect("joined")));
    // A strip of 25 on half of the first sheet's side, from its corner: as many edges as the two
    // had apart (#44508).
    let strip = given(&|| flat([10.0, 0.0], [15.0, 5.0], 0.0));
    out.push(("boundary_join, part of an edge", 125.0, 2, boundary_join(&left, &strip).expect("joined")));
    // A 2 mm cube without its top, closed by four quarters: the rim's edges split at their corners.
    let open = without(&boxed(v(0.0, 0.0, 0.0), v(2.0, 2.0, 2.0)), up);
    let lid = given(&|| {
        let quarters = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]].map(|[x, y]| flat([x, y], [x + 1.0, y + 1.0], 2.0));
        crate::stitch(&quarters.each_ref(), 1e-6).expect("the lid")
    });
    out.push(("stitch_split", 8.0, 9, stitch_split(&[&open, &lid], 1e-6).expect("closed")));
    // A cube's top face replaced by the five other faces of a box of half its height on it.
    let cube = boxed(v(0.0, 0.0, -2.0), v(2.0, 2.0, 0.0));
    let hood = without(&boxed(v(0.0, 0.0, 0.0), v(2.0, 2.0, 1.0)), down);
    out.push(("replace_matched_face", 12.0, 10, replace_matched_face(&cube, facing(&cube, up), &hood, false, 1e-6).expect("asked").expect("fits")));
    // A 10 mm square cut by a sheet of two faces along y = 3 to x = 5 and up to y = 5 at x = 10.
    let square = given(&|| flat([0.0, 0.0], [10.0, 10.0], 0.0));
    let at = |x: f64, y: f64| Vec2::new(x, y);
    let bent = vec![Seg2::Line { a: at(-5.0, 3.0), b: at(5.0, 3.0) }, Seg2::Line { a: at(5.0, 3.0), b: at(15.0, 7.0) }];
    let knife = given(&|| crate::extrude_sheet(&Plane::XY, std::slice::from_ref(&bent), -5.0, 5.0).expect("the cutter"));
    let (low, high) = (v(2.0, 1.0, 0.0), v(2.0, 9.0, 0.0));
    let trimmed = |by: &Body, keep: TrimKeep<'_>| trim_sheet_keep(&square, by, keep).expect("trimmed");
    out.push(("trim_sheet_keep, below", 35.0, 1, trimmed(&knife, TrimKeep::Side(low))));
    out.push(("trim_sheet_keep, above", 65.0, 1, trimmed(&knife, TrimKeep::Regions(&[high]))));
    out.push(("trim_sheet_keep, both", 100.0, 2, trimmed(&knife, TrimKeep::Regions(&[low, high]))));
    // The square in three by two walls, x = 3 and x = 6: the outer two kept, 30 and 40, apart.
    let wall_at = |x: f64| vec![Seg2::Line { a: at(x, -5.0), b: at(x, 15.0) }];
    let walls = given(&|| crate::extrude_sheet(&Plane::XY, &[wall_at(3.0), wall_at(6.0)], -5.0, 5.0).expect("two walls"));
    let outer = TrimKeep::Regions(&[v(1.0, 5.0, 0.0), v(8.0, 5.0, 0.0)]);
    out.push(("trim_sheet_keep, two apart", 70.0, 2, trimmed(&walls, outer)));
    // The same square cut by a block over x < 4.
    let tool = boxed(v(-1.0, -1.0, -1.0), v(4.0, 11.0, 1.0));
    out.push(("trim_sheet_keep, in the block", 40.0, 1, trimmed(&tool, TrimKeep::Side(v(1.0, 1.0, 0.5)))));
    out.push(("trim_sheet_keep, outside the block", 60.0, 1, trimmed(&tool, TrimKeep::Side(v(8.0, 1.0, 5.0)))));
    // The six faces of a 2 mm cube, a surface closed on itself, cut at half height, both halves
    // kept: still a surface, its four sides in two.
    let shell = crate::as_surface(&boxed(v(0.0, 0.0, 0.0), v(2.0, 2.0, 2.0))).expect("its faces");
    let across = given(&|| flat([-1.0, -1.0], [3.0, 3.0], 1.0));
    let halves = TrimKeep::Regions(&[Vec3::ZERO, v(2.0, 2.0, 2.0)]);
    out.push(("trim_sheet_keep, a closed surface", 24.0, 10, trim_sheet_keep(&shell, &across, halves).expect("trimmed")));
    // A 4 x 4 prism half over the edge of a 10 mm cube ends at the cube's top, carried on.
    let target = boxed(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0));
    let prism = boxed(v(8.0, 2.0, 0.0), v(12.0, 6.0, 20.0));
    let mut parts = face_split_extended(&prism, &target, facing(&target, up), &Plane::XY, 0.0, 20.0).expect("cut").expect("ends there");
    assert_eq!(parts.len(), 1);
    out.push(("face_split_extended", 160.0, 6, parts.pop().expect("one part")));
    out.push(("offset_surface", 200.0, 1, offset_surface(&block, &[facing(&block, up)], 5.0, 0.01).expect("offset")));
    out
}

/// `made` against the volume or area and the faces it has by hand.
fn measures(made: &[(&'static str, f64, usize, Body)]) {
    for (what, want, faces, body) in made {
        let mass = crate::measure_mass(body).unwrap_or_else(|e| panic!("{what}: {e}"));
        let got = if body.is_surface() { mass.area } else { mass.volume };
        assert!((got - want).abs() < 1e-9 * want, "{what}: {got}, by hand {want}");
        let shells = if *what == "trim_sheet_keep, two apart" { 2 } else { 1 };
        assert_eq!((body.face_count(), body.shell_count()), (*faces, shells), "{what}");
    }
}

/// The operations made of routed ones give the shapes worked out by hand.
#[test]
fn operations_made_of_routed_ones_give_solidcores_shapes() {
    let made = made_of_routed(|b| b);
    measures(&made);
}

/// The same operations on bodies another kernel gives: the same shapes, from the same faces.
#[test]
fn operations_made_of_routed_ones_take_another_kernels_bodies() {
    let want = made_of_routed(|b| b);
    let got = made_of_routed(in_the_model);
    measures(&got);
    for ((what, .., got), (.., want)) in got.iter().zip(&want) {
        assert_eq!((got.face_count(), got.edge_count()), (want.face_count(), want.edge_count()), "{what}");
        let count = |b: &Body| b.history().map(|h| (h.operands, h.faces.iter().map(|f| f.origins.len()).sum::<usize>()));
        assert_eq!(count(got), count(want), "{what}: from as many faces");
    }
}

/// What the operations made of routed ones refuse, `of` handing the bodies over: each with the words
/// it is refused in, or "made".
fn refused_of_routed(of: impl Fn(Body) -> Body) -> Vec<(&'static str, String)> {
    let v = Vec3::new;
    let boxed = |a: Vec3, b: Vec3| of(crate::box_solid(a, b).expect("a box"));
    let square = of(flat([0.0, 0.0], [10.0, 10.0], 0.0));
    let above = of(flat([0.0, 0.0], [10.0, 10.0], 1.0));
    let tool = boxed(v(-1.0, -1.0, -1.0), v(4.0, 11.0, 1.0));
    let around = boxed(v(-1.0, -1.0, -1.0), v(11.0, 11.0, 1.0));
    let inside = TrimKeep::Side(v(1.0, 1.0, 0.0));
    let on_the_cut = v(4.0, 5.0, 0.0);
    [
        ("a cutter that doesn't meet the sheet", trim_sheet_keep(&square, &above, inside)),
        ("a cutter all round the sheet", trim_sheet_keep(&square, &around, inside)),
        ("a side picked on the cut", trim_sheet_keep(&square, &tool, TrimKeep::Side(on_the_cut))),
        ("a piece picked on the cut", trim_sheet_keep(&square, &tool, TrimKeep::Regions(&[on_the_cut]))),
        ("no piece picked", trim_sheet_keep(&square, &tool, TrimKeep::Regions(&[]))),
        ("a solid trimmed as a sheet", trim_sheet_keep(&tool, &square, inside)),
        ("two sheets apart joined", boundary_join(&square, &above)),
        ("a stitch whose tolerance is no number", stitch_split(&[&square], f64::NAN)),
        ("a face the sheet doesn't have offset", offset_surface(&square, &[7], 1.0, 0.01)),
        ("no face offset", offset_surface(&square, &[], 1.0, 0.01)),
        // A block's top and bottom moved onto the plane half way between them.
        ("two faces offset onto each other", offset_surface(&tool, &[facing(&tool, v(0.0, 0.0, 1.0)), facing(&tool, v(0.0, 0.0, -1.0))], -1.0, 0.01)),
    ]
    .map(|(what, made)| (what, made.err().map_or_else(|| "made".to_owned(), |e| e.to_string())))
    .to_vec()
}

/// The operations made of routed ones refuse the same on another kernel's bodies as on scx's, in the
/// same words.
///
/// Test change: main's kernel refuses a block's top and bottom offset onto the plane half way between
/// them. scx gives each its own sheet there, as it does a hair before and after that plane.
#[test]
fn operations_made_of_routed_ones_refuse_the_same_on_another_kernels_bodies() {
    let want = refused_of_routed(|b| b);
    let made: Vec<&str> = want.iter().filter(|(_, said)| said == "made").map(|(what, _)| *what).collect();
    assert_eq!(made, ["two faces offset onto each other"], "{want:?}");
    let said = |what: &str| want.iter().find(|(w, _)| *w == what).map(|(_, said)| said.as_str()).expect("a case of that name");
    assert!(said("two sheets apart joined").contains("shares no edge"), "{want:?}");
    assert_eq!(refused_of_routed(in_the_model), want);
}

/// Work that was stopped gives its answer or says it was stopped, and never another reason: not that a
/// point can't be measured, nor that a body has no exact faces.
#[test]
fn stopped_work_is_not_told_as_another_refusal() {
    let v = Vec3::new;
    let stop = crate::Stop::new();
    stop.stop();
    let sheet = flat([0.0, 0.0], [10.0, 10.0], 0.0);
    let tool = crate::box_solid(v(-1.0, -1.0, -1.0), v(4.0, 11.0, 1.0)).expect("a box");
    // (each handed over for the first time under the stop)
    let [block, other] = [(); 2].map(|()| in_the_model(crate::box_solid(Vec3::ZERO, v(10.0, 20.0, 30.0)).expect("a box")));
    let wall = crate::SplitTool::Plane(Plane { origin: v(20.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z });
    let further = crate::ExtendOptions { mode: crate::ExtendMode::Natural, limit: crate::ExtendLimit::Distance(5.0), neighbours: true, angle: 0.0 };
    let up_to = crate::ExtendOptions { limit: crate::ExtendLimit::UpTo(&wall), ..further };
    stop.within(|| {
        for (what, answer) in [
            ("a trim with a point to keep", trim_sheet_keep(&sheet, &tool, TrimKeep::Side(v(1.0, 1.0, 0.0))).map(drop)),
            ("flat faces on a plane", planar_faces_on(&block, &Plane::XY, 1e-6).map(drop)),
            ("faces parallel to a plane", parallel_faces(&other, &Plane::XY).map(drop)),
            ("an extension", crate::extend_surface(&sheet, &[v(10.0, 5.0, 0.0)], &further).map(drop)),
            ("an extension up to a plane", crate::extend_surface(&sheet, &[v(10.0, 5.0, 0.0)], &up_to).map(drop)),
        ] {
            assert!(matches!(answer, Ok(()) | Err(crate::KernelError::Stopped(_))), "{what}: {answer:?}");
        }
    });
}

/// The operations that sew exact faces refuse a mesh body beside a sheet.
#[test]
fn a_mesh_beside_a_held_body_is_refused() {
    let v = Vec3::new;
    let corners = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0)];
    let mesh = mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]).expect("a mesh");
    let sheet = flat([0.0, 0.0], [10.0, 10.0], 0.0);
    let keep = TrimKeep::Side(v(5.0, 5.0, 0.0));
    for refused in [
        boundary_join(&mesh, &sheet),
        boundary_join(&sheet, &mesh),
        stitch_split(&[&sheet, &mesh], 1e-6),
        trim_sheet_keep(&sheet, &mesh, keep),
        trim_sheet_keep(&mesh, &sheet, keep),
    ] {
        let words = refused.err().map(|e| e.to_string()).unwrap_or_default();
        assert!(words.contains("mesh bodies can only be moved"), "{words:?}");
    }
}

/// The segments of a `side` mm square from `at`, in order round it.
fn square_at(at: f64, side: f64) -> Loop2 {
    let p = |x: f64, y: f64| Vec2::new(at + x * side, at + y * side);
    Loop2::polygon(&[p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0), p(0.0, 1.0)])
}

/// A loft of each kind through sections 10 mm wide and 10 mm apart up z, with the volume, or
/// the area of a surface, and the faces it has by hand.
fn lofts() -> Vec<(&'static str, f64, usize, Body)> {
    let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let up = |z: f64| Plane { origin: v(0.0, 0.0, z), ..Plane::XY };
    let line = |x0: f64, x1: f64| vec![Seg2::Line { a: Vec2::new(x0, 0.0), b: Vec2::new(x1, 0.0) }];
    let plain = LoftShape::default();
    let square = square_at(0.0, 10.0);
    let squares = [(up(0.0), square.clone()), (up(10.0), square.clone())];
    let chains = [(up(0.0), square.segs.clone()), (up(10.0), square.segs.clone())];
    let holed = Region2 { outer: square.clone(), holes: vec![square_at(3.0, 4.0)] };
    let lines = [(up(0.0), line(0.0, 10.0)), (up(10.0), line(0.0, 10.0))];
    let apart = [vec![false], vec![false]];
    // Two sides of the square: a single line has no plane for an end to be square to.
    let corner: Vec<Seg2> = square.segs.iter().take(2).cloned().collect();
    let corners = [(up(0.0), corner.clone()), (up(10.0), corner)];
    let middle = [PathSeg::Line { a: v(5.0, 5.0, 0.0), b: v(5.0, 5.0, 10.0) }];
    let rail = [vec![v(0.0, 0.0, 0.0), v(0.0, 0.0, 10.0)]];
    let space = |z: f64| SpaceLoftSection::Planar { plane: up(z), segs: line(0.0, 10.0) };
    let in_space = [space(0.0), space(10.0)];
    // Five stations along a line 10 mm long from `x`, the surface leaving straight up or down.
    let stations = |x: f64, z: f64, leave: f64| -> Vec<Frame> {
        let still = v(0.0, 0.0, 0.0);
        (0..5).map(|i| Frame { p: v(x + 2.5 * f64::from(i), 0.0, z), leave: v(0.0, 0.0, leave), bend: still, bend_change: still }).collect()
    };
    let strip = |x: f64| vec![stations(x, 0.0, 1.0), stations(x, 10.0, -1.0)];
    let g1 = [Continuity::G1; 2];
    let scale = RailFit::Scale;
    let three = [space(0.0), space(10.0), space(20.0)];
    let long = loft_sheet_space_with_rails_joined(&three, &[vec![false], vec![false], vec![false]], &[], scale, false, true).expect("a long loft");
    vec![
        ("loft_along_centerline", 1000.0, 6, loft_along_centerline(&squares, &middle, false).expect("a loft along a line")),
        ("loft_sheet_along_centerline", 400.0, 4, loft_sheet_along_centerline(&squares, &middle, false).expect("its walls")),
        ("loft_with_rails_shaped", 1000.0, 6, loft_with_rails_shaped(&squares, &[false; 8], &rail, scale, &plain).expect("a railed loft")),
        (
            "loft_regions_shaped",
            840.0,
            10,
            loft_regions_shaped(&[(up(0.0), holed.clone()), (up(10.0), holed)], &[false; 16], &plain).expect("a holed loft"),
        ),
        ("loft_sheet_shaped", 100.0, 1, loft_sheet_shaped(&lines, &apart, &[], scale, true, &plain).expect("a sheet")),
        (
            "loft_sheet_square_ends",
            200.0,
            2,
            loft_sheet_square_ends(&corners, &[vec![false; 2], vec![false; 2]], true, g1, [0.0; 2], false, false, true).expect("square ends"),
        ),
        ("loft_sheet_planar_g1", 400.0, 4, loft_sheet_planar_g1(&chains, 0, 0.0, true).expect("a tangent end")),
        (
            "loft_sheet_space_with_rails_joined",
            100.0,
            1,
            loft_sheet_space_with_rails_joined(&in_space, &apart, &rail, scale, false, true).expect("in space"),
        ),
        (
            "loft_sheet_space_with_rails_legacy_sides",
            100.0,
            1,
            loft_sheet_space_with_rails_legacy_sides(&in_space, &apart, &[], scale, false, true).expect("legacy sides"),
        ),
        ("loft_blend", 100.0, 1, loft_blend(&strip(0.0), g1, [0.0; 2], 5).expect("a blend")),
        ("loft_sheet_relimited", 100.0, 1, loft_sheet_relimited(&long, &three, [0, 1]).expect("cut back")),
    ]
}

/// The lofts give the shapes worked out by hand.
#[test]
fn lofts_give_solidcores_shapes() {
    let made = lofts();
    measures(&made);
}

/// Two sides of a 10 mm square in space, 10 mm apart up z, lofted with a connector up the edge
/// between them: two walls of 100 mm2 (main's row `loft_sheet_space_connected`).
#[test]
fn a_loft_in_space_with_a_connector_gives_solidcores_shape() {
    use crate::SpaceLoftPoint;
    let v = Vec3::new;
    let up = |z: f64| Plane { origin: v(0.0, 0.0, z), ..Plane::XY };
    let square = square_at(0.0, 10.0);
    // The same two sides in space, and a connector up the edge between them.
    let bent = [0.0, 10.0].map(|z| SpaceLoftSection::Planar { plane: up(z), segs: square.segs.iter().take(2).cloned().collect() });
    let connector = [[0.0, 10.0].map(|z| SpaceLoftPoint { at: v(10.0, 0.0, z), piece: 0, fraction: 1.0 }).to_vec()];
    let made = loft_sheet_space_connected(&bent, &[vec![false; 2], vec![false; 2]], &connector, true, false, true).expect("connected");
    measures(&[("loft_sheet_space_connected", 200.0, 2, made)]);
}

/// What a To Next found, its body left out: the outcome, the bodies and the face it names.
fn outcome(end: &ToNextEnd) -> String {
    match end {
        ToNextEnd::Stopped { hit, inside, .. } => format!("stopped at {hit:?}, inside {inside}"),
        other => format!("{other:?}"),
    }
}

/// Each operation that runs To Next, on bodies the kernel of the run makes, with a mesh in the
/// list before the body that counts: what it is, its outcome, and the bodies it made with their
/// volume or area. `of` hands the bodies over.
fn to_next_runs(of: impl Fn(Body) -> Body) -> Vec<(&'static str, String, Vec<(f64, Body)>)> {
    let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let boxed = |a: [f64; 3], b: [f64; 3]| of(crate::box_solid(v(a[0], a[1], a[2]), v(b[0], b[1], b[2])).expect("a box"));
    let corners = [v(4.0, 4.0, 5.0), v(6.0, 4.0, 5.0), v(4.0, 6.0, 5.0), v(4.0, 4.0, 7.0)];
    let mesh = mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]).expect("a mesh");
    let up = v(0.0, 0.0, 1.0);
    let column = boxed([0.0, 0.0, 0.0], [10.0, 10.0, 50.0]);
    let aside = boxed([40.0, 40.0, 0.0], [50.0, 50.0, 10.0]);
    let slab = boxed([-1.0, -1.0, 20.0], [11.0, 11.0, 22.0]);
    let half = boxed([-1.0, -1.0, 20.0], [5.0, 11.0, 22.0]);
    let high = boxed([-1.0, -1.0, 30.0], [11.0, 11.0, 32.0]);
    let over_start = boxed([-1.0, -1.0, -5.0], [5.0, 11.0, 20.0]);
    let mut runs = Vec::new();
    let mut solid = |what, end: Result<ToNextEnd>, volume: f64| {
        let end = end.unwrap_or_else(|e| panic!("{what}: {e}"));
        let said = outcome(&end);
        runs.push((what, said, if let ToNextEnd::Stopped { body, .. } = end { vec![(volume, *body)] } else { Vec::new() }));
    };
    solid("an extrude to the slab", extrude_to_next(&column, &[&aside, &mesh, &slab], up), 2000.0);
    solid("an extrude past the side of a body", extrude_to_next(&column, &[&mesh, &half, &high], up), 0.0);
    solid("an extrude part of which meets nothing", extrude_to_next(&column, &[&mesh, &half], up), 0.0);
    solid("an extrude that starts partly inside", extrude_to_next(&column, &[&mesh, &over_start], up), 0.0);
    solid("a cut that starts partly inside", cut_to_next(&column, &[&mesh, &over_start], up), 1000.0);
    solid("an extrude with only a mesh in its way", extrude_to_next(&column, &[&mesh], up), 0.0);

    let line = vec![Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(10.0, 0.0) }];
    let sheet = of(crate::extrude_sheet(&Plane::XY, &[line], 0.0, 50.0).expect("a sheet"));
    let across = boxed([-1.0, -1.0, 20.0], [11.0, 1.0, 22.0]);
    let (kept, met) = stop_at_bodies(&sheet, &[&mesh, &across], &[v(0.0, 0.0, 0.0)], up).expect("a sheet to the body");
    runs.push(("a sheet to the body", format!("{met}"), vec![(200.0, kept)]));
    let (whole, met) = stop_at_bodies(&sheet, &[&mesh, &aside], &[v(0.0, 0.0, 0.0)], up).expect("a sheet past the body");
    runs.push(("a sheet with nothing in its way", format!("{met}"), vec![(500.0, whole)]));

    let under = (0..slab.face_count()).find(|&f| slab.planar_face(f).is_some_and(|p| (p.origin.z - 20.0).abs() < 1e-9 && p.normal().z < 0.0));
    let under = under.expect("the slab's underside");
    let on = |body: &Body, what| match face_split_if_on_face(body, &slab, under, v(5.0, 5.0, 20.0), &Plane::XY, 0.0, 50.0) {
        Ok(parts) => (what, format!("{:?}", parts.as_ref().map(Vec::len)), parts.unwrap_or_default().into_iter().map(|p| (2000.0, p)).collect()),
        Err(e) => panic!("{what}: {e}"),
    };
    runs.push(on(&column, "a prism onto a face"));
    runs.push(on(&boxed([5.0, 0.0, 0.0], [15.0, 10.0, 50.0]), "a prism partly off the face"));
    runs
}

/// What runs To Next gives the outcomes and the shapes worked out by hand.
#[test]
fn to_next_gives_solidcores_shapes() {
    let runs = to_next_runs(|b| b);
    to_next_as_by_hand(&runs);
}

/// The same on bodies another kernel gives.
#[test]
fn to_next_takes_another_kernels_bodies() {
    to_next_as_by_hand(&to_next_runs(in_the_model));
}

#[allow(clippy::type_complexity)]
fn to_next_as_by_hand(runs: &[(&'static str, String, Vec<(f64, Body)>)]) {
    for (what, _, made) in runs {
        for (want, body) in made {
            let mass = crate::measure_mass(body).unwrap_or_else(|e| panic!("{what}: {e}"));
            let got = if body.is_surface() { mass.area } else { mass.volume };
            assert!((got - want).abs() < 1e-9 * want, "{what}: {got}, by hand {want}");
        }
    }
    let said = |what: &str| runs.iter().find(|(w, ..)| *w == what).map(|(_, said, _)| said.as_str()).expect("a run of that name");
    assert_eq!(said("an extrude to the slab"), "stopped at [2], inside false");
    assert!(said("an extrude past the side of a body").starts_with("RunsOnPast { body: 1,"), "{runs:?}");
    assert!(said("an extrude part of which meets nothing").starts_with("Missed"), "{runs:?}");
    assert_eq!(said("an extrude that starts partly inside"), "Mixed");
    assert_eq!(said("a cut that starts partly inside"), "stopped at [1], inside true");
    assert_eq!(said("an extrude with only a mesh in its way"), "NoBody");
    assert_eq!((said("a sheet to the body"), said("a sheet with nothing in its way")), ("true", "false"));
    assert_eq!((said("a prism onto a face"), said("a prism partly off the face")), ("Some(1)", "None"));
}

/// A wall run To Next has the outcomes and the volumes worked out by hand: upright, widening and
/// closing by 2 degrees, and with nothing but a mesh in its way.
#[test]
fn a_wall_to_next_gives_solidcores_shapes() {
    use solidcraft_math::plane_geom::{DirectedWall, WallFace};
    let v = Vec3::new;
    let boxed = |a: [f64; 3], b: [f64; 3]| crate::box_solid(v(a[0], a[1], a[2]), v(b[0], b[1], b[2])).expect("a box");
    let corners = [v(4.0, 4.0, 5.0), v(6.0, 4.0, 5.0), v(4.0, 6.0, 5.0), v(4.0, 4.0, 7.0)];
    let mesh = mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]).expect("a mesh");
    let mut runs: Vec<(&str, String, Vec<(f64, Body)>)> = Vec::new();
    // The wall of `a_drafted_wall_to_next_ends_at_the_first_body_however_far_it_would_run` in
    // the solidcore adapter: 2 thick, up to y = 10, holding 400 (1 + 6.25 tan) mm3.
    let wall = DirectedWall::new([v(0.0, 0.0, 0.0), v(20.0, 0.0, 0.0)], v(3.0, 4.0, 0.0), false).expect("a wall");
    let near = boxed([-20.0, 10.0, -5.0], [60.0, 12.0, 5.0]);
    for (what, degrees, closes) in [("a wall", 0.0_f64, false), ("a wall that widens", 2.0, false), ("a wall that closes", -2.0, true)] {
        let angle = degrees.to_radians();
        let lean = (degrees != 0.0).then(|| (wall.along() * -1.0, angle));
        let (body, faces, end) = wall_to_next(&wall, 60.0, 2.0, lean, &[&mesh, &near]).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!((body.face_count(), faces.contains(&WallFace::Far)), (faces.len(), !closes), "{what}: {faces:?}");
        let said = format!("{faces:?}, {}", outcome(&end));
        let ToNextEnd::Stopped { body: kept, .. } = end else { panic!("{what}: {said}") };
        runs.push((what, said, vec![(400.0 * (1.0 + 6.25 * angle.det_tan()), *kept)]));
    }
    let (body, faces, end) = wall_to_next(&wall, 60.0, 2.0, None, &[&mesh]).expect("a wall with only a mesh in its way");
    // 20 wide, 60 along the travel, of which 0.8 is square to the line, and 2 thick.
    runs.push(("a wall with only a mesh in its way", format!("{faces:?}, {}", outcome(&end)), vec![(20.0 * 60.0 * 0.8 * 2.0, body)]));
    for (what, _, made) in &runs {
        for (want, body) in made {
            let got = crate::measure_mass(body).unwrap_or_else(|e| panic!("{what}: {e}")).volume;
            assert!((got - want).abs() < 1e-9 * want, "{what}: {got}, by hand {want}");
        }
    }
    assert!(runs[3].1.ends_with("NoBody"), "{runs:?}");
}

/// A face To Next names is the body's own number of it, for a body whose kernel numbers its faces
/// otherwise: the top of the third body, which reaches over half the profile.
///
/// Test change: main's kernel in this test makes its answer up and names the underside. Here scx gives
/// the answer: the face that turns away from the start, beyond which the other half runs on
/// ([`ToNextEnd::RunsOnPast`]), and of this box that is its top alone.
#[test]
fn to_next_names_faces_by_our_numbers_whatever_the_kernels_ids() {
    let probe = |a: [f64; 3], b: [f64; 3]| Body::held(std::sync::Arc::new(solidcraft_kernel_probe::ProbeBox::new(a, b).expect("a box")));
    let v = Vec3::new;
    let corners = [v(4.0, 4.0, 5.0), v(6.0, 4.0, 5.0), v(4.0, 6.0, 5.0), v(4.0, 4.0, 7.0)];
    let mesh = mesh_body(&corners, &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]]).expect("a mesh");
    let column = probe([0.0, 0.0, 0.0], [10.0, 10.0, 50.0]);
    let aside = probe([40.0, 40.0, 0.0], [50.0, 50.0, 10.0]);
    let half = probe([-1.0, -1.0, 20.0], [5.0, 11.0, 22.0]);
    let high = probe([-1.0, -1.0, 30.0], [11.0, 11.0, 32.0]);
    let end = extrude_to_next(&column, &[&aside, &mesh, &half, &high], v(0.0, 0.0, 1.0)).expect("an answer");
    let ToNextEnd::RunsOnPast { body: 2, face } = end else { panic!("{end:?}") };
    assert!(half.planar_face(face).expect("a flat face").normal().z > 0.999, "face {face} is not the top");
}

/// The loft from the rim of one round body to the rim of another, 20 mm further up, and from
/// that rim to a square drawn in space; each with whether a section has a corner.
fn closed_lofts(cans: &[Body; 2]) -> Result<[ClosedLoft; 2]> {
    use crate::{PathPiece as PointPiece, PointPath};
    let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let corners = [v(20.0, 20.0, 30.0), v(-20.0, 20.0, 30.0), v(-20.0, -20.0, 30.0), v(20.0, -20.0, 30.0), v(20.0, 20.0, 30.0)];
    let square = SpaceLoftSection::Space(PointPath { pieces: corners.windows(2).map(|side| PointPiece::Polyline(side.to_vec())).collect() });
    let (top, bottom) = ([v(0.0, -10.0, 10.0)], [v(0.0, -10.0, 30.0)]);
    let first = || ClosedLoftSection::Edges { body: &cans[0], edges: &top };
    let loft = |last| closed_loft(&[first(), last], [Continuity::G0; 2], [0.0; 2], 41);
    Ok([
        loft(ClosedLoftSection::Edges { body: &cans[1], edges: &bottom })?,
        loft(ClosedLoftSection::Curves { section: &square, joins: &[], chords: &[] })?,
    ])
}

/// Two round bodies of radius 10 mm, one from 0 to 10 mm up and one from 30 to 40 mm.
fn cans() -> [Body; 2] {
    let v = |z: f64| Vec3::new(0.0, 0.0, z);
    [0.0, 30.0].map(|z| crate::cylinder(v(z), v(1.0), 10.0, 10.0).expect("a round body"))
}

/// The closed loft between two rims is the round wall between them, 400 pi mm2
/// (through 41 stations of each rim, so not to the last digit), without a corner; a square
/// has corners.
///
/// Test change (behaviour decision 217): main samples points of both sections and says that the
/// square's corners may be rounded. scx lofts flat sections held by position through their own
/// curves, so each corner of the square is a corner of the sheet, and there is nothing to say.
#[test]
fn closed_lofts_give_solidcores_shapes() {
    // (once more between two bodies another kernel gives)
    for cans in [cans(), cans().map(in_the_model)] {
        let [ClosedLoft { body: wall, corners: round, .. }, ClosedLoft { body: to_square, corners: square, .. }] =
            closed_lofts(&cans).expect("closed lofts");
        let want = 400.0 * std::f64::consts::PI;
        let area = crate::measure_mass(&wall).expect("measured").area;
        assert!((area - want).abs() < 1e-4 * want, "{area}, by hand {want}");
        assert_eq!((wall.face_count(), round, square), (1, false, false));
        let vertices = to_square.scx().expect("scx's").vertices().map(|v| crate::body::sp(v.point())).collect::<Vec<_>>();
        for (x, y) in [(20.0, 20.0), (-20.0, 20.0), (-20.0, -20.0), (20.0, -20.0)] {
            let corner = Vec3::new(x, y, 30.0);
            assert!(vertices.iter().any(|v| v.dist(corner) <= 1e-6), "the corner at ({x}, {y}) is kept: {vertices:?}");
        }
    }
}

/// A kernel that takes none of the lofts: work on it is refused them, and scx makes none in its place.
#[test]
fn lofts_a_kernel_does_not_take_are_refused_in_its_work() {
    #[derive(Debug)]
    struct Takes;
    impl HeldKernel for Takes {
        fn backend(&self) -> solidcraft_kernel_api::BackendId {
            solidcraft_kernel_api::BackendId("takes-none")
        }
    }
    let up = |z: f64| Plane { origin: Vec3::new(0.0, 0.0, z), ..Plane::XY };
    let squares = [(up(0.0), square_at(0.0, 10.0)), (up(10.0), square_at(0.0, 10.0))];
    let work = crate::held_kernel::WorkKernel::only(std::sync::Arc::new(Takes));
    let refused = work.run(|| loft_with_rails_shaped(&squares, &[false; 8], &[], RailFit::Scale, &LoftShape::default()));
    assert!(matches!(refused, Err(crate::KernelError::Unsupported(_))), "{refused:?}");
}
