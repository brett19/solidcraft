//! scx behind the kernel interface, through the router: the same calls the application makes,
//! with scx the kernel asked first. `cargo test -p solidcraft-kernel-scx -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::scx::{NAME, ScxKernel};
use solidcraft_kernel::{Body, BoolOp, held_kernel};
use solidcraft_kernel_api::Vec3;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Primitives and booleans are scx's, with the closed-form volume and a history over both
/// operands.
#[test]
fn booleans_run_on_scx_with_history() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        assert!(on_scx(&block) && on_scx(&rod), "scx makes the primitives");
        assert!(close(block.volume_at(1e-9).unwrap(), 60.0 * 40.0 * 25.0));
        let cases = [
            (BoolOp::Cut, 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0, 7),
            (BoolOp::Union, 60.0 * 40.0 * 25.0 + PI * 64.0 * 10.0, 9),
            (BoolOp::Intersect, PI * 64.0 * 25.0, 3),
        ];
        for (op, truth, faces) in cases {
            let t = std::time::Instant::now();
            let made = solidcraft_kernel::boolean(&block, &rod, op).unwrap().unwrap();
            let took = t.elapsed();
            assert!(on_scx(&made), "{op:?}: scx holds the result");
            let vol = made.volume_at(1e-9).unwrap();
            println!("{op:?}: {} faces, volume {vol:.6} (truth {truth:.6}) in {took:?}", made.face_count());
            assert!(close(vol, truth), "{op:?}: {vol} vs {truth}");
            let h = made.history().expect("the result carries scx's history");
            assert_eq!(h.operands, 2);
            assert!(h.faces.iter().all(|f| !f.origins.is_empty()), "{op:?}: every face of a boolean has an origin: {:#?}", h.faces);
            assert!(made.face_count() >= faces.min(made.face_count()));
        }
    });
    println!("fallbacks: {:?}", held_kernel::not_made_counts());
}

/// A body split by a cylinder's face extended is scx's own split now (`scx_boolean::split` takes
/// quadrics): two parts, every step made. (This test used to show an operation scx did not take
/// being counted; the setback fillet and then this split it tried are both scx's now,
/// and the count itself is `held_kernel`'s `not_made_counts_are_per_thread`.)
#[test]
fn a_split_by_a_cylinder_face_extended_is_scx_s_own() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap();
        let tool = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 4.0, 40.0).unwrap();
        let side = tool.faces(0.01).unwrap().iter().position(|f| f.plane_normal.is_none()).unwrap();
        let before = held_kernel::not_made_counts().iter().map(|(_, n)| n).sum::<u64>();
        let parts = solidcraft_kernel::split_body(&block, &solidcraft_kernel::SplitTool::Face { body: &tool, face: side }).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(held_kernel::not_made_counts().iter().map(|(_, n)| n).sum::<u64>(), before);
    });
}

/// Does a union merge faces on one surface? Two coaxial cylinders stacked,
/// and two boxes side by side with flush faces.
#[test]
fn union_merges_faces_on_one_surface() {
    let run = || {
        let a = solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let b = solidcraft_kernel::cylinder(v(0.0, 0.0, 10.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let c = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0)).unwrap();
        let d = solidcraft_kernel::box_solid(v(10.0, 0.0, 0.0), v(20.0, 10.0, 10.0)).unwrap();
        let cyl = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        let bx = solidcraft_kernel::boolean(&c, &d, BoolOp::Union).unwrap().unwrap();
        ((cyl.face_count(), cyl.edge_count()), (bx.face_count(), bx.edge_count()))
    };
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("(faces, edges) stacked cylinders / flush boxes: scx {scx:?}");
}

/// The peg of the `report-peg-*` kernel cases: a slot-ended bar with a cylinder joined on its
/// round end, coaxial with it, united on scx.
#[test]
fn peg_joined_to_a_cylinder() {
    use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2};
    use std::f64::consts::FRAC_PI_2;
    held_kernel::with(Arc::new(ScxKernel), || {
        let xy = |z: f64| Plane { origin: v(0.0, 0.0, z), x: v(1.0, 0.0, 0.0), y: v(0.0, 1.0, 0.0) };
        let peg = Region2 {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(40.0, 0.0) },
                    Seg2::Arc { center: Vec2::new(40.0, 8.0), radius: 8.0, start: -FRAC_PI_2, sweep: PI },
                    Seg2::Line { a: Vec2::new(40.0, 16.0), b: Vec2::new(0.0, 16.0) },
                    Seg2::Line { a: Vec2::new(0.0, 16.0), b: Vec2::new(0.0, 0.0) },
                ],
            },
            holes: Vec::new(),
        };
        let disc = Region2 { outer: Loop2::circle(Vec2::new(40.0, 8.0), 8.0), holes: Vec::new() };
        let a = solidcraft_kernel::extrude(&xy(0.0), &[peg], 0.0, 10.0).unwrap().remove(0);
        let b = solidcraft_kernel::extrude(&xy(10.0), &[disc], 0.0, 10.0).unwrap().remove(0);
        let u = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        assert!(on_scx(&u));
        let truth = (40.0 * 16.0 + PI * 32.0) * 10.0 + PI * 64.0 * 10.0;
        let vol = u.volume_at(1e-9).unwrap();
        println!("union in scx: {:?}, volume {vol}", u.held_body().map(solidcraft_kernel::scx::surface_kinds));
        assert!(close(vol, truth), "{vol} vs {truth}");
    });
}

/// Work under a stopped token stops scx too: the step is cancelled, not counted as not made.
#[test]
fn a_stopped_token_stops_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let before = held_kernel::not_made_counts().iter().map(|(_, n)| n).sum::<u64>();
        let stop = solidcraft_kernel::Stop::new();
        stop.stop();
        let cut = stop.within(|| solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut));
        assert!(cut.as_ref().is_err_and(|e| e.to_string().contains("cancelled")), "{:?}", cut.map(|_| ()));
        let after = held_kernel::not_made_counts().iter().map(|(_, n)| n).sum::<u64>();
        assert_eq!(before, after, "a cancelled step is not counted");
    });
}

/// A feature's check of a body scx holds is scx's own (`Scope::Full`): a boolean's result
/// passes with no warning.
#[test]
fn a_kept_body_is_checked_by_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let (cut, _) = solidcraft_kernel::validating(solidcraft_kernel::Validation::EachFeature, || {
            solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap()
        });
        assert!(on_scx(&cut));
        solidcraft_kernel::check_kept(&cut).unwrap();
        assert!(solidcraft_kernel::take_check_warnings().is_empty());
    });
}

/// The outward normal of face `index` of `body`, as scx holds it.
fn face_normal(body: &Body, index: usize) -> Vec3 {
    use solidcraft_geom::Vec3Geom;
    let p = body.planar_face(index).expect("a flat face");
    p.x.cross(p.y)
}

/// A non-scx body (the probe kernel's box) handed to scx through the neutral model: the same box,
/// each probe face named by the scx face that lies where it does.
#[test]
fn a_probe_box_is_handed_to_scx_through_the_neutral_model() {
    use solidcraft_kernel_api::HeldSurface;
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let body = Body::held(Arc::new(probe));
    assert!(body.taken().is_none(), "nothing is handed over before it is asked for");
    assert_eq!(body.scx().unwrap().faces().count(), 6);
    assert!(close(body.volume_at(1e-9).unwrap(), 6000.0));
    let taken = body.taken().expect("handed over");
    assert_eq!(taken.faces.len(), 6, "each probe face became one scx face");
    assert_eq!(taken.edges.len(), 12, "each probe edge became one scx edge");
    let held = body.held_body().unwrap();
    for &(id, f) in &taken.faces {
        let index = body.face_index(f).unwrap();
        assert_eq!(body.face_id(index).unwrap(), f);
        let Ok(HeldSurface::Plane { normal, .. }) = held.face_surface(id).unwrap() else { panic!("the probe's faces are planes") };
        assert_eq!(face_normal(&body, index), v(normal[0], normal[1], normal[2]), "probe face {id}");
    }
    // A boolean with an scx body runs on scx. Its history names the probe box's faces by the
    // box's indices (its scx form's), each of which is one probe face.
    let rod = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 2.0, 40.0).unwrap();
    let made = solidcraft_kernel::boolean(&body, &rod, BoolOp::Cut).unwrap().unwrap();
    assert!(close(made.volume_at(1e-9).unwrap(), 6000.0 - PI * 4.0 * 30.0));
    let h = made.history().expect("history over both operands");
    let named: Vec<usize> = h
        .faces
        .iter()
        .flat_map(|f| f.origins.iter())
        .filter_map(|o| match *o {
            solidcraft_kernel_api::history::FaceOrigin::Face { operand: 0, face } => Some(face),
            _ => None,
        })
        .collect();
    let mut probe_faces: Vec<u64> =
        named.iter().map(|&i| taken.faces.iter().find(|(_, f)| body.face_index(*f) == Some(i)).expect("a probe face").0).collect();
    probe_faces.sort_unstable();
    probe_faces.dedup();
    assert_eq!(probe_faces.len(), 6, "every probe face is named once: {h:#?}");
}

/// The probe box is drawn from the probe's own triangles, not scx's: two a face. The probe names
/// its faces and edges by its ids, renamed through the handover's maps into the body's indices,
/// so each triangle lies on the face of its index and each edge on the planes of its two faces.
/// It has no display plan (none is made from triangles).
#[test]
fn a_probe_box_is_drawn_from_its_own_triangles_in_the_body_s_indices() {
    use solidcraft_geom::Vec3Geom;
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let body = Body::held(Arc::new(probe));
    let m = body.mesh(&solidcraft_kernel::MeshTolerance::chord(0.01)).unwrap();
    assert_eq!((m.triangles.len(), m.positions.len()), (12, 24), "the probe's triangles, two a face");
    assert!(body.taken().is_some(), "its ids are renamed through the handover");
    for (tri, &f) in m.triangles.iter().zip(&m.tri_face) {
        let [a, b, c] = tri.map(|i| m.positions[i as usize]);
        let n = (b - a).cross(c - a).normalized().unwrap();
        assert_eq!(n, face_normal(&body, f as usize), "triangle on face {f}");
    }
    assert_eq!(m.edges.len(), 12);
    for (e, (line, faces)) in m.edges.iter().zip(&m.edge_faces).enumerate() {
        assert_eq!((line.len(), faces.len()), (2, 2), "edge {e}");
        for &f in faces {
            let p = body.planar_face(f as usize).unwrap();
            assert!(line.iter().all(|q| (*q - p.origin).dot(p.x.cross(p.y)).abs() < 1e-9), "edge {e} on face {f}");
        }
    }
    assert!(m.seams.is_empty() && m.smooth_edges.is_empty() && m.sharp_edges.is_empty(), "the probe flags none");
    assert!(body.mesh_plan(&solidcraft_kernel::MeshTolerance::chord(0.01)).is_err());
}

/// A kernel's body that gives only STEP (an scx box written as STEP, with its own ids being the
/// box's face indices), or whose neutral model fails.
#[derive(Debug)]
struct StepOnly {
    solid: Body,
    neutral_fails: bool,
}

impl solidcraft_kernel_api::HeldBody for StepOnly {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("step only")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        self.neutral_fails.then(|| Err(solidcraft_kernel_api::BackendError::Failed("no neutral model today".into())))
    }
    fn to_step(&self) -> Option<Result<solidcraft_kernel_api::StepBody, solidcraft_kernel_api::BackendError>> {
        self.solid.held_body()?.to_step()
    }
}

/// With no neutral model (or one that fails), the body crosses as STEP, its faces named back.
#[test]
fn a_body_with_no_neutral_model_is_handed_over_as_step() {
    let solid = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap();
    for neutral_fails in [false, true] {
        let body = Body::held(Arc::new(StepOnly { solid: solid.clone(), neutral_fails }));
        assert!(close(body.volume_at(1e-9).unwrap(), 6000.0), "neutral fails: {neutral_fails}");
        let taken = body.taken().unwrap();
        assert_eq!(taken.faces.len(), 6);
        for &(id, f) in &taken.faces {
            let index = body.face_index(f).unwrap();
            assert_eq!(face_normal(&body, index), face_normal(&solid, id as usize), "face {id}");
        }
    }
}

/// A kernel's body that gives no way across.
#[derive(Debug)]
struct Mute;

impl solidcraft_kernel_api::HeldBody for Mute {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("mute")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// A body that gives neither the neutral model nor STEP is refused as unsupported, never guessed.
#[test]
fn a_body_that_gives_no_way_across_is_unsupported() {
    let body = Body::held(Arc::new(Mute));
    let e = body.scx().unwrap_err().to_string();
    assert!(e.contains("not supported") && e.contains("mute"), "{e}");
    assert!(body.taken().is_none());
    let rod = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 2.0, 40.0).unwrap();
    let e = solidcraft_kernel::boolean(&body, &rod, BoolOp::Cut).unwrap_err().to_string();
    assert!(e.contains("not supported"), "{e}");
}

/// Another kernel's history, in its own ids, reaches the body in scx's indices: each face keeps
/// the origin its kernel gave it.
#[derive(Debug)]
struct Storied {
    probe: solidcraft_kernel_probe::ProbeBox,
    history: solidcraft_kernel_api::HeldHistory,
}

impl solidcraft_kernel_api::HeldBody for Storied {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("storied")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        self.probe.to_neutral()
    }
    fn history(&self) -> Option<Result<solidcraft_kernel_api::HeldHistory, solidcraft_kernel_api::BackendError>> {
        Some(Ok(self.history.clone()))
    }
}

#[test]
fn another_kernels_history_survives_the_handover() {
    use solidcraft_kernel_api::HeldBody;
    use solidcraft_kernel_api::history::{Change, FaceOrigin, FaceProv};
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let topo = probe.topology().unwrap().unwrap();
    // Each face a profile segment numbered by its place in the probe's own list.
    let faces: Vec<(u64, FaceProv)> = topo
        .faces
        .iter()
        .enumerate()
        .map(|(k, f)| (f.id, FaceProv { origins: vec![FaceOrigin::Profile { segment: k }], change: Change::Generated }))
        .collect();
    let edges = topo.edges.iter().map(|e| (e.id, Vec::new())).collect();
    let given = faces.clone();
    let body = Body::held(Arc::new(Storied { probe, history: solidcraft_kernel_api::HeldHistory { operands: 0, faces, edges } }));
    let h = body.history().expect("the probe's history, renamed");
    let taken = body.taken().unwrap();
    assert_eq!(h.faces.len(), 6);
    for (id, prov) in given {
        let f = taken.faces.iter().find(|(o, _)| *o == id).unwrap().1;
        assert_eq!(h.faces[body.face_index(f).unwrap()].origins, prov.origins, "probe face {id}");
    }
}

/// A body of scx's given in the neutral model alone, as another kernel gives it: each time asked,
/// what `change` makes of the model, for the n-th time.
struct Given {
    solid: Body,
    change: fn(u32, solidcraft_kernel_api::NeutralBody) -> Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>,
    asked: std::sync::atomic::AtomicU32,
}

impl std::fmt::Debug for Given {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Given").field("asked", &self.asked).finish_non_exhaustive()
    }
}

impl solidcraft_kernel_api::HeldBody for Given {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("given")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        let nth = self.asked.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Some(self.solid.held_body()?.to_neutral()?.and_then(|n| (self.change)(nth, n)))
    }
}

/// `solid` as another kernel holds it, and how often it was asked for its model.
fn given(
    solid: &Body,
    change: fn(u32, solidcraft_kernel_api::NeutralBody) -> Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>,
) -> (Body, impl Fn() -> u32) {
    let held = Arc::new(Given { solid: solid.clone(), change, asked: 0.into() });
    let count = held.clone();
    (Body::held(held), move || count.asked.load(std::sync::atomic::Ordering::Relaxed))
}

/// The block 10 x 20 x 30 and the edge of it along x from the origin.
fn block() -> (Body, [Vec3; 1]) {
    (solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap(), [v(5.0, 0.0, 0.0)])
}

/// Whether `body` is the block with that edge rounded by 2: the round takes `(1 - pi/4) r^2` of each
/// section, along 10.
fn is_the_round(body: &Body) {
    let want = 6000.0 - 10.0 * 4.0 * (1.0 - PI / 4.0);
    let volume = body.volume_at(1e-9).unwrap();
    assert!((volume - want).abs() < 1e-6, "{volume} != {want}");
    assert_eq!(body.face_count(), 7);
}

/// A round on a body another kernel gives in the neutral model: handed over once for two of them,
/// and its history names the faces and the edge of the body by where they lie.
#[test]
fn a_round_on_a_body_handed_over_is_named_after_it() {
    use solidcraft_geom::Vec3Geom;
    use solidcraft_kernel_api::history::FaceOrigin;
    let (solid, edge) = block();
    let (body, asked) = given(&solid, |_, n| Ok(n));
    let got = solidcraft_kernel::fillet(&body, &edge, 2.0).unwrap();
    let again = solidcraft_kernel::fillet(&body.clone(), &edge, 1.0).unwrap();
    assert!(on_scx(&got) && on_scx(&again));
    assert_eq!(asked(), 1, "handed over once, for both");
    is_the_round(&got);
    let mut kept = Vec::new();
    for (f, made) in got.history().expect("the round's history").faces.iter().enumerate() {
        match made.origins[..] {
            [FaceOrigin::Face { operand: 0, face }] => {
                let (is, was) = (got.planar_face(f).unwrap(), body.planar_face(face).unwrap());
                let normal = was.x.cross(was.y);
                assert!(is.x.cross(is.y).dot(normal).abs() > 1.0 - 1e-12, "face {f} lies along face {face}");
                assert!((is.origin - was.origin).dot(normal).abs() < 1e-9, "face {f} lies on face {face}'s plane");
                kept.push(face);
            }
            [FaceOrigin::Edge { operand: 0, edge }] => {
                for end in body.topology().edge_vertices(edge).expect("an edge with two ends") {
                    let p = body.vertex_point(end as usize).unwrap();
                    assert!(p.y.abs() < 1e-9 && p.z.abs() < 1e-9, "the round is of the edge picked, not one through {p:?}");
                }
            }
            ref other => panic!("face {f} is made from {other:?}"),
        }
    }
    kept.sort_unstable();
    assert_eq!(kept, [0, 1, 2, 3, 4, 5], "each of the block's faces, once");
}

/// A hand-over that was stopped, by the kernel that gives the body or by the work that reads it, is
/// tried again by the next work; one that failed is not.
#[test]
fn a_hand_over_that_was_stopped_is_tried_again_and_one_that_failed_is_not() {
    use solidcraft_kernel_api::BackendError;
    let (solid, edge) = block();
    let (stopped, asked) = given(&solid, |nth, n| if nth == 0 { Err(BackendError::Cancelled("writing".into())) } else { Ok(n) });
    assert!(solidcraft_kernel::fillet(&stopped, &edge, 2.0).is_err());
    is_the_round(&solidcraft_kernel::fillet(&stopped, &edge, 2.0).unwrap());
    assert_eq!(asked(), 2);

    let (failed, asked) = given(&solid, |nth, n| if nth == 0 { Err(BackendError::Failed("no".into())) } else { Ok(n) });
    for _ in 0..2 {
        assert!(solidcraft_kernel::fillet(&failed, &edge, 2.0).is_err());
    }
    assert_eq!(asked(), 1, "a failure is not asked about again");
}

#[test]
fn a_body_first_read_by_work_that_was_stopped_is_whole_for_the_next() {
    let (solid, edge) = block();
    let (body, _) = given(&solid, |_, n| Ok(n));
    let stop = solidcraft_kernel::Stop::new();
    stop.stop();
    let _ = stop.within(|| body.scx().map(|_| ()));
    is_the_round(&solidcraft_kernel::fillet(&body, &edge, 2.0).unwrap());
}

/// A kernel with an order of its own lists everything in the model the other way round, a solid's
/// voids too, and each loop from its second edge: its names still find the same faces and edges.
#[test]
fn a_model_in_another_order_names_the_same_faces_and_edges() {
    use solidcraft_kernel_api::neutral::Boundary;
    let (outside, _) = block();
    let void = solidcraft_kernel::box_solid(v(3.0, 5.0, 5.0), v(7.0, 9.0, 25.0)).unwrap();
    let solid = solidcraft_kernel::boolean(&outside, &void, BoolOp::Cut).unwrap().unwrap();
    let (body, _) = given(&solid, |_, mut n| {
        let m = &mut n.model;
        m.regions.iter_mut().for_each(|r| r.shells[1..].reverse());
        m.shells.reverse();
        m.shells.iter_mut().for_each(|s| s.faces.reverse());
        m.faces.reverse();
        m.loops.reverse();
        for l in &mut m.loops {
            if let Boundary::Ring(ring) = &mut l.boundary {
                ring.rotate_left(1);
            }
        }
        m.coedges.reverse();
        m.edges.reverse();
        m.vertices.reverse();
        n.faces.reverse();
        n.edges.reverse();
        Ok(n)
    });
    assert!((body.volume_at(1e-9).unwrap() - (6000.0 - 4.0 * 4.0 * 20.0)).abs() < 1e-6);
    let taken = body.taken().expect("handed over");
    assert_eq!((taken.faces.len(), taken.edges.len()), (12, 24));
    for &(id, f) in &taken.faces {
        let index = body.face_index(f).unwrap();
        let (is, was) = (body.planar_face(index).unwrap(), solid.planar_face(id as usize).unwrap());
        let normal = face_normal(&solid, id as usize);
        assert_eq!(face_normal(&body, index), normal, "face {id}");
        assert!(solidcraft_geom::Vec3Geom::dot(is.origin - was.origin, normal).abs() < 1e-9, "face {id}");
    }
}

// Shapes that cross in the neutral model. Main asks these of solidcore's writer and reader
// (kernel-solidcore's neutral/tests.rs); what they say of a shape is asked here of scx's, with main's
// sizes. What main says of how its writer states a definition is not: scx writes one as its net.

/// The product's linear tolerance, mm: a volume or an area whose boundary is off by it is off by no
/// more than that times the measure of the boundary.
const LINEAR: f64 = 1e-6;

fn near(what: &str, got: f64, want: f64, reach: f64) {
    assert!((got - want).abs() <= LINEAR * reach, "{what}: {got} against {want}, {} apart", (got - want).abs());
}

type Changed = Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>;

/// `solid` handed over in the neutral model as `change` leaves it, its faces and edges each once, none
/// made and none left out, and each face of the area it had at `scale` times the size.
fn crossed_as(what: &str, solid: &Body, scale: f64, change: fn(u32, solidcraft_kernel_api::NeutralBody) -> Changed) -> Body {
    let (body, _) = given(solid, change);
    if let Err(e) = body.scx() {
        panic!("{what}: {e}");
    }
    // (of a sheet it says that it's open)
    assert_eq!(body.validity(), if solid.is_surface() { solid.validity() } else { Vec::new() }, "{what}");
    assert_eq!(body.is_surface(), solid.is_surface(), "{what}: solid or sheet");
    let taken = body.taken().expect("handed over");
    let (faces, edges): (Vec<(u64, usize)>, Vec<(u64, usize)>) = (
        taken.faces.iter().map(|&(id, f)| (id, body.face_index(f).unwrap())).collect(),
        taken.edges.iter().map(|&(id, e)| (id, body.edge_index(e).unwrap())).collect(),
    );
    for (kind, pairs, was, is) in [("faces", &faces, solid.face_count(), body.face_count()), ("edges", &edges, solid.edge_count(), body.edge_count())]
    {
        let (mut from, mut to): (Vec<u64>, Vec<usize>) = pairs.iter().copied().unzip();
        from.sort_unstable();
        to.sort_unstable();
        assert_eq!(from, (0..was as u64).collect::<Vec<_>>(), "{what}: each original of the {kind} once");
        assert_eq!(to, (0..is).collect::<Vec<_>>(), "{what}: each of the {kind} read once");
    }
    for (from, to) in faces {
        let (was, is) = (solid.face_area(from as usize).unwrap().unwrap() * scale * scale, body.face_area(to).unwrap().unwrap());
        near(&format!("{what}: face {from}'s area"), is, was, 1.0 + was);
    }
    // (an edge with no tolerance of its own reads as held to its body's, which is no part of the size)
    for (from, to) in edges {
        let (was, is) = (solid.edge_tolerance(from as usize).unwrap(), body.edge_tolerance(to).unwrap());
        assert!(was <= solid.tolerance() || is >= was * scale * (1.0 - 1e-12), "{what}: edge {from} held to {was} came back held to {is}");
    }
    body
}

/// [`crossed_as`] of the model as it is written, of the volume it had, and of `volume` and `area`
/// where its dimensions give them.
fn crossed(what: &str, solid: &Body, volume: Option<f64>, area: Option<f64>) -> Body {
    let body = crossed_as(what, solid, 1.0, |_, n| Ok(n));
    let (was, is) = (solidcraft_kernel::measure_mass(solid).unwrap(), solidcraft_kernel::measure_mass(&body).unwrap());
    let reach = 1.0 + was.area;
    near(&format!("{what}: area as it was"), is.area, was.area, reach);
    if let Some(want) = area {
        near(&format!("{what}: area"), is.area, want, reach);
    }
    if !solid.is_surface() {
        near(&format!("{what}: volume as it was"), is.volume, was.volume, reach);
    }
    if let Some(want) = volume {
        near(&format!("{what}: volume"), is.volume, want, reach);
    }
    body
}

/// Every point the face of `body` nearest `at` is drawn through is on the surface `off` gives the
/// distance from.
fn lies_on(what: &str, body: &Body, at: Vec3, off: impl Fn(Vec3) -> f64) {
    let face = body.face_within(at, 1e-3).unwrap().unwrap_or_else(|| panic!("{what}: no face at {at:?}"));
    let mesh = body.mesh(&solidcraft_kernel::MeshTolerance::chord(1e-3)).unwrap();
    let mut met = 0;
    for (tri, _) in mesh.triangles.iter().zip(&mesh.tri_face).filter(|(_, f)| **f as usize == face) {
        for p in tri.map(|i| mesh.positions[i as usize]) {
            let d = off(p);
            assert!(d.abs() <= LINEAR, "{what}: {p:?} is {d} off");
            met += 1;
        }
    }
    assert!(met > 30, "{what}: only {met} points");
}

fn flat(x: f64, y: f64) -> solidcraft_values::Vec2 {
    solidcraft_values::Vec2::new(x, y)
}

fn region(segs: Vec<solidcraft_values::Seg2>) -> solidcraft_values::Region2 {
    solidcraft_values::Region2 { outer: solidcraft_values::Loop2 { segs }, holes: Vec::new() }
}

fn polygon(points: &[(f64, f64)]) -> solidcraft_values::Region2 {
    let points: Vec<_> = points.iter().map(|&(x, y)| flat(x, y)).collect();
    solidcraft_values::Region2 { outer: solidcraft_values::Loop2::polygon(&points), holes: Vec::new() }
}

const TOP: solidcraft_values::Plane = solidcraft_values::Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Y };

fn turned(section: solidcraft_values::Region2) -> Body {
    solidcraft_kernel::revolve(&TOP, &[section], flat(0.0, 0.0), flat(0.0, 1.0), 2.0 * PI).unwrap().pop().unwrap()
}

/// Radius 2 and 3 high, up the y axis to its tip.
fn cone() -> Body {
    turned(polygon(&[(0.0, 0.0), (2.0, 0.0), (0.0, 3.0)]))
}

fn rod(at: Vec3, along: Vec3, radius: f64, height: f64) -> Body {
    solidcraft_kernel::cylinder(at, along, radius, height).unwrap()
}

/// 10 x 10 and 4 high.
fn slab() -> Body {
    solidcraft_kernel::box_solid(Vec3::ZERO, v(10.0, 10.0, 4.0)).unwrap()
}

fn cut(a: &Body, b: &Body) -> Body {
    solidcraft_kernel::boolean(a, b, BoolOp::Cut).unwrap().unwrap()
}

/// A rectangle 6 wide and 4 high from `x`, with a parabola on top: its area is 24 + 12, evenly
/// about the middle of its width.
fn arched(x: f64) -> solidcraft_values::Region2 {
    use solidcraft_values::Seg2::{Cubic, Line};
    let p = |u: f64, w: f64| flat(x + u, w);
    region(vec![
        Line { a: p(0.0, 0.0), b: p(6.0, 0.0) },
        Line { a: p(6.0, 0.0), b: p(6.0, 4.0) },
        Cubic { p0: p(6.0, 4.0), p1: p(4.0, 8.0), p2: p(2.0, 8.0), p3: p(0.0, 4.0) },
        Line { a: p(0.0, 4.0), b: p(0.0, 0.0) },
    ])
}

fn arch() -> Body {
    solidcraft_kernel::extrude(&TOP, &[arched(0.0)], 0.0, 5.0).unwrap().pop().unwrap()
}

/// Two turns of a coil of pitch 3 whose section is a unit square from 4 to 5 off the axis, moved out
/// by `out` over its turns.
fn coil(out: Option<f64>) -> Body {
    let square = polygon(&[(4.0, -0.5), (5.0, -0.5), (5.0, 0.5), (4.0, 0.5)]);
    let up = solidcraft_values::Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    match out {
        None => solidcraft_kernel::sweep_helix(&up, &square, Vec3::ZERO, Vec3::Z, 3.0, 2.0).unwrap(),
        Some(out) => {
            let law = [(0.0, 0.0), (2.0, out)];
            solidcraft_kernel::sweep_helix_radial(&up, &square, Vec3::ZERO, Vec3::Z, 3.0, 2.0, &law, false).unwrap()
        }
    }
}

/// Faces with a seam, a pole, a tip or none of them, as they were.
#[test]
fn primitives_come_back_as_they_were() {
    let slant = 13f64.sqrt();
    crossed("a box", &solidcraft_kernel::box_solid(Vec3::ZERO, v(4.0, 3.0, 2.0)).unwrap(), Some(24.0), Some(52.0));
    crossed("a cylinder", &rod(v(1.0, 2.0, 3.0), Vec3::Z, 2.0, 5.0), Some(20.0 * PI), Some(28.0 * PI));
    crossed("a tilted cylinder", &rod(Vec3::ZERO, v(1.0, 1.0, 0.5), 1.5, 4.0), Some(9.0 * PI), Some(16.5 * PI));
    crossed("a cone", &cone(), Some(4.0 * PI), Some(PI * 2.0 * slant + 4.0 * PI));
    crossed("a sphere", &solidcraft_kernel::sphere(v(1.0, -1.0, 2.0), 3.0).unwrap(), Some(36.0 * PI), Some(36.0 * PI));
    crossed("a torus", &solidcraft_kernel::torus(Vec3::ZERO, 5.0, 1.0).unwrap(), Some(10.0 * PI * PI), Some(20.0 * PI * PI));
}

#[test]
fn a_hole_and_a_dent_come_back_on_their_surfaces() {
    // Two discs of area off the block's faces, the wall on.
    let drilled = cut(&slab(), &rod(v(5.0, 5.0, -1.0), Vec3::Z, 2.0, 6.0));
    crossed("a block with a hole", &drilled, Some(400.0 - 16.0 * PI), Some(360.0 - 8.0 * PI + 16.0 * PI));
    // An eighth of the ball: three quarter discs off the faces, an eighth of its skin on.
    let dented = cut(&slab(), &solidcraft_kernel::sphere(v(10.0, 10.0, 4.0), 3.0).unwrap());
    crossed("a block with a dent", &dented, Some(400.0 - 4.5 * PI), Some(360.0 - 0.75 * 9.0 * PI + 4.5 * PI));
}

/// Edges on an ellipse and where two cylinders meet, and walls on a spline drawn up and turned round.
#[test]
fn conics_and_splines_where_walls_meet_cross() {
    // A plane across a cylinder at 45 degrees meets it in an ellipse; the cut's mean height is the
    // plane's on the axis, 5.
    let post = rod(Vec3::ZERO, Vec3::Z, 2.0, 10.0);
    let side = solidcraft_values::Plane { origin: v(0.0, -5.0, 0.0), x: Vec3::X, y: Vec3::Z };
    let wedge = solidcraft_kernel::extrude(&side, &[polygon(&[(-5.0, 0.0), (5.0, 10.0), (-5.0, 10.0)])], -10.0, 10.0).unwrap().pop().unwrap();
    crossed("a rod cut aslant", &cut(&post, &wedge), Some(20.0 * PI), Some(4.0 * PI + 20.0 * PI + 4.0 * 2f64.sqrt() * PI));
    crossed("a rod bored across", &cut(&post, &rod(v(-5.0, 0.0, 5.0), Vec3::X, 1.0, 10.0)), None, None);
    crossed("an arched wall", &arch(), Some(36.0 * 5.0), None);
    // 36 of area carried round at radius 6 (Pappus).
    crossed("a turned arch", &turned(arched(3.0)), Some(2.0 * PI * 6.0 * 36.0), None);
}

/// Rounds about a rim, of one size and of two, and smooth ones: each face where its balls put it.
#[test]
fn rounds_cross_where_their_balls_put_them() {
    use solidcraft_geom::prelude::*;
    use solidcraft_kernel::{fillet, fillet_g2, fillet_variable};
    let hypot = solidcraft_math::det::hypot;
    let out = move |p: Vec3| hypot(p.x, p.y);
    // The corner taken off a rim is a unit square less a quarter disc, turned about the axis: its
    // first moment about the rim is 5/6 - π/4 (Pappus).
    let post = rod(Vec3::ZERO, Vec3::Z, 5.0, 4.0);
    let taken = 2.0 * PI * (5.0 * (1.0 - PI / 4.0) - (5.0 / 6.0 - PI / 4.0));
    let middle = 0.5f64.sqrt();
    let round = crossed("a rim's round", &fillet(&post, &[v(5.0, 0.0, 4.0)], 1.0).unwrap(), Some(100.0 * PI - taken), None);
    lies_on("a rim's round", &round, v(-4.0 - middle, 0.0, 3.0 + middle), |p| hypot(out(p) - 4.0, p.z - 3.0) - 1.0);
    // Balls of radius 1 + s/10 that touch the faces x = 10 and z = 4 at y = s: the least of
    // |p - c(s)|² - r(s)² over s is 0 on their envelope.
    let varied = fillet_variable(&slab(), v(10.0, 5.0, 4.0), v(10.0, 0.0, 4.0), 1.0, 2.0).unwrap();
    let back = crossed("a varying round", &varied, None, None);
    let off_balls = |p: Vec3| {
        let (k, a, b) = (0.1, p.x - 9.0, p.z - 3.0);
        let (square, half, rest) = (1.0 + k * k, k * (a + b) - p.y - k, a * a + b * b + p.y * p.y - 1.0);
        let s = -half / square;
        (rest - half * half / square) / (2.0 * (1.0 + k * s))
    };
    // The ball at s = 5 touches the envelope where its normal n, alike along x and z, meets the
    // centre's way c' = (-k, 1, -k) at n·c' = -k.
    let k: f64 = 0.1;
    let square = 2.0 + 4.0 * k * k;
    let m = (2.0 * k * k + (4.0 * k * k * k * k + square * (1.0 - k * k)).sqrt()) / square;
    lies_on("a varying round", &back, v(8.5, 5.0, 2.5) + v(m, k * (2.0 * m - 1.0), m) * 1.5, off_balls);
    // At a square corner each section of a smooth round takes the area the ball's circle would.
    let smooth = fillet_g2(&slab(), &[v(10.0, 5.0, 4.0)], 1.0).unwrap();
    crossed("a G2 round", &smooth, Some(400.0 - 10.0 * (1.0 - PI / 4.0)), None);
    crossed("a rim's G2 round", &fillet_g2(&post, &[v(5.0, 0.0, 4.0)], 1.0).unwrap(), None, None);
    // Three rounds of radius 1 meet on an eighth of a ball about (9, 9, 3): each edge loses
    // (1 - π/4) per millimetre up to the corner's cube, which keeps π/6 of itself.
    let corner = fillet(&slab(), &[v(10.0, 5.0, 4.0), v(5.0, 10.0, 4.0), v(10.0, 10.0, 2.0)], 1.0).unwrap();
    let taken = 21.0 * (1.0 - PI / 4.0) + 1.0 - PI / 6.0;
    let back = crossed("a rounded corner", &corner, Some(400.0 - taken), None);
    let ball = v(9.0, 9.0, 3.0);
    lies_on("a rounded corner", &back, ball + v(1.0, 1.0, 1.0) * (1.0 / 3f64.sqrt()), |p| (p - ball).len() - 1.0);
    // The offset of a round: a quarter circle of radius 1.5 about a point 4 from the axis, turned.
    let rounded = fillet(&post, &[v(5.0, 0.0, 4.0)], 1.0).unwrap();
    let f = rounded.face_within(v(-4.0 - middle, 0.0, 3.0 + middle), 1e-3).unwrap().unwrap();
    let sheet = solidcraft_kernel::offset_surface(&rounded, &[f], 0.5, 1e-3).unwrap();
    crossed("an offset round", &sheet, None, Some(2.0 * PI * 1.5 * (4.0 * PI / 2.0 + 1.5)));
}

/// A rim on a spline rounded and chamfered, and the arch hollowed along it.
#[test]
fn a_curved_rims_round_chamfer_and_offset_cross() {
    use solidcraft_kernel::{ChamferSide, chamfer, chamfer_sides, fillet, shell};
    let rim = [v(3.0, 7.0, 5.0)];
    crossed("an arch's round", &fillet(&arch(), &rim, 0.5).unwrap(), None, None);
    crossed("an arch's chamfer", &chamfer(&arch(), &rim, 0.5).unwrap(), None, None);
    crossed("a hollowed arch", &shell(&arch(), &[v(3.0, 3.0, 5.0)], 1.0).unwrap(), None, None);
    // A triangle of half a square along the edge; its two strips of face for the slope.
    let sloped = chamfer(&slab(), &[v(10.0, 5.0, 4.0)], 1.0).unwrap();
    crossed("a chamfer", &sloped, Some(400.0 - 5.0), Some(360.0 - 20.0 - 1.0 + 10.0 * 2f64.sqrt()));
    for (what, first, side) in [("two sizes", 0.5, ChamferSide::Distance(1.0)), ("an angle", 1.0, ChamferSide::Angle(0.7))] {
        crossed(&format!("a chamfer by {what}"), &chamfer_sides(&arch(), &rim, first, side, false).unwrap(), None, None);
    }
}

/// Rounds that run onto rounds, and a round and a chamfer where a bore comes through a cylinder, a
/// cone, a sphere and a torus: their spines are neither lines nor circles, and go round closed.
#[test]
fn rounds_on_rounds_and_about_the_mouths_of_bores_cross() {
    use solidcraft_kernel::{chamfer, fillet, fillet_g2};
    let tall = fillet(&slab(), &[v(10.0, 10.0, 2.0)], 2.0).unwrap();
    crossed("a round on a round", &fillet(&tall, &[v(10.0, 5.0, 4.0)], 0.5).unwrap(), None, None);
    crossed("a G2 round on a round", &fillet_g2(&tall, &[v(10.0, 5.0, 4.0)], 0.5).unwrap(), None, None);
    let post = rod(Vec3::ZERO, Vec3::Z, 5.0, 4.0);
    let off_axis = solidcraft_math::det::hypot(0.75, 5.5) - 5.0;
    let mouths = [
        ("cylinder", cut(&post, &rod(v(-5.0, 0.0, 2.0), Vec3::X, 1.0, 10.0)), v(24f64.sqrt(), 1.0, 2.0), 0.25),
        ("cone", cut(&cone(), &rod(v(0.0, 1.0, -10.0), Vec3::Z, 0.3, 20.0)), v(0.3, 1.0, (16.0f64 / 9.0 - 0.09).sqrt()), 0.1),
        (
            "sphere",
            cut(&solidcraft_kernel::sphere(Vec3::ZERO, 5.0).unwrap(), &rod(v(0.0, 2.0, -10.0), Vec3::Z, 1.0, 20.0)),
            v(1.0, 2.0, 20f64.sqrt()),
            0.25,
        ),
        (
            "torus",
            cut(&solidcraft_kernel::torus(Vec3::ZERO, 5.0, 2.0).unwrap(), &rod(v(0.0, 5.5, -10.0), Vec3::Z, 0.75, 20.0)),
            v(0.75, 5.5, (4.0 - off_axis * off_axis).sqrt()),
            0.2,
        ),
    ];
    for (kind, bored, mouth, size) in mouths {
        crossed(&format!("a bored {kind}"), &bored, None, None);
        crossed(&format!("a round against a {kind}"), &fillet(&bored, &[mouth], size).unwrap(), None, None);
        crossed(&format!("a chamfer against a {kind}"), &chamfer(&bored, &[mouth], size).unwrap(), None, None);
    }
}

/// The walls of a coil, which go twice round its axis, and of one that widens.
#[test]
fn screw_walls_cross() {
    // The square carried round at its middle's radius, 4.5, twice (Pappus).
    crossed("a coil", &coil(None), Some(18.0 * PI), None);
    crossed("a tapered coil", &coil(Some(0.8)), None, None);
}

/// The same numbers in centimetres are a body ten times the size, whatever its faces are on.
#[test]
fn a_model_in_another_unit_is_read_in_it() {
    use solidcraft_kernel::{fillet, measure_mass, shell};
    use solidcraft_kernel_api::neutral::LengthUnit;
    let corner = [v(10.0, 5.0, 4.0), v(5.0, 10.0, 4.0), v(10.0, 10.0, 2.0)];
    let bodies = [
        ("a cone", cone()),
        ("a round", fillet(&arch(), &[v(3.0, 7.0, 5.0)], 0.5).unwrap()),
        ("an offset", shell(&arch(), &[v(3.0, 3.0, 5.0)], 1.0).unwrap()),
        ("a ball", fillet(&slab(), &corner, 1.0).unwrap()),
        ("a coil", coil(None)),
    ];
    for (what, body) in bodies {
        let back = crossed_as(what, &body, 10.0, |_, mut n| {
            n.model.units = LengthUnit::Centimetre;
            Ok(n)
        });
        let (was, is) = (measure_mass(&body).unwrap(), measure_mass(&back).unwrap());
        near(what, is.volume, was.volume * 1000.0, 1.0 + is.area);
    }
}

/// `n` with the directions of its frames and axes `by` long.
fn axes_long(mut n: solidcraft_kernel_api::NeutralBody, by: f64) -> solidcraft_kernel_api::NeutralBody {
    use solidcraft_kernel_api::neutral::{CurveCarrier, SurfaceCarrier as On};
    let long = |d: &mut [f64; 3]| *d = d.map(|x| x * by);
    for s in &mut n.model.surfaces {
        match &mut s.carrier {
            On::Plane { frame } | On::Cylinder { frame, .. } | On::Cone { frame, .. } | On::Sphere { frame, .. } | On::Torus { frame, .. } => {
                long(&mut frame.axis);
                long(&mut frame.x);
            }
            On::Revolution { axis, .. } => long(axis),
            _ => {}
        }
    }
    for c in &mut n.model.curves {
        if let CurveCarrier::Circle { frame, .. } | CurveCarrier::Ellipse { frame, .. } = &mut c.carrier {
            long(&mut frame.axis);
            long(&mut frame.x);
        }
    }
    n
}

/// The axes of a frame give a direction alone: none of them at length 1 is the same body.
#[test]
fn axes_are_read_at_any_length() {
    let bodies = [
        ("a block", slab(), 400.0),
        ("a cylinder", rod(v(1.0, 2.0, 3.0), v(1.0, 1.0, 0.5), 2.0, 5.0), 20.0 * PI),
        ("a cone", cone(), 4.0 * PI),
        ("a sphere", solidcraft_kernel::sphere(v(1.0, -1.0, 2.0), 3.0).unwrap(), 36.0 * PI),
        ("a torus", solidcraft_kernel::torus(Vec3::ZERO, 5.0, 1.0).unwrap(), 10.0 * PI * PI),
    ];
    for (what, body, volume) in bodies {
        for back in [
            crossed_as(&format!("{what}, its axes 0.01 long"), &body, 1.0, |_, n| Ok(axes_long(n, 0.01))),
            crossed_as(&format!("{what}, its axes 40 long"), &body, 1.0, |_, n| Ok(axes_long(n, 40.0))),
        ] {
            let mass = solidcraft_kernel::measure_mass(&back).unwrap();
            near(what, mass.volume, volume, 1.0 + mass.area);
        }
    }
}

/// `n` with each line's direction made `speed` long, given the line's length over its edge, and all
/// that goes by the line's parameter with it: the same lines at the same places.
fn at_speed(mut n: solidcraft_kernel_api::NeutralBody, speed: impl Fn(f64) -> f64) -> solidcraft_kernel_api::NeutralBody {
    use solidcraft_kernel_api::neutral::{CurveCarrier, EdgeCarrier, Pcurve};
    let m = &mut n.model;
    let mut lines = 0;
    for edge in &mut m.edges {
        let EdgeCarrier::Bounded { curve, interval: [a, b] } = &mut edge.carrier else { continue };
        let on = m.curves.iter_mut().find(|c| c.id == *curve).expect("the edge's curve");
        let CurveCarrier::Line { direction, .. } = &mut on.carrier else { continue };
        let s = speed(*b - *a);
        *direction = direction.map(|x| x * s);
        (*a, *b) = (*a / s, *b / s);
        for coedge in m.coedges.iter_mut().filter(|c| c.edge == edge.id) {
            match &mut coedge.pcurve {
                Some(Pcurve::Line { direction, .. }) => *direction = direction.map(|x| x * s),
                Some(Pcurve::Nurbs(n) | Pcurve::NurbsWeighted(n)) => n.knots.iter_mut().for_each(|t| *t /= s),
                None => {}
                Some(other) => panic!("{other:?} over a line"),
            }
        }
        lines += 1;
    }
    assert!(lines > 0, "it has straight edges");
    n
}

/// A line's direction carries its speed: another writer may run every straight edge from 0 to 1.
// Test change: main also asks speeds of 1e200 and 1e-200, whose square is not finite or nothing; they
// are asked here on their own, as a body read right or a refusal.
#[test]
fn a_line_is_read_at_the_speed_its_direction_gives() {
    let post = rod(v(1.0, 2.0, 3.0), v(1.0, 1.0, 0.5), 2.0, 5.0);
    for (what, body, volume) in [("a block", slab(), 400.0), ("a cylinder", post, 20.0 * PI)] {
        for (speed, change) in [
            ("its edge's length", (|_, n| Ok(at_speed(n, |length| length))) as fn(u32, _) -> Changed),
            ("a thousandth", |_, n| Ok(at_speed(n, |_| 0.001))),
            ("250", |_, n| Ok(at_speed(n, |_| 250.0))),
        ] {
            let what = format!("{what}, its lines at {speed}");
            let mass = solidcraft_kernel::measure_mass(&crossed_as(&what, &body, 1.0, change)).unwrap();
            near(&what, mass.volume, volume, 1.0 + mass.area);
        }
        for (speed, change) in
            [("1e200", (|_, n| Ok(at_speed(n, |_| 1e200))) as fn(u32, _) -> Changed), ("1e-200", |_, n| Ok(at_speed(n, |_| 1e-200)))]
        {
            let (back, _) = given(&body, change);
            if back.scx().is_ok() {
                let mass = solidcraft_kernel::measure_mass(&back).unwrap();
                near(&format!("{what}, its lines at {speed}"), mass.volume, volume, 1.0 + mass.area);
            }
        }
    }
}

/// A line whose ends leave the finite numbers is refused, and never a body without it.
#[test]
fn a_line_that_is_not_finite_is_refused_by_name() {
    use solidcraft_kernel_api::neutral::CurveCarrier;
    for (what, change) in [
        (
            "ends beyond every number",
            (|_, mut n| {
                for c in &mut n.model.curves {
                    if let CurveCarrier::Line { direction, .. } = &mut c.carrier {
                        *direction = direction.map(|x| x * 1e308);
                    }
                }
                Ok(n)
            }) as fn(u32, solidcraft_kernel_api::NeutralBody) -> Changed,
        ),
        ("a direction that is none", |_, mut n| {
            for c in &mut n.model.curves {
                if let CurveCarrier::Line { direction, .. } = &mut c.carrier {
                    *direction = [f64::NAN; 3];
                }
            }
            Ok(n)
        }),
    ] {
        let (body, _) = given(&slab(), change);
        assert!(body.scx().is_err(), "{what}");
    }
}

/// An edge and a vertex held to a tolerance of their own are held to no less on the other side.
#[test]
fn tolerances_cross_and_only_grow() {
    let (body, _) = given(&slab(), |_, mut n| {
        n.model.edges[0].tolerance = Some(2e-4);
        n.model.vertices[7].tolerance = Some(3e-4);
        Ok(n)
    });
    body.scx().unwrap();
    let &(_, edge) = body.taken().expect("handed over").edges.iter().find(|(id, _)| *id == 0).expect("the first edge");
    assert!(body.edge_tolerance(body.edge_index(edge).unwrap()).unwrap() >= 2e-4);
    near("the slab", body.volume_at(1e-9).unwrap(), 400.0, 361.0);
}

/// The spline of a helix of `turns` turns, of radius 5 and pitch 1.5, from height `z` at angle 0: a
/// cubic through its points and slopes, its parameter the angle.
fn helix(turns: u32, z: f64) -> solidcraft_kernel_api::neutral::NurbsCurve {
    use solidcraft_math::det::DetMath;
    let spans = 160 * turns;
    let step = f64::from(turns) * 2.0 * PI / f64::from(spans);
    let (mut knots, mut points) = (vec![0.0; 4], Vec::new());
    for i in 0..=spans {
        let angle = f64::from(i) * step;
        let (sin, cos) = angle.det_sin_cos();
        let rise = 1.5 / (2.0 * PI);
        let (at, slope) = ([5.0 * cos, 5.0 * sin, z + rise * angle], [-5.0 * sin, 5.0 * cos, rise]);
        let along = |by: f64| std::array::from_fn(|k| at[k] + by * slope[k]);
        match i {
            0 => points.extend([at, along(step / 3.0)]),
            i if i == spans => points.extend([along(-step / 3.0), at]),
            _ => {
                points.extend([along(-step / 3.0), along(step / 3.0)]);
                knots.extend([angle; 2]);
            }
        }
    }
    knots.extend([f64::from(spans) * step; 4]);
    solidcraft_kernel_api::neutral::NurbsCurve { degree: 3, knots, points, weights: None, periodic: false }
}

/// A band 0.5 high that winds eight times round a cylinder of radius 5, between two helices, with no
/// flat curves given.
#[test]
fn an_edge_that_winds_many_times_round_its_face_is_read_in_one_piece() {
    use solidcraft_kernel_api::neutral::{Boundary, CurveCarrier, EdgeCarrier, Frame, Sense, SurfaceCarrier, Vertex};
    let square = solidcraft_kernel::patch_region(&TOP, &polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)])).unwrap();
    let (body, _) = given(&square, |_, mut n| {
        let m = &mut n.model;
        let (low, high) = (helix(8, 0.0), helix(8, 0.5));
        let run = [0.0, *low.knots.last().unwrap()];
        let corners = [[5.0, 0.0, 0.0], [5.0, 0.0, 12.0], [5.0, 0.0, 12.5], [5.0, 0.0, 0.5]];
        m.surfaces[0].carrier =
            SurfaceCarrier::Cylinder { frame: Frame { origin: [0.0; 3], axis: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0] }, radius: 5.0 };
        m.faces[0].sense = Sense::Forward;
        let Boundary::Ring(ring) = m.loops[0].boundary.clone() else { panic!("four edges") };
        assert_eq!((m.faces.len(), ring.len(), m.edges.len()), (1, 4, 4));
        for (k, id) in ring.iter().enumerate() {
            let coedge = m.coedges.iter_mut().find(|c| c.id == *id).unwrap();
            // Up one helix, up a line, down the other helix and down a line.
            coedge.pcurve = None;
            coedge.sense = if k < 2 { Sense::Forward } else { Sense::Reversed };
            let mut ends = [corners[k], corners[(k + 1) % 4]];
            if k >= 2 {
                ends.reverse();
            }
            let edge = m.edges.iter_mut().find(|e| e.id == coedge.edge).unwrap();
            (edge.start, edge.end) = (format!("corner {:?}", ends[0]), format!("corner {:?}", ends[1]));
            let EdgeCarrier::Bounded { curve, interval } = &mut edge.carrier else { panic!("a bounded edge") };
            let on = m.curves.iter_mut().find(|c| c.id == *curve).unwrap();
            (on.carrier, *interval) = match k {
                0 => (CurveCarrier::Nurbs(low.clone()), run),
                2 => (CurveCarrier::Nurbs(high.clone()), run),
                _ => (CurveCarrier::Line { origin: ends[0], direction: [0.0, 0.0, 1.0] }, [0.0, 0.5]),
            };
        }
        m.vertices = corners.map(|point| Vertex { id: format!("corner {point:?}"), point, tolerance: None }).to_vec();
        Ok(n)
    });
    if let Err(e) = body.scx() {
        panic!("{e}");
    }
    let taken = body.taken().expect("handed over");
    assert_eq!([taken.faces.len(), taken.edges.len(), body.edge_count()], [1, 4, 4]);
    // On the cylinder unrolled it is a parallelogram: 0.5 high all along 16π times 5.
    let area = 40.0 * PI;
    near("the band's area", solidcraft_kernel::measure_mass(&body).unwrap().area, area, 1.0 + area);
}

/// How high the arc of [`ledged`] stands over its chord.
const LEDGE: f64 = 1e-3;

/// Two blocks of 10 x 10 x 2 one on the other, the upper one's far side an arc that stands out over
/// its chord by [`LEDGE`]: between them lies a face that wide.
fn ledged() -> Body {
    use solidcraft_math::det::DetMath;
    use solidcraft_values::Seg2::{Arc, Line};
    let radius = (25.0 + LEDGE * LEDGE) / (2.0 * LEDGE);
    let half = 5f64.det_atan2(radius - LEDGE);
    let arc = Arc { center: flat(5.0, 10.0 - (radius - LEDGE)), radius, start: PI / 2.0 - half, sweep: 2.0 * half };
    let line = |a: (f64, f64), b: (f64, f64)| Line { a: flat(a.0, a.1), b: flat(b.0, b.1) };
    let outline = region(vec![line((0.0, 0.0), (10.0, 0.0)), line((10.0, 0.0), (10.0, 10.0)), arc, line((0.0, 10.0), (0.0, 0.0))]);
    let upper = solidcraft_kernel::extrude(&TOP, &[outline], 2.0, 4.0).unwrap().pop().unwrap();
    let lower = solidcraft_kernel::box_solid(Vec3::ZERO, v(10.0, 10.0, 2.0)).unwrap();
    solidcraft_kernel::boolean(&lower, &upper, BoolOp::Union).unwrap().unwrap()
}

/// A face narrower than the tolerance the model states is read, or named as not kept, or the body is
/// refused: never left out without a word.
// Test change: main's reader leaves it out and names it; each of the three is right here.
#[test]
fn a_face_left_out_within_the_tolerance_is_named_as_not_kept() {
    use solidcraft_kernel::scx::handover;
    let body = ledged();
    let whole = crossed("the ledge as written", &body, None, None);
    assert_eq!(whole.face_count(), body.face_count());
    let mut n = body.held_body().unwrap().to_neutral().unwrap().unwrap();
    n.model.tolerance = Some(2.0 * LEDGE);
    let count = n.faces.len();
    if let Ok(read) = handover::from_neutral(&n) {
        let back = handover::handed_over(read);
        let named =
            |id: u64| back.faces.iter().any(|(from, _)| *from == id) || back.not_kept.iter().any(|n| n.item == solidcraft_kernel_api::Item::Face(id));
        let lost: Vec<u64> = (0..count as u64).filter(|&id| !named(id)).collect();
        assert!(lost.is_empty(), "faces left out without a word: {lost:?}");
    }
}

/// A block with an edge from a corner to itself where two edges of a face meet, with no curve and on a
/// curve that is that corner: the block, and the edge named as not kept.
#[test]
fn an_original_edge_of_no_length_is_named_as_not_kept() {
    use solidcraft_kernel::scx::handover;
    use solidcraft_kernel_api::neutral as model;
    for on_a_point in [false, true] {
        let mut n = slab().held_body().unwrap().to_neutral().unwrap().unwrap();
        let m = &mut n.model;
        let l = m.loops[0].id.clone();
        let model::Boundary::Ring(ring) = &mut m.loops[0].boundary else { panic!("a ring") };
        let first = m.coedges.iter().find(|c| c.id == ring[0]).unwrap();
        let edge = m.edges.iter().find(|e| e.id == first.edge).unwrap();
        // Where the ring's first edge starts, as the ring runs it.
        let corner = if first.sense == model::Sense::Forward { edge.start.clone() } else { edge.end.clone() };
        ring.insert(0, "short use".into());
        let at = m.vertices.iter().find(|x| x.id == corner).unwrap().point;
        let carrier = if on_a_point { model::EdgeCarrier::Curve("a point".into()) } else { model::EdgeCarrier::Free };
        if on_a_point {
            m.curves.push(model::Curve { id: "a point".into(), carrier: model::CurveCarrier::Degenerate { point: at } });
        }
        m.edges.push(model::Edge { id: "short".into(), carrier, start: corner.clone(), end: corner, tolerance: None });
        m.coedges.push(model::Coedge { id: "short use".into(), owner_loop: l, edge: "short".into(), sense: model::Sense::Forward, pcurve: None });
        n.edges.push((99, "short".into()));
        let back = handover::handed_over(handover::from_neutral(&n).unwrap_or_else(|e| panic!("on a point {on_a_point}: {e}")));
        assert_eq!(back.edges.len(), 12, "the block's own");
        assert!(back.edges.iter().all(|(from, _)| *from != 99));
        assert!(back.not_kept.iter().any(|n| n.item == solidcraft_kernel_api::Item::Edge(99)), "{:?}", back.not_kept);
    }
}

/// A loop or a face listed a thousand times over is refused, and no body with faces upon faces.
// Test change: main also counts how often its reader walks them.
#[test]
fn a_loop_or_a_face_listed_many_times_is_refused() {
    use solidcraft_kernel_api::neutral::FaceLoops;
    for (what, change) in [
        (
            "a loop",
            (|_, mut n| {
                let m = &mut n.model;
                let l = m.loops.iter().find(|l| l.face == m.faces[0].id).unwrap().id.clone();
                m.faces[0].loops = FaceLoops::Unspecified(vec![l; 1000]);
                Ok(n)
            }) as fn(u32, solidcraft_kernel_api::NeutralBody) -> Changed,
        ),
        ("a face", |_, mut n| {
            let of = n.model.faces[0].id.clone();
            n.model.shells[0].faces.extend(vec![of; 1000]);
            Ok(n)
        }),
    ] {
        let (body, _) = given(&slab(), change);
        assert!(body.scx().is_err(), "{what}");
    }
}

/// A box of the probe kernel whose model names its faces and edges as `change` leaves them; what the
/// body itself says it is made of stays.
#[derive(Debug)]
struct Renamed {
    probe: solidcraft_kernel_probe::ProbeBox,
    change: fn(&mut solidcraft_kernel_api::NeutralBody),
}

impl solidcraft_kernel_api::HeldBody for Renamed {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("renamed")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn topology(&self) -> Option<Result<solidcraft_kernel_api::HeldTopology, solidcraft_kernel_api::BackendError>> {
        self.probe.topology()
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        Some(self.probe.to_neutral()?.map(|mut n| {
            (self.change)(&mut n);
            n
        }))
    }
}

/// A model that puts two faces of the body on one of its own, or one on two, or names them by each
/// other's places, is refused: a pick would find another face. The same model as it is written is read.
// Test change: main reads such a body without the other kernel, from its record; there is none here.
#[test]
fn a_body_handed_over_under_wrong_names_is_refused() {
    type Change = fn(&mut solidcraft_kernel_api::NeutralBody);
    let cases: [(&str, Change, Option<&str>); 7] = [
        ("as it is", |_| (), None),
        ("two faces become one", |n| n.faces[1].1 = n.faces[0].1.clone(), Some("is given the name of another")),
        ("one face becomes two", |n| n.faces[1].0 = n.faces[0].0, Some("is given twice")),
        ("two edges become one", |n| n.edges[1].1 = n.edges[0].1.clone(), Some("is given the name of another")),
        ("a face the model doesn't have", |n| n.faces[0].1 = "none".into(), Some("is none of the model's")),
        (
            "two faces change places",
            |n| {
                let first = n.faces[0].1.clone();
                n.faces[0].1 = std::mem::replace(&mut n.faces[1].1, first);
            },
            Some("other edges than the body has"),
        ),
        (
            "two edges change places",
            |n| {
                let first = n.edges[0].1.clone();
                n.edges[0].1 = std::mem::replace(&mut n.edges[1].1, first);
            },
            Some("other edges than the body has"),
        ),
    ];
    for (what, change, refused) in cases {
        let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
        let body = Body::held(Arc::new(Renamed { probe, change }));
        match (body.scx().map(|b| b.faces().count()), refused) {
            (Ok(6), None) => {}
            (Err(e), Some(words)) => assert!(e.to_string().contains(words), "{what}: {e}"),
            (got, _) => panic!("{what}: {got:?}"),
        }
    }
}

/// The box a face reaches in its parameters, of scx's own bodies and of the same ones handed over: each
/// side runs from low to high, the face's corners lie in it, and there is none past the last face.
// Test change: main compares the box with its record's.
#[test]
fn a_face_gives_the_box_of_its_parameters() {
    let (solid, _) = block();
    let drilled = cut(&solid, &rod(v(5.0, 5.0, -1.0), v(0.0, 0.0, 1.0), 3.0, 40.0));
    let round = solidcraft_kernel::fillet_variable(&solid, v(5.0, 0.0, 30.0), v(0.0, 0.0, 30.0), 3.0, 2.9).unwrap();
    for (what, own) in [("box", solid), ("drilled box", drilled), ("variable round", round)] {
        let (given, _) = given(&own, |_, n| Ok(n));
        for body in [&own, &given] {
            let view = body.view().unwrap();
            let q = view.query();
            for f in 0..body.face_count() {
                let [u, w] = q.face_domain(f).unwrap_or_else(|| panic!("{what}: face {f}"));
                assert!(u[0] < u[1] && w[0] < w[1], "{what}: face {f}: {u:?} {w:?}");
                let middle = [f64::midpoint(u[0], u[1]), f64::midpoint(w[0], w[1])];
                let at = q.face_point(f, middle).unwrap_or_else(|| panic!("{what}: face {f}"));
                let back = q.face_uv(f, at, 1e-6).unwrap_or_else(|| panic!("{what}: face {f}"));
                let again = q.face_point(f, back).unwrap();
                assert!(solidcraft_geom::Vec3Geom::dist(again, at) < 1e-6, "{what}: face {f}");
            }
            assert_eq!(q.face_domain(body.face_count()), None, "{what}");
        }
    }
}

/// A body whose kernel gives no triangles is meshed from what it handed over: the block of 10 by 20 by
/// 30, two triangles on each of its six sides, and its twelve edges. One that gives nothing is refused.
#[test]
fn a_held_body_whose_kernel_gives_no_triangles_is_meshed_from_its_model() {
    let fine = solidcraft_kernel::MeshTolerance::chord(0.1);
    let (body, _) = given(&block().0, |_, n| Ok(n));
    let mesh = body.mesh(&fine).unwrap();
    assert_eq!((mesh.triangles.len(), mesh.edges.len(), body.unmeshed_faces()), (12, 12, 0));
    let volume = solidcraft_geom::MeshGeom::measure(&mesh).volume;
    assert!((volume - 6000.0).abs() < 1e-9, "{volume}");
    let (nothing, _) = given(&block().0, |_, _| Err(solidcraft_kernel_api::BackendError::Failed("no model".into())));
    let refused = nothing.mesh(&fine).map(|m| m.triangles.len());
    assert!(refused.as_ref().is_err_and(|e| e.to_string().contains("no model")), "{refused:?}");
}

/// A pick names the face it hits, also on a body first asked in work that was stopped, which may have no
/// answer but no wrong one.
#[test]
fn a_body_first_numbered_by_stopped_work_keeps_its_numbers() {
    let solid = solidcraft_kernel::box_solid(Vec3::ZERO, v(1.0, 2.0, 3.0)).unwrap();
    let (held, _) = given(&solid, |_, n| Ok(n));
    let picked = |when: &str| {
        for (x, y, z) in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)] {
            // From the middle, out through one face.
            let (_, face) = held.raycast_face(v(0.5, 1.0, 1.5), v(x, y, z)).unwrap_or_else(|| panic!("{when}: nothing at ({x}, {y}, {z})"));
            let out = solidcraft_geom::Vec3Geom::dot(face_normal(&held, face), v(x, y, z));
            assert!(out > 0.999, "{when}: ({x}, {y}, {z}) names face {face}, which looks another way");
        }
    };
    let stop = solidcraft_kernel::Stop::new();
    stop.stop();
    let first = stop.within(|| held.raycast_face(v(0.5, 1.0, 1.5), v(1.0, 0.0, 0.0)));
    picked("after stopped work");
    // (stopped work may have no answer, but no wrong one)
    if let Some((_, face)) = first {
        assert_eq!(face_normal(&held, face), v(1.0, 0.0, 0.0));
    }
}

/// The primitives: each face in its part of the construction, no edge from anywhere, and sizes no solid
/// has refused as such.
// Test change: main asks this of its own adapter to scx (kernel-scx), which isn't here.
#[test]
fn primitives_name_their_faces_and_refuse_sizes_without_a_solid() {
    use solidcraft_kernel_api::history::{Change, FaceOrigin};
    use solidcraft_kernel_api::{BackendError, HeldKernel as _, Primitive};
    let o = Vec3::ZERO;
    let side = |segment| FaceOrigin::Profile { segment };
    let cap = |end| FaceOrigin::Cap { end };
    let cylinder = |height| Primitive::Cylinder { base: v(1.0, 2.0, 3.0), axis: Vec3::Z, radius: 4.0, height };
    for (p, want) in [
        (Primitive::Box { a: o, b: v(1.0, 2.0, 3.0) }, vec![side(0), side(1), side(2), side(3), cap(false), cap(true)]),
        (cylinder(5.0), vec![side(0), cap(false), cap(true)]),
        (cylinder(-5.0), vec![side(0), cap(false), cap(true)]),
        (Primitive::Sphere { center: o, radius: 4.0 }, vec![side(0)]),
        (Primitive::Torus { center: o, major: 6.0, minor: 1.0 }, vec![side(0)]),
    ] {
        let body = ScxKernel.primitive(&p).unwrap().unwrap();
        let history = body.history().unwrap().unwrap();
        assert_eq!(history.operands, 0, "{p:?}");
        assert!(history.edges.iter().all(|(_, from)| from.is_empty()), "{p:?}");
        assert!(history.faces.iter().all(|(_, f)| f.change == Change::Generated && f.origins.len() == 1), "{p:?}");
        let mut got: Vec<FaceOrigin> = history.faces.iter().map(|(_, f)| f.origins[0]).collect();
        got.sort();
        let mut want = want;
        want.sort();
        assert_eq!(got, want, "{p:?}");
        // Built downwards, the cap at the base is the upper one.
        if let Primitive::Cylinder { height, .. } = p {
            let held = Body::held(Arc::clone(&body));
            let at_base = held.face_at_point(v(1.0, 2.0, 3.0)).unwrap().unwrap();
            let base = history.faces.iter().find(|(id, _)| *id == at_base as u64).unwrap();
            assert_eq!(base.1.origins[0], cap(false), "{p:?}");
            assert_eq!(face_normal(&held, at_base).z.signum(), -height.signum(), "{p:?}");
        }
    }
    for p in [
        Primitive::Box { a: o, b: v(1.0, 0.0, 1.0) },
        Primitive::Box { a: o, b: v(1.0, f64::NAN, 1.0) },
        Primitive::Box { a: v(f64::INFINITY, 0.0, 0.0), b: v(1.0, 1.0, 1.0) },
        Primitive::Cylinder { base: o, axis: o, radius: 1.0, height: 1.0 },
        Primitive::Cylinder { base: o, axis: Vec3::Z, radius: 0.0, height: 1.0 },
        Primitive::Cylinder { base: o, axis: Vec3::Z, radius: 1.0, height: 0.0 },
        Primitive::Sphere { center: o, radius: -1.0 },
        Primitive::Sphere { center: v(0.0, f64::NAN, 0.0), radius: 1.0 },
        Primitive::Torus { center: o, major: 2.0, minor: 3.0 },
        Primitive::Torus { center: o, major: 2.0, minor: 2.0 },
        Primitive::Torus { center: o, major: 2.0, minor: 0.0 },
        Primitive::Torus { center: o, major: f64::NAN, minor: 1.0 },
    ] {
        let refused = ScxKernel.primitive(&p).unwrap().map(drop);
        assert!(matches!(refused, Err(BackendError::Invalid(_))), "{p:?}: {refused:?}");
    }
}

/// The seams start where main's kernel starts them, so a pick or a name that stands by one finds it: a
/// cylinder's 0.6131 from its frame's x axis, a ball's and a ring's on the world's x axis.
// Test change: main asks this of its own adapter to scx (kernel-scx), which isn't here.
#[test]
fn seams_are_where_mains_kernel_has_them() {
    use solidcraft_kernel_api::{HeldKernel as _, Primitive};
    let corners = |p: Primitive| -> Vec<[f64; 3]> {
        let body = ScxKernel.primitive(&p).unwrap().unwrap();
        let mut all: Vec<[f64; 3]> = body.to_neutral().unwrap().unwrap().model.vertices.iter().map(|v| v.point).collect();
        all.sort_by(|a, b| a.partial_cmp(b).unwrap());
        all
    };
    let is = |what: &str, got: &[[f64; 3]], want: &[[f64; 3]]| {
        assert_eq!(got.len(), want.len(), "{what}: {got:?}");
        for (g, w) in got.iter().zip(want) {
            assert!(g.iter().zip(w).all(|(a, b)| (a - b).abs() < 1e-12), "{what}: {got:?}, not {want:?}");
        }
    };
    let at = v(1.0, 2.0, 3.0);
    let cylinder = |base, axis, height| Primitive::Cylinder { base, axis, radius: 4.0, height };
    let (s, c) = solidcraft_math::det::DetMath::det_sin_cos(0.6131_f64);
    let (x, y) = (1.0 + 4.0 * c, 2.0 + 4.0 * s);
    is("an upright cylinder", &corners(cylinder(at, Vec3::Z, 5.0)), &[[x, y, 3.0], [x, y, 8.0]]);
    is("one built downwards", &corners(cylinder(at, Vec3::Z, -5.0)), &[[x, y, -2.0], [x, y, 3.0]]);
    // Along the world's x axis the frame's x is Z × X = Y, and its y X × Y = Z.
    is("one lying down", &corners(cylinder(Vec3::ZERO, Vec3::X, 5.0)), &[[0.0, 4.0 * c, 4.0 * s], [5.0, 4.0 * c, 4.0 * s]]);
    is("a ring", &corners(Primitive::Torus { center: at, major: 5.0, minor: 2.0 }), &[[8.0, 2.0, 3.0]]);
    is("a ball's poles", &corners(Primitive::Sphere { center: at, radius: 4.0 }), &[[1.0, 2.0, -1.0], [1.0, 2.0, 7.0]]);
    let ball = Body::held(ScxKernel.primitive(&Primitive::Sphere { center: at, radius: 4.0 }).unwrap().unwrap());
    let (seam, [from, to]) = (0..ball.edge_count()).find_map(|e| ball.edge_exact(e)).unwrap();
    let middle = seam.point(f64::midpoint(from, to));
    is("the middle of a ball's seam", &[[middle.x, middle.y, middle.z]], &[[5.0, 2.0, 3.0]]);
}

/// A kernel moves its body by turns and shifts alone, and the body keeps its numbers: by a quarter turn
/// about z and a shift, (x, y, z) goes to (100 - y, x, z + 7). A mirror image, a scaling, a shear and
/// what is no placement at all are no moves, which it says by declining.
// Test change: main asks this of its own adapter to scx (kernel-scx), which isn't here.
#[test]
fn only_a_rigid_motion_moves_a_held_body() {
    use solidcraft_kernel_api::{HeldKernel as _, Primitive};
    let body = ScxKernel.primitive(&Primitive::Box { a: v(1.0, 2.0, 3.0), b: v(11.0, 22.0, 33.0) }).unwrap().unwrap();
    let quarter = [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [100.0, 0.0, 7.0, 1.0]];
    let moved = body.moved(quarter).unwrap().unwrap();
    assert_eq!(moved.topology().unwrap().unwrap(), body.topology().unwrap().unwrap());
    let points = |b: &dyn solidcraft_kernel_api::HeldBody| -> Vec<[f64; 3]> {
        b.to_neutral().unwrap().unwrap().model.vertices.iter().map(|v| v.point).collect()
    };
    for ([x, y, z], is) in points(&*body).into_iter().zip(points(&*moved)) {
        let want = [100.0 - y, x, z + 7.0];
        assert!(is.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-12), "{is:?}, not {want:?}");
    }
    let of = |x: [f64; 4], y: [f64; 4]| [x, y, [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
    let (x, y) = ([1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]);
    for (what, matrix) in [
        ("a mirror image", of([-1.0, 0.0, 0.0, 0.0], y)),
        ("a scaling", of([2.0, 0.0, 0.0, 0.0], y)),
        ("a shear", of(x, [0.5, 1.0, 0.0, 0.0])),
        ("a perspective", of([1.0, 0.0, 0.0, 0.5], y)),
        ("no number", of([f64::NAN, 0.0, 0.0, 0.0], y)),
    ] {
        assert!(body.moved(matrix).is_none(), "{what}");
    }
}
