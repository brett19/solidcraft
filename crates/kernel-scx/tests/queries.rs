//! What a held scx body answers from its own form (`crates/kernel-scx/src/queries.rs`), each
//! answer compared with the router's answer from the same body's record (a solidcore body of
//! it). `cargo test -p solidcraft-kernel-scx --test queries -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::too_many_lines)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::{Body, BoolOp, MeshTolerance, held_kernel};
use solidcraft_kernel_api::Vec3;
use solidcraft_math::Vec3Geom;
use solidcraft_kernel_scx::{NAME, ScxKernel};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}

fn near3(a: Vec3, b: Vec3, tol: f64) -> bool {
    near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol)
}

/// Bodies scx holds, with their names and exact volumes.
fn bodies() -> Vec<(&'static str, Body, f64)> {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let ball = solidcraft_kernel::sphere(v(60.0, 40.0, 25.0), 10.0).unwrap();
        let cyl = solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 10.0, 20.0).unwrap();
        let tilted = solidcraft_kernel::cylinder(v(5.0, -3.0, 2.0), v(1.0, 1.0, 0.5), 4.0, 30.0).unwrap();
        let torus = solidcraft_kernel::torus(v(0.0, 0.0, 0.0), 20.0, 5.0).unwrap();
        let cut = solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap();
        let union = solidcraft_kernel::boolean(&block, &rod, BoolOp::Union).unwrap().unwrap();
        let corner = solidcraft_kernel::boolean(&block, &ball, BoolOp::Cut).unwrap().unwrap();
        let out = vec![
            ("box", block, 60.0 * 40.0 * 25.0),
            ("cylinder", cyl, PI * 100.0 * 20.0),
            ("tilted cylinder", tilted, PI * 16.0 * 30.0),
            ("sphere", ball, 4.0 / 3.0 * PI * 1000.0),
            ("torus", torus, 2.0 * PI * PI * 20.0 * 25.0),
            ("box minus rod", cut, 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0),
            ("box with rod", union, 60.0 * 40.0 * 25.0 + PI * 64.0 * 10.0),
            ("box minus a corner ball", corner, 60.0 * 40.0 * 25.0 - 4.0 / 3.0 * PI * 1000.0 / 8.0),
        ];
        for (name, b, _) in &out {
            assert!(on_scx(b), "{name}: scx holds it");
        }
        out
    })
}

/// The same body as solidcore holds it: its record.
fn record_body(b: &Body) -> Body {
    Body::from_record(b.record().clone()).unwrap()
}

/// How many times the record of a held body was read so far.
fn reads() -> u64 {
    solidcraft_kernel::record_reads().reads
}

#[test]
fn box_mass_and_bounds_come_from_scx_with_no_record() {
    for (name, b, volume) in bodies() {
        let before = reads();
        let m = solidcraft_kernel::measure_mass(&b).unwrap();
        let bounds = b.exact_bounds().unwrap();
        let sheet = b.is_surface();
        assert_eq!(reads(), before, "{name}: mass, bounds and sheetness read no record");
        assert!(!sheet, "{name}: a solid");
        assert_eq!(m.measured_by, NAME, "{name}: scx measured it");
        let r = record_body(&b);
        let rm = solidcraft_kernel::measure_mass(&r).unwrap();
        let rb = r.exact_bounds().unwrap();
        println!(
            "{name}: volume {:.9} (truth {volume:.9}, record {:.9}), area {:.6} (record {:.6}), box {:?} (record {:?})",
            m.volume, rm.volume, m.area, rm.area, bounds, rb
        );
        assert!(near(m.volume, volume, 1e-7), "{name}: volume {} vs {volume}", m.volume);
        assert!(near(m.area, rm.area, 1e-6), "{name}: area {} vs {}", m.area, rm.area);
        assert!(near3(m.centroid, rm.centroid, 1e-6), "{name}: centroid {:?} vs {:?}", m.centroid, rm.centroid);
        assert!(near3(bounds.min, rb.min, 1e-6) && near3(bounds.max, rb.max, 1e-6), "{name}: box {bounds:?} vs {rb:?}");
    }
}

#[test]
fn meshes_come_from_scx_and_hold_together() {
    for (name, b, volume) in bodies() {
        let t = MeshTolerance::chord(0.01);
        let before = reads();
        let m = b.mesh(&t).unwrap();
        let after_mesh = reads();
        let unmeshed = b.unmeshed_faces();
        eprintln!("READS {name}: mesh {} unmeshed {}", after_mesh - before, reads() - after_mesh);
        let given = b.held_body().unwrap().tessellate(t.chord, t.angle).is_some();
        if given {
            assert_eq!(reads(), before, "{name}: the mesh read no record");
        }
        let r = record_body(&b);
        let rm = r.mesh(&t).unwrap();
        // The signed volume of the triangles: outward, closed.
        let vol: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        // Normals out of the material: along each triangle's own turn.
        let against = m
            .triangles
            .iter()
            .filter(|t| {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                let n = (b - a).cross(c - a);
                t.iter().any(|&i| m.normals[i as usize].dot(n) < 0.0)
            })
            .count();
        let faces = |tri_face: &[u32]| {
            let mut f: Vec<u32> = tri_face.to_vec();
            f.sort_unstable();
            f.dedup();
            f
        };
        println!(
            "{name}: scx gives a mesh: {given}; {} triangles (record {}), volume {vol:.4} (truth {volume:.4}), {against} against their normals, edges {} (record {}), seams {} (record {})",
            m.triangles.len(),
            rm.triangles.len(),
            m.edges.len(),
            rm.edges.len(),
            m.seams.iter().filter(|s| **s).count(),
            rm.seams.iter().filter(|s| **s).count()
        );
        assert_eq!(unmeshed, 0, "{name}");
        assert!(near(vol, volume, 1e-2), "{name}: mesh volume {vol} vs {volume}");
        assert_eq!(against, 0, "{name}: normals out of the material");
        assert_eq!(faces(&m.tri_face), faces(&rm.tri_face), "{name}: every face meshed");
        assert_eq!(m.edges.len(), rm.edges.len(), "{name}: every edge");
        for (e, (p, q)) in m.edges.iter().zip(&rm.edges).enumerate() {
            assert!(!p.is_empty(), "{name}: edge {e} has a polyline");
            let (a, z) = (p[0], p[p.len() - 1]);
            let (ra, rz) = (q[0], q[q.len() - 1]);
            assert!(
                (near3(a, ra, 1e-6) && near3(z, rz, 1e-6)) || (near3(a, rz, 1e-6) && near3(z, ra, 1e-6)),
                "{name}: edge {e} ends {a:?} {z:?} vs record {ra:?} {rz:?}"
            );
            let mut fa = m.edge_faces[e].clone();
            let mut fb = rm.edge_faces[e].clone();
            fa.sort_unstable();
            fb.sort_unstable();
            assert_eq!(fa, fb, "{name}: edge {e}'s faces");
        }
        assert_eq!(m.seams, rm.seams, "{name}: seams");
    }
}

#[test]
fn rays_and_points_answer_as_the_record_does() {
    let mut taken = 0;
    for (name, b, _) in bodies() {
        let r = record_body(&b);
        let bb = r.exact_bounds().unwrap();
        let c = (bb.min + bb.max) * 0.5;
        let rays = [
            ([c.x, c.y, bb.max.z + 50.0], [0.0, 0.0, -1.0]),
            ([bb.min.x - 50.0, c.y + 0.37, c.z + 0.21], [1.0, 0.0, 0.0]),
            ([c.x + 1.3, bb.min.y - 50.0, c.z - 0.7], [0.0, 2.0, 0.0]),
            ([bb.min.x - 10.0, bb.min.y - 11.0, bb.min.z - 12.0], [1.0, 1.1, 1.2]),
        ];
        let before = reads();
        let held: Vec<_> = rays.iter().map(|(o, d)| b.face_hits_by_ray(*o, *d).unwrap()).collect();
        if b.held_body().unwrap().ray(rays[0].0, rays[0].1).is_some() {
            taken += 1;
            assert_eq!(reads(), before, "{name}: rays read no record");
        }
        for ((o, d), h) in rays.iter().zip(&held) {
            let want = r.face_hits_by_ray(*o, *d).unwrap();
            let show = |hits: &[solidcraft_kernel_api::FaceHit]| hits.iter().map(|h| (h.face, (h.distance * 1e6).round() / 1e6)).collect::<Vec<_>>();
            assert_eq!(h.len(), want.len(), "{name}: ray {o:?} {d:?}: {:?} vs record {:?}", show(h), show(&want));
            for (a, w) in h.iter().zip(&want) {
                assert!(near(a.distance, w.distance, 1e-7), "{name}: ray {o:?}: {:?} vs {:?}", show(h), show(&want));
            }
            let mut fa: Vec<_> = h.iter().map(|h| h.face).collect();
            let mut fw: Vec<_> = want.iter().map(|h| h.face).collect();
            fa.sort_unstable();
            fw.sort_unstable();
            assert_eq!(fa, fw, "{name}: ray {o:?} meets the same faces");
        }
        // Points on a grid through the box, and on faces.
        let n = 5;
        for i in 0..=n {
            for j in 0..=n {
                for k in 0..=n {
                    let f = |a: f64, b: f64, s: usize| a + (b - a) * (s as f64 + 0.123) / (n as f64);
                    let p = v(f(bb.min.x - 1.0, bb.max.x + 1.0, i), f(bb.min.y - 1.0, bb.max.y + 1.0, j), f(bb.min.z - 1.0, bb.max.z + 1.0, k));
                    assert_eq!(b.classify_point(p).unwrap(), r.classify_point(p).unwrap(), "{name}: {p:?}");
                }
            }
        }
        for h in held.iter().flatten() {
            let p = Vec3::from(h.point);
            assert_eq!(b.classify_point(p).unwrap(), r.classify_point(p).unwrap(), "{name}: on a face, {p:?}");
        }
    }
    assert!(taken > 0, "scx answers rays");
}

#[test]
fn faces_edges_and_vertices_answer_as_the_record_does() {
    for (name, b, _) in bodies() {
        let r = record_body(&b);
        let before = reads();
        for f in 0..r.face_count() {
            let (hs, rs) = (solidcraft_kernel::face_surface(&b, f), solidcraft_kernel::face_surface(&r, f));
            assert_eq!(six(&hs), six(&rs), "{name}: face {f}'s surface");
            let (hp, rp) = (b.planar_face(f), r.planar_face(f));
            assert_eq!(six(&hp), six(&rp), "{name}: face {f}'s plane");
            assert_eq!(b.face_sense(f), r.face_sense(f), "{name}: face {f}'s sense");
            let (he, re) = (b.face_exact(f).unwrap(), r.face_exact(f).unwrap());
            println!("{name}: face {f}: {:.4?}\n      record {:.4?}", he.surface, re.surface);
        }
        for e in 0..r.edge_count() {
            assert_eq!(b.edge_tolerance(e), r.edge_tolerance(e), "{name}: edge {e}'s tolerance");
            let (hc, rc) = (b.edge_curve(e).unwrap(), r.edge_curve(e).unwrap());
            let (hi, ri) = (hc.interval(), rc.interval());
            for s in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let p = hc.point(hi[0] + (hi[1] - hi[0]) * s).unwrap();
                let q = rc.point(ri[0] + (ri[1] - ri[0]) * s).unwrap();
                if s == 0.0 || s == 1.0 {
                    assert!(near3(p, q, 1e-7), "{name}: edge {e} at {s}: {p:?} vs {q:?}");
                }
                // A point of the held curve lies on the record's (its parameter may differ).
                let pts = r.edges(1e-4).unwrap()[e].points.clone();
                // Distance to the record edge's polyline, segment by segment (a line's has only its ends).
                let on = pts
                    .windows(2)
                    .map(|w| {
                        let (a, d) = (w[0], w[1] - w[0]);
                        let t = if d.dot(d) > 0.0 { ((p - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
                        (a + d * t - p).length()
                    })
                    .fold(f64::MAX, f64::min);
                assert!(on < 1e-2, "{name}: edge {e} at {s}: {p:?} off the record's edge by {on}");
            }
            let (ht, rt) = (hc.tangent((hi[0] + hi[1]) / 2.0).unwrap(), rc.tangent((ri[0] + ri[1]) / 2.0).unwrap());
            println!("{name}: edge {e}: {:?} / {:?}, tangents {ht:.4?} {rt:.4?}", hc.kind(), rc.kind());
            assert_eq!(six(&hc.kind()), six(&rc.kind()), "{name}: edge {e}'s kind");
        }
        for vx in 0..r.vertex_count() {
            assert!(near3(b.vertex_point(vx).unwrap(), r.vertex_point(vx).unwrap(), 1e-9), "{name}: vertex {vx}");
            assert_eq!(b.vertex_tolerance(vx), r.vertex_tolerance(vx), "{name}: vertex {vx}'s tolerance");
        }
        println!("{name}: {} record reads for its faces, edges and vertices", reads() - before);
    }
}

#[test]
fn bodies_are_checked_stored_restored_and_moved_on_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        for (name, b, volume) in bodies() {
            let before = reads();
            solidcraft_kernel::check_kept(&b).unwrap();
            let bytes = solidcraft_kernel::encode_native_body(&b).unwrap();
            println!("{name}: {} record reads to check and store, {} bytes", reads() - before, bytes.len());
            let back = solidcraft_kernel::decode_native_body(&bytes).unwrap();
            assert!(on_scx(&back), "{name}: restored on scx");
            assert_eq!((back.face_count(), back.edge_count()), (b.face_count(), b.edge_count()), "{name}");
            assert!(near(back.volume_at(1e-9).unwrap(), volume, 1e-7), "{name}: restored volume");
            assert_eq!(back.record(), b.record(), "{name}: the same record");
            // A rigid move: a turn about z and a shift.
            let (c, s) = (0.6_f64.cos(), 0.6_f64.sin());
            let m = [[c, s, 0.0, 0.0], [-s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [100.0, -20.0, 7.0, 1.0]];
            let moved = solidcraft_kernel::transform_matrix(&b, m).unwrap();
            let rmoved = solidcraft_kernel::transform_matrix(&record_body(&b), m).unwrap();
            println!("{name}: moved on scx: {}", on_scx(&moved));
            assert!(near(moved.volume_at(1e-9).unwrap(), volume, 1e-7), "{name}: moved volume");
            let (bb, rb) = (moved.exact_bounds().unwrap(), rmoved.exact_bounds().unwrap());
            assert!(near3(bb.min, rb.min, 1e-6) && near3(bb.max, rb.max, 1e-6), "{name}: moved box {bb:?} vs {rb:?}");
            assert_eq!(moved.face_count(), rmoved.face_count(), "{name}");
            for vx in 0..rmoved.vertex_count() {
                assert!(near3(moved.vertex_point(vx).unwrap(), rmoved.vertex_point(vx).unwrap(), 1e-8), "{name}: moved vertex {vx}");
            }
        }
    });
}

/// `x` to six places, a negative zero written as zero (scx and the record may round a zero
/// either way).
fn six(x: &impl std::fmt::Debug) -> String {
    format!("{x:.6?}").replace("-0.000000", "0.000000").replace("-0.0000", "0.0000")
}
