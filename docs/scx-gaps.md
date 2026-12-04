# scx: API and feature gaps found by the SolidCraft port

What SolidCraft needs from scx that scx has no API or feature for yet. **This list has no bugs
in it.** Defects and wrong results are held back until scx believes it has parity.

The evidence comes from the SolidCraft adapter (branch `scx-prototype`, brett19/solidcraft):
- every operation family ported onto scx;
- the kernel rig (1,044 cases).

Each `scx: ...` refusal the adapter logs names the gap it hit. "Rig" gives calls that fell back to
solidcore in the first full run (counted before the rerun with today's fixes). The per-family
detail is in `ports/<family>.md`.

## 1. Reading SolidCraft's records (`scx-import-sc`)

1. **`sweep` surfaces.** `record/geom.rs` has no `"sweep"` arm (~l.377). SolidCraft needs the
   screw-swept wall (profile, axis, pitch, radial law, stations, map) as a procedural surface, or
   at least its NURBS net as the face surface. *Rig: 64 adoptions in the prototype run (threads,
   coils); 2 still on modelled threads.*
2. **Blend supports' `plane` field.** `SupportRecord::read` (`record/blend.rs` ~l.445) accepts
   `form`, `kind` and `revolution` only. solidcore writes `plane` on NURBS supports as well. *7
   adoptions.*
3. **A sheet face used backward.** `build.rs` `sides()` refuses it (`BackwardSheetFace`), though
   both sides are one shell. *3.*

## 2. Profiles: `scx_planar` and `scx_make` (extrude, revolve)

4. **More `Segment` kinds.** SolidCraft needs:
   - Béziers of degree 4–9;
   - rational conics of weight ≥ 1 (parabola, hyperbola);
   - or a general NURBS segment.

   They are needed in `Region::new`, `extrude`, `revolve`, `screw`, `sweep` and `scx_taper`.
   *Rig: 6 text and conic profiles, 3 G2 blend curves.*
5. **One wall over a run of segments.** SolidCraft joins an ellipse's quarters or a spline's spans
   into one B-spline wall. `ExtrudeFaces`/`RevolveFaces` should also report which input segments
   each wall covers. *11.*
6. **Seam angle on `Segment::Circle`.** It is fixed at `centre + (r, 0)`. solidcore seams a circle
   at its start angle, so several circles with different starts cannot be matched.
7. **Revolve that keeps one wall per arc.** It always joins arcs of one circle (`arc_runs`). There
   should also be an option not to split a segment that touches the axis.
8. **Planar union that keeps each segment's source.** Overlapping regions, with ellipses and cubics
   (`scx_planar::boolean` PARTIAL, PF860). This is for `extrude_material`.
9. **`scx_taper::extrude`:**
   - a section height inside the span (`from ≠ 0`);
   - a straight foot before the slope;
   - tapered conics and splines.

## 3. Blends (`scx_blend`)

10. **Carried-face blend** (`CarriedFace`, PT204). This is the flat face carried on past a concave
    round or chamfer that runs off it. *5.*
11. **`Blended::removed`.** The asked edges that a larger overflowing round consumed whole, for
    `fillet_removing`.
12. **Overflow roll coverage.** `RollWhy` refuses Partway, Chain, Concave, NotPlane, NotLine,
    NotStrip, Crowded, NoCrossing and Blocked (BL16). The rig's basin, notch and rim fillets need
    these.
13. **A turn per edge.** One per edge or ask, in precedence groups (`blend_with_turns`). This is
    for re-blending earlier rounds at a mitre corner.
14. **Open set-back corners** (`Corners::Open`). Leave the hole and return its boundary in order,
    for G2 corners.
15. **Largest fit of a two-sided chamfer as a scale of both distances.** At present it is in
    `Size::scale` units.
16. **A first-face rule for ties in `edge_faces_along`.** For example, a vertical edge chamfered
    with `flip = false`.
17. **Blend tolerances in `BlendOptions`.** Tangency is fixed at 10°. This is low priority.

## 4. Sweeps and lofts (`scx_make`)

18. **Sweep walls beyond the plain and simple-law cases.** These all return `NeedsKind{ProceduralSweep}`:
    - Parallel or Direction orientation;
    - rails;
    - law sweeps with corners;
    - closed paths;
    - mitres next to an arc piece.

    *Rig: 5 + 3.*
19. **Cubic and ellipse profile segments** in plain sweep walls and in `screw`.
20. **A free-form path piece.** `Piece` has Line, Arc and Helix only; SolidCraft needs NURBS
    (PF921).
21. **Oblique profile.** One not square to the path at its start (`Refusal::Placement`).
22. **Expose the screw definition,** so the record can hold `Surface::Sweep` rather than a net.
23. **`loft_to_point` with multi-segment sections** (`ApexUndecided`). This covers every pyramid.
    *3.*
24. **Tangent-apex (dome) loft.**
25. **Loft sections with holes.** `loft::Section` is one loop.
26. **Which input segments each loft wall spans,** for every section (`LoftFaces.walls`).

## 5. Offsets, shells, local edits (`scx_offset`, `scx_local`)

27. **Thicken multi-face sheets:** Crease, Corner, Mixed and Wall (`SheetWhy`).
28. **Offsets that change topology** (`TopologyChanges`, OF3a). Loops that cross, and gaps closed
    by a merge. *4.*
29. **Carrying procedural neighbours through an offset** (sweep, offset, blend; §13.27).
30. **Blends through an offset:** NotExact, Chain, Size and Standing (`BlendWhy`). *5.*
31. **Shell rims and hollow bodies:** RimSplits and Shells (`ShellWhy`), and features thinner than
    the wall.
32. **Tangent joins** (`JoinWhy::Tangent`, SM6b).
33. **NURBS offsets** (`OffsetUnsupported::Net`).
34. **Move faces next to a blend, with reblend** (`MoveRefusal::TouchesBlend`).
35. **Draft:**
    - spheres, tori and NURBS;
    - trimming where it breaks through;
    - naming the face in `DraftRefusal`.
36. **Named error causes,** as solidcore names them: WallsTouch, WallsMeetAcross, SeamOpened.

## 6. Booleans, splits, trims (`scx_boolean`)

37. **NURBS intersection.** Currently "not intersected yet" and "meet in no closed form yet".
    *2–8.*
38. **Bounded sheet tools built from curves.** `Tool::Curves{chains, sweep}`, or sheet bodies for
    multi-segment sketches, open arcs and 3D curves. Only `curve_sweep` surfaces exist today.
39. **`split` by non-plane surfaces:** cylinder, cone, sphere, torus and NURBS, with
    inside/outside for closed ones.
40. **`split_faces` by a torus or NURBS tool,** and crossings of two tools on one curved face.
41. **Extract one region or lump as its own body** (`region_body`), or `Sides` returned as bodies
    with lineage.
42. **`trim` that keeps a side.** Today it keeps only the picked pieces; SolidCraft needs "keep every
    piece on p's side", and a plane taken as the tool without a sheet.

## 7. Queries (`scx_tess`, `scx_bodyq`, `scx_check`)

43. **Seam-aware mesh and pick ids.** Neither can say which piece of a seam-split face a triangle
    or hit is in.
44. **An exact (ungrown) tight box,** or the growth reported.
45. **Outward per-position normals and G1/G2 edge flags** in `Mesh`.
46. **An id-preserving transform** that carries the mesh, so a moved copy needs no rebuild.
47. **Documentation of what `check` `Scope::Full` guarantees,** against solidcore's
    `CheckLevel::All`.

## Not scx's (SolidCraft's own, for reference)

These are in the SolidCraft adapter or router, not in scx:
- sheets and wires in `ExactBody`;
- record assembly speed;
- the record having no hyperbola;
- router paths that never reach the held kernel (`loft_*_joined`, `*_shaped`,
  `sweep_point_path_with`);
- rounds re-blending at mitre corners;
- solidcore's blend pre-checks made callable from the adapter;
- polyline rails for lofts;
- a lazy record.
