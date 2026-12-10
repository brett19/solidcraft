# SolidCraft on scx: behaviour decisions

This is a record of every case where SolidCraft on scx **deliberately behaves differently** from SolidCraft main on solidcore, or where a choice of behaviour was made during the port. Add an entry for each new decision when it is made, and update its status when it lands.

**The standing rule (Brett, 2026-12-10):** always do what is best for users and/or most correct. Matching solidcore ("the pin") is not a reason to keep a worse result. The scx team records each place scx departs from the pin in scx's `docs/12-solidcore-bugs.md` (the pin's answer, scx's, and the derivation). A SolidCraft test that encoded the pin's behaviour gets a `Test change:` comment with the derivation, and its entry here names the test.

Each entry says:
- **Before:** SolidCraft main on solidcore.
- **Now:** SolidCraft on scx.
- **Decided:** by whom and when.
- **Why.**
- **Tracking:** scx rows (PF numbers), commits and the tests changed.
- **Status.**

## Modelling

### 1. Distance-and-angle chamfer builds the true angle
- **Before:** solidcore read the angle as a tangent-plane wedge, so on a curved face the built angle was not the angle asked for.
- **Now:** the chamfer's angle is the true angle between the faces. Its distance is the straight line from the edge.
- **Decided:** Brett, 2026-12-08.
- **Why:** it is what the user asked for. The old reading is recorded as a solidcore bug (`docs/scx-port-bugs.md`).
- **Status:** done. A saved chamfer beside a curved face can change shape slightly when its design is reopened.

### 2. Variable fillet is a rolling ball
- **Before:** solidcore's variable round.
- **Now:** `LawRound::RollingBall`, with no cross-section switch and no fallback. A radius running to zero at a corner is an scx gap to fill, not a reason to change the model.
- **Decided:** Brett, 2026-12-08.
- **Status:** done.

### 3. Variable round with its law minimum on a seam: the corner ball's sphere patch is a face
- **Before:** solidcore found law corners only at interior knots, so it built 5 faces for the cone-rim round in `a_variable_round_peaking_halfway_round_a_cone_rim_builds_at_every_height`.
- **Now:** 6 faces. A rolling ball's centre moves with its radius (c = e + r b, |b| > 1), so at a law minimum a strip of the corner ball facing the edge lies outside every neighbouring ball and must be a face.
- **Decided:** scx PF2614 and PF2670, checked independently by both sides, 2026-12-10.
- **Tracking:** commit afcf00ef9a; the derivation is in the test.
- **Status:** done.

### 4. A chamfer whose chain ends at a narrower corner chamfer runs out onto the end face's plane
- **Before:** solidcore carried the corner chamfer's plane on as the end cap, which cut a notch into a boss beside it.
- **Now:** the chamfer continues and ends flat on the end face's plane, as other CAD systems do.
- **Decided:** Brett, 2026-12-10 (hell_with_a_chamfer, Chamfer5).
- **Tracking:** scx PF2702.
- **Status:** filed. Designs that relied on the notch rebuild differently.

### 5. A chamfer continuous across a support's seam is one face
- **Before:** solidcore split it into one face per picked edge piece at the seam.
- **Now:** one face across the seam.
- **Decided:** Brett's standing rule, 2026-12-10 (hell_with_a_chamfer, Chamfer4).
- **Tracking:** scx PF2703.
- **Status:** filed. Face and edge counts change; names follow history.

### 6. Rail loft tolerance
- **Now:** scx is asked to honour the size × 1e-4 tolerance SolidCraft passes to its rail-crossing check. Snapping happens in the adapter only if scx declines.
- **Decided:** Brett, 2026-12-08.
- **Status:** asked of scx.

## Checking and certainty

### 7. Check scope: per-feature checks are cheaper, and the full check warns at save and export
- **Before:** solidcore's check after each feature.
- **Now:**
  - After each feature: scx `Scope::Feature`, every test but the face pairs.
  - At save, STEP export, explicit validation and in the kernel rig: `Scope::Full`.
  - A failing full check at save or STEP export warns and the file is still written; it never refuses. The save reply lists the findings (`warnings`, `full_check`). The STEP export's report carries them.
  - The desktop shows a failing full check at save as a plain status, not the red error line: "Saved, with a warning: the full check found {findings} in {bodies}."
- **Decided:** Brett, 2026-12-09 (the scope and warn-not-refuse); the status-line wording was approved 2026-12-10.
- **Tracking:** commits 8376c4db58, 226389b7c3 and 425d481754.
- **Status:** done.

### 8. "Certify geometry" off runs scx's fast mode
- **Before:** on solidcore it skipped proofs, and blends were proved later.
- **Now:** each scx call runs under `Proofs::Defer`. Refinement-only proofs are deferred; every proof that decides a result still runs, so shapes are the same. Faces built that way report as Unchecked.
  - Not yet: proving them later at export (`scx_brep::op::settle`).
- **Decided:** Brett asked for fast mode wired in, 2026-12-09.
- **Tracking:** commit cc848c3a58.
- **Status:** done, except proving at export.

## Files and import

### 9. STEP import reads each file to its own stated accuracy
- **Now:** `scx_step::ProvedTo::Source`, as solidcore's reader took its distance tolerance from the file.
- **Decided:** Brett, 2026-12-08.
- **Status:** done. The "repair part" import flow is kept (also decided 2026-12-08).

### 10. Kernel stamp keeps main's meaning
- **Now:** a design without a kernel stamp counts as built on solidcore and warns once when opened. An exported design carries no stamp, so it warns once when reopened.
- **Decided:** Brett, 2026-12-09.
- **Status:** done. Tests updated with `Test change:` derivations.

## Tests

### 11. Tests prove outcomes, not recorded values
- **Before:** many suites compared against values, bytes or digests recorded from solidcore.
- **Now:** a test derives the outcome it wants and checks it within a derived tolerance. Recorded solidcore values are removed, never re-blessed. The units recipes' recorded readings are already gone (commit 57c6be022c). action_matrix and the other golden suites are next.
- **Decided:** Brett, 2026-12-09.
- **Status:** in progress.

### 12. A test past 300 s fails
- **Now:** in the full run, a single test taking over 300 s is a failure, sent to the scx team with a 60 s call-graph profile. There are no long reruns or skip lists.
- **Decided:** Brett, 2026-12-09.
- **Status:** done (`plans/scx-port/tools/run-full.sh`).
