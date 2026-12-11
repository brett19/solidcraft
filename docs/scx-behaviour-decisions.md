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

### 26. Chamfers that meet build, their overlap taken once
- **Before:** two chamfers of one feature whose bands meet on a face between them (a plate's corner chamfer and a hole's beside it, #15984) were refused as too large, naming the size where they first touch (0.7781 mm).
- **Now:** scx builds them: the two 45° chamfers meet in a ridge, and the material both would take off is taken off once. The 0.8 mm case passes the check, and its volume is the chamfers' summed removals less their overlap, to 4e-13 mm³.
- **Decided:** the coordinator, on the standing rule (the pin's refusal is worse for users than the correct part), 2026-12-11.
- **Tests:** engine `tests::blend_fit::chamfering_a_plate_and_a_hole_past_where_their_chamfers_meet_takes_the_overlap_once` (Test change, renamed from `…too_far_names_the_largest_that_fits`; the overlap derived in its comment).
- **Status:** done.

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

### 16. A feature refused with "Certify geometry" off is not run again certified
- **Before:** on solidcore, a feature that failed in fast mode ran again certified, except for a few error types measured to fail the same way, because solidcore's proofs could refine a failure away.
- **Now:** the fast run's failure is final. Under scx's `Proofs::Defer` only proofs whose answer is a recorded number are skipped. Every proof that picks a branch (split, cross, inside, refuse) runs in both modes, on the same input bodies, and the per-feature check ignores the rigor. So the certified run can only repeat the failure.
- **Decided:** the coordinator, on the scx proofs contract, 2026-12-10.
- **Why:** each refusal took twice as long. The sliver-rim round's two fillets refused after 39 s and 66 s, then again, the same way.
- **Tracking:** `proofs_cannot_change` in `crates/doc/src/eval.rs`.
- **Status:** done (the numbers are in the order decided, not by section).

### 19. App maths' transcendental functions are scx's correctly rounded ones
- **Before:** main routes every app crate's `sin`, `exp`, `powf` and the rest through `cad_geom::det` (#13866), which still calls `std`, so the platform's C maths library decides the last bits.
- **Now:** the same call sites go through `solidcraft_math::det`, which forwards to `scx_num::fmath`: correctly rounded, the same bits on every platform, and the functions scx's kernel computes with. scx has no `asinh`, `acosh`, `atanh`, `exp_m1`, `ln_1p` or `log(x, base)` yet; those still call `std`, as on main.
- **Decided:** the coordinator, on the owner's standing rule (most correct), during the main sync, 2026-12-10.
- **Why:** it is what #13866 asks for (one result on every machine), and scx already provides it.
- **Status:** done. A result can differ from main's in the last bit.

## Files and import

### 9. STEP import reads each file to its own stated accuracy
- **Now:** `scx_step::ProvedTo::Source`, as solidcore's reader took its distance tolerance from the file.
- **Decided:** Brett, 2026-12-08.
- **Status:** done. The "repair part" import flow is kept (also decided 2026-12-08).

### 10. Kernel stamp keeps main's meaning
- **Now:** a design without a kernel stamp counts as built on solidcore and warns once when opened. An exported design carries no stamp, so it warns once when reopened.
- **Decided:** Brett, 2026-12-09.
- **Status:** done. Tests updated with `Test change:` derivations.

### 11. A STEP part whose gaps exceed the file's stated accuracy imports as a usable solid with raised accuracy, rather than as needing repair
- **Before:** solidcore took such a part, but its check failed the gaps: the import said the part needed repair, every join or round on it was refused, and Repair's bad-gap step had to cover the gap first.
- **Now:** scx proves each gap and raises the edge's or vertex's accuracy to it (a `Raise` record, said in the import's warning: "read with that as their tolerance"). The part passes the check and every operation takes it. Repair says there is nothing to repair. The repair-part flow stays for parts the kernel refuses or the check fails, and for STEP parts whose shell is open (13). A scan of every file in tests/step-regressions, heal on and off, found none that imports as a part scx's check faults (`plans/scx-port/runs/step-fixture-scan-720.txt`), so the tests below now prove the new outcome rather than a faked fixture.
- **Decided:** the coordinator, on the owner's standing rule (best for users and most correct), 2026-12-10.
- **Why.** The gap is proved and carried as accuracy, so the part is valid to that accuracy. Calling it broken would block work on a part every operation can model.
- **Tests changed** (each with a `Test change:` derivation):
  - doc: `eval_cost_tests::ok_refuses_its_previews_round_with_the_words_building_it_gives`, `tests::a_result_shown_before_its_check_refuses_it_is_not_kept`, and `eval::kept_refused_tests::a_refusal_names_only_the_results_own_inputs_that_failed_the_check` (no longer ignored).
  - engine browser: `a_step_part_the_check_fails_is_named_at_import_at_the_join_and_by_repair`, `body_repair_covers_bad_gap_and_unlocks_boolean_join`, `body_repair_partial_keeps_warning_and_needs_repair_until_resolved`, `a_command_that_reads_the_model_reads_it_checked_in_a_window`.
  - engine component_link: `linked_design_preserves_needs_repair_defects_on_insert_update_and_reload`, `linked_design_preserves_partial_repair_needs_repair_across_insert_update_and_reload`, `linked_design_preserves_unrepaired_step_defects_without_flagging_healthy_surfaces`.
  - engine edit: `remove_history_keeps_step_fallback_when_body_fails_the_check`.
  - ui: `apply_off_thread_tests::ok_refuses_the_previews_round_with_the_words_building_it_gives`, `context_menu::body_menu_keeps_repair_part_after_partial_repair_and_clears_when_fully_repaired`, `context_menu::body_menu_shows_no_repair_part_for_a_step_block_read_valid` (was `body_menu_shows_repair_part_when_import_warns_needs_repair`, ignored), `timeline_marks_tests::a_part_the_check_passes_after_the_import_shows_raises_no_chip_and_no_status` (was `a_part_the_check_fails_after_the_import_shows_raises_the_chip_and_the_status_once`, ignored).
  - cli: `apps/solidcraft-cli/src/lib.rs` measured-while-checking test; `tests/run_results.rs` `a_profile_names_the_feature_and_step_part_of_each_span`.
- **Status:** done.

### 12. The import's check and the per-feature check agree: a vertex that is not manifold, alone, passes
- **Before:** the import's background check counted every definite finding as a fault, while the check after each feature passes a lone `VertexNotManifold` with a warning (`crate::scx::queries`).
- **Now:** the import's check leaves `VertexNotManifold` findings out of its faults too (`crates/kernel/src/step_in/checks.rs`). A part every operation accepts is never called "needs repair".
- **Decided:** the coordinator, on the owner's standing rule, 2026-12-10.
- **Status:** done.

### 13. A STEP part imported as surfaces because its shell is open is offered Repair Part
- **Before:** solidcore refused such a part, so the menus offered Repair Part for it. On scx it imports as an open body (an `OpenBody` note) that the kernel holds, so nothing offered Repair Part.
- **Now:** `refused_part::needs_repair` also flags a non-mesh part whose import notes say `OpenBody` while it is still a surface body. Both menus offer Repair Part for it and for its other placements; Repair sews it, and once it is a solid the offer goes.
- **Decided:** the coordinator, on the owner's repair-part ruling and standing rule, 2026-12-10.
- **Why.** It keeps the owner's repair-part flow for exactly the parts that need it: Repair can sew an open body.
- **Tests:** ui `context_menu::body_menu_offers_repair_part_for_a_step_part_whose_shell_is_open` (a box with its top unstitched, written as STEP with its shell declared closed, and read back: since main's 95b241acce a shell the file declares open is a surface by definition and gets no `OpenBody` note).
- **Status:** done.

### 25. A saved hole's half-turn flanks rebuild continuous
- **Before:** a modelled tapped hole saved before continuous flanks (`half_turn_flanks`, set by the format note) kept its flank faces split at every half turn, through rebuilds and edits.
- **Now:** scx's screw sweep makes each flank one exact face whatever the flag: such a hole rebuilds, and is edited, with the new cut's faces and volume. The flag is still read and kept in the file.
- **Decided:** the main-sync agent, on the owner's standing rule (the product is developmental: a better behaviour applies to every design, with no legacy mode), 2026-12-11; the coordinator confirmed it the same day.
- **Why.** One face per flank is the better result (picks, blends and names along the whole thread); scx has no half-turn split to keep.
- **Tests:** engine `thread_tests::a_tapped_hole_saved_with_half_turn_flanks_keeps_them_through_an_edit` (Test change).
- **Status:** done.

## Tests

### 14. Tests prove outcomes, not recorded values
- **Before:** many suites compared against values, bytes or digests recorded from solidcore.
- **Now:** a test derives the outcome it wants and checks it within a derived tolerance. Recorded solidcore values are removed, never re-blessed. The units recipes' recorded readings are already gone (commit 57c6be022c). action_matrix and the other golden suites are next.
- **Decided:** Brett, 2026-12-09.
- **Status:** in progress.

### 15. A test past 300 s fails
- **Now:** in the full run, a single test taking over 300 s is a failure, sent to the scx team with a 60 s call-graph profile. There are no long reruns or skip lists.
- **Decided:** Brett, 2026-12-09.
- **Status:** done (`plans/scx-port/tools/run-full.sh`).
