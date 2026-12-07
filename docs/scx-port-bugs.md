# SolidCraft bugs found during the scx port

SolidCraft bugs (not scx gaps or scx bugs; those are in `docs/scx-gaps.md`) found while porting off
solidcore and fixing the tests. **Origin** says whether the bug was already on main before the port
(`pre-existing`) or came in with the port (`port`). Pre-existing bugs may need their own fix on main.

| Area | Bug | Origin | Fix | Tests |
|---|---|---|---|---|
| kernel topology | `shell_count` counted 2 shells for a single closed solid | port | counts scx shells of the body once (`topology.rs`) | — |
| mesh export | `MeshSpec.min_angle` read as radians in one path and degrees in another; `export_mesh` dropped size and min angle | unknown | degrees throughout; `export_mesh` passes both | — |
| kernel router | shell, thicken, draft, blends and sweeps went straight to scx, skipping SolidCraft's own layers | port | router sends scx-held bodies through the layers (`scx_runs`) | — |
| kernel tests | old test fixture STEP file with an unknown licence | pre-existing | fixture and its test removed | `discord_fillet_operand_reads_as_one_closed_solid` (deleted) |
| ray picking | `ray_bounds_entry` assumed a unit direction | unknown | direction normalized | (F5, being confirmed) |
| STEP import warnings | notes shown as debug dumps (`Fitted {..}`, `TurnedShell {..}`, `Protocol(..)`) and every note treated as a repair | port | notes grouped into worded counts (`notes_said`); doubts use scx's wording | about 8 |
| STEP mapped items | one body placed twice at the same place came in twice; the mapped template product came in as an extra root | port | placements deduplicated per part; roots reached only through mapped items skipped | 4 |
| STEP placement | an unplaced mapped body went silently to the origin | port | now warned | — |
| STEP AP242 tessellated parts | sat at the origin | port | placed through the product definition's shapes | 3 |
| STEP layers | a layer listing a representation wasn't applied to its bodies | port | falls back to the item's representation | 1 |
| STEP refusal text | reasons read only "#54" | port | whole error chain (`one_line`) | — |
| transform errors | an error dumped the whole scx draft (`{e:?}`) | port | Display | — |
| sew | a solid with a cavity failed "shell s0 is in pieces" | port | cavities found by assembling each shell alone first | 1 |
| heal | a split line kept on purpose was merged away (groups joined across corner edges) | port | groups join only across smooth edges | 1 |
| primitives and sweeps (`smlib_sweeps`) | box and extrude failed "box construction source" | port | `renamed`/`revolved_primitive` built bodies with no history, so no face sources; `made_from_nothing` now attaches the kernel history | about 36 |
| display mesh tolerance | scx refused a mesh chord at or below its 1e-5 mm zone | port | `finest_chord` raises the chord just above the zone | about 3 |
| blend refusals | oversize blends reported as Failed/unported, not TooLarge | port | scx refusals that carry a fitting size mapped to TooLarge | about 5 |
| blend setbacks | a setback longer than its edge gave Failed | port | `setback_too_long` → TooLarge naming the most that fits | 1 |
| blend BreaksThrough | message lost where it breaks through | port | location restored | 1 |
| delete face refusal | refusal stopped naming the faces | port | names restored | about 2 |
| blend setbacks | a setback at a corner with no rounded edge silently ignored | port | refused, naming the corner | 1 |
| fair faces | fairing a sheet failed the exit check | port | refused up front as unported (sheets) | — |
| primitives and sweeps validation | per-feature validation never deferred for primitives | port | `check_step` added (the old fallback used to do it) | 1 |
| body history | about 57 failures "operation reports its history", plus `unwrap` on None: bodies from direct scx paths carried no history | port | `Body::held` attaches the held scx history | about 57 across groups |
| history: blend rails | after a fillet or chamfer, "edge N does not lie along Edge…" (rails reported as pieces of the blended edge) | port | an edge origin dropped when a face of the edge was made along it | about 9 |
| history: corner patches | "face N has no origin" for corner patches (vertex origins dropped) | port | mapped to the edges at the vertex | 2 |
| history: kept faces | faces only cut at a new vertex, and copied tool faces, reported Modified | port | geometric `same_region` check plus single-copy rule | 3+ |
| history: split edge | a split line named as the meeting of a face with itself | port | no origin between pieces of one face | 1 |
| primitives | box primitive reported no construction history | port | scx_make face roles recorded | 1 |
| ruled surface | law-extension strip face had no origin | port | stitch operand 0's face mapped to piece 0 | 1 |
| transform face | an in-plane slide not recognised as no change | port | empty changes give an unchanged step | 1 |
| delete face wording | refusals lost the "requires planar neighbours / select all the rounds" explanation | port | restored from scx's refusal | 4 |
| split by a sheet's face | refused (sheet split rules not ported) | port | open: ignored as gap | 0 |
| booleans export | face sources, regularization protection, cancel and profiler span lost on every boolean | port | `lib.rs` exported raw `route::boolean`; now `ops::boolean` | about 6 |
| ray picking | entry distance not in mm | port | `ray_bounds_entry` normalizes the direction (confirmed) | 2 |
| sheet outward normal | errored on sheets (scx's NoMaterialSide) | port | a sheet's front is its natural normal | 3 |
| face queries | NaN point errored; curvatures answered for points off the face | port | None in both cases | 2 |
| seam extremes | `stations` argument ignored | port | range validated | 1 |
| mirrored sheets | a sheet mirrored by a transform faced backwards | port | turned over when the determinant is negative | 1 |
| smooth edges | a 0.2° crease drawn as smooth | port | crease also decided from scx's G1 refutation and measured angle | 1 |
| merged topology counts | scx's zero-length pole and apex edges counted | port | skipped | 1+ |
| screw across the axis | reported as unported | port | plain "profile crosses the axis" refusal | 1 |
| box profiler span | span dropped | port | restored | — |
| tapered extrude | conics, splines and closing to an apex refused (leftover port refusal) | port | allowed | 2 |
| loft rails | every railed loft refused "tolerance not above the resolution" (5e-6 passed where scx needs 1e-5) | port | `loft_shape::rail_tolerance` | about 20 |
| primitive routing | cylinder, sphere and torus skipped their checks (radius 1e7, major > minor), history and sources | port | routed to `build::*` | about 4 |
| revolved sheet | a closed curve touching the axis accepted; closed sheets not made solids | port | refusal restored; sewn into a solid | about 3 |
| loft and sweep refusals | user mistakes (crossing rails, laws) reported as unported scx refusals | port | mapped to Invalid with worded reasons | about 7 |
| sheet loft, straight section | rail or plane mismatch (old #4056 plane rule dropped) | port | rule restored | about 2 |
| loft rails | rails drawn last-to-first refused or misplaced | port | rails oriented to the first section | about 3 |
| controlled sweep | profile drawn part way along the path refused as oblique | port | profile carried back to the path start | about 3 |
| T-spline sheet | collapsed hostile input hung | port | collapsed or non-finite elements refused | 1 |
| **revolve** | **partial revolves came out mirrored across the sketch plane** (e.g. XY sketch, axis +Y, profile at +X, +90°); full turns and profiles on the other side were right | port | angle flipped twice (build.rs and `revolve_region`); one flip undone; test pins closed-form boxes for ±90° and both sides | new test |
| draft refusals | every draft refusal reported as Failed | port | refusals mapped to Invalid in the draft's words | 2 |
| shell refusals | walls that touch said "the operation failed"; "largest wall" named one that doesn't build | port | wording restored; the named thinner wall is built first | 2 |
| extend up to a body | law and natural extensions always "never meets" (far edges chosen by midpoint; a face grown in place had no seed) | port | far edges = neither end on the original; `stop_extension_along` | 3 |
| stop errors | scx gaps reported as invalid input | port | "not supported yet" | 1 |
| natural extension to a target | a target behind the edge accepted (strip stretched 50×) | port | refused when the far edge survives | 1 |
| law strips | "cut strip away" wording lost, so the length search didn't shorten; near-fold failure not treated as a fold | port | restored; `strip_folds` | 1 |
| surface extend | one pick grew the face across a crease | port | crease rule restored | 1 |
| offset curve | the offset chopped into 3 pieces at the face boundary (fit tolerance not allowed for) | **pre-existing** | allowance added (`inside_within`) | 1 |
| split by plane | halves lost imported face sources | port | operand roles carried | 1 |
| drawing-standards sufficiency (xtask) | never found exact bounds: checked `measured_by == "smlib"`, but the kernel now reports `"scx"` | port | checks `"scx"` | — |
| engine tests (profiler) | test runs leave Chrome-trace files named after hostile parameter strings (`w = w`, `a = = 3`, 57 MB) in `crates/engine/` while `a_step_import_reports_its_profile…` has the global profiler on | unknown | open: files removed; a test or command writes its profile to a path taken from a parameter | — |
| display mesh warning | named an unmeshed face by raw slot and ignored unsampled edges | port | `display_notes` names faces by body index; edges listed | new test |
| mesh export holes | only the first unmeshed face refused; a face scx didn't list could be exported as a hole | port | export refuses any face without triangles or unsampled edge, naming all | new test |
| xtask layers | `cargo xtask layers` failed on 9 stale solidcore ratchet lines | port | lines removed | — |
| OBJ export normals | a box's OBJ has 5 normals, not 6: creases smoothed because faces shared one normal per point | port | each face gets its own copy of a shared point with scx's corner normal; welded STL/3MF unchanged | 1 + new test |
| point-in-loop (`affine::loop_holds`) | `None` for a point ~7e-6 mm inside a corner; sheet-metal slits unwrapped it | port | classify at 1e-9 mm, not scx's default 1e-5 zone | 3 |
| sheet-metal flat (`flatten_curves`) | a cone spiral accepted with degenerate cubics ~2e10 mm out | port | refuse when scx's reported deviation exceeds the target | 1 |
| loft through holed sections | bore (and outline) twisted when a section plane faces the other way: 2/3 of the volume | port | each loop matched with scx's `matched_sections` before `loft_capped_loops` | geometry fixed (test still ignored for scx's hole-wall sources) |
| blend fit-size offer | PastSideEdge offered `fits` as "the largest radius that fits", and that radius fails | port | names the bound only; offers a radius only after a short search builds it | 1 |
| KiCad outline | an Edge.Cuts outline that touches itself was taken whole; solidcore gave its signed area (365.31 where 456.64 is right) | pre-existing | the outline is cut into loops at its pinches before `Region::new` | 3 |
| KiCad `stroke_region` | a closed stroke drawn clockwise vanished: the right-hand offset (its inside) was taken as the outer loop | pre-existing | the larger loop is the outer one | 2 |
| `route::tessellate::fill` | a pinched fill outline fed one point twice to the triangulation | port | identical points merged | 1 |
| `route::tessellate::triangulate_union` | a hole crossing the outline refused; pieces touching at a point got separate point indices and merged | port | outline minus holes by planar Boolean; one index map across pieces | 2 |
| cadmpeg export (`write_body`) | every Rhino/USD body exported as a mesh | port | `cadir_write.rs` restates `scx_cadir::write`'s model as cadmpeg's, with pcurves | 19 |
| cadmpeg IGES export | an exact body refused: "only encodes NURBS pcurves" | port | analytic pcurves restated as NURBS for IGES | 1 |
| thicken refusal | a sheet with faces facing different ways was refused as "a sheet whose faces face different ways", without the faces or the Reverse Normal hint | port | names the two faces (lower index first) and the hint again (`scx/ops/offset.rs`) | `a_sheet_turned_in_part_keeps_each_faces_side` |
| shell failure code | a refused shell left no failure code, so a fast run and its certified rerun could not be matched | port | `offset_backend::shell` records the code of scx's refusal | `a_fast_shell_refusal_run_again_certified_tries_no_thinner_wall` |
| shell refusal | scx's `TopologyChanges` (walls that part or cross) showed as "not supported yet" | port | the user's error with a thinner-wall hint, as `NoSolid` | `a_closed_shell_of_crossing_bosses_says_it_does_not_close_into_a_solid` |
| STEP export name | a flat STEP export named its part after the whole file name (`t.step`), so the body read back as `t.step` | port | the part takes the file name without its `.step`/`.stp` ending, as solidcore's writer did (`step_out.rs`) | `solidcraft-io tests::exports_write_design_properties` |
| profiler trace | `diagnostics.profile` wrote its Chrome trace to any path, relative ones into the working folder: the hostile-parameter test left files named after its values (`nope`, `w = 20`, …) in `crates/engine` | pre-existing | `trace` must be an absolute path (handler and schema) | `schema::diagnostics::tests::*`, `tests::hostile_params_never_panic` |
| STEP import speed and progress | a large assembly (a 256 MB STEP of 1947 solids, the StealthChanger design) never finished opening: no progress, no cancel between bodies | port | the port called `scx_step::import`, which builds every body one after another in one call, and dropped the import's `workers` (`let _ = workers`), so the pre-port's parallel conversion and its "converting" progress were gone; `step_in::import_bodies` now builds each body on its own context on up to 8 threads (`par::map_on_threads`), reports "converting" per body and starts no body once stopped (scx's import loop and its private heal restated) | `watched_import_reports_progress_and_stops_on_cancel_without_caching` (un-ignored) |
| profile curves (weld beads, spots, plugs, studs, curve extrudes) | revolving, extruding or facing a closed chain of space curves was always refused as a gap ("not a planar region"), failing about 100 weld tests | port | the port stubbed the curve-to-region step; `route/profiles.rs` now builds on `scx_planar::region_of_curves` / `regions_in_frame` and `scx_make` (`revolve_joined`/`revolve_sheet`, `extrude_joined`, `sheet`) | weld tests in `solidcraft-doc`, `route::profiles::tests::*` (6) |
| symmetric thicken naming | scx made a symmetric thicken's second skin a plain copy of the sheet face, so two faces carried the sheet face's name and saved picks like `F4:inner(F3:side:l1)#1` no longer resolved | port | `offset_backend::thicken` marks the new skin as the sheet face's offset and the other keeps the face, as solidcore did; the vanes test's saved picks named both skins as offsets (solidcore's fallback when it could not tell the sides) and now name each skin | `thicken_offsets_the_surface`, `both_skins_of_a_symmetric_thicken_take_a_sketch` (the vanes test now reaches its join) |
| planar form sheets | a fitted tensor sheet whose net is planar stayed a NURBS face (Collapse refused it: "requires an exact planar leaf"; the trimmed planar support was refused as unported) | port | `tspline::on_plane` moves the face onto the net's plane and writes exact pcurves again (`Draft::face_mut`, `write_pcurves`), as solidcore's `planar_supported` did | forms Collapse tests (`fresh_refined_cap_preserves_restore_policy_and_commits_one_tool_checkpoint` then waits on capping) |
| stitched edge history | an edge sewn from two sheets named only one source edge, so refined Weld refused it ("retained Weld edge was not interior") | port | `scx/history.rs` also reads `changes.edges.merged` (absorbed and taken), as it already did for faces | refined Weld tests |
| cutting-line tests | three section-line tests assumed the kernel tolerance scales with model size (solidcore); scx's is a fixed 1e-5 mm zone | port | steps and expected messages set against the fixed zone; volume checked to 1e-6 relative | three `drawing::cutting_line_tests` |
| sheet face normals | `Query::face_normal` gave no normal on a sheet face (scx's outward normal refuses a face with air on both sides), so sheet.convert of a roll or cone found "no face that is a plane, a cylinder or a cone" | port | a sheet face's normal is its surface's own (`route/query.rs`), as `scx_bodyq::face_normal_at` reads a sheet | 7 (roll, cone, pipe and ball cut tests) |
| planar regions back from scx | `region2_of` refused a region with an ellipse arc, so a midsurface with a slanted bore failed ("a region scx made has a curve a sheet's outline does not hold") | port | `route/planar.rs` turns ellipse arcs into conic arcs, as `prism::loose::region_from` already did | 6 midsurface bore tests |
| closed sheets | a closed sheet (a swept torus) counted as open: `Body::is_surface` is now scx's sheet kind, not "has an open edge", so `ModelBody::is_open` gave the wrong refusal for joining it | port | `is_open` asks for an open edge (`eval.rs`) | `closed_sweeps_and_offsets_stay_surfaces` (its refusal; the test still fails later) |
| weld spot dish heights | dished spot volumes missed their closed form by 1e-6 to 5e-6 and a pin's dish ended 4.8e-6 past the axis ("the profile crosses the revolve axis") | port | `where_at` searched the arc to the zone tolerance, which scx fixes at 1e-5 (solidcore's was size-relative); it now uses the closed form: the dish circle's centre is on the axis | `weld_spot` volume, dish and every-body tests |
| sheet booleans | a boolean with a sheet operand gave nothing (sheet ∩ solid) or dropped the sheet, so a spot weld's footprint on a curved face was never found ("not single-valued"): `ScxKernel::boolean` (`scx/mod.rs`) called the regularised `scx_boolean::boolean`, which keeps no sheet faces | port | a sheet operand goes through `scx_boolean::combine` with `Faces::Where`, keeping the faces solidcore's non-manifold boolean kept (inside the solid for ∩, outside for ∪ and sheet − solid, walls for solid − sheet, both sheets for ∪); solid-solid stays regularised | 7 `weld_spot` curved-site tests, `thicken_a_sphere_patch_across_its_faces_seam`, `thicken_a_sphere_patch_across_the_seam_of_the_face_below`, `union_with_a_surface_crossing_a_certified_face_keeps_the_circle_it_meets_it_along` |
| sheet face normal cones | `face_normal_angle_interval` gave nothing for a sheet's face | port | scx refuses a face with air on both sides; the face is read against its own normal (`body.rs`) | `weld_spot` curved-site tests |
| profile arcs | a circle given to `curve_pieces` came back as NURBS, so a revolved dish was a procedural surface the check could not intersect (undecided) | port | `curve_pieces` keeps a circle an exact arc, so the revolve makes a sphere | `every_body_of_every_style_passes_the_check` |
| profile splines | an extruded or revolved NURBS profile curve made one wall per Bézier span | port | `extrude_curves`/`revolve_curves` pass `regions_in_frame`'s joins to `extrude_joined`/`revolve_joined`, so a spline's spans make one wall | (wall count; the extruded spline spot test then waits on an scx thicken gap) |
| kernel handover | a body another kernel holds, taken over by scx for an operation: the result's history renamed that operand's faces to the other kernel's own ids, while SolidCraft numbers the operand's faces by its scx form, so any kernel whose ids are not 0..n failed "a face origin lies outside its operand"; `On::ids` gave `None` for a taken-over operand (it looked for an scx body in the original), so face picks on it never reached scx; and the other kernel's own history was dropped | port | taken-over operands keep their scx form's indices, no renaming (`route/modelling.rs`); `Body::kernel_history` renames another kernel's history through the handover's id maps (`body.rs`) | `a_probe_box_is_handed_to_scx_through_the_neutral_model`, `another_kernels_history_survives_the_handover` |
