# scx prototype: SolidCraft on the scx kernel

Branch `scx-prototype` (brett19/solidcraft), started 2026-12-04 from tangency-labs/solidcraft
`3c0f5c97f2` against brett19/scx `9f0b69e29`. scx itself is unchanged. What it lacks is listed
under [Missing from scx](#missing-from-scx); SolidCraft's own share of the work is under
[Work on SolidCraft's side](#work-on-solidcrafts-side).

## How it is wired

scx is an adapter behind SolidCraft's kernel interface, as `docs/design/kernel-layer.md` lays out.
It is not a switch inside solidcore's wrapper. The pieces:

- **`crates/kernel-scx`** (`solidcraft-kernel-scx`): `ScxKernel` implements `HeldKernel` and
  `ScxBody` implements `HeldBody`. A body scx makes stays an `scx_brep::Brep`, and the router asks
  scx for each operation it routes.
- **The composition root** (`apps/solidcraft-cli/src/lib.rs`, `install_kernel`) registers scx
  when `SOLIDCRAFT_KERNEL` is unset. `SOLIDCRAFT_KERNEL=solidcore` runs solidcore alone, for
  comparison.
- **Adoption** (new in `kernel-api`: `HeldKernel::adopts` / `adopt`). The router hands scx every
  operand it does not hold, from the operand's record. A boolean between a solidcore body and an
  scx body therefore runs on scx, not solidcore. Each adoption is counted
  (`held_kernel::adoptions`).
- **Fallback.** An operation scx does not take (`None`) or fails runs on solidcore, and is counted
  by kind (`held_kernel::fallbacks`). The CLI prints both counts at the end of a run. That count
  is the list of what is left to port.

### How bodies cross

- **Into scx (adopt):** the record is saved as `SCBREP05` and opened by `scx_import_sc`
  (`Trust::Heal`). The id each record entity was built with is kept, so history on an adopted
  operand names the operand's record indices.
- **Out of scx:** the scx body is written as an `ExactBody` (`crates/kernel-scx/src/exact.rs`,
  following scx's own STEP writer's orientation rules) and assembled into the record by the
  router's assembler (`solidcraft_kernel::exact::assemble`). Nothing goes through a file.
- **History:** scx's `Changes` are mapped onto SolidCraft's history
  (`crates/kernel-scx/src/history.rs`).
  - Kept, split, merged and coincident entities become face and edge origins.
  - An edge with no edge origin is named by where its two faces meet.
  - The router renumbers and checks the result as for any held kernel.

The record is made when the body is made, not lazily. That way the body's topology and history
can be given in record indices.

### What scx takes so far

| Operation | Status |
|---|---|
| Primitives | box, cylinder, sphere and torus (`scx_make`). The cylinder's seam is turned to solidcore's angle. |
| Booleans | union, cut, intersect (`scx_boolean`). |
| Everything else | Falls back to solidcore, counted. |

## Results

### Adapter tests

`cargo test -p solidcraft-kernel-scx -- --nocapture`:

- Booleans on scx match closed-form volumes to 1e-6, with history over both operands.
- A solidcore operand is adopted, and the box's six faces trace back to it.
- A fillet falls back to solidcore and is counted.

Time for one box-minus-rod boolean, dev profile:

| Step | Time |
|---|---|
| Adopt a solidcore body | 0.3–0.6 ms |
| scx's boolean | 0.4–1.2 ms |
| scx body → exact body | 0.02 ms |
| Exact body → record (the assembler) | 30–58 ms |

The assembler is now the whole cost. It is SolidCraft's code, not scx's: see
[Work on SolidCraft's side](#work-on-solidcrafts-side).

### The kernel rig

The kernel rig (`tests/kernel-cases`, 1,044 cases with answers worked out by hand) was run once
on solidcore and once on scx, one process per case. Reproduce with:

```sh
SOLIDCRAFT_KERNEL=solidcore target/debug/solidcraft-cli kernel-cases <case>
target/debug/solidcraft-cli kernel-cases <case>    # scx
```

| | Cases |
|---|---|
| Pass on both | 966 (977 after the seam fix below) |
| Fail on both, or crash on both | 29 |
| Pass on solidcore, fail on scx | 49 at first, 38 after the seam fix |
| Pass on scx only | 0 |

First pass of the rig, scx operations that fell back to solidcore (calls, and cases they occur in):

| Calls | Cases | What |
|---|---|---|
| 1009 | 318 | extrude: scx does not take it |
| 249 | 208 | fillet: not taken |
| 94 | 78 | chamfer: not taken |
| 90 | 46 | boolean: scx failed (reasons below) |
| 72 | 62 | sweep: not taken |
| 64 | 57 | revolve: not taken |
| 38 | 34 | shell: not taken |
| 30 | 27 | offset faces: not taken |
| 11 | 11 | split: not taken |
| 3 + 3 + 2 | | loft, thicken, draft: not taken |
| 4 + 4 + 3 + 1 | | fillet, offset faces, thicken, box: scx failed |

Why scx's booleans failed:

| Calls | Reason | Whose |
|---|---|---|
| 64 | adopt: `scx_import_sc::read` refuses a `Sweep` surface | scx (1) |
| 7 | adopt: `scx_import_sc::read` refuses a `Blend` whose supports are NURBS (`exact_round.supports[n].Nurbs`) | scx (2) |
| 6 | `scx_boolean`: "NURBS geometry is not intersected yet" (an edge on a NURBS operand) | scx (3) |
| 2 | `scx_boolean`: two NURBS surfaces "meet in no closed form yet" | scx (3) |
| 5 | the result has a hyperbola edge, which the record cannot hold | SolidCraft (record format) |
| 3 | adopt: `scx_import_sc::open`: "a sheet's face used backward is not built yet" | scx (4) |
| 2 | adopt: `scx_import_sc::open`: a loop's pcurves do not join in uv | scx (5) or the record |
| 10 | the assembler cannot make a pcurve of a B-spline edge on a spline face ("no exact pcurve of a B-spline on a spline surface") | SolidCraft (assembler) |

Solidcore code still reading the records of scx bodies, top files by reads: `blend_smlib.rs`
5,879, `native.rs` 4,337, `body.rs` 3,925, `record.rs` 363, `blend.rs` 346. These are the
decoupling stages' list (`kernel-layer.md` §12); every one is a solidcore operation or query
answered from the record.

### The 38 regressions left

| Cases | What | Whose |
|---|---|---|
| ~25 (`fillets/report-peg-*`, `report-fillet-*-into-cylinder`, `report-drafted-peg-*`) | A slot-ended bar joined to a coaxial cylinder. scx's union keeps the merged wall a `Cylinder`, but the assembler turns that face into a `RationalSpline` ("a face of more than one turn"), and solidcore's fillet and chamfer then fail beside it. Repro: `peg_joined_to_a_cylinder` in `crates/kernel-scx/tests/scx_kernel.rs`. | SolidCraft (assembler) |
| 4 (`fillets/cov-fillet-exact-*`) | Solidcore's two rolling-ball patches come back as one spline with u and v swapped after passing through scx. Not yet known whether the merge is scx's or the export's. | unknown |
| 3 (`fillets/1080`, `1390`, `5835` chamfer basins) | Solidcore's chamfer fails on an scx-made body. | unknown |
| 2 (`booleans/4877`, `crashes/4092`) | SMLib's check refuses a later extrude on an scx-made body. | unknown |
| 2 (`surfaces/cov-patch-*-torus`) | A torus made by scx is parameterised differently from solidcore's (the patch's fit is singular). The torus's seam should probably be turned as the cylinder's was. | adapter (SolidCraft) |
| 1 (`inspect/cov-isocurve-*`) | Isocurves of a box face: the face's (u, v) is scx's plane frame, not solidcore's. | adapter (SolidCraft) |

The seam fix: scx's cylinder had its seam line at the frame's x axis, exactly where the cases pick
a rim (`[65, 0, 10]` on a cylinder at `[60, 0, 0]`), so a pick found the seam. Solidcore starts
its circles at `SEAM_ANGLE` (0.6131 rad) for this reason. The adapter now builds scx's cylinder
on the same frame, and 11 cases pass again.

## Missing from scx

To take up in scx after the prototype. None of these were changed in scx. The full inventory is
`reports/scx-inventory/README.md`.

1. **`scx-import-sc` does not read `sweep` surfaces** (PF876). The largest single blocker: 64
   adoptions refused in the rig (threads, coils, swept walls).
2. **`scx-import-sc` does not read a blend whose supports are NURBS**
   (`definition.exact_round.supports[n]`). 7 adoptions refused.
3. **NURBS intersection in `scx_boolean`.** An edge on a NURBS operand is "not intersected yet",
   and two NURBS surfaces "meet in no closed form yet". 8 booleans fell back.
4. **`scx-import-sc::open` does not build a sheet's face used backward.** 3 adoptions refused.
5. **`scx-import-sc::open` refuses a loop whose pcurves do not join in uv.** 2 adoptions
   refused; it may be a defect in the record instead.
6. **Every operation besides primitives and booleans**, in the order the rig needs them:
   extrude, fillet, chamfer, sweep, revolve, shell, offset faces, split, loft, thicken, draft. scx
   has most of these (`scx_make::extrude`/`revolve`/sweeps, `scx_blend`, `scx_offset`). They are
   not mapped onto `HeldKernel` yet; that mapping is adapter work. The inventory lists what each
   lacks against solidcore's.
7. **Toolchain.** scx needs Rust 1.100; the branch moves SolidCraft to 1.100.0.

No longer on the list: "a writer of solidcore's record". With the adapter, scx hands over an exact
body in memory and SolidCraft assembles the record, as `kernel-layer.md` intends. The STEP
writer's refusal of non-manifold edges no longer matters to SolidCraft either: nothing goes
through STEP.

## Work on SolidCraft's side

- **The assembler** (`solidcore-step::assembly`, via `solidcraft_kernel::exact::assemble`):
  - It is 30–58 ms of every scx result, against scx's sub-millisecond boolean. Passing scx's own
    pcurves (`ExactUse::pcurve`) would spare the fitting.
  - It turns a cylinder face that wraps its axis around a partial band into a spline (the peg
    family above).
  - It cannot make a pcurve of a B-spline edge on a spline face.
- **A lazy record.** The adapter makes the record eagerly, so that topology and history are in
  record indices. Giving topology and history in scx's own ids instead (the router renumbers them)
  would leave the record unmade until something reads it.
- **Held-body queries.** Giving them from scx (`tessellate`, `bounds`, `mass`, `ray`, `classify`,
  `store`/`restore` via `scx-record`) would cut the 15,000-odd record reads listed above.
- **Router change:** `Body::mesh_plan` refused to plan the record of a held body even when the
  kernel gives no triangles. It now plans the record, as the held-body contract says.
- **Primitive conventions:** match solidcore's seam and parameterisation for the torus, sphere and
  box faces (see the regressions).
- **The record has no hyperbola** (5 booleans): scx's results can hold one.
- **Layering:**
  - `crates/kernel-scx` uses `solidcraft-kernel` for `exact::assemble` and
    `topology::of_record`. Both belong in a crate an adapter may use; `cargo xtask layers` will
    object.
  - `named_primitive` and the primitive naming in `smlib_sweeps` were gated to the OCCT build;
    they now serve any registered kernel.
- **Dependencies:** scx is a path dependency on a sibling checkout (`../scx`). A git dependency
  pinned to a commit would let others build the branch.
