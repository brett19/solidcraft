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

| Family | On scx | Falls back to solidcore |
|---|---|---|
| Primitives | box, cylinder, sphere, torus (cylinder seam at solidcore's angle) | |
| Booleans | union, cut, intersect | NURBS meetings; operands scx cannot adopt |
| Profiles (`ops/profile.rs`) | extrude, revolve, tapered extrude of lines and arcs | free-form runs, high-degree Béziers, parabola/hyperbola, `extrude_material`, taper with a foot or a section off the start |
| Blends (`ops/blend.rs`) | fillet, fillet_each, fillet_removing, chamfer, two-sided chamfer, carried-face variants (plain case) | set-back corners (scx's corner differs), lean ties, carried faces, overflow cases scx refuses |
| Sweeps (`ops/sweep.rs`) | plain sweeps along lines and arcs, lofts without rails or holes | anything whose walls scx holds as procedural surfaces (helices, twist, scale), rails, free-form paths, pyramids, domes |
| Offsets (`ops/offset.rs`) | shell, thicken, offset faces, transform face, draft | see `docs/scx-gaps.md` §5 |
| Splits (`ops/split.rs`) | split faces by a plane, face, line or circle; split body by a plane | curved tools, sheets, trims |
| Queries (`queries.rs`) | bounds, mesh, ray, classify, mass, check, store/restore, face and edge geometry, move | bodies with procedural faces (bounds), faces the record split at a seam |

Every scx call runs on a work budget (`WORK_BUDGET`): scx's own default is unlimited.

## Results

### Adapter tests

`cargo test -p solidcraft-kernel-scx -- --test-threads=1` (the fallback counters are
process-global, so the tests run one at a time): 59 tests across `scx_kernel`, `profile`,
`blend`, `sweep`, `offset`, `split`, `queries` and `crossing`, each against solidcore and closed
forms. All pass.

### The kernel rig, after the ports (2026-12-04)

1,044 cases, once on solidcore and once on scx, one process per case:

| | Cases |
|---|---|
| Pass on both | 982 |
| Pass on scx only | 4 (three sloped-basin fillets, a Y-junction round) |
| Fail on both, or crash on both | 25 |
| Pass on solidcore, not on scx | 33 |

Before the ports (primitives and booleans only) scx fell back 1,009 times on extrude, 249 on
fillet, 94 on chamfer, 72 on sweep, 64 on revolve. After:

| Calls | Cases | What |
|---|---|---|
| 76 | 49 | boolean: scx failed (64 are adoptions of solidcore's thread `Sweep` surfaces) |
| 52 | 47 | sweep: scx failed (43 procedural walls, refused on purpose) |
| 40 | 20 | extrude: scx failed (tapered conics, free-form runs, conics) |
| 37 | 37 | fillet: scx failed |
| 11, 5, 5, 5, 3, 3 | | shell, revolve, chamfer, split, loft, thicken |

The 33 left (bugs, to report once scx claims parity):

| Cases | What |
|---|---|
| 13 | Fillets whose result is not SMLib's: a torus where SMLib makes a rolling-ball blend (`cov-fillet-exact-*`), G0 where the case wants G1 at blend seams (`1207-*`, `4174`), a pocket rim, a refusal scx does not make |
| 7 | `report-*` concave-and-front rounds: scx refuses (`blend_rails_cross`), and solidcore's fallback on the scx-made body then fails |
| 2 | `cov-split-face-*`: one face fewer than solidcore |
| 2 | `cov-patch-*-torus`: torus parameterised differently (adapter) |
| 1 each | isocurve frame (adapter), `shell/12` split-face piece, `shell/566`, `booleans/3612`, `booleans/1140`, `sweeps/1140`, `crashes/4092`, `1207` scx mass defect, `sweeps/2005` (timeout) |

## Missing from scx

The list of API and feature gaps for the scx team is [`docs/scx-gaps.md`](scx-gaps.md) (47
items, no bugs: those wait until scx believes it has parity). Per-family evidence was gathered by
one agent per family; their reports are summarised there.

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
