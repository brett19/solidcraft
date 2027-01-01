# SolidCraft's value types: scx-num throughout

## Decision (2026-12-06)

SolidCraft uses scx's simple value types throughout: the app, the feature crates and `crates/kernel-api`.
Other kernels behind kernel-api convert from scx's types themselves.

- **Simple types** are scx-num's plain maths types (`Vec2`, `Vec3`, `Point2`, `Point3`, unit vectors)
  and loose, unchecked profile data. Checked types (`scx_brep::Brep`, `scx_planar::Region` and `Segment`,
  anything tied to a `Resolution`) stay inside scx calls.
- **One crate:** SolidCraft reaches them through `solidcraft-values` (`crates/values`), which also holds
  the few types that are SolidCraft's own, such as the loose sketch plane.
- **The saved form stays SolidCraft's.** scx-num has no serde. The markers in `crates/values/src/wire.rs`
  (`Arr` for `[x, y, z]`, for example) write scx's types with `serde_as`, and a field without a marker
  doesn't compile.

**Why:** scx-num is a maths library with no dependency on a kernel. SolidCraft calls scx in many places
outside the kernel interface, and with its own types it would convert at every one of them.

## Order

1. Done: every import goes through `solidcraft-values`, which still re-exports `cad_values`.
2. Done: the markers, with tests that they save what `cad_values` saves.
3. Open: switch `solidcraft-values` and kernel-api to scx-num in one change. The other kernels convert,
   and points and vectors become different types. A `normalized()` that gives a vector today gives a
   unit vector then.
4. Open: take the loose profile types from scx, and build scx-planar's regions from them.
5. Open: remove the parts of `crates/math` that scx-num covers.

Results may move in the last bits at step 3.
