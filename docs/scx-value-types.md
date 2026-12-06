# SolidCraft's value types: scx-num throughout

Decided 2026-12-06 on branch `scx-prototype`. This replaces the earlier "keep cad_values" recommendation.

## Decision

SolidCraft uses scx's simple value types throughout: the app, the feature crates and `crates/kernel-api`. Other kernels behind kernel-api (OCCT, the probe kernel, solidcore while it remains) convert from scx's types themselves.

- "Simple types" means scx-num's plain maths types (Vec2, Vec3, Point2, Point3, unit vectors) plus loose, unchecked profile data. Checked types (`scx_brep::Brep`, `scx_planar::Region`/`Segment`, anything tied to a `Resolution`) stay inside scx calls.
- SolidCraft reaches them through one crate of its own, `solidcraft-values`. It re-exports scx's types and holds the few SolidCraft-only ones, such as the loose sketch plane. Today it re-exports `cad_values`.

## Why this changed

The earlier recommendation rested on three things that no longer hold:

1. **"scx has no serde, and the orphan rule blocks adding it."** SolidCraft encodes scx's types itself with `serde_with`'s `serde_as`: marker types in `solidcraft-values` (for example `Arr` for `[x, y, z]`) implement `SerializeAs`/`DeserializeAs`/`JsonSchemaAs` for scx's types, and each saved field names its marker (`#[serde_as(as = "Option<Vec<Arr>>")]`). The wire format stays SolidCraft's, an unannotated field fails to compile, and no scx change is needed.
2. **"scx-num belongs to a kernel."** scx is meant to be a mostly public API whose components are reused on their own, and scx-num is a generic maths library. `docs/design/kernel-layer.md` wants value types in a crate that belongs to no kernel. A dependency-free maths crate meets that.
3. **"Convert at the adapter."** SolidCraft will call scx for many operations outside the kernel seam (sketches, projections, curve queries, display plans, threads, measuring). With solidcore's types gone, the app would convert at every one of those calls. Using scx's types puts the conversions on the other kernels instead, which are fewer and smaller.

## What SolidCraft asked scx for

Handed to the scx agent as https://gist.github.com/brett19/67b63d89db89632dee0030a896a03806:

- **R1 (not blocking):** an optional generic `serde` feature on scx-num for scx's other users. SolidCraft won't use it.
- **R2:** a crate of loose profile data on scx-num alone (Seg2, Loop2, a region with holes, Bézier to degree 9, conics of any weight), losslessly readable and constructible. No serde needed.
- **R3:** scx-num's simple types as stable public API: readable fields, `const fn new`, operators. SolidCraft's encoders rest on these.
- **R4:** Display, a list of maths SolidCraft has that scx-num lacks, and a statement on numerics.

## Order

1. Add `solidcraft-values` as a re-export of `cad_values`, and move every import to it.
2. Add the `serde_as` markers in `solidcraft-values`, matching today's saved forms, with round-trip tests against saved designs.
3. Switch `solidcraft-values` and kernel-api to scx-num in one change. The other backends convert, and each remaining direct solidcore call converts through a small SolidCraft trait (the orphan rule forbids `From` between two foreign crates). New code in the direct-call migration uses the final types.
4. When R2 lands, take the profile types from scx's crate, and move the adapter's profile conversion onto scx-planar's constructors.
5. Retire the parts of `crates/math` that scx-num covers.

## Costs we accept

- About 850 saved fields carry a `serde_as` annotation. A script adds most; the compiler finds the rest.
- About 1,500 `.normalized()` sites become `Option<UnitVec3>` instead of `Option<Vec3>`, and points and vectors split. The switch has to settle these by hand where a script can't.
- Results may move in the last bits, so golden files will be refreshed.
- SolidCraft follows scx-num's API changes until scx publishes (R3 asks for this to be stable).
