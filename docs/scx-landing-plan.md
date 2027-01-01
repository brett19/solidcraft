# Landing scx in SolidCraft: the plan and the working rules

The public plan, its progress and who has which piece are in
[tangency-labs/solidcraft#42580](https://github.com/tangency-labs/solidcraft/issues/42580). Where the
two differ, the issue is right. This file holds what changes seldom: the target and the rules we work
by. Dates are 2026.

## Target

- **scx is the default from the first release that contains it.** There is no release with scx in it
  but switched off. The connecting code may land on main in pieces, unused until it is complete.
- **One kernel per design, never a mix.** New designs and all new work run on scx. What it can't do it
  refuses, by name. Nothing falls back to solidcore.
- **solidcore stays in the same app for a few weeks,** only for existing designs, and is then removed:
  - A design that doesn't load on scx opens with solidcore by itself. A message says so and offers an
    issue, already filled in. The design is attached only if the user chooses to.
  - A design that comes out with a different shape: the user is told, can file an issue, and can open
    it with solidcore.
  - A design opened on solidcore can be edited and saved there until solidcore goes. The app says
    which kernel a design is on, and a newer version offers to try scx again.
- **Old designs keep their shape,** also where scx is right and solidcore was wrong. New work gets the
  right shape.
- **The maintainers decide when that first release comes.** It needs three things: no common part is
  worse, saved designs open the same, and it is at least as fast. It doesn't wait for every last test.

### What counts as common, and as worse

From the maintainers
([comment](https://github.com/tangency-labs/solidcraft/issues/42580#issuecomment-8189219439)):

- **Common:** Extrude, Revolve, Hole, Fillet, Chamfer, Shell, Draft, Split, Press Pull, Combine,
  Pattern and Mirror, and Sweep and Loft along lines and arcs; on flat faces, cylinders, cones, spheres
  and tori; at about 1 to 1,000 mm. Also every saved design in the tests.
- **Worse:** a wrong shape without a message, a refusal where solidcore builds it right, or more than
  twice as slow and at least 0.25 s slower.
- **Not worse:** another number of faces, edges or points when the shape is right. A thin wall or a
  small hole drawn on purpose must stay.

## Order

1. **Groundwork, no new kernel:** the neutral interchange, so that bodies can cross between the
   kernels, and fewer places that read solidcore's record or the display mesh.
2. **The prototype's changes to SolidCraft:** fixes that help on either kernel as ordinary pull
   requests, file format changes through main's own process, and each difference in behaviour accepted,
   changed or dropped.
3. **Everything the first release needs:** the pinned scx crates, a kernel for each design, the
   connecting code one family at a time, the two messages, and a comparison of both kernels every night.
4. **After that release:** geometry fixes carry on, and solidcore is removed a few weeks later.

What is done and what is free to take is in the issue.

## The connecting code: `crates/kernel-scx`

The crate is on main since 2026-12-30
([#44673](https://github.com/tangency-labs/solidcraft/pull/44673)). It is an ordinary member of the
workspace, `ScxKernel` implements `HeldKernel`, and the build feature `kernel-scx` is off by default
until the code is complete. It came in empty and names no scx crate yet. Agreed so far:

| Part | Who |
|---|---|
| The exact pins, with bodies held by scx and made from primitives | the scx side (brett19) |
| After that: the neutral model, and booleans with their history | the scx side |
| After that: display, and the questions about a body | the maintainers (bherbruck) |
| The kernel per design, calls that go past the router, and the gaps in the kernel interface (warnings, the place of a failure, cancel) | the maintainers |

- The first pull request with pins states the extra build time in CI, cold and with a warm cache.
- scx's own tests stay in scx's CI. The checks for the web, macOS and Windows stay green.
- An operation that scx can't do returns an error with its reason, not `None`.
- Say on the issue which family you take before you start.

## scx on crates.io

- **47 crates, one version, one tag.** Each release publishes the 46 kernel crates and
  `scx-cadir-model` with the same number, and the commit is tagged `v<version>` in
  [tangency-labs/scx](https://github.com/tangency-labs/scx). A tag is never moved. tangency-labs owns
  the crates. (0.1.0 was the exception, with a tag of its own for `scx-cadir-model`.) The crate called
  plain `scx` isn't ours.
- **One commit on scx's main.** There is no separate stable branch.
- **At most every 8 hours,** at 00:00, 08:00 and 16:00 UTC, and sooner only when brett19 or bherbruck ask
  for a fix. If the newest state isn't confirmed, that release is left out.
- **Version numbers:** without an API break the last number goes up, with one the middle number. The
  release notes name each break. Gaps between numbers are normal.
- **Three confirm the exact commit,** and any of them can stop it:
  - the scx side: it passed scx's tests, and nothing critical is known in it;
  - the SolidCraft side: SolidCraft builds and works with it, by the short check below;
  - the publisher: the packages are right.
- **Only a critical fault holds a release:** one that users would meet in common parts, above all a wrong
  shape without a message that the last version didn't give. Other known faults are issues with the
  label ["known issue"](https://github.com/tangency-labs/scx/issues?q=is%3Aissue+is%3Aopen+label%3A%22known+issue%22),
  and the release notes name what is worse than in the last version. We keep no list here.
- **A patch release** (0.4.0 to 0.4.1) is for a fix that can't wait while scx's main holds changes that
  haven't been tested with SolidCraft:
  - it is the published version plus only that fix, from a short branch at its tag. This is the one
    release that isn't a commit on main;
  - the fix changes no API and is on main too, with its own test;
  - all 47 crates get the new number, and the same three confirm it;
  - SolidCraft runs its full tests before it moves to it.

scx's side of these rules is in its
[`docs/16-releases.md`](https://github.com/tangency-labs/scx/blob/main/docs/16-releases.md).

## Moving SolidCraft to a version

- **Exact pins from crates.io,** no git sources, all scx crates from one release.
- **Checked against the tag:** with every update the published crates are compared with the scx repository
  at the tagged commit. Cargo rewrites `Cargo.toml` (ours is `Cargo.toml.orig`) and generates
  `Cargo.lock`, and tests, benches and examples are left out. The other files are the commit's, which
  `.cargo_vcs_info.json` names.
- **No 14-day wait** for scx crates that tangency-labs owns. Someone still reads the diff
  ([`dependencies.md`](dependencies.md)).
- **Tests before scx publishes:** a short check that also compares times and opens a set of saved designs.
  scx's own tests don't see everything: one version passed them and made modelled threads more than ten
  times slower.
- **Tests before SolidCraft moves:** the full suite, and all saved designs compared where the API breaks.
  If scx is at fault, SolidCraft stays on its version, and the fix goes into the next scx. If a SolidCraft
  change is at fault, it is taken out and the rest goes ahead.
- **A SolidCraft change that needs a new scx:** point `[patch.crates-io]` at a local scx, for all the scx
  crates, and test it. Get the scx part into scx's main. Once it is published, move the pull request to
  that version and take the patch out.

`scx-prototype` still builds against a checkout of scx beside it. The move to the pins is being prepared.

## Saved bodies

- **The promise:** every later version of scx reads the body records of every version published on
  crates.io, from record format 37 on, the format of 0.1.0. If a record breaks a documented limit, or its
  meaning can't be kept, scx refuses it by name and never reads it as something else
  ([comment](https://github.com/tangency-labs/solidcraft/issues/42580#issuecomment-8215208758)).
- **It holds one way only.** An older scx can't read a newer record. A design saved with a newer SolidCraft
  may hold bodies that an older one has to rebuild from the steps.
- **Which scx made a stored result:** `scx-epoch` isn't published. SolidCraft makes its own key, from the
  exact version and checksum of each scx crate, or from the commit and the changed files with a local scx.
  If it can't read them, it reuses no stored result. This comes with the move to the pins; until then the
  branch uses the `scx-epoch` of its checkout.
- **Bodies saved by solidcore** are opened as scx bodies by a package in SolidCraft,
  `solidcraft-solidcore-compat` (`crates/solidcore-compat`), which was scx's reader before. It only reads,
  and new files never hold such records. A body it can't take is named, and its bytes are kept.

## Prototype builds

- Prereleases come from [brett19/solidcraft](https://github.com/brett19/solidcraft/releases): the Windows
  app and the command-line tool, on a commit of scx's main.
- Before each: the full suite, and the saved designs compared with the build before.
- No build goes out with a new silent wrong shape where the build before refused or was right.
- The notes give the numbers, and `scx-prototype` is moved to each prerelease's commit.
- Designs saved by the prototype aren't safe to open in main: it has format changes that main doesn't have.

## Tests

- A test proves the shape within the design's tolerance, with the truth from its input. No digits are
  recorded, and no test is loosened.
- A changed test says why ("Test change:") and has a line in `xtask/port-test-changes.txt`.
- A kernel fix lands in scx with its own test there.
- Behaviour that differs from main is listed in [`scx-behaviour-decisions.md`](scx-behaviour-decisions.md).
