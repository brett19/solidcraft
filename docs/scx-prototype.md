# The scx prototype: SolidCraft on the scx kernel

`scx-prototype` in [brett19/solidcraft](https://github.com/brett19/solidcraft/tree/scx-prototype) is
SolidCraft with [scx](https://github.com/tangency-labs/scx) as its only geometry kernel. It shows what
works on scx and what doesn't, and it is where the pieces for SolidCraft's main come from. It isn't
merged as a whole: the way into main, and how far it is, are in
[tangency-labs/solidcraft#42580](https://github.com/tangency-labs/solidcraft/issues/42580).

**Builds:** the [prereleases](https://github.com/brett19/solidcraft/releases) have the Windows app and
the command-line tool. Their notes name the commit of scx they were built with and say what changed. Keep
a copy of a design before you save it with one: main can't be relied on to open it afterwards.

## How SolidCraft calls scx

- **`crates/kernel` calls scx directly.** The operations are in `crates/kernel/src/scx/` (`ScxKernel` is
  scx behind the interface of `crates/kernel-api`) and in the modules beside it. Other crates go through
  `solidcraft-kernel`. By themselves they use only scx's base crates, the maths and value types
  (`SCX_BASE` in `xtask/src/layers.rs`), and `cargo xtask layers` checks that.
- **A body is an scx body.** It stays the `scx_brep::Brep` that scx made, and its faces and edges are
  named by the history scx gives. It is encoded only to be stored or exported.
- **Calls run in a context** from `scx::with_cx` in `crates/kernel/src/scx/mod.rs`: a limit on the work,
  the user's cancel, and how much is proved.
- **"Certify geometry" sets how much is proved.** On is scx's `Proofs::Prove`. Off, as in new designs, is
  `Proofs::Sample`: some bounds and decisions are sampled, and those faces count as unchecked until
  a check of the body proves them. Tests prove, unless they ask to follow the design.
- **Nothing falls back to solidcore.** What scx refuses is the step's error, with scx's reason. What isn't
  connected yet fails as `unported`, from `crates/kernel/src/scx/gaps.rs`.

## Building and testing it

The branch takes scx from a checkout beside it, `../scx` (the paths are in the root `Cargo.toml`):

```sh
git clone -b scx-prototype https://github.com/brett19/solidcraft
git clone https://github.com/tangency-labs/scx
git -C scx checkout <commit>      # the one the newest prerelease names
cd solidcraft
cargo run --release -p solidcraft
cargo test --profile ci -p solidcraft-kernel
cargo xtask test                  # everything
```

What else a build needs is in [building.md](building.md). To try a change to scx, edit `../scx` and build
again. Results stored by another state of scx are then computed anew. A newer scx may need changes here
before it builds.

## Where things stand

- **Decisions:** [scx-behaviour-decisions.md](scx-behaviour-decisions.md) has each case where the branch
  behaves differently from main on purpose, and why.
- **Changes:** [scx-fork-changes.md](scx-fork-changes.md) lists by topic what the branch changed in
  SolidCraft. Changed tests are in [`xtask/port-test-changes.txt`](../xtask/port-test-changes.txt).
- **Plan:** [scx-landing-plan.md](scx-landing-plan.md) has the target and the rules, and
  [#42580](https://github.com/tangency-labs/solidcraft/issues/42580) the progress and who has what.
- **Known faults of scx:** its issues with the label
  ["known issue"](https://github.com/tangency-labs/scx/issues?q=is%3Aissue+is%3Aopen+label%3A%22known+issue%22).
