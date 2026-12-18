# framework (Rust module)

Robot-level API: robots built from catalog parts (design files, mounts, spawning), firmware
building blocks, and the simple diff-drive robot with its `DriveCommand` interface. Sits on top
of `engine` in the root `docs/architecture.md`.

This module follows the root `CLAUDE.md` (outside-in rule, conventions). Rules here add to it.

## Commands

- `task check`: must pass before every commit (fmt, clippy `-D warnings`, tests).
- `task fmt`: format.
- `task rover -- --controller keyboard|avoid --seed N`: the parts-built rover.
- `task drive -- --seed N`: drive the simple robot with WASD in a generated arena.

## Rules

- The public API is what `README.md` documents. Update it in the same change as the code.
- Use `engine` only through its documented API, pinned by tag. Missing something? Change and
  release `engine` first, then bump the tag here.
- Depend on `bevy` directly (same version as engine) because Bevy's derives need it; take avian
  from `engine::avian3d`.
- Robots are controlled only through their inputs, never by writing motor or physics state from
  outside: a parts-built robot through its firmware (`Controller`) and `Radio`, the simple robot
  through `DriveCommand`. A future policy uses the same interface as the keyboard.
- Parts-built robots stay physical: masses, materials and electrical limits come from the
  catalog; fix behaviour in the design or firmware (as a real builder would), not with fudge
  factors.
- Robot behaviour gets a headless test in `tests/` (see `tests/rover.rs` for the pattern).
- Physics stability rules (substeps, collider overlap, inertia ratios) are in engine's `CLAUDE.md`.
