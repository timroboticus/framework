# framework (Rust module)

Robot-level API: robots built from catalog parts (design files, mounts, spawning as body trees)
and firmware building blocks. Sits on top
of `engine` in the root `docs/architecture.md`.

This module follows the root `CLAUDE.md` (outside-in rule, conventions). Rules here add to it.

## Commands

- `go-task check`: must pass before every commit (fmt, clippy `-D warnings`, tests).
- `go-task fmt`: format.
- `go-task rover -- --controller keyboard|avoid --seed N`: the parts-built rover.

## Rules

- The public API is what `README.md` documents. Update it in the same change as the code.
- Use `engine` only through its documented API, pinned by tag. Missing something? Change and
  release `engine` first, then bump the tag here.
- Depend on `bevy` directly (same version as engine) because Bevy's derives need it. Physics goes
  through engine's `scene` (bodies, joints, geoms), never MuJoCo directly.
- Robots are controlled only through their inputs, never by writing motor or physics state from
  outside: through its firmware (`Controller`) and `Radio`. A future policy uses the same
  interface as the keyboard.
- Robots stay physical: masses, sizes, materials and electrical limits come from the catalog;
  every support is a real part touching what it holds. Fix behaviour in the design or firmware
  (as a real builder would), not with fudge factors.
- Robot behaviour gets a headless test in `tests/` (see `tests/rover.rs` for the pattern).
- Physics modelling rules are in engine's `CLAUDE.md`.
