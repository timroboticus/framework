# framework (Rust module)

Robot-level API: robot definitions (differential drive) and their control interface
(`DriveCommand`). Sits on top of `engine` in the root `docs/architecture.md`.

This module follows the root `CLAUDE.md` (outside-in rule, conventions). Rules here add to it.

## Commands

- `task check`: must pass before every commit (fmt, clippy `-D warnings`, tests).
- `task fmt`: format.
- `task drive -- --seed N`: drive a robot with WASD in a generated arena.

## Rules

- The public API is what `README.md` documents. Update it in the same change as the code.
- Use `engine` only through its documented API, pinned by tag. Missing something? Change and
  release `engine` first, then bump the tag here.
- Depend on `bevy` directly (same version as engine) because Bevy's derives need it; take avian
  from `engine::avian3d`.
- Robots are controlled only through command components (`DriveCommand`), never by writing motor
  or physics state from outside: a future policy uses the same interface as the keyboard.
- Robot behaviour gets a headless test in `tests/` (see `tests/drive.rs` for the pattern).
- Physics stability rules (substeps, collider overlap, inertia ratios) are in engine's `CLAUDE.md`.
