# AGENTS.md — Engineering Rules for RustRbo

All autonomous agents and human contributors working in this repository **must** follow these rules.

## 1. Safety & Zero-Panic Policy

- Every production crate **must** include at the top of `src/lib.rs` (and `src/main.rs`):
  ```rust
  #![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]
  ```
- Never use `unwrap()`, `expect()`, `panic!()`, `todo!()`, or unchecked slice indexing (`slice[i]`) in non-test production code. Prefer `.get()` / `.get_mut()`, saturating/checked arithmetic, and explicit `Result` / `Option` handling.
- In System 0 hot paths (`core`, `safety`, `control`, `estimation`, `hal`), avoid heap allocations per tick. Use fixed-capacity arrays or pre-allocated buffers.

## 2. `no_std` & Units Discipline

- `crates/core` (`rustrbo-core`) **must** compile with `--no-default-features` (`#![no_std]`).
- All physical quantities **must** use strongly-typed SI newtypes from `rustrbo-core` (`Meters`, `Radians`, `MetersPerSecond`, `RadiansPerSecond`, `MetersPerSecondSq`, `NewtonMeters`, `Volts`, `Amperes`, `Seconds`, `TimestampNs`). Never pass bare `f32`/`f64` for ambiguous physical units in public APIs.
- Use `libm` instead of `std::f64` math in `no_std` crates.
- All public message, configuration, safety, and telemetry structs **must** derive or implement `serde::Serialize` and `serde::Deserialize`.

## 3. Scope Discipline

- Work on **one milestone at a time**, matching `ROADMAP.md`.
- Keep changes minimal and strictly scoped to the crates required by the current milestone.
- Do not break existing `rustrbo-core` contracts without updating every affected downstream crate and test in the same commit.
- Never hardcode robot dimensions, actuator limits, PID gains, or sensor timeouts—place them in `rustrbo-config` and TOML files under `configs/`.

## 4. Definition of Done (Every Milestone)

Before marking a milestone complete in `ROADMAP.md` or committing:

1. `cargo check -p rustrbo-core --no-default-features` exits `0`.
2. `cargo clippy --workspace --all-targets -- -D warnings` exits `0` with zero warnings.
3. `cargo test --workspace` exits `0` with all tests passing.
4. Update `ROADMAP.md` (check off the completed milestone `[x]`) and `PROGRESS.md` (add summary, verification status, test count, and next milestone).
5. Create a clean, descriptive git commit (`feat: ...`, `chore: ...`, `docs: ...`) containing only the milestone's changes.
