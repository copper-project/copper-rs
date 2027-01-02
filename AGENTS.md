# Copper agent guidance

Copper is a Rust robotics runtime/SDK with compile-time task graphs, deterministic
replay, unified logging, and `std`/`no_std` targets.

## Skills

Before relevant work, read the applicable `SKILL.md`:

| Work | Skill |
|---|---|
| Architecture / reading apps | `copper-arch` |
| Rust / documentation / console or UI style | `copper-coding-style` |
| Core / runtime changes | `copper-core-dev` |
| Public traits, adapters, config policies | `copper-api-flavor` |
| Sources, tasks, sinks, bridges | `copper-component-design` |
| RON config | `copper-ron-config` |
| Build, checks, justfiles, releases | `copper-workflow` |
| Proc-macro failures | `copper-macro-debug` |
| Runtime debugging / logs / replay | `copper-debug-replay` |

Use discovered skills; otherwise read `<skill>/SKILL.md` from
[copper-project/copper-rs-skills](https://github.com/copper-project/copper-rs-skills).
If the skill cannot be accessed, report it before dependent work. Setup is
documented in the repository's [README](https://github.com/copper-project/copper-rs-skills#readme);
do not silently install skills.

## Always apply

- Never put explanatory prose or instructions in a UI. Use symbols, layout,
  hierarchy, and interaction first. Give every plot a readable title, axis
  labels, and units. Keep text to concise names, values, and actionable
  errors. Put explanations in documentation. Check the rendered UI at its
  intended size for clipping, overlap, and unreadable labels.

- Never pair gold and cyan anywhere in Copper unless the user explicitly requests
  this combination. This includes examples, twins, web pages, apps, terminal UI,
  charts, diagrams, documentation, and generated assets.

- Source authority: code > rustdoc/API > wiki/book. Start with `README.md`,
  `justfile`, and `CONTRIBUTING.md`; narrative docs live in `../copper-rs.wiki`
  and `../copper-rs-book/book/src`.
- For APIs and formats introduced only on an unreleased branch or PR, proceed
  with breaking changes and call them out in the handoff. If a change affects
  a released version or a known deployment, confirm which APIs, formats, and
  existing user data must remain compatible.
- Treat missing units as a safety issue during design, implementation and
  review. For every physical value, identify the quantity and the unit at
  each boundary. If unclear, flag the exact field and ask before guessing
  (e.g. does thrust mean newtons or kilogram-force?).
- Use zero-cost `cu29-units` types throughout, including calibration axes,
  outputs, derivatives and messages. Extend `cu29-units` when support is
  missing. Keep raw scalars inside typed numeric kernels or at explicit
  conversion boundaries. Show units during inspection from static metadata.
- Preserve static typed wiring, deterministic replay, and `no_std`. Require
  explicit user approval for added hot-path copies, allocation, serialization,
  or latency; keep offline/debug costs outside the real-time path.
- Before a work pass, remove generated `Cargo.lock` files unless instructed
  otherwise; do not remove them as final cleanup.
- Run `just fmt` after each edit pass. Before pushing, run the narrowest relevant
  root verification target (default `just pr-check`; details in `copper-workflow`).

## Justfiles are user-facing

- Treat every justfile, including examples, components, imports, and generated
  templates, as a user-facing command menu. Keep recipes few, readable, and
  organized around operations users will repeat.
- Add a recipe only when you can name its intended user and recurring use.
  Prefer extending or parameterizing an existing workflow over adding another
  command. Keep workspace workflows at the root and app workflows with the app.
- Never commit one-shot patch validation, debugging checklists, or aliases for
  individual regression tests (for example, `metadata-rollover-check`). Run
  focused Cargo commands directly; keep maintained checks in existing test/lint
  suites or CI. Hiding a one-shot recipe does not make it appropriate.
- Keep recipe names and help comments concise. Review `just --list` for clutter
  when changing recipes, and update callers and documentation when removing one.
