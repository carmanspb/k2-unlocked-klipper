# K2 Unlocked Klipper agent instructions

Start with the [shared K2 Unlocked agent instructions](https://github.com/carmanspb/k2-unlocked/blob/develop/AGENTS.md) and follow the linked guides for your task. Use `../k2-unlocked/AGENTS.md` when the sibling checkout belongs to `carmanspb/k2-unlocked` and reflects the current `develop` guidance. Otherwise, use GitHub. Report when neither source is accessible.

Use the [upstream Klipper contribution guide](docs/CONTRIBUTING.md) for coding conventions and commit sign-off. If upstream guidance conflicts with K2 Unlocked guidance, follow K2 Unlocked guidance for work in this fork. Follow upstream contribution rules when submitting work upstream.

## Klipper-specific rules

- Keep Klipper host and controller integration here. Put reusable printer profiles and shared macros in `k2-unlocked-config`. Keep K2-specific technical documentation in [`docs/K2-adaptation/`](docs/K2-adaptation/README.md).
- Use plain descriptive G-code helper names, such as `PRINT_WARMUP`, without a project prefix. Preserve standard slicer-facing commands such as `M191`. Avoid digits inside macro names because Klipper's command parser may truncate them. When renaming a helper, update its registration and all config callers together.
- Verify that `origin` identifies `carmanspb/k2-unlocked-klipper`. Target `develop` for standalone K2 PRs and the dependency branch for stacked PRs.
- For K2 behavior changes, run `python3 -m unittest discover -s test/k2 -v` in the Klipper environment. Use the [integration verification guide](docs/K2-adaptation/integration-verification.md) and [CI build workflow](.github/workflows/build-test.yaml) for applicable host, configuration, and MCU build checks.
- Keep software verification and printer qualification separate. Follow the [hardware qualification guide](docs/K2-adaptation/hardware-qualification.md) and get task-specific authorization before live printer checks.

- Follow the [shared package release pipeline](https://github.com/carmanspb/k2-unlocked/blob/develop/docs/development/package-releases.md) for release preparation and publication.
