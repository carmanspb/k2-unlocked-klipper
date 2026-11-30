# K2 Unlocked Klipper agent instructions

This fork is part of K2 Unlocked. Follow the [main AGENTS.md](https://github.com/carmanspb/k2-unlocked/blob/main/AGENTS.md). Prefer `../k2-unlocked/AGENTS.md` after verifying that the sibling's Git remote identifies `carmanspb/k2-unlocked`. Use GitHub if the local file is unavailable. Report when neither source is accessible.

## Klipper-specific rules

- Keep Klipper host and controller integration here. Put reusable printer profiles and shared macros in `k2-unlocked-config`. Keep K2-specific technical documentation in [`docs/K2-adaptation/`](docs/K2-adaptation/README.md).
- Verify that `origin` identifies `carmanspb/k2-unlocked-klipper`. Target `master` for standalone K2 PRs and the dependency branch for stacked PRs. Follow the [contribution guide](docs/CONTRIBUTING.md) for coding conventions and commit sign-off.
- For K2 behavior changes, run `python3 -m unittest discover -s test/k2 -v` in the Klipper environment. Use the [integration verification guide](docs/K2-adaptation/integration-verification.md) and [CI build workflow](.github/workflows/build-test.yaml) for applicable host, configuration, and MCU build checks.
- Keep software verification and printer qualification separate. Follow the [hardware qualification guide](docs/K2-adaptation/hardware-qualification.md) and get task-specific authorization before live printer checks.
