# Prepare a component candidate

Use **Prepare component candidate** (`prepare-release.yml`) to prepare this
component for Package Feed without creating a metadata PR, tag, or release.
The coordinated release workflow can dispatch the same preparation automatically.

1. Select `develop` for an alpha or beta candidate, or `main` for stable.
2. Select the release channel. Leave **force-rebuild** disabled to reuse verified
   payloads with matching source, build recipe, architecture, and version.
3. Run the workflow and confirm that **Prepare component payload** succeeds.
4. Pass its `component-candidate` artifact to the coordinated dependency review
   and APK preparation flow. Review the resolved dependency map before APK builds.

For one-time migration, set the repository variable `K2_INITIAL_VERSION` to the
owner-selected initial `major.minor.patch` version. The **initial-version** input
can override it during setup. Subsequent versions are calculated automatically.
Alpha and beta numbers advance independently.

Stable preparation verifies a merged `develop` to `main` promotion and uses its
byte-identical development source as the artifact and canonical tag source.
The workflow runs on `main`. Documentation-only changes retain the existing
version and verified payload when the relevant source inputs match. The
workflow summary and manifest identify whether a new release is required.

The candidate contains payload archives, `component-manifest.json`, centralized
`release-metadata.json`, and categorized `release-notes.md`. Checksums and original
build provenance remain attached to reused bytes. The workflow uploads candidate
artifacts for 30 days; approved release assets provide durable storage separately.

If an unchanged version has no surviving verified payload, preparation fails.
A forced recovery rebuild must match the previously recorded payload checksum.
Prepare source or packaging fixes through a feature PR when the bytes differ.

The [coordinated K2 Unlocked release workflow](https://github.com/carmanspb/k2-unlocked/actions/workflows/prepare-selected-release.yml)
publishes verified artifacts after dependency approval and integration
validation. To rebuild for troubleshooting, run **Prepare component candidate**
with **force-rebuild**. GitHub Pages publication remains a separate manual action.

## K2 and upstream tags

The shared project registry selects `k2-v` for new K2 release tags in this fork.
Package versions remain numeric. Existing upstream `v` tags remain in history;
they do not select the initial K2 version. Set `K2_INITIAL_VERSION` before the
first K2 stable baseline. Existing owned legacy prereleases reserve their numbers.

Fetch upstream branches with `git fetch --no-tags upstream`; configure an existing
local upstream remote with `git config remote.upstream.tagopt --no-tags`. Do not
force-fetch or force-push release tags. The shared prefix providers, loader, and
publisher must deploy together before the first prefixed preparation.
