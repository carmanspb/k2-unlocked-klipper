# Configure release branches

Use this procedure to enable protected development and stable branches for K2 Unlocked.
The repository owner reviews and applies the rulesets after the workflows are available.

1. Install the CI and release branch workflows on `develop` and `main` through reviewed pull requests.
2. Verify the application checks on both branches and the **Release branches / Check promotion source** check on a promotion PR.
   A same-repository `develop` promotion must pass. A different source branch must fail.
3. In **Settings → Rules → Rulesets**, import the three JSON files under `.github/rulesets/` whose names start with `k2-`.
   Review overlapping rulesets and preserve existing owner access restrictions and upstream branch protections.
4. Confirm the owner is the sole repository administrator and disable auto-merge.
5. Verify that `develop` accepts feature PRs and `main` accepts merge-commit promotions from `develop`.
   Confirm both branches reject direct pushes, force pushes, and deletion.

The owner access ruleset reserves branch updates for administrators. The separate
PR and required-check rulesets apply to administrators as well.
Upstream branches such as `master` retain their existing synchronization procedure.

Continue using the existing release preparation workflow until the coordinated
candidate workflow is installed. Its source branch restrictions are independent
of these branch protection checks.

The stable ruleset accepts checks on the reviewed development head without
requiring `main` to be merged back into `develop` after each promotion. Keep
merge commits for promotions so the released development commits remain in
the stable history. Development PRs still require an up-to-date base.
