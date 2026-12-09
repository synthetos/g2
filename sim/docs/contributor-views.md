<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Motion views for fork pull requests

Same-repository pull requests and pushes are published by `g2core-sim` (`sim.yml`, job `publish-motion`)
exactly as before. A pull request from a fork is simulated by the same workflow, with no credentials. Its
motion view is published only after a maintainer applies the **`publish-g2view`** label.
`g2view-contributor` (`.github/workflows/sim-contributor.yml`) handles that publication and the view's
removal.

The workflow is **off** until the repository variable `G2VIEW_CONTRIBUTOR_PREVIEWS` is `true`. It must stay
off until the g2view service implements the routes below.

## What happens

| Event | Result |
|---|---|
| Fork simulation completes, PR not labeled | Nothing beyond the simulation and its 7-day Actions artifact. No identity token and no service call. |
| Label applied by a maintainer (before or after the simulation finished) | The newest completed run for the PR's current head is validated and published, and the PR comment is written. |
| Label applied by someone without admin, maintain or write access, or by an app or bot | Refused. Any existing view is removed. |
| New push | The old view is removed immediately. When the new head's simulation completes, it is published. |
| Re-run of the simulation for the same head | Replaces the view (one view per PR). |
| Label removed, PR closed | View removed. The comment says why. |
| 14 days after publication | View removed. The same head under the same label event is not republished. A maintainer must remove and re-apply the label. Reopening a closed PR also needs a fresh label. |
| Every 6 hours (`schedule`) | Reconcile: removes any expired, closed, unlabeled or superseded view the service still lists, and retries removals that were interrupted. It never publishes. |

A run counts as a source only if all of the following hold:
- It belongs to workflow `.github/workflows/sim.yml` (matched by workflow id and path) for a `pull_request` event in this repository.
- Its head repository, branch and SHA equal the PR's current head as the API reports it.
- It has completed with conclusion `success` or `failure`. A failing gate still has measurements worth seeing, but cancelled and timed-out runs do not count.
- Its unexpired `motion-view-inputs` artifact belongs to that run and that head.

Anything else fails closed.

## Trust boundary

- The fork's simulation job (`regression`) has only `contents: read`. It uploads `motion-view-inputs` as data.
- `g2view-contributor` never checks out or runs code from a pull request. Its decision script is
  `sim/scripts/contributor_view.py`, sparse-checked-out from the **default branch**. The publisher and verifier
  come from the g2emu commit pinned in the workflow. Every job runs under `python3 -I`.
- `resolve` has `contents: read` and `pull-requests: read`.
- `sync` and `reconcile` add `actions: read` (to download the artifact), `pull-requests: write` (to write the comment) and `id-token: write` (for the service).
- Identity comes from the API only: repository, PR number, head SHA, base SHA, source workflow, run id, attempt, conclusion, artifact-to-run association, label state, who applied the label, and that person's repository role.
  - g2emu `fork_report.verify` replaces the artifact's repository, commit, base commit and PR fields with these values.
  - It also re-validates every measurement and discards unknown fields.
- Before the upload, after the upload and before the comment, the script re-reads that state. If anything changed, it does not comment and it revokes.
- The artifact is untrusted and is never extracted by a general-purpose tool. Each zip entry is checked and then written with mode 0600 under a name the script builds itself. Only these are accepted:
  - `run-summary.json` (at most 256 KiB)
  - `view-objects/sha256/<64 lowercase hex>`, each a single complete gzip member (at most 8 MiB stored and 64 MiB expanded)
- Every link, directory, device file, encrypted entry, other compression method, duplicate, traversal path or other name is refused. Totals are capped at:
  - 32 MiB for the zip, both as reported by the API and as downloaded
  - 5,000 files
  - 32 MiB of stored objects (the **hard per-view cap**)
  - 256 MiB expanded
- The download redirect is followed without the GitHub token and only to a plain HTTPS address.
- Pictures are SVG and are checked against the g2emu allowlist before upload. The service serves them under its own content-security policy.

GitHub keeps at most one *pending* run per concurrency group and cancels older pending runs. For that reason no run trusts its own triggering event. Every run converges the PR on the state the API reports: it publishes the current head or it revokes. Whichever run is last, or the next reconcile, gives the right result, and a cancelled run cannot leave a stale view that nothing removes.

## Service contract this depends on (synthetos/g2view)

Not implemented by g2view `cce53f0`; tracked separately. The client refuses to upload if the listing route
is absent.

- A `contributor` area. The Worker assigns it only to identity tokens whose `job_workflow_ref` is
  `synthetos/g2/.github/workflows/sim-contributor.yml@refs/heads/edge-preview`.
  - Objects are referenced per PR, so removing one PR never deletes bytes another run still uses.
- Expiry: 14 days from storage, enforced on every read (runs, objects, pictures, listings). Writes never
  extend it.
  - A Worker cron physically deletes expired runs and unreferenced objects.
  - An R2 lifecycle rule on `contributor/` at 15 days is the backstop. Adding it is a live bucket setting and needs Riley's approval.
- `DELETE /runs/<owner>/<repo>/pr/<n>`: idempotent (200 or 204). Removes that PR's contributor runs, index rows and unreferenced objects.
  - It records a fence at the caller's workflow run id. A later write from a run id at or below the fence is refused, so a re-run or a late, cancelled publication cannot revive a removed view.
- Storing a contributor run for a PR removes that PR's older contributor runs.
- `GET /contributor/<owner>/<repo>` (authenticated) returns `{"pull_requests": [{"number", "run", "expires_at"}]}`.

**Cleanup bound:**
- The view becomes unreadable at expiry, or as soon as the removing run's `DELETE` succeeds.
- An interrupted removal is retried by the next reconcile, within 6 hours.
- Stored bytes are deleted by the Worker cron, with the 15-day lifecycle rule as backstop.

## Storage and cost

Measured on run 47465829430 (88 programs): `motion-view-inputs` was 3.24 MB zipped, with 1,162 objects. The objects were 2.99 MB stored and 41 MB expanded, and the summary was 62 KB. An earlier run was 1.3 MB zipped.

- **Retained by the service:** active labeled fork PRs × bytes per view, each view at most 14 days. Typically about 3 MB per view; never more than 32 MiB (the hard cap). For example, 5 labeled PRs hold about 15 MB, which is about 210 MB-days over a full 14 days. Worst case is 160 MiB.
- **Operations per publication:** up to one write per missing object (about 1,160), about 10 presence requests and one run write. A removal performs about the same number of deletes plus listings.
- **Actions artifacts:** every fork simulation now retains `motion-view-inputs` for 7 days, labeled or not. That adds about 1.3–3.2 MB per fork run to Actions artifact storage.
- **Transfer:** each publication downloads one artifact into the runner and uploads the objects.
- **Runner time:**
  - `resolve`: about 10 seconds per fork simulation that completes, labeled or not (it reads the label from the API and stops), and per label, close, reopen or push event on a labeled PR.
  - `sync`: publication takes about as long as the same-repository `publish-motion` job.
  - `reconcile`: runs every 6 hours.
- **Same-repository publication:** unchanged in path, retention (the existing 30-day `preview` area) and cost.

No dollar figure is given here. Convert with the current Cloudflare R2 and GitHub Actions rates when approving activation.

## Activation and rollback

Activation needs all of the following, in order. Each needs Riley's approval:
1. The g2view contract above is deployed.
2. The R2 lifecycle rule is added.
3. This change is merged to the default branch. `workflow_run` and `schedule` run only from there.
4. The `publish-g2view` label is created.
5. `G2VIEW_CONTRIBUTOR_PREVIEWS=true` is set.

`G2VIEW_SERVICE` is shared with `publish-motion`.

**Rollback:**
- Set `G2VIEW_CONTRIBUTOR_PREVIEWS` to anything but `true`. Every job is then skipped.
- Existing contributor views still expire under the service's own expiry. To remove them sooner, call the service's `DELETE` route for each listed PR.
- Reverting the `sim.yml` change only stops fork runs from retaining the artifact.

## Tests

`sim/scripts/test_contributor_view.py` runs in the regression job's `ci.py tests`. It simulates GitHub and the service in memory and uses the real pinned g2emu verifier, renderer and store. It covers:
- label gating
- provenance binding
- size and format bounds, with inert hostile zip fixtures
- the lifecycle races above
- expiry without revival
- interrupted-cleanup retry
- workflow permissions and checkout sources
