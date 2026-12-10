<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Motion views for pull requests

Every pull request, from this repository or from a fork, is simulated by `g2core-sim` (`sim.yml`) with no
credentials. Its motion view is published only after a maintainer applies the **`publish-g2view`** label.
`g2view-contributor` (`.github/workflows/sim-contributor.yml`) handles that publication and the view's removal.
An unlabeled pull request of either origin is simulated and nothing is published.

`publish-motion` in `sim.yml` publishes pushes to the default branch and manual runs only. It no longer
publishes or comments on pull requests.

The contributor workflow is **off** until the repository variable `G2VIEW_CONTRIBUTOR_PREVIEWS` is `true`. It
must stay off until the g2view contributor routes are deployed and allow-listed (see "Service contract").

## What happens

| Event | Result |
|---|---|
| Simulation completes, PR not labeled (either origin) | Nothing beyond the simulation and its 7-day Actions artifact. No identity token and no service call. |
| Label applied by a maintainer (before or after the simulation finished) | The newest run for the PR's current head is used if it succeeded. It is validated, published and the PR comment is written. |
| Label applied by someone without admin, maintain or write access, or by an app or bot | Refused. Any existing view is removed. |
| New push | The current view stays until the new head's simulation succeeds and replaces it. If the new head's simulation fails or has no artifact, the view is removed. |
| Re-run of the simulation for the same head | Replaces the view (one view per PR). |
| Label removed, PR closed | View removed. The comment says why. |
| 14 days after first publication under the current label | View expired. Neither a new push, a re-run nor a reopen republishes it. A maintainer must remove and re-apply the label. |
| Every 6 hours (`schedule`) | Reconcile: removes views of closed or unlabeled PRs, marks expired ones, enforces the label period and retries interrupted removals. It never publishes. |

A run counts as a source only if all of the following hold:
- It belongs to workflow `.github/workflows/sim.yml` (matched by workflow id and path) for a `pull_request` event in this repository.
- Its head repository, branch and SHA equal the PR's current head as the API reports it.
- It is the newest run and attempt for that head, and it completed with conclusion `success`. A failing gate, a cancelled or a timed-out run publishes nothing.
- Its unexpired `motion-view-inputs` artifact belongs to that run and that head.

Anything else fails closed.

## Expiry and replacement

The service sets a view's expiry at the first commit after the PR has no view: 14 days later. Replacing the view
(new push, re-run) keeps that expiry. The service's answer is the only source of the date in the PR comment.

`DELETE` resets the service's period. So the client never removes a view because of a new push alone: a push
keeps the 14 days running rather than restarting them. (This is a policy choice; the service also supports
removing and republishing on every push, which would restart the period. Riley decides at review.) It removes
it only when the newest head has no successful simulation to show, or the PR is closed or unlabeled.

After such a removal the label period still runs from the first publication. The comment's state record
(`period_ends`) carries it, and every later publication under the same label event keeps the earlier of the two
dates. When it passes, `sync` or `reconcile` removes the view even if the service would keep it longer.

After the service's own expiry, it answers `410` until a `DELETE`. Under the same label event, the client
records the expiry and stops. After a maintainer re-applies the label (a new label event), the client
removes the stale record and publishes once. Reopening a closed PR needs a fresh label for the same head.

## Trust boundary

- The simulation jobs (`regression`, `sanitizers`) have only `contents: read`. `regression` uploads `motion-view-inputs` as data for every pull request.
- `g2view-contributor` never checks out or runs code from a pull request.
  - Its decision and publication code is `sim/scripts/contributor_view.py`, sparse-checked-out from the **default branch**.
  - The verifier, renderer, closure and picture helpers come from the g2emu commit pinned in the workflow. This is the same commit as the `sim/tools` submodule; a test checks that.
  - Every job runs under `python3 -I`.
- `resolve` has `contents: read` and `pull-requests: read`. It requests no identity token.
- `sync` and `reconcile` add `actions: read` (to download the artifact), `pull-requests: write` (to write the comment) and `id-token: write` (for the service).
- Identity comes from the API only: repository, PR number, head SHA, base SHA, source workflow, run id, attempt, conclusion, artifact-to-run association, label state, who applied the label, and that person's repository role.
  - g2emu `fork_report.measurements` re-validates every measurement and discards unknown fields.
  - The script then sets the repository, commit, base commit and PR fields from those API values.
- Order of a publication:
  1. Download, extract and verify the artifact.
  2. Plan every object (pack closure and pictures) and check it against the bounds. Nothing reaches the service before this.
  3. Begin a generation.
  4. Re-read the PR, label and source run. If the PR is no longer eligible, revoke; if anything else changed, start again.
  5. Upload, then commit.
  6. Re-read once more. If the PR became ineligible, revoke without commenting.
  7. Write the comment.

  A label removal either voids the generation (its `DELETE` runs before the commit) or is seen by step 4.
- The artifact is untrusted and is never extracted by a general-purpose tool. Each zip entry is checked and then written with mode 0600 under a name the script builds itself. Only these are accepted:
  - `run-summary.json` (at most 256 KiB)
  - `view-objects/sha256/<64 lowercase hex>`, each a single complete gzip member (at most 8 MiB stored and 64 MiB expanded), whose content must hash to its name
- Every link, directory, device file, encrypted entry, other compression method, duplicate, traversal path or other name is refused. Totals are capped at:
  - 32 MiB for the zip, both as reported by the API and as downloaded
  - 4,096 objects (the service's per-view limit) plus the summary
  - 32 MiB of stored objects in the artifact and in the upload (the **hard per-view cap**, below the service's 64 MB)
  - 256 MiB expanded
- The download redirect is followed without the GitHub token and only to a plain HTTPS address.
- Pictures are SVG and are checked against the g2emu allowlist before upload. The PR comment links them only by the run-bound address `/runs/<owner>/<repo>/<run>/i/sha256/<hex>.svg`; the service never serves a contributor picture from `/i/`.

GitHub keeps at most one *pending* run per concurrency group and cancels older pending runs. For that reason no run trusts its own triggering event. Every run converges the PR on the state the API reports. Whichever run is last, or the next reconcile, gives the right result.

## Service contract (synthetos/g2view)

The client follows "Contributor previews" in g2view `docs/contract.md` ([synthetos/g2view#1](https://github.com/synthetos/g2view/pull/1), reviewed at `3014f64`). `B` is `/contributor/<owner>/<repo>/pr/<n>`.

| Call | Use |
|---|---|
| `GET /contributor/<owner>/<repo>[?cursor=]` | Checked before any download, so an absent route refuses early. Read with every page up to `cursor: null` (at most 50 pages); a page may be empty while `cursor` is still set. Rows carry `number`, `run` (`pr-<n>-<32 hex>`, or `null`), `expires_at` (ISO, or `null`) and `open_generation`. |
| `POST B/generations` | Begin. The answer names the generation `<g>` and the run id `pr-<n>-<g>` the view will have; the client uses that id for the comment's links and pictures and never makes up its own. `409` means a newer run removed the view: stop. `410` means the period has ended. |
| `POST B/generations/<g>/present` | Batches of at most 128. |
| `PUT B/generations/<g>/o/sha256/<hex>` | Dependencies first, root indexes last. `409` means the generation was voided: stop. `413` refuses the view. |
| `PUT B/generations/<g>/run` | Commit; the body is the summary. `201` stores it; an identical retry answers `200` with `existing: true`. The answer's `run` must be the id from begin, and its `expires_at` is authoritative. `409` means the publication was removed, replaced, open over 6 hours or given a different summary. `410` means the period has ended. |
| `DELETE /runs/<owner>/<repo>/pr/<n>` | Removal. Idempotent. |

The client never calls the ordinary `PUT /o`, `PUT /runs` or `POST /objects/present` routes, which refuse a
contributor identity. Every publication gets a new id from the service, so a replacement never reuses one.

The allow-list entry the service needs at activation is:

```
"contributor": {"workflow": ".github/workflows/sim-contributor.yml", "events": ["workflow_run", "pull_request_target", "schedule"]}
```

The service requires `workflow_ref` (and `job_workflow_ref`, when present) to be
`synthetos/g2/.github/workflows/sim-contributor.yml@refs/heads/edge-preview`. So the jobs must stay in this file
and must not become a reusable workflow defined elsewhere.

**Cleanup bound:**
- A view becomes unreadable as soon as the removing run's `DELETE` succeeds, or at the service's expiry. The service checks this on every read.
- An interrupted removal is retried by the next reconcile, within 6 hours.
- A label period that ends before the service's own expiry (after a `DELETE` reset) is enforced by the next `sync` or reconcile, within 6 hours.
- The service deletes stored bytes of removed, replaced and expired views at once where possible, otherwise by its hourly cleanup (g2view `worker/README.md`). An uncommitted generation is void after 6 hours.

## Storage and cost

Measured on run 47465829430 (88 programs): `motion-view-inputs` was 3.24 MB zipped, with 1,162 objects. The objects were 2.99 MB stored and 41 MB expanded, and the summary was 62 KB. An earlier run was 1.3 MB zipped.

- **Retained by the service:** active labeled PRs (either origin) × bytes per view, each view for at most 14 days.
  - Typically about 3 MB per view; never more than 32 MiB (the hard cap).
  - While a replacement is being uploaded, a PR can briefly hold two views' worth, at most 64 MiB.
  - For example, 5 labeled PRs hold about 15 MB, which is about 210 MB-days over a full 14 days. Worst case is 160 MiB steady.
- **Operations per publication:** about 10 presence requests, up to one write per missing object (about 1,160), one begin and one commit. A removal is one `DELETE`; the service then deletes the objects. Listings: one or more pages per `sync` and per reconcile.
- **Actions artifacts:** every pull request simulation retains `motion-view-inputs` for 7 days, labeled or not. That is about 1.3–3.2 MB per run of Actions artifact storage.
- **Transfer:** each publication downloads one artifact into the runner and uploads the objects. Readers fetch from the service only while a view is live.
- **Runner time:**
  - `resolve`: about 10 seconds for each completed pull request simulation, labeled or not (it reads the label from the API and stops), and for each label, close, reopen or push event on a labeled PR.
  - `sync`: publication takes about as long as `publish-motion`.
  - `reconcile`: runs every 6 hours.
- Same-repository pull requests no longer publish into the 30-day `preview` area automatically. Their storage now follows the bounds above.

No dollar figure is given here. Convert with the current Cloudflare R2 and GitHub Actions rates when approving activation.

## Activation and rollback

Activation needs all of the following, in order. Each needs Riley's approval:
1. The g2view contributor routes are deployed and the allow-list entry above is added.
2. This change is merged to the default branch. `workflow_run` and `schedule` run only from there.
3. The `publish-g2view` label is created.
4. `G2VIEW_CONTRIBUTOR_PREVIEWS=true` is set.

Merging this change stops pull request publication from `sim.yml` at once, before step 4. Until the variable is set, no pull request
gets a motion view or comment.

`G2VIEW_SERVICE` is shared with `publish-motion`.

**Rollback:**
- Set `G2VIEW_CONTRIBUTOR_PREVIEWS` to anything but `true`. Every contributor job is then skipped.
- Existing views still expire under the service's own expiry. To remove them sooner, call `DELETE` for each listed PR.
- Reverting this change restores the previous automatic same-repository PR publication.

## Tests

`sim/scripts/test_contributor_view.py` runs in the regression job's `ci.py tests`.

The setup:
- GitHub is simulated in memory.
- The service is an HTTP stub of the contract above: generations, run-bound reads, the removal fence, expiry, the 6-hour limit, service-chosen run ids, identical-retry and changed-summary commits, quotas and paginated listings with empty pages.
- The stub is driven by the real client and the real pinned g2emu helpers.

It covers:
- label gating for both PR origins, and removal of the automatic same-repository path
- success-only source selection and provenance binding
- size and format bounds, with inert hostile zip fixtures
- the lifecycle races above
- expiry without revival, and expiry carried across replacement
- comment-write interruption and interrupted-cleanup retry
- workflow permissions and checkout sources
