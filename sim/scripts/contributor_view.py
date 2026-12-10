#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Publish or remove a fork pull request's motion view, gated by the publish-g2view label.

Runs only from the base repository's default branch (g2view-contributor workflow). Every
invocation derives the wanted state of one pull request from the GitHub API, never from the
triggering event or the artifact, and then makes the service and the PR comment agree with it:

* eligible (open fork PR into the default branch, label present and last applied by a
  maintainer, a completed g2core-sim run for the current head with an unexpired artifact)
  -> publish that run once, then comment;
* anything else -> revoke the PR's contributor view (idempotent) and mark the comment removed.

Because each run converges on API state, a cancelled or superseded run cannot leave a stale
view behind: the next run, or the scheduled reconcile, removes it. Artifact files are data:
nothing from them is imported, executed or written outside a fresh directory.
"""
import argparse
from datetime import datetime
import io
import json
import os
from pathlib import Path
import re
import stat
import sys
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.parse import quote, urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener
import zipfile
import zlib

LABEL = 'publish-g2view'
WORKFLOW_PATH = '.github/workflows/sim.yml'
ARTIFACT = 'motion-view-inputs'
TTL_SECONDS = 14 * 86400
AUTHORIZED_ROLES = ('admin', 'maintain', 'write')
RUN_PREFIX = 'fork-'

# Hard per-view bounds. A representative run (1162 objects) is about 3 MB zipped and stored,
# 41 MB expanded; these leave roughly tenfold headroom and bound every later stage.
MAX_ARTIFACT_BYTES = 32 * 1024 * 1024     # zip as reported by the API and as downloaded
MAX_FILES = 5000                          # zip entries, including the summary
MAX_SUMMARY_BYTES = 256 * 1024
MAX_STORED_BYTES = 32 * 1024 * 1024       # sum of gzip objects: what the service retains
MAX_OBJECT_STORED = 8 * 1024 * 1024       # the service's per-object limit
MAX_OBJECT_EXPANDED = 64 * 1024 * 1024
MAX_EXPANDED_BYTES = 256 * 1024 * 1024
MAX_API_BYTES = 4 * 1024 * 1024
MAX_EVENT_PAGES = 30

STATE_PREFIX = '<!-- g2view-contributor-state '
STATE_SUFFIX = ' -->'
SHA = re.compile(r'[0-9a-f]{40}')
OBJECT = re.compile(r'view-objects/sha256/([0-9a-f]{64})')


class Refused(ValueError):
    """A precondition failed: fail closed with a message, without raising a workflow error."""


class NotFound(ValueError):
    pass


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def _read(response, limit, what):
    data = response.read(limit + 1)
    if len(data) > limit:
        raise ValueError(what + ' exceeds its size bound')
    return data


class GitHub:
    """Bounded GitHub REST reads. Redirects are never followed with credentials."""

    def __init__(self, api, token, repo):
        if not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repo or ''):
            raise ValueError('invalid repository')
        if not token or any(c.isspace() for c in token):
            raise ValueError('invalid GitHub token')
        self.api, self.token, self.repo = api.rstrip('/'), token, repo
        self.opener = build_opener(NoRedirect())

    def _open(self, path):
        req = Request(self.api + path, headers={
            'Authorization': 'Bearer ' + self.token, 'Accept': 'application/vnd.github+json',
            'X-GitHub-Api-Version': '2022-11-28', 'User-Agent': 'g2-contributor-view/1'})
        return self.opener.open(req, timeout=30)

    def get(self, path):
        try:
            with self._open(path) as response:
                return json.loads(_read(response, MAX_API_BYTES, 'GitHub response'))
        except HTTPError as error:
            code = error.code
            error.close()
            if code == 404:
                raise NotFound('GitHub resource not found') from None
            raise ValueError(f'GitHub request failed: HTTP {code}') from None
        except URLError:
            raise ValueError('GitHub connection failed') from None

    def download(self, path, limit):
        """Artifact zips answer with a redirect to storage; fetch it without our credentials."""
        try:
            with self._open(path) as response:
                return _read(response, limit, 'artifact')
        except HTTPError as error:
            code, location = error.code, error.headers.get('Location', '')
            error.close()
            if code not in (301, 302, 303, 307, 308):
                raise ValueError(f'artifact download failed: HTTP {code}') from None
        except URLError:
            raise ValueError('artifact download failed') from None
        parts = urlsplit(location)
        if parts.scheme != 'https' or not parts.hostname or parts.username or parts.password:
            raise ValueError('artifact redirect is not a plain HTTPS address')
        try:
            req = Request(location, headers={'User-Agent': 'g2-contributor-view/1'})
            with self.opener.open(req, timeout=120) as response:
                return _read(response, limit, 'artifact')
        except HTTPError as error:
            code = error.code
            error.close()
            raise ValueError(f'artifact download failed: HTTP {code}') from None
        except URLError:
            raise ValueError('artifact download failed') from None


class Worker:
    """Client for the contributor-area routes of the g2view service (see sim/docs/contributor-views.md)."""

    def __init__(self, service, identity, origin):
        self.base, self.identity = origin(service), identity
        self.opener = build_opener(NoRedirect())

    def _call(self, method, path):
        credential, refreshed = self.identity.get(), False
        while True:
            req = Request(self.base + path, method=method, headers={
                'Authorization': 'Bearer ' + credential, 'User-Agent': 'g2-contributor-view/1'})
            try:
                with self.opener.open(req, timeout=60) as response:
                    return response.status, _read(response, 65536, 'service response')
            except HTTPError as error:
                code = error.code
                error.close()
                if code == 401 and not refreshed:
                    credential, refreshed = self.identity.get(rejected=credential), True
                    continue
                if code in (404, 405, 501):
                    raise Refused('the service has no contributor lifecycle routes; keep '
                                  'G2VIEW_CONTRIBUTOR_PREVIEWS disabled until it does') from None
                raise ValueError(f'service request failed: HTTP {code}') from None
            except URLError:
                raise ValueError('service connection failed') from None

    def contributors(self, repo):
        _, raw = self._call('GET', '/contributor/' + repo)
        value = json.loads(raw)
        rows = value.get('pull_requests') if isinstance(value, dict) else None
        if not isinstance(rows, list) or len(rows) > 1000:
            raise ValueError('invalid contributor listing')
        result = []
        for row in rows:
            if (not isinstance(row, dict) or type(row.get('number')) is not int or row['number'] <= 0
                    or not isinstance(row.get('run'), str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,100}', row['run'])
                    or type(row.get('expires_at')) not in (int, float)):
                raise ValueError('invalid contributor listing entry')
            result.append(row)
        return result

    def revoke(self, repo, number):
        status, _ = self._call('DELETE', f'/runs/{repo}/pr/{number}')
        if status not in (200, 204):
            raise ValueError('revocation not confirmed')


# ---- eligibility, from API state only ---------------------------------------------------

def pull_request(gh, number, default_branch):
    pr = gh.get(f'/repos/{gh.repo}/pulls/{number}')
    if pr.get('number') != number or pr.get('base', {}).get('repo', {}).get('full_name') != gh.repo:
        raise ValueError('pull request response does not match the request')
    head = pr.get('head') or {}
    if not SHA.fullmatch(str(head.get('sha', ''))):
        raise ValueError('invalid pull request head')
    if pr.get('state') != 'open':
        return pr, 'the pull request is closed'
    if pr['base'].get('ref') != default_branch:
        return pr, 'the pull request does not target ' + default_branch
    if not head.get('repo'):
        return pr, 'the fork repository no longer exists'
    if head['repo'].get('full_name') == gh.repo:
        return pr, 'same-repository'
    if LABEL not in [label.get('name') for label in pr.get('labels', [])]:
        return pr, 'the ' + LABEL + ' label is not present'
    return pr, None


def authorizing_label(gh, number):
    """The last labeled/unlabeled event for LABEL must be 'labeled' by a human maintainer."""
    last = None
    for page in range(1, MAX_EVENT_PAGES + 1):
        rows = gh.get(f'/repos/{gh.repo}/issues/{number}/events?per_page=100&page={page}')
        if not isinstance(rows, list):
            raise ValueError('invalid event list')
        for row in rows:
            if row.get('event') in ('labeled', 'unlabeled') and (row.get('label') or {}).get('name') == LABEL:
                last = row
        if len(rows) < 100:
            break
    else:
        raise Refused('label history exceeds the reviewed page bound')
    if last is None or last['event'] != 'labeled':
        return None, 'the ' + LABEL + ' label has no current labeled event'
    actor = last.get('actor') or {}
    if type(last.get('id')) is not int or actor.get('type') != 'User' or not isinstance(actor.get('login'), str):
        return None, 'the ' + LABEL + ' label was not applied by a person'
    try:
        role = gh.get(f'/repos/{gh.repo}/collaborators/{quote(actor["login"], safe="")}/permission').get('role_name')
    except NotFound:
        role = None
    if role not in AUTHORIZED_ROLES:
        return None, 'the ' + LABEL + ' label was applied by someone without maintainer access'
    return {'id': last['id'], 'login': actor['login']}, None


def source(gh, pr, now):
    """The newest g2core-sim run for this exact head and fork branch, and its artifact."""
    head = pr['head']
    workflow = gh.get(f'/repos/{gh.repo}/actions/workflows/' + WORKFLOW_PATH.rsplit('/', 1)[1])
    if workflow.get('path') != WORKFLOW_PATH or type(workflow.get('id')) is not int:
        raise ValueError('unexpected simulation workflow')
    query = urlencode({'event': 'pull_request', 'head_sha': head['sha'], 'per_page': 100})
    listing = gh.get(f'/repos/{gh.repo}/actions/workflows/{workflow["id"]}/runs?{query}')
    runs = [r for r in listing.get('workflow_runs', [])
            if r.get('workflow_id') == workflow['id'] and r.get('path') == WORKFLOW_PATH
            and r.get('event') == 'pull_request' and r.get('head_sha') == head['sha']
            and r.get('head_branch') == head['ref']
            and (r.get('repository') or {}).get('full_name') == gh.repo
            and (r.get('head_repository') or {}).get('full_name') == head['repo']['full_name']
            and type(r.get('id')) is int and type(r.get('run_attempt')) is int]
    if not runs:
        return None, 'pending', 'no simulation run exists for the current head yet'
    run = max(runs, key=lambda r: r['id'])
    if run.get('status') != 'completed':
        return None, 'pending', 'the simulation for the current head has not finished'
    if run.get('conclusion') not in ('success', 'failure'):
        return None, 'unavailable', 'the simulation for the current head did not complete'
    rows = gh.get(f'/repos/{gh.repo}/actions/runs/{run["id"]}/artifacts?' + urlencode({'name': ARTIFACT, 'per_page': 100}))
    artifacts = [a for a in rows.get('artifacts', [])
                 if a.get('name') == ARTIFACT and not a.get('expired') and type(a.get('id')) is int
                 and (a.get('workflow_run') or {}).get('id') == run['id']
                 and (a.get('workflow_run') or {}).get('head_sha') == head['sha']]
    if not artifacts:
        return None, 'unavailable', 'the simulation artifact is missing or expired'
    artifact = max(artifacts, key=lambda a: a['id'])
    if type(artifact.get('size_in_bytes')) is not int or not 0 < artifact['size_in_bytes'] <= MAX_ARTIFACT_BYTES:
        return None, 'unavailable', 'the simulation artifact exceeds the per-view size bound'
    if _timestamp(artifact.get('expires_at')) <= now:
        return None, 'unavailable', 'the simulation artifact is missing or expired'
    return {'run': run, 'artifact': artifact}, 'ready', None


def _timestamp(value):
    if not isinstance(value, str):
        return 0
    try:
        return datetime.fromisoformat(value.replace('Z', '+00:00')).timestamp()
    except ValueError:
        return 0


def run_id(run):
    return f'{RUN_PREFIX}{run["id"]}-{run["run_attempt"]}'


# ---- artifact: bounded, data-only extraction ---------------------------------------------

def extract(data, target):
    """Write only allowlisted, bounded regular files from an untrusted zip into a fresh directory."""
    if len(data) > MAX_ARTIFACT_BYTES:
        raise Refused('artifact exceeds its compressed size bound')
    try:
        archive = zipfile.ZipFile(io.BytesIO(data))
        entries = archive.infolist()
    except (zipfile.BadZipFile, ValueError):
        raise Refused('artifact is not a valid zip') from None
    if len(entries) > MAX_FILES:
        raise Refused('artifact has too many files')
    target = Path(target)
    (target / 'view-objects' / 'sha256').mkdir(parents=True)
    seen, stored, expanded = set(), 0, 0
    for entry in entries:
        name = entry.filename
        mode = entry.external_attr >> 16
        if name in ('view-objects/', 'view-objects/sha256/') and entry.is_dir():
            continue
        if entry.is_dir() or stat.S_IFMT(mode) not in (0, stat.S_IFREG):
            raise Refused('artifact contains a link, directory or special file')
        if entry.compress_type not in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED) or entry.flag_bits & 0x1:
            raise Refused('artifact uses an unsupported zip encoding')
        if name in seen:
            raise Refused('artifact contains a duplicate name')
        seen.add(name)
        match = OBJECT.fullmatch(name)
        if name == 'run-summary.json':
            limit, path = MAX_SUMMARY_BYTES, target / 'run-summary.json'
        elif match:
            limit, path = MAX_OBJECT_STORED, target / 'view-objects' / 'sha256' / match.group(1)
        else:
            raise Refused('artifact contains an unexpected file')
        if entry.file_size > limit:
            raise Refused('artifact file exceeds its size bound')
        with archive.open(entry) as stream:
            content = stream.read(limit + 1)
        if len(content) > limit or len(content) != entry.file_size:
            raise Refused('artifact file exceeds its size bound')
        if match:
            stored += len(content)
            if stored > MAX_STORED_BYTES:
                raise Refused('artifact exceeds the per-view stored byte bound')
            expanded += _expanded_size(content)
            if expanded > MAX_EXPANDED_BYTES:
                raise Refused('artifact exceeds the per-view expanded byte bound')
        descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, 'wb') as out:
            out.write(content)
    if 'run-summary.json' not in seen:
        raise Refused('artifact has no run summary')
    return {'files': len(seen), 'stored_bytes': stored, 'expanded_bytes': expanded}


def _expanded_size(content):
    """Inflate one gzip object incrementally, refusing anything beyond the per-object bound."""
    inflater, total, data = zlib.decompressobj(16 + zlib.MAX_WBITS), 0, content
    try:
        while True:
            total += len(inflater.decompress(data, 1024 * 1024))
            if total > MAX_OBJECT_EXPANDED:
                raise Refused('artifact object exceeds its expanded size bound')
            if inflater.eof:
                break
            data = inflater.unconsumed_tail
            if not data:
                raise Refused('artifact object is a truncated gzip stream')
    except zlib.error:
        raise Refused('artifact object is not valid gzip') from None
    if inflater.unused_data:
        raise Refused('artifact object is not a single gzip member')
    return total


# ---- the PR comment and its state record -------------------------------------------------

def find_comment(gh, number, marker):
    for page in range(1, 101):
        rows = gh.get(f'/repos/{gh.repo}/issues/{number}/comments?per_page=100&page={page}')
        if not isinstance(rows, list):
            raise ValueError('invalid comment list')
        for row in rows:
            if (row.get('user') or {}).get('login') == 'github-actions[bot]' and str(row.get('body', '')).startswith(marker + '\n'):
                return row['body']
        if len(rows) < 100:
            return None
    raise ValueError('comment pagination limit reached')


def read_state(body):
    """The last state line of our own bot comment; anything malformed counts as no state."""
    if not body:
        return None
    for line in reversed(body.splitlines()):
        if line.startswith(STATE_PREFIX) and line.endswith(STATE_SUFFIX) and len(line) < 1024:
            try:
                state = json.loads(line[len(STATE_PREFIX):-len(STATE_SUFFIX)])
            except ValueError:
                return None
            if (isinstance(state, dict) and state.get('state') in ('published', 'removed', 'expired')
                    and type(state.get('label_event')) is int and SHA.fullmatch(str(state.get('head', '')))
                    and isinstance(state.get('run'), str) and type(state.get('expires_at')) is int):
                return state
            return None
    return None


def state_line(state):
    return STATE_PREFIX + json.dumps(state, sort_keys=True, separators=(',', ':')) + STATE_SUFFIX


REMOVED_TEXT = {
    'removed': 'The contributor motion view for this pull request was removed: {reason}.',
    'expired': 'The contributor motion view for this pull request expired 14 days after publication. '
               'A maintainer can remove and re-apply the `' + LABEL + '` label to publish the current head again.',
}


# ---- the convergence step ----------------------------------------------------------------

class Context:
    def __init__(self, gh, worker, tools, service, default_branch, now=time.time, out=print):
        self.gh, self.worker, self.tools, self.service = gh, worker, tools, service
        self.default_branch, self.now, self.out = default_branch, now, out


def _write_removed(ctx, number, state, kind, reason):
    if state is None or state['state'] != 'published':
        return
    record = dict(state, state=kind)
    text = (ctx.tools.MARKER + '\n' + REMOVED_TEXT[kind].format(reason=reason) + '\n\n' + state_line(record) + '\n')
    ctx.tools.update(text, ctx.gh.repo, number, ctx.gh.token, ctx.gh.api)


def revoke(ctx, number, state, reason, kind='removed'):
    ctx.worker.revoke(ctx.gh.repo, number)
    _write_removed(ctx, number, state, kind, reason)
    ctx.out(f'contributor view for #{number} revoked: {reason}')
    return 'revoked'


def wanted(ctx, number):
    """Everything publication depends on, read freshly from the API.

    kind is one of: same-repository, ineligible, pending, unavailable, ready."""
    pr, reason = pull_request(ctx.gh, number, ctx.default_branch)
    if reason == 'same-repository':
        return {'pr': pr, 'kind': reason, 'reason': reason}
    if reason:
        return {'pr': pr, 'kind': 'ineligible', 'reason': reason}
    label, reason = authorizing_label(ctx.gh, number)
    if reason:
        return {'pr': pr, 'kind': 'ineligible', 'reason': reason}
    found, kind, reason = source(ctx.gh, pr, ctx.now())
    return {'pr': pr, 'kind': kind, 'reason': reason, 'label': label, 'source': found}


def same(a, b):
    return (a['kind'] == b['kind'] == 'ready' and a['pr']['head']['sha'] == b['pr']['head']['sha']
            and a['label']['id'] == b['label']['id'] and run_id(a['source']['run']) == run_id(b['source']['run']))


def sync(ctx, number, workdir, depth=0):
    want = wanted(ctx, number)
    if want['kind'] == 'same-repository':
        ctx.out(f'#{number} is a same-repository pull request; g2core-sim publishes it')
        return 'skipped'
    state = read_state(find_comment(ctx.gh, number, ctx.tools.MARKER))
    if want['kind'] == 'ineligible':
        return revoke(ctx, number, state, want['reason'])
    head = want['pr']['head']['sha']
    published = state is not None and state['state'] == 'published'
    if published and ctx.now() >= state['expires_at']:
        revoke(ctx, number, state, 'expired', kind='expired')
        state = dict(state, state='expired')
        published = False
    if want['kind'] in ('pending', 'unavailable'):
        # A newer push supersedes the old view at once. A view of the current head stays for its
        # full retention even after the 7-day Actions artifact behind it has expired.
        if published and state['head'] != head:
            return revoke(ctx, number, state, 'a newer commit was pushed')
        ctx.out(f'#{number}: {want["reason"]}' + ('; its completion triggers publication' if want['kind'] == 'pending' else ''))
        return want['kind']
    rid = run_id(want['source']['run'])
    if state and state['label_event'] == want['label']['id'] and state['head'] == head:
        if not published:
            ctx.out(f'#{number}: this head was already published under the current label and has since '
                    'expired or been removed; re-apply the label to publish it again')
            return 'expired'
        if state['run'] == rid:
            ctx.out(f'#{number}: run {rid} is already published')
            return 'current'
    ctx.worker.contributors(ctx.gh.repo)   # refuses before any upload if lifecycle routes are absent
    inputs = Path(tempfile.mkdtemp(prefix='contributor-view-', dir=workdir))
    data = ctx.gh.download(f'/repos/{ctx.gh.repo}/actions/artifacts/{want["source"]["artifact"]["id"]}/zip', MAX_ARTIFACT_BYTES)
    measured = extract(data, inputs)
    ctx.out(f'#{number}: artifact {measured["files"]} files, {measured["stored_bytes"]} stored bytes, '
            f'{measured["expanded_bytes"]} expanded bytes')
    event = {'workflow_run': want['source']['run'], 'repository': {'full_name': ctx.gh.repo}}
    summary = ctx.tools.verify(inputs, event, want['pr'], ctx.gh.repo)
    if not same(want, wanted(ctx, number)):
        if depth >= 2:
            raise Refused('pull request state keeps changing; the next event or reconcile converges it')
        ctx.out(f'#{number}: state changed during validation; starting again')
        return sync(ctx, number, workdir, depth + 1)
    published_at = int(ctx.now())
    ctx.tools.publish(summary, ctx.tools.LocalStore(inputs / 'view-objects'), ctx.service, None, rid,
                      audience='g2view', workers=8)
    record = {'state': 'published', 'label_event': want['label']['id'], 'head': head, 'run': rid,
              'expires_at': published_at + TTL_SECONDS}
    after = wanted(ctx, number)
    if not same(want, after):
        # Nothing was announced for this upload; only an earlier announcement is marked removed.
        return revoke(ctx, number, state, after.get('reason') or 'the pull request changed during publication')
    text = ctx.tools.body(summary, ctx.service, rid, True)
    text += ('\n_Contributor view: published at a maintainer\'s request for this head. It is removed 14 days after '
             'publication, when the pull request closes, when a newer commit is pushed or when the `'
             + LABEL + '` label is removed._\n\n' + state_line(record) + '\n')
    ctx.tools.update(text, ctx.gh.repo, number, ctx.gh.token, ctx.gh.api)
    ctx.out(f'#{number}: published {rid}')
    return 'published'


def reconcile(ctx):
    """Scheduled cleanup: never publishes; removes every view that is no longer wanted."""
    outcomes = {}
    for row in ctx.worker.contributors(ctx.gh.repo):
        number = row['number']
        try:
            state = read_state(find_comment(ctx.gh, number, ctx.tools.MARKER))
            if ctx.now() >= row['expires_at']:
                outcomes[number] = revoke(ctx, number, state, 'expired', kind='expired')
                continue
            want = wanted(ctx, number)
            if want['kind'] in ('ineligible', 'same-repository'):
                outcomes[number] = revoke(ctx, number, state, want['reason'])
                continue
            match = re.fullmatch(RUN_PREFIX + r'([0-9]{1,20})-([0-9]{1,6})', row['run'])
            run = ctx.gh.get(f'/repos/{ctx.gh.repo}/actions/runs/{match.group(1)}') if match else {}
            if run.get('head_sha') != want['pr']['head']['sha']:
                outcomes[number] = revoke(ctx, number, state, 'a newer commit was pushed')
            else:
                outcomes[number] = 'kept'
        except (ValueError, KeyError, TypeError) as error:
            outcomes[number] = 'error: ' + str(error)
            ctx.out(f'#{number}: reconcile failed ({error}); the next scheduled run retries')
    return outcomes


# ---- event resolution (no credentials beyond read access) --------------------------------

def resolve(event_name, event, gh):
    """The single PR number an event concerns, or None."""
    if event_name == 'pull_request_target':
        pr = event.get('pull_request') or {}
        if event.get('action') in ('labeled', 'unlabeled') and (event.get('label') or {}).get('name') != LABEL:
            return None
        if (pr.get('head', {}).get('repo') or {}).get('full_name') == gh.repo:
            return None
        return pr.get('number') if type(pr.get('number')) is int else None
    if event_name == 'workflow_run':
        run = event.get('workflow_run') or {}
        if run.get('path') != WORKFLOW_PATH or run.get('event') != 'pull_request':
            return None
        head_repo = run.get('head_repository') or {}
        if head_repo.get('full_name') == gh.repo or not isinstance(run.get('head_branch'), str):
            return None
        query = urlencode({'state': 'open', 'head': head_repo['owner']['login'] + ':' + run['head_branch'], 'per_page': 100})
        rows = gh.get(f'/repos/{gh.repo}/pulls?{query}')
        rows = [r for r in rows if r.get('head', {}).get('sha') == run.get('head_sha')
                and (r.get('head', {}).get('repo') or {}).get('full_name') == head_repo.get('full_name')]
        if len(rows) != 1 or type(rows[0].get('number')) is not int:
            return None
        # An unlabeled fork pull request is simulated only: no service call, no identity token.
        return rows[0]['number'] if LABEL in [label.get('name') for label in rows[0].get('labels', [])] else None
    return None


def load_tools(path):
    """Import the pinned, trusted g2emu publisher functions."""
    sys.path.insert(0, str(Path(path).resolve()))
    import comment as comment_tool
    import fork_report as fork_tool
    import publish as publish_tool
    import store as store_tool

    class Tools:
        MARKER = comment_tool.MARKER
        body = staticmethod(comment_tool.body)
        update = staticmethod(comment_tool.update)
        verify = staticmethod(fork_tool.verify)
        publish = staticmethod(publish_tool.publish)
        origin = staticmethod(publish_tool.origin)
        LocalStore = store_tool.LocalStore
    return Tools


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = p.add_subparsers(dest='command', required=True)
    r = sub.add_parser('resolve')
    r.add_argument('--event', type=Path, required=True)
    for name in ('sync', 'reconcile'):
        s = sub.add_parser(name)
        s.add_argument('--tools', type=Path, required=True)
        s.add_argument('--service', default=os.environ.get('G2VIEW_SERVICE', ''))
        s.add_argument('--default-branch', required=True)
        s.add_argument('--workdir', type=Path, default=Path(os.environ.get('RUNNER_TEMP', tempfile.gettempdir())))
        if name == 'sync':
            s.add_argument('--pr', type=int, required=True)
    args = p.parse_args(argv)
    gh = GitHub(os.environ.get('GITHUB_API_URL', 'https://api.github.com'), os.environ.get('GH_TOKEN', ''),
                os.environ.get('GITHUB_REPOSITORY', ''))
    if args.command == 'resolve':
        number = resolve(os.environ['GITHUB_EVENT_NAME'], json.loads(args.event.read_text()), gh)
        print(f'pull request: {number}' if number else 'no fork pull request concerned; nothing to do')
        with open(os.environ['GITHUB_OUTPUT'], 'a') as out:
            out.write(f'pr={number or ""}\n')
        return 0
    if not args.service:
        print('contributor view skipped: G2VIEW_SERVICE is not configured')
        return 0
    tools = load_tools(args.tools)
    from publish_identity import Identity
    worker = Worker(args.service, Identity(None, 'g2view'), tools.origin)
    ctx = Context(gh, worker, tools, tools.origin(args.service), args.default_branch)
    if args.command == 'sync':
        print('outcome:', sync(ctx, args.pr, args.workdir))
        return 0
    outcomes = reconcile(ctx)
    print('outcomes:', json.dumps(outcomes, sort_keys=True))
    return 1 if any(str(v).startswith('error') for v in outcomes.values()) else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Refused as error:
        sys.exit(f'contributor view refused: {error}')
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit(f'contributor view: {error}')
