#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Publish or remove a pull request's motion view, gated by the publish-g2view label.

Runs only from the base repository's default branch (sim-contributor.yml), for pull requests from
this repository and from forks alike. Every invocation derives the wanted state of one pull request
from the GitHub API, never from the triggering event or the artifact, and then makes the g2view
service and the PR comment agree with it:

* eligible (open PR into the default branch, label present and last applied by a maintainer, a
  successful g2core-sim run for the current head with an unexpired artifact) -> publish that run
  through a service generation (begin, recheck GitHub, upload, commit), then comment;
* not eligible -> revoke the PR's contributor view (idempotent) and mark the comment removed.

Because each run converges on API state, a cancelled or superseded run cannot leave a stale view
behind: the next run, or the scheduled reconcile, removes it. Artifact files are data: nothing from
them is imported, executed or written outside a fresh directory.
"""
import argparse
from datetime import datetime, timezone
import gzip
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
AUTHORIZED_ROLES = ('admin', 'maintain', 'write')

# Hard per-view bounds. A representative run (1162 objects) is about 3 MB zipped and stored,
# 41 MB expanded. The service refuses a view past 64 MB or 4096 objects; these stay inside both.
MAX_ARTIFACT_BYTES = 32 * 1024 * 1024     # zip as reported by the API and as downloaded
MAX_OBJECTS = 4096                        # objects in one view (the service's own limit)
MAX_FILES = MAX_OBJECTS + 1               # zip entries: the objects and the summary
MAX_SUMMARY_BYTES = 256 * 1024
MAX_STORED_BYTES = 32 * 1024 * 1024       # gzip bytes of the artifact's objects and of the upload
MAX_OBJECT_STORED = 8 * 1024 * 1024       # the service's per-object limit
MAX_OBJECT_EXPANDED = 64 * 1024 * 1024
MAX_EXPANDED_BYTES = 256 * 1024 * 1024
MAX_IMAGE_STORED = 128 * 1024
MAX_IMAGE_EXPANDED = 512 * 1024
MAX_API_BYTES = 4 * 1024 * 1024
MAX_EVENT_PAGES = 30
MAX_LISTING_PAGES = 50
PRESENCE_BATCH = 128
UPLOAD_WORKERS = 8

STATE_PREFIX = '<!-- g2view-contributor-state '
STATE_SUFFIX = ' -->'
SHA = re.compile(r'[0-9a-f]{40}')
HEX64 = re.compile(r'[0-9a-f]{64}')
GENERATION = re.compile(r'[0-9a-f]{32}')
RUN = re.compile(r'pr-[0-9]{1,10}-[0-9a-f]{32}')    # the service names each publication; never ours to choose
SOURCE_ID = re.compile(r'[0-9]{1,20}-[0-9]{1,6}')
OBJECT = re.compile(r'view-objects/sha256/([0-9a-f]{64})')


class Refused(ValueError):
    """A precondition failed: fail closed with a message."""


class NotFound(ValueError):
    pass


class Superseded(Exception):
    """The service voided this publication: a newer begin, a removal, or this run is fenced."""


class Expired(Exception):
    """The service answered 410: this pull request's view period has ended."""


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def _read(response, limit, what):
    data = response.read(limit + 1)
    if len(data) > limit:
        raise ValueError(what + ' exceeds its size bound')
    return data


def timestamp(value):
    """An ISO 8601 time with a zone, as epoch seconds; anything else raises."""
    if not isinstance(value, str) or len(value) > 40:
        raise ValueError('invalid time')
    try:
        moment = datetime.fromisoformat(value.replace('Z', '+00:00'))
    except ValueError:
        raise ValueError('invalid time') from None
    if moment.tzinfo is None:
        raise ValueError('time has no zone')
    return int(moment.timestamp())


def iso(seconds):
    return datetime.fromtimestamp(seconds, timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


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
            'X-GitHub-Api-Version': '2022-11-28', 'User-Agent': 'g2-contributor-view/2'})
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
            req = Request(location, headers={'User-Agent': 'g2-contributor-view/2'})
            with self.opener.open(req, timeout=120) as response:
                return _read(response, limit, 'artifact')
        except HTTPError as error:
            code = error.code
            error.close()
            raise ValueError(f'artifact download failed: HTTP {code}') from None
        except URLError:
            raise ValueError('artifact download failed') from None


class Worker:
    """Client for the g2view contributor routes (g2view docs/contract.md, "Contributor previews")."""

    def __init__(self, service, identity, origin, repo):
        self.base, self.identity, self.repo = origin(service), identity, repo
        self.opener = build_opener(NoRedirect())

    def _call(self, method, path, body=None, content_type=None, limit=65536):
        credential, refreshed, retried = self.identity.get(), False, False
        while True:
            headers = {'Authorization': 'Bearer ' + credential, 'User-Agent': 'g2-contributor-view/2'}
            if content_type:
                headers['Content-Type'] = content_type
            req = Request(self.base + path, data=body, method=method, headers=headers)
            try:
                with self.opener.open(req, timeout=60) as response:
                    return response.status, _read(response, limit, 'service response')
            except HTTPError as error:
                code = error.code
                error.close()
                if code == 401 and not refreshed:
                    credential, refreshed = self.identity.get(rejected=credential), True
                    continue
                if code in (502, 503, 504) and not retried:
                    retried = True
                    continue
                if code in (404, 405, 501):
                    raise Refused('the service has no contributor lifecycle routes; keep '
                                  'G2VIEW_CONTRIBUTOR_PREVIEWS disabled until it does') from None
                if code == 409:
                    raise Superseded(method + ' answered 409') from None
                if code == 410:
                    raise Expired(method + ' answered 410') from None
                if code == 413:
                    raise Refused('the view exceeds the service limits (HTTP 413)') from None
                raise ValueError(f'service request failed: HTTP {code}') from None
            except URLError:
                if not retried:
                    retried = True
                    continue
                raise ValueError('service connection failed') from None

    @staticmethod
    def _json(raw, what):
        try:
            value = json.loads(raw)
        except ValueError:
            raise ValueError('invalid ' + what) from None
        if not isinstance(value, dict):
            raise ValueError('invalid ' + what)
        return value

    def _pr(self, number):
        if type(number) is not int or number <= 0:
            raise ValueError('invalid pull request number')
        return f'/contributor/{self.repo}/pr/{number}'

    def listing(self):
        """Every pull request the service still holds a view or an open generation for."""
        rows, cursor, seen = {}, None, set()
        for _ in range(MAX_LISTING_PAGES):
            path = f'/contributor/{self.repo}' + ('?' + urlencode({'cursor': cursor}) if cursor else '')
            _, raw = self._call('GET', path, limit=1024 * 1024)
            value = self._json(raw, 'contributor listing')
            page, cursor = value.get('pull_requests'), value.get('cursor')
            if not isinstance(page, list) or len(page) > 1000:
                raise ValueError('invalid contributor listing')
            for row in page:
                if (not isinstance(row, dict) or type(row.get('number')) is not int or row['number'] <= 0
                        or not (row.get('run') is None or self._run(row['number'], row['run']))
                        or not (row.get('expires_at') is None or isinstance(row['expires_at'], str))
                        or type(row.get('open_generation')) is not bool or row['number'] in rows):
                    raise ValueError('invalid contributor listing entry')
                expires = None if row['expires_at'] is None else timestamp(row['expires_at'])
                rows[row['number']] = dict(number=row['number'], run=row['run'], expires_at=expires,
                                           open_generation=row['open_generation'])
            if cursor is None:
                return [rows[n] for n in sorted(rows)]
            if not isinstance(cursor, str) or not 0 < len(cursor) <= 1024 or cursor in seen:
                raise ValueError('invalid contributor listing cursor')
            seen.add(cursor)
        raise Refused('contributor listing exceeds the reviewed page bound')

    @staticmethod
    def _run(number, run):
        return isinstance(run, str) and RUN.fullmatch(run) is not None and run.split('-')[1] == str(number)

    def view(self, number):
        return next((row for row in self.listing() if row['number'] == number), None)

    def begin(self, number):
        """Open a publication. Returns (generation, run): the service chooses the run id it will serve."""
        status, raw = self._call('POST', self._pr(number) + '/generations', b'', 'application/json')
        value = self._json(raw, 'generation')
        generation, run = value.get('generation'), value.get('run')
        if (status != 201 or not isinstance(generation, str) or not GENERATION.fullmatch(generation)
                or run != f'pr-{number}-{generation}' or value.get('url') != f'/runs/{self.repo}/{run}'):
            raise ValueError('invalid generation')
        timestamp(value.get('upload_until'))
        if value.get('expires_at') is not None:
            timestamp(value['expires_at'])
        return generation, run

    def present(self, number, generation, keys):
        if not 1 <= len(keys) <= PRESENCE_BATCH:
            raise ValueError('invalid presence batch')
        body = json.dumps({'sha256': keys}, separators=(',', ':')).encode()
        _, raw = self._call('POST', f'{self._pr(number)}/generations/{generation}/present', body, 'application/json')
        value = self._json(raw, 'presence response')
        found = value.get('present')
        if (set(value) != {'present'} or not isinstance(found, list) or len(set(found)) != len(found)
                or any(not isinstance(k, str) or k not in keys for k in found)):
            raise ValueError('presence response is not a unique subset of the request')
        return found

    def put_object(self, number, generation, key, body, content_type):
        status, _ = self._call('PUT', f'{self._pr(number)}/generations/{generation}/o/sha256/{key}', body, content_type)
        if not 200 <= status < 300:
            raise ValueError('object upload not confirmed')

    def commit(self, number, generation, run, data):
        """Make the summary this PR's view. Returns the service's expiry (epoch seconds).

        201 stores it; an identical retry answers 200 with existing=true and the same expiry."""
        status, raw = self._call('PUT', f'{self._pr(number)}/generations/{generation}/run', data, 'application/json')
        value = self._json(raw, 'commit response')
        if (status not in (200, 201) or value.get('stored') is not True or value.get('existing') is not (status == 200)
                or value.get('run') != run or value.get('url') != f'/runs/{self.repo}/{run}'):
            raise ValueError('commit not confirmed')
        return timestamp(value.get('expires_at'))

    def revoke(self, number):
        if type(number) is not int or number <= 0:
            raise ValueError('invalid pull request number')
        status, _ = self._call('DELETE', f'/runs/{self.repo}/pr/{number}')
        if status not in (200, 204):
            raise ValueError('revocation not confirmed')


# ---- eligibility, from API state only ---------------------------------------------------

def pull_request(gh, number, default_branch):
    pr = gh.get(f'/repos/{gh.repo}/pulls/{number}')
    if pr.get('number') != number or pr.get('base', {}).get('repo', {}).get('full_name') != gh.repo:
        raise ValueError('pull request response does not match the request')
    head = pr.get('head') or {}
    if not SHA.fullmatch(str(head.get('sha', ''))) or not SHA.fullmatch(str(pr['base'].get('sha', ''))):
        raise ValueError('invalid pull request head or base')
    if pr.get('state') != 'open':
        return pr, 'the pull request is closed'
    if pr['base'].get('ref') != default_branch:
        return pr, 'the pull request does not target ' + default_branch
    if not head.get('repo') or not isinstance(head.get('ref'), str):
        return pr, 'the head repository no longer exists'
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
    """The newest g2core-sim run for this exact head and branch, if it succeeded, and its artifact."""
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
    run = max(runs, key=lambda r: (r['id'], r['run_attempt']))
    if run.get('status') != 'completed':
        return None, 'pending', 'the simulation for the current head has not finished'
    if run.get('conclusion') != 'success':
        return None, 'unavailable', 'the simulation for the current head did not succeed'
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
    try:
        if timestamp(artifact.get('expires_at')) <= now:
            raise ValueError
    except ValueError:
        return None, 'unavailable', 'the simulation artifact is missing or expired'
    return {'run': run, 'artifact': artifact}, 'ready', None


def source_id(run):
    return f'{run["id"]}-{run["run_attempt"]}'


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


def verify(tools, inputs, run, pr, repo):
    """The artifact's summary, re-validated and with its identity replaced from API state.

    The pinned g2emu `measurements` keeps only validated measurement fields; repository, commits and
    pull request come from the API. Every object is hash-checked and every picture allowlisted."""
    if (run.get('event') != 'pull_request' or run.get('status') != 'completed' or run.get('conclusion') != 'success'
            or run.get('path') != WORKFLOW_PATH or run.get('head_sha') != pr['head']['sha']
            or (run.get('head_repository') or {}).get('full_name') != pr['head']['repo']['full_name']
            or run.get('head_branch') != pr['head']['ref'] or pr['base']['repo']['full_name'] != repo):
        raise ValueError('stale or unrelated source run')
    paths = list(inputs.rglob('*'))
    if len(paths) > MAX_FILES + 2 or any(p.is_symlink() for p in paths):
        raise ValueError('unsafe artifact paths or object count')
    summary_path = inputs / 'run-summary.json'
    if summary_path.stat().st_size > MAX_SUMMARY_BYTES:
        raise ValueError('summary too large')
    summary = tools.measurements(json.loads(summary_path.read_text()))
    summary.update(repository=repo, commit=pr['head']['sha'], base_commit=pr['base']['sha'],
                   pull_request=tools.pull_request({'pull_request': pr}))
    store = tools.LocalStore(inputs / 'view-objects')
    for path in paths:
        if path.is_file() and path != summary_path:
            if path.parent != store.root / 'sha256':
                raise ValueError('unexpected artifact file')
            store.get(tools.valid_hash(path.name))
    return summary, store


def plan_upload(tools, summary, store):
    """Every object the summary needs, gzip-staged in memory and checked before any service write."""
    if summary.get('schema') != 1 or 'verified' in summary:
        raise ValueError('unsupported summary or writer-supplied verified identity')
    data = tools.canonical(summary)
    if len(data) > MAX_SUMMARY_BYTES:
        raise Refused('summary exceeds 256 KiB')
    roots = sorted({tools.valid_hash(p[f]) for p in summary['programs'] for f in ('pack', 'trace') if p.get(f)})
    keys, seen = [], set()

    def visit(key):
        tools.valid_hash(key)
        if key in seen:
            return
        seen.add(key)
        if len(seen) > MAX_OBJECTS:
            raise Refused('the view exceeds the per-view object bound')
        for dependency in sorted(tools.object_keys(json.loads(store.get(key)))):
            visit(dependency)
        keys.append(key)
    for key in roots:
        visit(key)
    images = sorted({tools.valid_hash(p['image']) for p in summary['programs'] if p.get('image')} - seen)
    if len(keys) + len(images) > MAX_OBJECTS:
        raise Refused('the view exceeds the per-view object bound')
    planned, total = [], 0
    for key, image in [(k, False) for k in keys] + [(k, True) for k in images]:
        raw = store.get(key)
        if image:
            if len(raw) > MAX_IMAGE_EXPANDED:
                raise Refused('picture exceeds 512 KiB expanded')
            tools.validate_image(raw)
        body = gzip.compress(raw, compresslevel=9, mtime=0)
        if len(body) > (MAX_IMAGE_STORED if image else MAX_OBJECT_STORED):
            raise Refused('object exceeds its stored size bound')
        total += len(body)
        if total > MAX_STORED_BYTES:
            raise Refused('the view exceeds the per-view stored byte bound')
        planned.append((key, body, 'image/svg+xml' if image else 'application/gzip'))
    return {'data': data, 'roots': set(roots), 'objects': planned, 'stored_bytes': total}


def upload(ctx, number, generation, plan):
    """Presence, then dependencies, then roots, then the commit; all scoped to one generation."""
    worker, tools = ctx.worker, ctx.tools
    ordered = sorted(key for key, _, _ in plan['objects'])
    batches = [ordered[i:i + PRESENCE_BATCH] for i in range(0, len(ordered), PRESENCE_BATCH)]
    present = set()
    for found in tools.parallel(batches, lambda b: worker.present(number, generation, b), UPLOAD_WORKERS, lambda: None):
        present.update(found)
    missing = [item for item in plan['objects'] if item[0] not in present]
    for phase in ([i for i in missing if i[0] not in plan['roots']], [i for i in missing if i[0] in plan['roots']]):
        tools.parallel(phase, lambda item: worker.put_object(number, generation, *item), UPLOAD_WORKERS, lambda: None)
    return len(missing)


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
    """The last state line of our own bot comment; anything malformed counts as no state.

    label_event: the labeled event the record belongs to. head/source/run: what was last published.
    period_ends: when the view period under that label event ends; carried across replacements so
    that neither a new push nor a service-side reset extends it."""
    if not body:
        return None
    for line in reversed(body.splitlines()):
        if line.startswith(STATE_PREFIX) and line.endswith(STATE_SUFFIX) and len(line) < 1024:
            try:
                state = json.loads(line[len(STATE_PREFIX):-len(STATE_SUFFIX)])
            except ValueError:
                return None
            if (isinstance(state, dict) and set(state) == {'state', 'label_event', 'head', 'source', 'run', 'period_ends'}
                    and state['state'] in ('published', 'removed', 'expired') and type(state['label_event']) is int
                    and SHA.fullmatch(str(state['head']))
                    and (state['source'] is None or (isinstance(state['source'], str) and SOURCE_ID.fullmatch(state['source'])))
                    and (state['run'] is None or (isinstance(state['run'], str) and RUN.fullmatch(state['run'])))
                    and (state['period_ends'] is None or type(state['period_ends']) is int)):
                return state
            return None
    return None


def state_line(state):
    return STATE_PREFIX + json.dumps(state, sort_keys=True, separators=(',', ':')) + STATE_SUFFIX


REMOVED_TEXT = {
    'removed': 'The motion view for this pull request was removed: {reason}.',
    'expired': 'The motion view for this pull request expired 14 days after it was first published under the '
               'current `' + LABEL + '` label. A maintainer can remove and re-apply the label to publish again.',
}


def bind_images(text, service, repo, run):
    """Point every picture at the run-bound address; the service never serves contributor pictures from /i/."""
    bound = text.replace('(' + service + '/i/sha256/', '(' + service + '/runs/' + repo + '/' + quote(run, safe='') + '/i/sha256/')
    if service + '/i/' in bound:
        raise ValueError('comment still links a global picture address')
    return bound


# ---- the convergence step ----------------------------------------------------------------

class Context:
    def __init__(self, gh, worker, tools, service, default_branch, now=time.time, out=print):
        self.gh, self.worker, self.tools, self.service = gh, worker, tools, service
        self.default_branch, self.now, self.out = default_branch, now, out


def _write(ctx, number, text, record):
    ctx.tools.update(ctx.tools.MARKER + '\n' + text + '\n\n' + state_line(record) + '\n',
                     ctx.gh.repo, number, ctx.gh.token, ctx.gh.api)


def _mark(ctx, number, state, kind, reason=''):
    if state is not None and state['state'] == 'published':
        _write(ctx, number, REMOVED_TEXT[kind].format(reason=reason), dict(state, state=kind))


def revoke(ctx, number, state, reason, kind='removed'):
    ctx.worker.revoke(number)
    _mark(ctx, number, state, kind, reason)
    ctx.out(f'contributor view for #{number} revoked: {reason}')
    return 'revoked' if kind == 'removed' else kind


def wanted(ctx, number):
    """Everything publication depends on, read freshly from the API.

    kind is one of: ineligible, pending, unavailable, ready."""
    pr, reason = pull_request(ctx.gh, number, ctx.default_branch)
    if reason:
        return {'pr': pr, 'kind': 'ineligible', 'reason': reason}
    label, reason = authorizing_label(ctx.gh, number)
    if reason:
        return {'pr': pr, 'kind': 'ineligible', 'reason': reason}
    found, kind, reason = source(ctx.gh, pr, ctx.now())
    return {'pr': pr, 'kind': kind, 'reason': reason, 'label': label, 'source': found}


def same(a, b):
    return (a['kind'] == b['kind'] == 'ready' and a['pr']['head']['sha'] == b['pr']['head']['sha']
            and a['label']['id'] == b['label']['id'] and source_id(a['source']['run']) == source_id(b['source']['run']))


def _expired(ctx, number, state, want):
    """The service refused with 410. Under this label event that is final; a fresh label resets it."""
    label, head = want['label']['id'], want['pr']['head']['sha']
    if state is not None and state['label_event'] == label:
        _mark(ctx, number, state, 'expired')
        ctx.out(f'#{number}: the view period under this label has ended; re-apply the label to publish again')
        return 'expired'
    record = dict(state='expired', label_event=label, head=head, source=None, run=None, period_ends=int(ctx.now()))
    _write(ctx, number, REMOVED_TEXT['expired'], record)
    ctx.out(f'#{number}: the service reports this pull request\'s view period has ended')
    return 'expired'


def sync(ctx, number, workdir, depth=0):
    want = wanted(ctx, number)
    state = read_state(find_comment(ctx.gh, number, ctx.tools.MARKER))
    if want['kind'] == 'ineligible':
        return revoke(ctx, number, state, want['reason'])
    head, label = want['pr']['head']['sha'], want['label']['id']
    published = state is not None and state['state'] == 'published'
    mine = state is not None and state['label_event'] == label
    period = state['period_ends'] if mine else None
    if period is not None and ctx.now() >= period:
        if published:
            return revoke(ctx, number, state, 'expired', kind='expired')
        ctx.out(f'#{number}: the view period under this label has ended; re-apply the label to publish again')
        return 'expired'
    if mine and not published and state['head'] == head:
        ctx.out(f'#{number}: this head was removed or expired under the current label; '
                're-apply the label to publish it again')
        return 'expired'
    if want['kind'] == 'pending':
        # An older view stays until the new head's run replaces it, which keeps its expiry.
        ctx.out(f'#{number}: {want["reason"]}; its completion triggers publication')
        return 'pending'
    if want['kind'] == 'unavailable':
        # A view of the current head stays for its period even after the 7-day Actions artifact expires.
        if published and state['head'] != head:
            return revoke(ctx, number, state, 'the newest commit has no successful simulation to show')
        ctx.out(f'#{number}: {want["reason"]}')
        return 'unavailable'
    sid = source_id(want['source']['run'])
    row = ctx.worker.view(number)    # refuses before any download if the lifecycle routes are absent
    live = row is not None and row['run'] is not None and (row['expires_at'] is None or row['expires_at'] > ctx.now())
    if published and mine and state['head'] == head and state['source'] == sid and live and row['run'] == state['run']:
        ctx.out(f'#{number}: run {sid} is already published as {state["run"]}')
        return 'current'
    inputs = Path(tempfile.mkdtemp(prefix='contributor-view-', dir=workdir))
    data = ctx.gh.download(f'/repos/{ctx.gh.repo}/actions/artifacts/{want["source"]["artifact"]["id"]}/zip', MAX_ARTIFACT_BYTES)
    measured = extract(data, inputs)
    ctx.out(f'#{number}: artifact {measured["files"]} files, {measured["stored_bytes"]} stored bytes, '
            f'{measured["expanded_bytes"]} expanded bytes')
    summary, store = verify(ctx.tools, inputs, want['source']['run'], want['pr'], ctx.gh.repo)
    plan = plan_upload(ctx.tools, summary, store)
    try:
        generation, run = ctx.worker.begin(number)
    except Expired:
        if depth == 0 and state is not None and not mine:
            # A maintainer re-applied the label after an earlier period ended: that is the reset.
            ctx.worker.revoke(number)
            return sync(ctx, number, workdir, depth + 1)
        return _expired(ctx, number, state, want)
    except Superseded:
        ctx.out(f'#{number}: a later removal fenced this run; the newer run converges the view')
        return 'superseded'
    # The check after begin is what makes removal safe: either a removal voids this generation,
    # or this read sees the label gone.
    after = wanted(ctx, number)
    if not same(want, after):
        if after['kind'] == 'ineligible':
            return revoke(ctx, number, state, after['reason'])
        if depth >= 2:
            raise Refused('pull request state keeps changing; the next event or reconcile converges it')
        ctx.out(f'#{number}: state changed after begin; starting again')
        return sync(ctx, number, workdir, depth + 1)
    try:
        missing = upload(ctx, number, generation, plan)
        expires = ctx.worker.commit(number, generation, run, plan['data'])
    except Superseded:
        ctx.out(f'#{number}: the publication was voided by a removal or a newer run; nothing was announced')
        return 'superseded'
    except Expired:
        return _expired(ctx, number, state, want)
    ctx.out(f'#{number}: {len(plan["objects"])} objects ({missing} uploaded), {plan["stored_bytes"]} stored bytes')
    period_ends = expires if period is None else min(period, expires)
    record = dict(state='published', label_event=label, head=head, source=sid, run=run, period_ends=period_ends)
    after = wanted(ctx, number)
    if after['kind'] == 'ineligible':
        # Nothing was announced for this commit; only an earlier announcement is marked removed.
        return revoke(ctx, number, state, after['reason'])
    text = bind_images(ctx.tools.body(summary, ctx.service, run, True), ctx.service, ctx.gh.repo, run)
    text = text.removeprefix(ctx.tools.MARKER + '\n')
    text += ('\n_Published at a maintainer\'s request for commit `' + head[:12] + '`. Available until '
             + iso(period_ends) + ' unless the pull request closes or the `' + LABEL + '` label is removed first; '
             'a newer commit replaces it once its simulation succeeds._')
    _write(ctx, number, text, record)
    ctx.out(f'#{number}: published {run} until {iso(period_ends)}')
    return 'published'


def reconcile(ctx):
    """Scheduled cleanup: never publishes; removes every view that is no longer wanted."""
    outcomes = {}
    for row in ctx.worker.listing():
        number = row['number']
        try:
            state = read_state(find_comment(ctx.gh, number, ctx.tools.MARKER))
            want = wanted(ctx, number)
            if want['kind'] == 'ineligible':
                outcomes[number] = revoke(ctx, number, state, want['reason'])
                continue
            if row['run'] is None:
                outcomes[number] = 'kept'      # only an open generation; the service voids it after 6 hours
                continue
            mine = state is not None and state['label_event'] == want['label']['id'] and state['run'] == row['run']
            period = state['period_ends'] if mine else None
            if row['expires_at'] is not None and ctx.now() >= row['expires_at']:
                _mark(ctx, number, state if mine else None, 'expired')   # the service already refuses reads
                outcomes[number] = 'expired'
            elif period is not None and ctx.now() >= period:
                outcomes[number] = revoke(ctx, number, state, 'expired', kind='expired')
            elif mine and want['kind'] == 'unavailable' and state['head'] != want['pr']['head']['sha']:
                outcomes[number] = revoke(ctx, number, state, 'the newest commit has no successful simulation to show')
            else:
                outcomes[number] = 'kept'
        except (ValueError, KeyError, TypeError) as error:
            outcomes[number] = 'error: ' + str(error)
            ctx.out(f'#{number}: reconcile failed ({error}); the next scheduled run retries')
    return outcomes


# ---- event resolution (no credentials beyond read access) --------------------------------

def resolve(event_name, event, gh):
    """The single PR number an event concerns, or None."""
    default_branch = (event.get('repository') or {}).get('default_branch')
    if event_name == 'pull_request_target':
        pr = event.get('pull_request') or {}
        if event.get('action') in ('labeled', 'unlabeled') and (event.get('label') or {}).get('name') != LABEL:
            return None
        if default_branch and (pr.get('base') or {}).get('ref') != default_branch:
            return None
        return pr.get('number') if type(pr.get('number')) is int else None
    if event_name == 'workflow_run':
        run = event.get('workflow_run') or {}
        if run.get('path') != WORKFLOW_PATH or run.get('event') != 'pull_request':
            return None
        head_repo = run.get('head_repository') or {}
        if not isinstance(run.get('head_branch'), str) or not isinstance((head_repo.get('owner') or {}).get('login'), str):
            return None
        query = urlencode({'state': 'open', 'head': head_repo['owner']['login'] + ':' + run['head_branch'], 'per_page': 100})
        rows = gh.get(f'/repos/{gh.repo}/pulls?{query}')
        rows = [r for r in rows if r.get('head', {}).get('sha') == run.get('head_sha')
                and (r.get('head', {}).get('repo') or {}).get('full_name') == head_repo.get('full_name')]
        if len(rows) != 1 or type(rows[0].get('number')) is not int:
            return None
        # An unlabeled pull request, from either origin, is simulated only: no service call, no identity token.
        return rows[0]['number'] if LABEL in [label.get('name') for label in rows[0].get('labels', [])] else None
    return None


def load_tools(path):
    """Import the pinned, trusted g2emu functions."""
    sys.path.insert(0, str(Path(path).resolve()))
    import comment as comment_tool
    import fork_report as fork_tool
    import preview as preview_tool
    import publish as publish_tool
    import store as store_tool
    import summary as summary_tool
    import viewpack_lod as lod_tool

    class Tools:
        MARKER = comment_tool.MARKER
        body = staticmethod(comment_tool.body)
        update = staticmethod(comment_tool.update)
        measurements = staticmethod(fork_tool.measurements)
        pull_request = staticmethod(summary_tool.pull_request)
        origin = staticmethod(publish_tool.origin)
        parallel = staticmethod(publish_tool.parallel)
        object_keys = staticmethod(lod_tool.object_keys)
        validate_image = staticmethod(preview_tool.validate_image)
        canonical = staticmethod(store_tool.canonical)
        valid_hash = staticmethod(store_tool.valid_hash)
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
        print(f'pull request: {number}' if number else 'no labeled pull request concerned; nothing to do')
        with open(os.environ['GITHUB_OUTPUT'], 'a') as out:
            out.write(f'pr={number or ""}\n')
        return 0
    if not args.service:
        print('contributor view skipped: G2VIEW_SERVICE is not configured')
        return 0
    tools = load_tools(args.tools)
    from publish_identity import Identity
    worker = Worker(args.service, Identity(None, 'g2view'), tools.origin, gh.repo)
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
