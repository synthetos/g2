# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Label-gated publication for both PR origins: eligibility, provenance, bounds, lifecycle races, cleanup.

GitHub is simulated in memory. The g2view service is an HTTP stub of the contributor contract
(synthetos/g2view docs/contract.md, "Contributor previews"), driven by the real Worker client. The
pinned g2emu verifier, renderer, closure, picture check and content store are the real ones. Invalid
artifacts are inert data fixtures."""
import copy
import gzip
import hashlib
import http.server
import io
import json
from pathlib import Path
import re
import secrets
import stat
import tempfile
import threading
import unittest
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen
from urllib.error import HTTPError
import warnings
import zipfile

import contributor_view as cv

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / 'sim' / 'tools' / 'check'
REPO = 'synthetos/g2'
FORK = 'contributor/g2'
HEAD_A, HEAD_B, HEAD_C, BASE = 'a' * 40, 'b' * 40, 'd' * 40, 'c' * 40
DAY = 86400
TTL = 14 * DAY
T0 = 1_800_000_000
REAL = cv.load_tools(TOOLS)


def iso(seconds):
    return cv.iso(seconds)


# ---- inert artifact fixtures ------------------------------------------------------------

PICTURE = (b'<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10" viewBox="0 0 10 10">'
           b'<path d="M0 0 H10" stroke="#000000" fill="none"/></svg>')
PIECE = b'{"piece":1}\n'


def h(data):
    return hashlib.sha256(data).hexdigest()


INDEX = json.dumps(dict(kind='viewpack-index', schema=1, overview=[dict(sha256=h(PIECE))], detail=[], lanes=[]),
                   sort_keys=True).encode()


def entry(program, digest):
    return dict(program=program, sha256=digest, bytes=10, records=5, segments=3, end_tick=100, final_steps=[0, 0, 0])


def summary():
    """Measurements with forged identity fields, which the verifier must replace."""
    return dict(schema=1, profile=dict(name='due', dda_hz=100000), repository='forged/repo', commit='e' * 40,
                base_commit='e' * 40, pull_request=dict(number=999, title='forged'), verified={'fake': True},
                programs=[dict(program='feature/arcs', status='changed', before=entry('feature/arcs', '1' * 64),
                               after=entry('feature/arcs', '2' * 64), first_difference=dict(record=1, tick=50),
                               pack=h(INDEX), image=h(PICTURE), violations_added=[], violations_removed=[])])


def artifact_zip(value=None, objects=(PIECE, INDEX, PICTURE), extra=()):
    out = io.BytesIO()
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('run-summary.json', json.dumps(summary() if value is None else value))
        for data in objects:
            z.writestr('view-objects/sha256/' + h(data), gzip.compress(data, mtime=0))
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', UserWarning)   # duplicate-name fixtures are deliberate
            for info, data in extra:
                z.writestr(info, data)
    return out.getvalue()


# ---- GitHub, in memory --------------------------------------------------------------------

class World:
    """In-memory GitHub state, answering the REST paths contributor_view reads."""

    def __init__(self, origin='fork'):
        self.repo, self.token, self.api = REPO, 'gh-token', 'https://api.github.com'
        self.now = T0
        self.head_repo = FORK if origin == 'fork' else REPO
        self.pr = dict(number=7, state='open', title='Faster arcs', html_url='https://github.com/x', body='',
                       user=dict(login='contributor'), labels=[dict(name=cv.LABEL)],
                       base=dict(ref='edge-preview', sha=BASE, repo=dict(full_name=REPO)),
                       head=dict(sha=HEAD_A, ref='arcs', repo=dict(full_name=self.head_repo)))
        self.events = [dict(id=100, event='labeled', label=dict(name=cv.LABEL), actor=dict(login='riley', type='User'))]
        self.roles = {'riley': 'admin', 'helper': 'triage'}
        self.workflow = dict(id=5, path=cv.WORKFLOW_PATH)
        self.runs, self.artifacts, self.zips = [], {}, {}
        self.comments = []
        self.downloads = 0
        self.on_get = []
        self.add_run(HEAD_A, 1000)

    def add_run(self, sha, run_id, attempt=1, status='completed', conclusion='success', artifact=True, **changes):
        owner = self.head_repo.split('/')[0]
        run = dict(id=run_id, run_attempt=attempt, workflow_id=5, path=cv.WORKFLOW_PATH, event='pull_request',
                   head_sha=sha, head_branch='arcs', status=status, conclusion=conclusion,
                   repository=dict(full_name=REPO), head_repository=dict(full_name=self.head_repo, owner=dict(login=owner)))
        run.update(changes)
        self.runs = [r for r in self.runs if r['id'] != run_id] + [run]
        self.artifacts.pop(run_id, None)
        if artifact:
            aid = run_id * 10 + attempt
            self.artifacts[run_id] = [dict(id=aid, name=cv.ARTIFACT, expired=False, size_in_bytes=4096,
                                           expires_at=iso(self.now + 7 * DAY),
                                           workflow_run=dict(id=run_id, head_sha=sha))]
            self.zips[aid] = artifact_zip()
        return run

    def push(self, sha):
        self.pr['head']['sha'] = sha

    def label(self, login='riley', added=True):
        self.events.append(dict(id=self.events[-1]['id'] + 1, event='labeled' if added else 'unlabeled',
                                label=dict(name=cv.LABEL), actor=dict(login=login, type='User')))
        names = [l['name'] for l in self.pr['labels'] if l['name'] != cv.LABEL]
        self.pr['labels'] = [dict(name=n) for n in names] + ([dict(name=cv.LABEL)] if added else [])

    def get(self, path):
        for hook in list(self.on_get):
            hook(path)
        if m := re.fullmatch(rf'/repos/{REPO}/pulls/(\d+)', path):
            if int(m.group(1)) != self.pr['number']:
                raise cv.NotFound('no such pull request')
            return copy.deepcopy(self.pr)
        if path.startswith(f'/repos/{REPO}/pulls?'):
            return [copy.deepcopy(self.pr)] if self.pr['state'] == 'open' else []
        if m := re.fullmatch(rf'/repos/{REPO}/issues/\d+/events\?per_page=100&page=(\d+)', path):
            page = int(m.group(1))
            return copy.deepcopy(self.events[(page - 1) * 100:page * 100])
        if m := re.fullmatch(rf'/repos/{REPO}/collaborators/([^/]+)/permission', path):
            if m.group(1) not in self.roles:
                raise cv.NotFound('not a collaborator')
            return dict(role_name=self.roles[m.group(1)])
        if path == f'/repos/{REPO}/actions/workflows/sim.yml':
            return dict(self.workflow)
        if m := re.fullmatch(rf'/repos/{REPO}/actions/workflows/5/runs\?event=pull_request&head_sha=([0-9a-f]+)&per_page=100', path):
            return dict(workflow_runs=[copy.deepcopy(r) for r in self.runs if r['head_sha'] == m.group(1)])
        if m := re.fullmatch(rf'/repos/{REPO}/actions/runs/(\d+)/artifacts\?name={cv.ARTIFACT}&per_page=100', path):
            return dict(artifacts=copy.deepcopy(self.artifacts.get(int(m.group(1)), [])))
        if m := re.fullmatch(rf'/repos/{REPO}/issues/(\d+)/comments\?per_page=100&page=(\d+)', path):
            rows = [c for c in self.comments if c['number'] == int(m.group(1))]
            return copy.deepcopy(rows) if m.group(2) == '1' else []
        raise AssertionError('unexpected GitHub path ' + path)

    def download(self, path, limit):
        self.downloads += 1
        data = self.zips[int(re.fullmatch(rf'/repos/{REPO}/actions/artifacts/(\d+)/zip', path).group(1))]
        if len(data) > limit:
            raise ValueError('artifact exceeds its size bound')
        return data


# ---- the g2view contributor contract, as an HTTP stub --------------------------------------

class ServiceState:
    """One control record per PR; generations, run-bound objects, expiry, the removal fence."""

    def __init__(self, world):
        self.world = world
        self.prs = {}
        self.trusted = set()                # objects in the trusted area
        self.seen = []
        self.hooks = []                     # callables(method, path) run before each answer
        self.failures = {}                  # (method, path prefix) -> list of status codes to answer first
        self.max_bytes, self.max_objects = 64_000_000, 4096
        self.routes = True
        self.page_size = 2
        self.empty_pages = 0                # leading pages with no entries and a non-null cursor
        self.lock = threading.RLock()

    def record(self, n):
        return self.prs.setdefault(n, dict(open=None, started=None, gens={}, live=None, expires=None, fence=0))

    def delete(self, n, run):
        with self.lock:
            rec = self.record(n)
            rec.update(open=None, live=None, expires=None, fence=max(rec['fence'], run))

    def live(self, n):
        rec = self.prs.get(n)
        if not rec or not rec['live'] or (rec['expires'] is not None and self.world.now >= rec['expires']):
            return None
        return rec['live']

    def commits(self):
        return [c for c in self.seen if c[0] == 'PUT' and c[1].endswith('/run')]


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, status, value=None, ctype='application/json', raw=None):
        body = raw if raw is not None else (b'' if value is None else json.dumps(value).encode())
        self.send_response(status)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def handle_any(self):
        s = self.server.state
        length = int(self.headers.get('Content-Length') or 0)
        body = self.rfile.read(length) if length else b''
        path = self.path
        s.seen.append((self.command, path))
        for hook in list(s.hooks):
            hook(self.command, path)
        for (method, prefix), codes in s.failures.items():
            if method == self.command and path.startswith(prefix) and codes:
                return self.send(codes.pop(0))
        if self.command == 'GET' and path.startswith('/runs/'):
            return self.read(path)
        if self.command == 'GET' and (path.startswith('/i/') or path.startswith('/o/')):
            return self.send(404)        # global reads look only in trusted areas, never at contributor objects
        if not s.routes:
            return self.send(404)
        auth = self.headers.get('Authorization', '')
        m = re.fullmatch(r'Bearer contrib-(\d+)', auth)
        if not m:
            return self.send(401)
        run = int(m.group(1))
        if path.startswith('/o/') or path.startswith('/objects/present') or re.match(r'/runs/[^/]+/[^/]+/[^/]+$', path):
            return self.send(403)        # ordinary routes refuse a contributor identity
        with s.lock:
            return self.route(s, run, path, body)

    def route(self, s, run, path, body):
        now = s.world.now
        if self.command == 'DELETE' and (m := re.fullmatch(rf'/runs/{REPO}/pr/(\d+)', path)):
            s.delete(int(m.group(1)), run)
            return self.send(204)
        u = urlsplit(path)
        if self.command == 'GET' and u.path == f'/contributor/{REPO}':
            numbers = sorted(n for n, r in s.prs.items() if r['live'] or r['open'])
            cursor = parse_qs(u.query).get('cursor', ['0'])[0]
            if cursor.startswith('e'):
                empty = int(cursor[1:]) + 1
                if empty < s.empty_pages:
                    return self.send(200, dict(pull_requests=[], cursor=f'e{empty}'))
                cursor = '0'
            elif not parse_qs(u.query) and s.empty_pages:
                return self.send(200, dict(pull_requests=[], cursor='e0'))
            start = int(cursor)
            page = numbers[start:start + s.page_size]
            rows = [dict(number=n, run=(s.prs[n]['live'] or {}).get('id'),
                         expires_at=iso(s.prs[n]['expires']) if s.prs[n]['expires'] is not None else None,
                         open_generation=s.prs[n]['open'] is not None) for n in page]
            nxt = str(start + s.page_size) if start + s.page_size < len(numbers) else None
            return self.send(200, dict(pull_requests=rows, cursor=nxt))
        m = re.fullmatch(rf'/contributor/{REPO}/pr/(\d+)/generations(?:/([0-9a-f]{{32}})(/present|/o/sha256/([0-9a-f]{{64}})|(/run)))?', path)
        if not m:
            return self.send(404)
        n, g = int(m.group(1)), m.group(2)
        rec = s.record(n)
        expired = rec['expires'] is not None and now >= rec['expires']
        if self.command == 'POST' and g is None:
            if expired:
                return self.send(410)
            if run < rec['fence']:
                return self.send(409)
            g = secrets.token_hex(16)
            rec.update(open=g, started=now)
            rec['gens'][g] = {}
            vid = f'pr-{n}-{g}'
            return self.send(201, dict(generation=g, run=vid, url=f'/runs/{REPO}/{vid}', upload_until=iso(now + 6 * 3600),
                                       expires_at=iso(rec['expires']) if rec['expires'] else None))
        objects = rec['gens'].get(g)
        if self.command == 'POST' and m.group(3) == '/present':
            if g != rec['open']:
                return self.send(409)
            keys = json.loads(body)['sha256']
            assert 1 <= len(keys) <= 128
            return self.send(200, dict(present=[k for k in keys if k in s.trusted or k in objects]))
        if self.command == 'PUT' and m.group(4):
            if g != rec['open']:
                return self.send(409)
            assert self.headers['Content-Type'] in ('application/gzip', 'image/svg+xml')
            assert hashlib.sha256(gzip.decompress(body)).hexdigest() == m.group(4)
            objects[m.group(4)] = body
            if len(objects) > s.max_objects or sum(map(len, objects.values())) > s.max_bytes:
                del objects[m.group(4)]
                return self.send(413)
            return self.send(201, dict(stored=True))
        if self.command == 'PUT' and m.group(5):
            vid = f'pr-{n}-{g}'
            if expired:
                return self.send(410)
            live = rec['live']
            if live and live['generation'] == g:
                if live['data'] != body:
                    return self.send(409)        # a different summary for a committed publication
                return self.send(200, dict(stored=True, existing=True, run=vid, url=f'/runs/{REPO}/{vid}',
                                           expires_at=iso(rec['expires'])))
            if g != rec['open'] or now - rec['started'] > 6 * 3600:
                return self.send(409)
            value = json.loads(body)
            assert value['pull_request']['number'] == n and value['repository'] == REPO
            for p in value['programs']:
                for key in (p.get('pack'), p.get('image')):
                    assert key is None or key in objects or key in s.trusted, 'commit before its objects'
            if live is None:
                rec['expires'] = now + TTL
            rec.update(open=None, live=dict(id=vid, generation=g, data=body, summary=value, objects=objects))
            return self.send(201, dict(stored=True, existing=False, run=vid, url=f'/runs/{REPO}/{vid}',
                                       expires_at=iso(rec['expires'])))
        return self.send(404)

    def read(self, path):
        s = self.server.state
        m = re.fullmatch(rf'/runs/{REPO}/([A-Za-z0-9_-]+)(?:/o/sha256/([0-9a-f]{{64}})|/i/sha256/([0-9a-f]{{64}})\.svg)?', path)
        if not m:
            return self.send(404)
        with s.lock:
            for n in s.prs:
                live = s.live(n)
                if live and live['id'] == m.group(1):
                    key = m.group(2) or m.group(3)
                    if key is None:
                        return self.send(200, dict(live['summary'], verified=dict(
                            area='contributor', pull_request=n, expires_at=iso(s.prs[n]['expires']))))
                    if key in live['objects']:
                        return self.send(200, raw=live['objects'][key], ctype='application/octet-stream')
        return self.send(404)

    do_GET = do_POST = do_PUT = do_DELETE = handle_any


class Identity:
    """Stands in for the Actions identity token of the publishing run."""

    def __init__(self):
        self.run, self.issued = 5000, 0

    def get(self, rejected=None):
        self.issued += 1
        return f'contrib-{self.run}'


def start_service(test, world):
    server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.state = ServiceState(world)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    test.addCleanup(server.server_close)
    test.addCleanup(server.shutdown)
    return server.state, f'http://127.0.0.1:{server.server_address[1]}'


class Tools(REAL):
    """The real pinned g2emu helpers; only the GitHub comment write is in memory."""
    world = None
    fail_updates = 0

    @classmethod
    def update(cls, text, repo, number, token, api):
        assert text.startswith(cls.MARKER + '\n') and repo == REPO
        if cls.fail_updates:
            cls.fail_updates -= 1
            raise ValueError('GitHub request failed: HTTP 502')
        rows = [c for c in cls.world.comments if c['number'] == number]
        if rows:
            rows[0]['body'] = text
        else:
            cls.world.comments.append(dict(number=number, user=dict(login='github-actions[bot]'), body=text))


class Harness(unittest.TestCase):
    origin = 'fork'

    def setUp(self):
        self.world = World(self.origin)
        self.service, self.base = start_service(self, self.world)
        self.identity = Identity()
        self.tools = type('BoundTools', (Tools,), dict(world=self.world, fail_updates=0))
        self.worker = cv.Worker(self.base, self.identity, REAL.origin, REPO)
        self.log = []
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    def ctx(self):
        """A fresh publishing run: its own run id, identity and view id, as in Actions."""
        self.identity.run += 1
        return cv.Context(self.world, self.worker, self.tools, self.base, 'edge-preview',
                          now=lambda: self.world.now, out=self.log.append)

    def sync(self, number=7):
        return cv.sync(self.ctx(), number, Path(self.dir.name))

    def reconcile(self):
        return cv.reconcile(self.ctx())

    def state(self):
        rows = [c['body'] for c in self.world.comments if c['number'] == 7]
        return cv.read_state(rows[0]) if rows else None

    def body(self):
        return self.world.comments[0]['body']

    def live(self):
        return self.service.live(7)

    def get(self, path):
        try:
            with urlopen(self.base + path) as response:
                return response.status, response.read()
        except HTTPError as error:
            error.close()
            return error.code, b''


class Publication(Harness):
    def test_labeled_fork_publishes_api_identity_through_a_generation(self):
        self.assertEqual(self.sync(), 'published')
        live = self.live()
        self.assertRegex(live['id'], r'^pr-7-[0-9a-f]{32}$')        # the service chose it at begin
        s = live['summary']
        self.assertEqual((s['repository'], s['commit'], s['base_commit'], s['pull_request']['number']),
                         (REPO, HEAD_A, BASE, 7))
        self.assertNotIn('verified', s)
        self.assertEqual(set(live['objects']), {h(PIECE), h(INDEX), h(PICTURE)})
        paths = [p for _, p in self.service.seen]
        self.assertTrue(all(p.startswith(('/contributor/', '/runs/' + REPO + '/pr/')) for p in paths))
        def kind(path):
            return next(k for k in ('/present', '/o/sha256/', '/run', '/generations', f'/contributor/{REPO}')
                        if k in path)
        order = [kind(p) for _, p in self.service.seen]
        self.assertEqual(order[:3], [f'/contributor/{REPO}', '/generations', '/present'])
        self.assertEqual(order[-1], '/run')
        self.assertEqual(order.count('/run'), 1)
        uploads = [p for _, p in self.service.seen if '/o/sha256/' in p]
        self.assertEqual(uploads[-1].rsplit('/', 1)[1], h(INDEX))      # dependencies before the root index
        self.assertEqual(self.state(), dict(state='published', label_event=100, head=HEAD_A, source='1000-1',
                                            run=live['id'], period_ends=T0 + TTL))
        self.assertIn('not re-run by the base repository', self.body())
        self.assertIn('Available until ' + iso(T0 + TTL), self.body())

    def test_comment_pictures_use_run_bound_addresses_that_the_service_serves(self):
        self.sync()
        run = self.live()['id']
        pictures = re.findall(r'!\[[^\]]*\]\(([^)]+)\)', self.body())
        self.assertEqual(pictures, [f'{self.base}/runs/{REPO}/{run}/i/sha256/{h(PICTURE)}.svg'])
        self.assertNotIn(self.base + '/i/', self.body())
        self.assertEqual(self.get(pictures[0][len(self.base):])[0], 200)
        self.assertEqual(self.get(f'/i/sha256/{h(PICTURE)}.svg')[0], 404)
        status, raw = self.get(f'/runs/{REPO}/{run}')
        self.assertEqual((status, json.loads(raw)['verified']['area']), (200, 'contributor'))
        self.assertIn(f'#run={REPO}/{run}', self.body())

    def test_unlabeled_pull_requests_of_both_origins_are_simulated_only(self):
        for origin in ('fork', 'same'):
            with self.subTest(origin):
                world = World(origin)
                world.pr['labels'] = []
                world.events = []
                event = dict(workflow_run=copy.deepcopy(world.runs[0]), repository=dict(default_branch='edge-preview'))
                self.assertIsNone(cv.resolve('workflow_run', event, world))
                synchronize = dict(action='synchronize', pull_request=copy.deepcopy(world.pr))
                self.assertEqual(cv.resolve('pull_request_target', synchronize, world), 7)   # workflow `if` filters it
        self.world.pr['labels'], self.world.events = [], []
        self.assertEqual(self.sync(), 'revoked')   # a forced sync converges to "no view"
        self.assertEqual([m for m, _ in self.service.seen], ['DELETE'])
        self.assertEqual((self.service.commits(), self.world.comments, self.world.downloads), ([], [], 0))

    def test_label_added_after_the_build_completed(self):
        event = dict(action='labeled', label=dict(name=cv.LABEL), pull_request=copy.deepcopy(self.world.pr),
                     repository=dict(default_branch='edge-preview'))
        self.assertEqual(cv.resolve('pull_request_target', event, self.world), 7)
        self.assertEqual(self.sync(), 'published')

    def test_unauthorized_labels_fail_closed(self):
        cases = {'triage role': dict(login='helper', type='User'), 'not a collaborator': dict(login='stranger', type='User'),
                 'automation': dict(login='riley', type='Bot')}
        for name, actor in cases.items():
            with self.subTest(name):
                self.world.events = [dict(id=1, event='labeled', label=dict(name=cv.LABEL), actor=actor)]
                self.assertEqual(self.sync(), 'revoked')
        self.world.events = [dict(id=1, event='labeled', label=dict(name=cv.LABEL), actor=dict(login='riley', type='User')),
                             dict(id=2, event='unlabeled', label=dict(name=cv.LABEL), actor=dict(login='riley', type='User'))]
        self.assertEqual(self.sync(), 'revoked')   # label shown on the PR but history says removed
        self.world.events = [dict(id=1, event='labeled', label=dict(name='other'), actor=dict(login='riley', type='User'))]
        self.assertEqual(self.sync(), 'revoked')
        self.assertEqual(self.service.commits(), [])

    def test_label_history_beyond_the_page_bound_fails_closed(self):
        self.world.events = [dict(id=i, event='commented') for i in range(cv.MAX_EVENT_PAGES * 100)]
        with self.assertRaises(cv.Refused):
            self.sync()

    def test_pull_request_into_another_branch_is_not_published(self):
        self.world.pr['base']['ref'] = 'main'
        self.assertEqual(self.sync(), 'revoked')
        event = dict(action='labeled', label=dict(name=cv.LABEL), pull_request=copy.deepcopy(self.world.pr),
                     repository=dict(default_branch='edge-preview'))
        self.assertIsNone(cv.resolve('pull_request_target', event, self.world))
        self.assertEqual(self.service.commits(), [])

    def test_only_a_successful_simulation_is_a_source(self):
        def run_case(**changes):
            self.world.runs = []
            self.world.add_run(HEAD_A, 2000, **changes)
            return self.sync()
        self.world.runs = []
        self.assertEqual(self.sync(), 'pending')
        self.assertEqual(run_case(status='in_progress', conclusion=None), 'pending')
        for conclusion in ('failure', 'cancelled', 'timed_out', 'skipped', 'startup_failure', 'neutral'):
            with self.subTest(conclusion):
                self.assertEqual(run_case(conclusion=conclusion), 'unavailable')
        self.assertEqual(run_case(artifact=False), 'unavailable')
        # A newer failed attempt of the same run is not bypassed in favour of the older success.
        self.world.runs = []
        self.world.add_run(HEAD_A, 2000)
        self.world.runs.append(dict(self.world.runs[0], run_attempt=2, conclusion='failure'))
        self.assertEqual(self.sync(), 'unavailable')
        self.assertEqual((self.service.commits(), self.world.downloads), ([], 0))

    def test_missing_and_expired_artifacts(self):
        self.world.runs = []
        self.world.add_run(HEAD_A, 2000)
        self.world.artifacts[2000][0]['expired'] = True
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[2000][0].update(expired=False, expires_at=iso(T0 - 1))
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[2000][0].update(expires_at='not a time')
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[2000][0].update(expires_at=iso(T0 + DAY), size_in_bytes=cv.MAX_ARTIFACT_BYTES + 1)
        self.assertEqual(self.sync(), 'unavailable')
        self.assertEqual((self.service.commits(), self.world.downloads), ([], 0))

    def test_wrong_run_repository_workflow_or_head_is_never_selected(self):
        wrong = dict(head_repository=dict(full_name='other/g2', owner=dict(login='other')))
        for changes in (wrong, dict(head_branch='other'), dict(workflow_id=6), dict(path='.github/workflows/evil.yml'),
                        dict(repository=dict(full_name='other/g2')), dict(event='push')):
            with self.subTest(changes):
                self.world.runs = []
                self.world.add_run(HEAD_A, 3000, **changes)
                self.assertEqual(self.sync(), 'pending')
        self.world.runs = []
        self.world.add_run(HEAD_A, 3000)
        self.world.artifacts[3000][0]['workflow_run']['head_sha'] = HEAD_B
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[3000][0]['workflow_run'].update(head_sha=HEAD_A, id=2999)
        self.assertEqual(self.sync(), 'unavailable')
        self.assertEqual(self.service.commits(), [])

    def test_workflow_run_resolution_binds_path_event_and_head(self):
        run = copy.deepcopy(self.world.runs[0])
        self.assertEqual(cv.resolve('workflow_run', dict(workflow_run=run), self.world), 7)
        for changes in (dict(path='.github/workflows/evil.yml'), dict(event='push'), dict(head_sha=HEAD_B),
                        dict(head_repository=dict(full_name='other/g2', owner=dict(login='other')))):
            with self.subTest(changes):
                self.assertIsNone(cv.resolve('workflow_run', dict(workflow_run=dict(run, **changes)), self.world))
        self.assertIsNone(cv.resolve('schedule', {}, self.world))
        other = dict(action='labeled', label=dict(name='bug'), pull_request=copy.deepcopy(self.world.pr))
        self.assertIsNone(cv.resolve('pull_request_target', other, self.world))


class SameRepository(Harness):
    """Same-repository pull requests take exactly the same label-gated route."""
    origin = 'same'

    def test_labeled_same_repository_pull_request_publishes(self):
        run = copy.deepcopy(self.world.runs[0])
        self.assertEqual(cv.resolve('workflow_run', dict(workflow_run=run), self.world), 7)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.live()['summary']['commit'], HEAD_A)
        self.assertIn('/runs/' + REPO + '/' + self.live()['id'] + '/i/sha256/', self.body())

    def test_unlabeled_same_repository_pull_request_publishes_nothing(self):
        self.world.label(added=False)
        run = copy.deepcopy(self.world.runs[0])
        self.assertIsNone(cv.resolve('workflow_run', dict(workflow_run=run), self.world))
        self.assertEqual(self.sync(), 'revoked')
        self.assertEqual((self.service.commits(), self.world.comments), ([], []))

    def test_label_removal_and_close_revoke(self):
        self.sync()
        self.world.label(added=False)
        self.assertEqual(self.sync(), 'revoked')
        self.assertIsNone(self.live())
        self.assertEqual(self.state()['state'], 'removed')


class Lifecycle(Harness):
    def test_repeated_events_are_idempotent(self):
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.sync(), 'current')
        self.assertEqual(self.sync(), 'current')
        self.assertEqual(len(self.service.commits()), 1)

    def test_a_rerun_of_the_same_head_replaces_the_view_and_keeps_its_expiry(self):
        self.sync()
        first = self.live()['id']
        self.world.now += 13 * DAY
        self.world.add_run(HEAD_A, 1000, attempt=2)
        self.assertEqual(self.sync(), 'published')
        self.assertNotEqual(self.live()['id'], first)
        self.assertEqual(self.state()['period_ends'], T0 + TTL)
        self.assertIn('Available until ' + iso(T0 + TTL), self.body())     # not day 27
        self.assertEqual(self.get(f'/runs/{REPO}/{first}')[0], 404)       # the replaced id is gone
        self.assertEqual(len(self.world.comments), 1)

    def test_newer_push_keeps_the_view_until_its_simulation_replaces_it(self):
        self.sync()
        first = self.live()['id']
        self.world.now += DAY
        self.world.push(HEAD_B)
        self.assertEqual(self.sync(), 'pending')
        self.assertEqual(self.live()['id'], first)              # no DELETE: that would restart the period
        self.world.add_run(HEAD_B, 1100)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual((self.live()['summary']['commit'], self.state()['head']), (HEAD_B, HEAD_B))
        self.assertEqual(self.service.prs[7]['expires'], T0 + TTL)
        self.assertEqual(self.state()['period_ends'], T0 + TTL)

    def test_a_failed_newer_head_removes_the_view_and_the_period_is_not_extended(self):
        self.sync()
        self.world.now += 2 * DAY
        self.world.push(HEAD_B)
        self.world.add_run(HEAD_B, 1100, conclusion='failure')
        self.assertEqual(self.sync(), 'revoked')
        self.assertIsNone(self.live())
        self.assertIn('no successful simulation', self.body())
        self.world.now += DAY
        self.world.push(HEAD_C)
        self.world.add_run(HEAD_C, 1200)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.service.prs[7]['expires'], T0 + 3 * DAY + TTL)   # the service restarted after DELETE
        self.assertEqual(self.state()['period_ends'], T0 + TTL)                 # g2 keeps the original period
        self.assertIn('Available until ' + iso(T0 + TTL), self.body())
        self.world.now = T0 + TTL
        self.assertEqual(self.sync(), 'expired')
        self.assertIsNone(self.live())
        self.assertEqual(self.state()['state'], 'expired')

    def test_stale_queued_event_for_an_old_head_publishes_nothing(self):
        old_event = dict(workflow_run=copy.deepcopy(self.world.runs[0]))
        self.world.push(HEAD_B)
        self.assertIsNone(cv.resolve('workflow_run', old_event, self.world))
        self.assertEqual(self.sync(), 'pending')         # even if forced, API state wins
        self.assertEqual(self.service.commits(), [])

    def test_label_removed_and_pull_request_closed(self):
        for change in ('unlabel', 'close'):
            with self.subTest(change):
                self.setUp()
                self.sync()
                run = self.live()['id']
                if change == 'unlabel':
                    self.world.label(added=False)
                else:
                    self.world.pr['state'] = 'closed'
                self.assertEqual(self.sync(), 'revoked')
                self.assertIsNone(self.live())
                self.assertEqual(self.get(f'/runs/{REPO}/{run}')[0], 404)
                self.assertEqual(self.state()['state'], 'removed')
                self.assertEqual(self.sync(), 'revoked')    # idempotent; comment unchanged
                self.assertEqual(len(self.service.commits()), 1)

    def test_label_removed_right_after_begin_is_seen_by_the_recheck(self):
        def unlabel(method, path):
            if method == 'POST' and path.endswith('/generations'):
                self.world.label(added=False)
        self.service.hooks.append(unlabel)
        self.assertEqual(self.sync(), 'revoked')
        self.assertEqual((self.service.commits(), self.world.comments), ([], []))
        self.assertIsNone(self.live())

    def test_label_removed_during_upload_voids_the_generation(self):
        fired = []
        def removal_run(method, path):
            if method == 'PUT' and '/o/sha256/' in path and not fired:
                fired.append(path)
                self.world.label(added=False)
                self.service.delete(7, self.identity.run + 1)       # the unlabeled event's run
        self.service.hooks.append(removal_run)
        self.assertEqual(self.sync(), 'superseded')
        self.assertIsNone(self.live())
        self.assertEqual(self.world.comments, [])     # nothing was ever announced
        self.assertEqual(self.sync(), 'revoked')      # the next run converges (comment stays absent)
        self.assertEqual(self.world.comments, [])

    def test_a_removal_from_a_newer_run_fences_an_older_publisher(self):
        self.service.delete(7, self.identity.run + 10)
        self.assertEqual(self.sync(), 'superseded')
        self.assertEqual(self.service.commits(), [])

    def test_closed_immediately_before_the_comment(self):
        def close_after_commit(method, path):
            if method == 'PUT' and path.endswith('/run'):
                self.world.pr['state'] = 'closed'
        self.service.hooks.append(close_after_commit)
        self.assertEqual(self.sync(), 'revoked')
        self.assertIsNone(self.live())
        self.assertEqual(self.world.comments, [])

    def test_change_after_begin_restarts_and_does_not_publish(self):
        def push(method, path):
            if method == 'POST' and path.endswith('/generations'):
                self.world.push(HEAD_B)
        self.service.hooks.append(push)
        self.assertEqual(self.sync(), 'pending')
        self.assertEqual(self.service.commits(), [])

    def test_a_generation_older_than_six_hours_cannot_commit(self):
        def slow(method, path):
            if method == 'PUT' and '/o/sha256/' in path:
                self.world.now = T0 + 7 * 3600
        self.service.hooks.append(slow)
        self.assertEqual(self.sync(), 'superseded')
        self.assertIsNone(self.live())

    def test_expiry_is_not_silently_revived(self):
        self.sync()
        self.world.now += TTL
        self.world.artifacts[1000][0]['expires_at'] = iso(self.world.now + DAY)   # artifact still downloadable
        self.assertEqual(self.sync(), 'expired')
        self.assertIsNone(self.live())
        self.assertEqual(self.state()['state'], 'expired')
        self.assertEqual(self.sync(), 'expired')          # repeated events do not republish
        self.world.add_run(HEAD_A, 1000, attempt=2)
        self.assertEqual(self.sync(), 'expired')          # nor does a re-run
        self.assertEqual(len(self.service.commits()), 1)
        self.world.label(added=False)
        self.assertEqual(self.sync(), 'revoked')
        self.world.label(added=True)                      # a maintainer's explicit fresh label
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.state()['period_ends'], self.world.now + TTL)

    def test_service_expiry_wins_over_a_stale_comment(self):
        self.sync()
        run = self.live()['id']
        rec = self.service.prs[7]
        rec['expires'] = T0 + DAY                          # the service's record is authoritative
        self.world.now = T0 + 2 * DAY
        self.assertEqual(self.get(f'/runs/{REPO}/{run}')[0], 404)
        self.world.add_run(HEAD_A, 1000, attempt=2)        # tries to publish: begin answers 410
        self.assertEqual(self.sync(), 'expired')
        self.assertEqual(self.state()['state'], 'expired')
        self.assertEqual(len(self.service.commits()), 1)

    def test_a_fresh_label_after_expiry_resets_a_record_whose_removal_was_missed(self):
        self.sync()
        self.world.now += TTL
        self.world.add_run(HEAD_A, 1000, attempt=2)        # a fresh artifact for the current head
        self.world.label(added=False)
        self.world.label(added=True)                       # the unlabeled run never reached the service
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.service.prs[7]['expires'], self.world.now + TTL)
        self.assertEqual(self.state()['label_event'], 102)

    def test_reopen_after_close_requires_a_fresh_label(self):
        self.sync()
        self.world.pr['state'] = 'closed'
        self.sync()
        self.world.pr['state'] = 'open'
        self.assertEqual(self.sync(), 'expired')
        self.assertEqual(len(self.service.commits()), 1)

    def test_view_outlives_its_seven_day_actions_artifact(self):
        self.sync()
        self.world.now += 8 * DAY
        self.assertEqual(self.sync(), 'unavailable')
        self.assertIsNotNone(self.live())
        self.assertEqual(self.state()['state'], 'published')

    def test_comment_write_interruption_republishes_under_a_new_id(self):
        self.tools.fail_updates = 1
        with self.assertRaises(ValueError):
            self.sync()
        first = self.live()['id']
        self.assertEqual(self.world.comments, [])
        self.assertEqual(self.sync(), 'published')
        self.assertNotEqual(self.live()['id'], first)
        self.assertEqual(self.state()['run'], self.live()['id'])
        self.assertEqual(self.state()['period_ends'], T0 + TTL)
        self.assertEqual(self.sync(), 'current')

    def test_service_without_lifecycle_routes_never_receives_an_upload(self):
        self.service.routes = False
        with self.assertRaises(cv.Refused):
            self.sync()
        self.assertEqual((self.service.commits(), self.world.downloads), ([], 0))

    def test_the_service_quota_refuses_the_view(self):
        self.service.max_objects = 2
        with self.assertRaisesRegex(cv.Refused, '413'):
            self.sync()
        self.assertEqual(self.service.commits(), [])

    def test_a_view_over_the_local_object_bound_is_refused_before_begin(self):
        original = cv.MAX_OBJECTS
        try:
            cv.MAX_OBJECTS = 2
            with self.assertRaisesRegex(cv.Refused, 'object bound'):
                self.sync()
        finally:
            cv.MAX_OBJECTS = original
        self.assertNotIn('POST', [m for m, _ in self.service.seen])


class Reconcile(Harness):
    def test_reconcile_never_publishes_and_removes_what_is_unwanted(self):
        self.sync()
        self.assertEqual(self.reconcile(), {7: 'kept'})
        self.world.push(HEAD_B)
        self.world.add_run(HEAD_B, 1100)
        self.assertEqual(self.reconcile(), {7: 'kept'})          # replacement is sync's job, not reconcile's
        self.world.add_run(HEAD_B, 1100, conclusion='failure')
        self.assertEqual(self.reconcile(), {7: 'revoked'})
        self.assertEqual(len(self.service.commits()), 1)

    def test_reconcile_marks_service_expiry_and_enforces_the_label_period(self):
        self.sync()
        self.world.now += TTL
        self.assertEqual(self.reconcile(), {7: 'expired'})
        self.assertEqual(self.state()['state'], 'expired')
        self.assertNotIn('DELETE', [m for m, _ in self.service.seen])   # 410 stays until the label is removed
        # A period that ends before the service's own expiry (after a reset) is enforced by DELETE.
        self.setUp()
        self.sync()
        self.service.prs[7]['expires'] = T0 + 30 * DAY
        self.world.now = T0 + TTL
        self.assertEqual(self.reconcile(), {7: 'expired'})
        self.assertIsNone(self.live())

    def test_cleanup_is_retried_after_an_interrupted_revocation(self):
        self.sync()
        self.world.pr['state'] = 'closed'
        self.service.failures[('DELETE', '/runs/')] = [500]
        with self.assertRaises(ValueError):
            self.sync()
        self.assertIsNotNone(self.live())           # interruption left the view behind
        self.assertEqual(self.reconcile(), {7: 'revoked'})
        self.assertIsNone(self.live())

    def test_paginated_listing_with_iso_and_null_fields_and_open_generations(self):
        self.sync()
        for n in (3, 8, 9, 12):
            self.service.record(n)['open'] = 'f' * 32      # begun, never committed: run and expiry are null
        self.service.empty_pages = 2                       # pages with no entries but a non-null cursor
        rows = self.worker.listing()
        self.assertEqual([r['number'] for r in rows], [3, 7, 8, 9, 12])
        self.assertEqual(rows[1], dict(number=7, run=self.live()['id'], expires_at=T0 + TTL, open_generation=False))
        self.assertEqual(rows[0], dict(number=3, run=None, expires_at=None, open_generation=True))
        self.assertEqual(sum(1 for m, p in self.service.seen if p.startswith(f'/contributor/{REPO}?') or p == f'/contributor/{REPO}'), 6)
        outcomes = self.reconcile()
        self.assertEqual(outcomes[7], 'kept')
        self.assertTrue(all(outcomes[n].startswith('error') for n in (3, 8, 9, 12)))   # unknown PRs: reported, retried

    def test_one_failing_pull_request_does_not_stop_the_others(self):
        self.sync()
        self.service.record(8)['live'] = dict(id='pr-8-' + 'e' * 32, generation='0' * 32, data=b'', summary={}, objects={})
        self.service.record(8)['expires'] = T0 + DAY
        outcomes = self.reconcile()
        self.assertEqual(outcomes[7], 'kept')
        self.assertTrue(outcomes[8].startswith('error'))


def info(name, mode=0o100644):
    item = zipfile.ZipInfo(name)
    item.external_attr = mode << 16
    item.compress_type = zipfile.ZIP_DEFLATED
    return item


class Artifact(unittest.TestCase):
    def extract(self, data):
        with tempfile.TemporaryDirectory() as d:
            target = Path(d) / 'inputs'
            return cv.extract(data, target), sorted(str(p.relative_to(target)) for p in target.rglob('*'))

    def test_representative_layout_is_accepted_with_measurements(self):
        measured, names = self.extract(artifact_zip(objects=[b'[]\n', b'x' * 100000]))
        self.assertEqual(measured['files'], 3)
        self.assertEqual(measured['expanded_bytes'], 100003)
        self.assertIn('run-summary.json', names)

    def test_inert_hostile_fixtures_are_refused(self):
        script = gzip.compress(b'#!/bin/sh\necho owned\n')
        good = hashlib.sha256(b'#!/bin/sh\n').hexdigest()
        bomb = gzip.compress(b'\0' * (cv.MAX_OBJECT_EXPANDED + 1))
        cases = {
            'path traversal': [(info('../escape'), b'x')],
            'absolute path': [(info('/etc/passwd'), b'x')],
            'nested traversal': [(info('view-objects/sha256/../../x'), b'x')],
            'symbolic link': [(info('view-objects/sha256/' + 'f' * 64, 0o120777), b'/etc/passwd')],
            'unexpected file': [(info('run.sh'), script)],
            'unexpected directory': [(info('workflows/', 0o040755), b'')],
            'bad object name': [(info('view-objects/sha256/' + 'F' * 64), script)],
            'duplicate name': [(info('run-summary.json'), b'{}')],
            'expanded bomb': [(info('view-objects/sha256/' + 'e' * 64), bomb)],
            'truncated gzip': [(info('view-objects/sha256/' + 'd' * 64), gzip.compress(b'abc' * 1000)[:-12])],
            'two gzip members': [(info('view-objects/sha256/' + 'c' * 64), gzip.compress(b'a') + gzip.compress(b'b'))],
            'not gzip': [(info('view-objects/sha256/' + good), b'#!/bin/sh\n')],
        }
        for name, extra in cases.items():
            with self.subTest(name), self.assertRaises(cv.Refused):
                self.extract(artifact_zip(extra=extra))
        link_target = gzip.compress(b'/etc/passwd')
        for name, item in (('symbolic link', info('view-objects/sha256/' + 'f' * 64, 0o120777)),
                           ('directory', info('view-objects/sha256/' + 'f' * 64 + '/', 0o040755)),
                           ('device', info('view-objects/sha256/' + 'f' * 64, 0o020644))):
            with self.subTest(name), self.assertRaisesRegex(cv.Refused, 'link, directory or special file'):
                self.extract(artifact_zip(extra=[(item, link_target if name != 'directory' else b'')]))
        with self.assertRaises(cv.Refused):
            self.extract(b'not a zip')
        with self.assertRaises(cv.Refused):
            self.extract(b'\0' * (cv.MAX_ARTIFACT_BYTES + 1))

    def test_count_summary_and_stored_byte_bounds(self):
        out = io.BytesIO()
        with zipfile.ZipFile(out, 'w') as z:
            z.writestr('view-objects/sha256/' + '0' * 64, gzip.compress(b'x'))
        with self.assertRaisesRegex(cv.Refused, 'no run summary'):
            self.extract(out.getvalue())
        with self.assertRaisesRegex(cv.Refused, 'size bound'):
            self.extract(artifact_zip(value={'pad': 'x' * cv.MAX_SUMMARY_BYTES}))
        self.assertEqual(cv.MAX_FILES, cv.MAX_OBJECTS + 1)
        self.assertLessEqual(cv.MAX_OBJECTS, 4096)               # the service's per-view object limit
        self.assertLess(cv.MAX_STORED_BYTES, 64_000_000)         # the service's per-view byte limit
        original = cv.MAX_FILES, cv.MAX_STORED_BYTES
        try:
            cv.MAX_FILES = 2
            with self.assertRaisesRegex(cv.Refused, 'too many files'):
                self.extract(artifact_zip(objects=[b'1', b'2']))
            cv.MAX_FILES, cv.MAX_STORED_BYTES = original[0], 40
            with self.assertRaisesRegex(cv.Refused, 'stored byte bound'):
                self.extract(artifact_zip(objects=[b'1', b'2', b'3']))
        finally:
            cv.MAX_FILES, cv.MAX_STORED_BYTES = original

    def test_encrypted_entries_are_refused(self):
        data = bytearray(artifact_zip())
        for signature, offset in ((b'PK\x03\x04', 6), (b'PK\x01\x02', 8)):
            start = 0
            while (start := data.find(signature, start)) != -1:
                data[start + offset] |= 1
                start += 4
        with self.assertRaisesRegex(cv.Refused, 'encoding'):
            self.extract(bytes(data))

    def test_content_is_written_as_inert_private_data(self):
        script = b'#!/bin/sh\necho owned\n'
        with tempfile.TemporaryDirectory() as d:
            target = Path(d) / 'inputs'
            cv.extract(artifact_zip(objects=[script]), target)
            for path in target.rglob('*'):
                if path.is_file():
                    self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)


class Verification(Harness):
    def test_forged_summary_fields_are_refused_by_the_pinned_verifier(self):
        forged = summary()
        forged['programs'][0]['program'] = '../../evil'
        self.world.zips[10001] = artifact_zip(value=forged)
        with self.assertRaises((ValueError, KeyError)):
            self.sync()
        self.assertNotIn('POST', [m for m, _ in self.service.seen])

    def test_active_picture_and_missing_dependency_are_refused_before_begin(self):
        active = b'<svg xmlns="http://www.w3.org/2000/svg"><script>alert(1)</script></svg>'
        bad = summary()
        bad['programs'][0]['image'] = h(active)
        self.world.zips[10001] = artifact_zip(value=bad, objects=(PIECE, INDEX, active))
        with self.assertRaises(ValueError):
            self.sync()
        self.world.zips[10001] = artifact_zip(objects=(INDEX, PICTURE))     # the index's piece is absent
        with self.assertRaises((ValueError, OSError)):
            self.sync()
        self.assertNotIn('POST', [m for m, _ in self.service.seen])

    def test_an_object_whose_content_does_not_match_its_name_is_refused(self):
        out = io.BytesIO()
        with zipfile.ZipFile(out, 'w') as z:
            z.writestr('run-summary.json', json.dumps(summary()))
            for data in (PIECE, INDEX):
                z.writestr('view-objects/sha256/' + h(data), gzip.compress(data, mtime=0))
            z.writestr('view-objects/sha256/' + h(PICTURE), gzip.compress(b'<svg/>', mtime=0))
        self.world.zips[10001] = out.getvalue()
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            self.sync()


class Comments(unittest.TestCase):
    def test_state_is_read_only_from_a_wellformed_bot_line(self):
        record = dict(state='published', label_event=1, head=HEAD_A, source='1-1', run='pr-7-' + 'a' * 32, period_ends=5)
        self.assertEqual(cv.read_state('x\n' + cv.state_line(record) + '\n'), record)
        self.assertIsNone(cv.read_state(cv.STATE_PREFIX + '{not json' + cv.STATE_SUFFIX))
        for bad in (dict(record, state='forever'), dict(record, head='zz'), dict(record, period_ends='soon'),
                    dict(record, extra=1), dict(record, run='../x'), dict(record, run='pr7-1-1')):
            self.assertIsNone(cv.read_state(cv.state_line(bad)))

    def test_only_the_bot_marker_comment_is_considered(self):
        world = World()
        line = cv.state_line(dict(state='expired', label_event=100, head=HEAD_A, source=None, run=None, period_ends=T0))
        world.comments = [dict(number=7, user=dict(login='contributor'), body=REAL.MARKER + '\n' + line)]
        self.assertIsNone(cv.find_comment(world, 7, REAL.MARKER))

    def test_times_must_carry_a_zone(self):
        self.assertEqual(cv.timestamp('2027-01-15T08:00:00Z'), cv.timestamp('2027-01-15T08:00:00+00:00'))
        self.assertEqual(cv.timestamp('2027-01-15T08:00:00.123Z'), cv.timestamp('2027-01-15T08:00:00Z'))
        for bad in ('2027-01-15T08:00:00', 1800000000, None, 'soon'):
            with self.assertRaises(ValueError):
                cv.timestamp(bad)

    def test_run_ids_come_only_from_the_service_and_name_their_pull_request(self):
        self.assertTrue(cv.Worker._run(7, 'pr-7-' + 'a' * 32))
        for bad in ('pr-8-' + 'a' * 32, 'pr7-1-1', 'pr-7-' + 'A' * 32, 'pr-7-' + 'a' * 31, None, 7):
            self.assertFalse(cv.Worker._run(7, bad))
        self.assertFalse(hasattr(cv, 'view_id'))


class Network(unittest.TestCase):
    def test_client_refreshes_identity_once_and_retries_a_transient_failure(self):
        world = World()
        service, base = start_service(self, world)
        identity = Identity()
        worker = cv.Worker(base, identity, REAL.origin, REPO)
        service.failures[('DELETE', '/runs/')] = [401, 503]
        worker.revoke(7)
        self.assertEqual(identity.issued, 2)
        self.assertEqual([m for m, _ in service.seen], ['DELETE'] * 3)

    def test_identical_commit_retry_answers_the_same_expiry(self):
        world = World()
        service, base = start_service(self, world)
        worker = cv.Worker(base, Identity(), REAL.origin, REPO)
        g, run = worker.begin(7)
        self.assertEqual(run, f'pr-7-{g}')
        data = json.dumps(dict(repository=REPO, pull_request=dict(number=7), programs=[])).encode()
        first = worker.commit(7, g, run, data)
        self.assertEqual(first, T0 + TTL)
        world.now += DAY
        self.assertEqual(worker.commit(7, g, run, data), first)          # 200, existing=true, same expiry
        other = json.dumps(dict(repository=REPO, pull_request=dict(number=7), programs=[], x=1)).encode()
        with self.assertRaises(cv.Superseded):
            worker.commit(7, g, run, other)                              # a different summary: 409
        g2, run2 = worker.begin(7)
        self.assertNotEqual(run2, run)                                   # a replacement never reuses an id
        self.assertEqual(worker.commit(7, g2, run2, data), first)        # superseding keeps the expiry
        with self.assertRaises(cv.Superseded):
            worker.commit(7, g, run, data)                               # the replaced publication

    def test_malformed_begin_and_commit_answers_are_refused(self):
        world = World()
        service, base = start_service(self, world)
        worker = cv.Worker(base, Identity(), REAL.origin, REPO)
        g = '0' * 32
        good = dict(generation=g, run=f'pr-7-{g}', url=f'/runs/{REPO}/pr-7-{g}', upload_until=iso(T0), expires_at=None)
        for change in (dict(run=f'pr-8-{g}'), dict(run=f'pr-8-{g}', url=f'/runs/{REPO}/pr-8-{g}'),
                       dict(run='pr-7-' + '1' * 32, url=f'/runs/{REPO}/pr-7-' + '1' * 32), dict(run='pr-7-' + '1' * 32), dict(url='/runs/other/x/pr-7-' + g),
                       dict(generation='zz'), dict(upload_until='later'), dict(expires_at=T0)):
            with self.subTest(change):
                worker._call = lambda *a, value=dict(good, **change), **k: (201, json.dumps(value).encode())
                with self.assertRaises(ValueError):
                    worker.begin(7)
        ok = dict(stored=True, existing=False, run=f'pr-7-{g}', url=f'/runs/{REPO}/pr-7-{g}', expires_at=iso(T0))
        for status, change in ((201, dict(existing=True)), (200, {}), (201, dict(run='pr-7-' + '1' * 32)),
                               (201, dict(expires_at=None)), (201, dict(stored=False))):
            with self.subTest(status=status, change=change):
                worker._call = lambda *a, value=dict(ok, **change), code=status, **k: (code, json.dumps(value).encode())
                with self.assertRaises(ValueError):
                    worker.commit(7, g, f'pr-7-{g}', b'{}')

    def test_ordinary_routes_refuse_a_contributor_identity_and_the_client_never_uses_them(self):
        world = World()
        service, base = start_service(self, world)
        for method, path in (('PUT', '/o/sha256/' + '0' * 64), ('POST', '/objects/present'), ('PUT', f'/runs/{REPO}/x')):
            from urllib.request import Request
            req = Request(base + path, data=b'{}', method=method, headers={'Authorization': 'Bearer contrib-1'})
            with self.assertRaises(HTTPError) as caught:
                urlopen(req)
            self.assertEqual(caught.exception.code, 403)
            caught.exception.close()
        source = Path(cv.__file__).read_text()
        self.assertNotRegex(source, r"'/o/sha256/|'/objects/present'|_call\('PUT', f'/runs/")

    def test_artifact_redirect_must_be_https_and_downloads_are_bounded(self):
        routes = {'/zip-http': (302, {'Location': 'http://storage.example/a.zip'}, b''), '/zip-large': (200, {}, b'x' * 101)}

        class Plain(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                status, headers, body = routes[self.path]
                self.send_response(status)
                for k, v in headers.items():
                    self.send_header(k, v)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Plain)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        gh = cv.GitHub(f'http://127.0.0.1:{server.server_address[1]}', 'gh-token', REPO)
        with self.assertRaisesRegex(ValueError, 'HTTPS'):
            gh.download('/zip-http', 100)
        with self.assertRaisesRegex(ValueError, 'size bound'):
            gh.download('/zip-large', 100)


class TrustBoundary(unittest.TestCase):
    def test_decision_code_never_executes_or_imports_artifact_content(self):
        source = Path(cv.__file__).read_text()
        for forbidden in ('subprocess', 'os.system', 'exec(', 'eval(', 'importlib', 'pickle', 'shutil.unpack',
                          'extractall', 'tarfile'):
            self.assertNotIn(forbidden, source)

    @unittest.skipUnless(__import__('importlib.util').util.find_spec('yaml'), 'PyYAML unavailable')
    def test_workflow_permissions_checkouts_and_both_origins(self):
        import yaml
        flow = yaml.safe_load((ROOT / '.github/workflows/sim-contributor.yml').read_text())
        self.assertEqual(flow['permissions'], {})
        self.assertEqual(set(flow[True]), {'workflow_run', 'pull_request_target', 'schedule'})
        condition = flow['jobs']['resolve']['if']
        self.assertIn("vars.G2VIEW_CONTRIBUTOR_PREVIEWS == 'true'", condition)
        self.assertNotIn('full_name', condition)            # no origin-based exclusion: both origins take this route
        self.assertIn("github.event.label.name == 'publish-g2view'", condition)
        self.assertEqual(flow['jobs']['resolve']['permissions'], {'contents': 'read', 'pull-requests': 'read'})
        for name in ('sync', 'reconcile'):
            self.assertEqual(flow['jobs'][name]['permissions'], {'contents': 'read', 'actions': 'read',
                                                                 'pull-requests': 'write', 'id-token': 'write'})
            self.assertIn("vars.G2VIEW_CONTRIBUTOR_PREVIEWS == 'true'", json.dumps(flow['jobs'][name].get('if', ''))
                          if name == 'reconcile' else condition)
        self.assertIn('needs.resolve.outputs.pr', flow['jobs']['sync']['concurrency']['group'])
        for job in flow['jobs'].values():
            self.assertNotIn('uses', job)                   # the service binds this file: no reusable workflow
            for step in job['steps']:
                text = json.dumps(step)
                self.assertNotRegex(text, r'pull_request\.head|workflow_run\.head|head_sha|head_ref')
                if 'uses' in step and step['uses'].startswith('actions/checkout@'):
                    self.assertEqual(step['with']['persist-credentials'], False)
                    ref = step['with']['ref']
                    self.assertIn(ref, ('refs/heads/${{ env.DEFAULT_BRANCH }}', '${{ env.TOOLS_COMMIT }}'))
                    if ref.startswith('refs/heads/'):
                        self.assertEqual(step['with']['sparse-checkout'], 'sim/scripts/contributor_view.py')
                    else:
                        self.assertEqual(step['with']['repository'], 'synthetos/g2emu')
                if 'uses' in step:
                    self.assertRegex(step['uses'], r'@[0-9a-f]{40}$')
                if 'run' in step:
                    self.assertIn('python3 -I trusted/sim/scripts/contributor_view.py', step['run'])
        self.assertRegex(flow['env']['TOOLS_COMMIT'], r'^[0-9a-f]{40}$')
        self.assertNotIn('download-artifact', json.dumps(flow))

    @unittest.skipUnless(__import__('importlib.util').util.find_spec('yaml'), 'PyYAML unavailable')
    def test_the_pinned_helpers_are_the_submodule_commit(self):
        import subprocess as sp
        import yaml
        flow = yaml.safe_load((ROOT / '.github/workflows/sim-contributor.yml').read_text())
        tree = sp.run(['git', '-C', str(ROOT), 'ls-tree', 'HEAD', 'sim/tools'], capture_output=True, text=True)
        if tree.returncode or not tree.stdout:
            self.skipTest('git metadata unavailable')
        self.assertEqual(tree.stdout.split()[2], flow['env']['TOOLS_COMMIT'])

    @unittest.skipUnless(__import__('importlib.util').util.find_spec('yaml'), 'PyYAML unavailable')
    def test_pull_requests_are_never_published_by_the_simulation_workflow(self):
        import yaml
        flow = yaml.safe_load((ROOT / '.github/workflows/sim.yml').read_text())
        self.assertEqual(flow['permissions'], {'contents': 'read'})
        for name in ('regression', 'sanitizers'):
            self.assertNotIn('permissions', flow['jobs'][name])
        retain = next(s for s in flow['jobs']['regression']['steps'] if s.get('name') == 'Retain publisher inputs')
        self.assertEqual(retain['if'], 'always()')
        self.assertEqual(retain['with']['name'], cv.ARTIFACT)
        self.assertEqual(retain['with']['retention-days'], 7)
        publish = flow['jobs']['publish-motion']
        self.assertIn("github.event_name != 'pull_request'", publish['if'])
        self.assertNotIn('full_name', publish['if'])
        self.assertEqual(publish['permissions'], {'contents': 'read', 'id-token': 'write'})
        text = json.dumps(publish)
        self.assertNotIn('comment.py', text)
        self.assertNotIn('pull_request.number', text)


if __name__ == '__main__':
    unittest.main()
