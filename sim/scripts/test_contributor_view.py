# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Label-gated fork publication: eligibility, provenance, bounds, lifecycle races and cleanup.

GitHub and the g2view service are simulated in memory; the pinned g2emu verifier, comment
renderer and content store are the real ones. Invalid artifacts are inert data fixtures."""
import copy
import gzip
import hashlib
import http.server
import io
import json
from pathlib import Path
import re
import stat
import sys
import tempfile
import threading
import unittest
import warnings
import zipfile

import contributor_view as cv

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / 'sim' / 'tools' / 'check'
REPO = 'synthetos/g2'
FORK = 'contributor/g2'
HEAD_A, HEAD_B, BASE = 'a' * 40, 'b' * 40, 'c' * 40
DAY = 86400
T0 = 1_800_000_000


def iso(seconds):
    import datetime
    return datetime.datetime.fromtimestamp(seconds, datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def summary():
    return dict(schema=1, profile=dict(name='due', dda_hz=100000), repository='forged/repo', commit='e' * 40,
                base_commit='e' * 40, pull_request=dict(number=999, title='forged'), verified={'fake': True},
                programs=[])


def artifact_zip(value=None, objects=(b'[]\n',), extra=()):
    out = io.BytesIO()
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('run-summary.json', json.dumps(summary() if value is None else value))
        for data in objects:
            z.writestr('view-objects/sha256/' + hashlib.sha256(data).hexdigest(), gzip.compress(data, mtime=0))
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', UserWarning)   # duplicate-name fixtures are deliberate
            for info, data in extra:
                z.writestr(info, data)
    return out.getvalue()


class World:
    """In-memory GitHub state, answering the REST paths contributor_view reads."""

    def __init__(self):
        self.repo, self.token, self.api = REPO, 'gh-token', 'https://api.github.com'
        self.now = T0
        self.pr = dict(number=7, state='open', title='Faster arcs', html_url='https://github.com/x', body='',
                       user=dict(login='contributor'), labels=[dict(name=cv.LABEL)],
                       base=dict(ref='edge-preview', sha=BASE, repo=dict(full_name=REPO)),
                       head=dict(sha=HEAD_A, ref='arcs', repo=dict(full_name=FORK)))
        self.events = [dict(id=100, event='labeled', label=dict(name=cv.LABEL), actor=dict(login='riley', type='User'))]
        self.roles = {'riley': 'admin', 'helper': 'triage'}
        self.workflow = dict(id=5, path=cv.WORKFLOW_PATH)
        self.runs, self.artifacts, self.zips = [], {}, {}
        self.comments = []
        self.downloads = 0
        self.on_get = []
        self.add_run(HEAD_A, 1000)

    def add_run(self, sha, run_id, attempt=1, status='completed', conclusion='success', artifact=True, **changes):
        run = dict(id=run_id, run_attempt=attempt, workflow_id=5, path=cv.WORKFLOW_PATH, event='pull_request',
                   head_sha=sha, head_branch='arcs', status=status, conclusion=conclusion,
                   repository=dict(full_name=REPO), head_repository=dict(full_name=FORK, owner=dict(login='contributor')))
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
        if m := re.fullmatch(rf'/repos/{REPO}/actions/runs/(\d+)', path):
            return copy.deepcopy(next(r for r in self.runs if r['id'] == int(m.group(1))))
        if m := re.fullmatch(rf'/repos/{REPO}/issues/\d+/comments\?per_page=100&page=(\d+)', path):
            return copy.deepcopy(self.comments) if m.group(1) == '1' else []
        raise AssertionError('unexpected GitHub path ' + path)

    def download(self, path, limit):
        self.downloads += 1
        data = self.zips[int(re.fullmatch(rf'/repos/{REPO}/actions/artifacts/(\d+)/zip', path).group(1))]
        if len(data) > limit:
            raise ValueError('artifact exceeds its size bound')
        return data


class Service:
    """The proposed contributor-area routes: one view per PR, revocation fence, expiry."""

    def __init__(self, world):
        self.world, self.views, self.revoked, self.publications = world, {}, [], []
        self.lifecycle_routes, self.fail_revocations = True, 0

    def contributors(self, repo):
        if not self.lifecycle_routes:
            raise cv.Refused('the service has no contributor lifecycle routes')
        return [dict(number=n, **v) for n, v in sorted(self.views.items())]

    def revoke(self, repo, number):
        if self.fail_revocations:
            self.fail_revocations -= 1
            raise ValueError('service connection failed')
        self.views.pop(number, None)
        self.revoked.append(number)


class Tools:
    """Real pinned g2emu verifier/renderer/store; publication and comment writes recorded."""
    sys.path.insert(0, str(TOOLS))
    real = cv.load_tools(TOOLS)
    MARKER, body, verify, origin, LocalStore = real.MARKER, staticmethod(real.body), staticmethod(real.verify), \
        staticmethod(real.origin), real.LocalStore

    def __init__(self, world, service):
        self.world, self.service, self.during_publish = world, service, []

    def publish(self, summary, store, address, token, run_id, audience=None, workers=8):
        assert audience == 'g2view' and token is None
        for key in store.root.joinpath('sha256').iterdir():
            store.get(key.name)
        number = summary['pull_request']['number']
        self.service.views[number] = dict(run=run_id, expires_at=self.world.now + cv.TTL_SECONDS, summary=summary)
        self.service.publications.append(run_id)
        for hook in self.during_publish:
            hook()

    def update(self, text, repo, number, token, api):
        assert text.startswith(self.MARKER + '\n') and repo == REPO
        rows = [c for c in self.world.comments if c['user']['login'] == 'github-actions[bot]'
                and c['body'].startswith(self.MARKER + '\n')]
        if rows:
            rows[0]['body'] = text
        else:
            self.world.comments.append(dict(user=dict(login='github-actions[bot]'), body=text))


class Harness(unittest.TestCase):
    def setUp(self):
        self.world = World()
        self.service = Service(self.world)
        self.tools = Tools(self.world, self.service)
        self.log = []
        self.ctx = cv.Context(self.world, self.service, self.tools, 'https://view.example', 'edge-preview',
                              now=lambda: self.world.now, out=self.log.append)
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    def sync(self):
        return cv.sync(self.ctx, 7, Path(self.dir.name))

    def state(self):
        rows = [c['body'] for c in self.world.comments]
        return cv.read_state(rows[0]) if rows else None


class Publication(Harness):
    def test_labeled_fork_publishes_api_identity_not_artifact_identity(self):
        self.assertEqual(self.sync(), 'published')
        view = self.service.views[7]
        self.assertEqual(view['run'], 'fork-1000-1')
        self.assertEqual(view['summary']['repository'], REPO)
        self.assertEqual(view['summary']['commit'], HEAD_A)
        self.assertEqual(view['summary']['base_commit'], BASE)
        self.assertEqual(view['summary']['pull_request']['number'], 7)
        self.assertNotIn('verified', view['summary'])
        body = self.world.comments[0]['body']
        self.assertIn('not re-run by the base repository', body)
        self.assertIn('removed 14 days after publication', body)
        self.assertEqual(self.state(), dict(state='published', label_event=100, head=HEAD_A, run='fork-1000-1',
                                            expires_at=T0 + cv.TTL_SECONDS))

    def test_unlabeled_fork_is_simulated_only(self):
        event = dict(workflow_run=copy.deepcopy(self.world.runs[0]))
        self.world.pr['labels'] = []
        self.assertIsNone(cv.resolve('workflow_run', event, self.world))
        self.assertEqual(self.sync(), 'revoked')   # a direct sync converges to "no view"
        self.assertEqual(self.service.publications, [])
        self.assertEqual(self.world.comments, [])

    def test_label_added_after_the_build_completed(self):
        event = dict(action='labeled', label=dict(name=cv.LABEL), pull_request=copy.deepcopy(self.world.pr))
        self.assertEqual(cv.resolve('pull_request_target', event, self.world), 7)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.service.publications, ['fork-1000-1'])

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
        self.assertEqual(self.service.publications, [])

    def test_label_history_beyond_the_page_bound_fails_closed(self):
        self.world.events = [dict(id=i, event='commented') for i in range(cv.MAX_EVENT_PAGES * 100)]
        with self.assertRaises(cv.Refused):
            self.sync()

    def test_same_repository_pull_requests_are_left_to_g2core_sim(self):
        self.world.pr['head']['repo']['full_name'] = REPO
        self.assertEqual(self.sync(), 'skipped')
        self.assertEqual((self.service.revoked, self.service.publications), ([], []))
        event = dict(action='closed', pull_request=copy.deepcopy(self.world.pr))
        self.assertIsNone(cv.resolve('pull_request_target', event, self.world))

    def test_pull_request_into_another_branch_is_not_published(self):
        self.world.pr['base']['ref'] = 'main'
        self.assertEqual(self.sync(), 'revoked')
        self.assertEqual(self.service.publications, [])

    def test_missing_failed_and_expired_artifacts(self):
        def run_case(**changes):
            self.world.runs = []
            self.world.add_run(HEAD_A, 2000, **changes)
            return self.sync()
        self.world.runs = []
        self.assertEqual(self.sync(), 'pending')
        self.assertEqual(run_case(status='in_progress', conclusion=None), 'pending')
        for conclusion in ('cancelled', 'timed_out', 'skipped', 'startup_failure'):
            self.assertEqual(run_case(conclusion=conclusion), 'unavailable')
        self.assertEqual(run_case(artifact=False), 'unavailable')
        self.world.runs = []
        self.world.add_run(HEAD_A, 2000)
        self.world.artifacts[2000][0]['expired'] = True
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[2000][0].update(expired=False, expires_at=iso(T0 - 1))
        self.assertEqual(self.sync(), 'unavailable')
        self.world.artifacts[2000][0].update(expires_at=iso(T0 + DAY), size_in_bytes=cv.MAX_ARTIFACT_BYTES + 1)
        self.assertEqual(self.sync(), 'unavailable')
        self.assertEqual((self.service.publications, self.world.downloads), ([], 0))

    def test_a_failing_gate_with_an_artifact_still_publishes(self):
        self.world.runs = []
        self.world.add_run(HEAD_A, 2000, conclusion='failure')
        self.assertEqual(self.sync(), 'published')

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
        self.assertEqual(self.service.publications, [])

    def test_workflow_run_resolution_binds_path_event_and_head(self):
        run = copy.deepcopy(self.world.runs[0])
        self.assertEqual(cv.resolve('workflow_run', dict(workflow_run=run), self.world), 7)
        for changes in (dict(path='.github/workflows/evil.yml'), dict(event='push'), dict(head_sha=HEAD_B),
                        dict(head_repository=dict(full_name=REPO, owner=dict(login='synthetos')))):
            with self.subTest(changes):
                self.assertIsNone(cv.resolve('workflow_run', dict(workflow_run=dict(run, **changes)), self.world))
        self.assertIsNone(cv.resolve('schedule', {}, self.world))
        other = dict(action='labeled', label=dict(name='bug'), pull_request=copy.deepcopy(self.world.pr))
        self.assertIsNone(cv.resolve('pull_request_target', other, self.world))


class Lifecycle(Harness):
    def test_repeated_events_are_idempotent(self):
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.sync(), 'current')
        self.assertEqual(self.sync(), 'current')
        self.assertEqual(self.service.publications, ['fork-1000-1'])

    def test_a_rerun_of_the_same_head_replaces_the_view(self):
        self.sync()
        self.world.add_run(HEAD_A, 1000, attempt=2)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.service.views[7]['run'], 'fork-1000-2')
        self.assertEqual(len(self.world.comments), 1)

    def test_newer_push_supersedes_then_publishes_the_new_head(self):
        self.sync()
        self.world.push(HEAD_B)
        self.assertEqual(self.sync(), 'revoked')       # synchronize: old view removed at once
        self.assertNotIn(7, self.service.views)
        self.assertIn('newer commit', self.world.comments[0]['body'])
        self.world.add_run(HEAD_B, 1100)
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.service.views[7]['run'], 'fork-1100-1')
        self.assertEqual(self.state()['head'], HEAD_B)

    def test_stale_queued_event_for_an_old_head_publishes_nothing(self):
        old_event = dict(workflow_run=copy.deepcopy(self.world.runs[0]))
        self.world.push(HEAD_B)
        self.assertIsNone(cv.resolve('workflow_run', old_event, self.world))
        self.assertEqual(self.sync(), 'pending')         # even if forced, API state wins
        self.assertEqual(self.service.publications, [])

    def test_label_removed_and_pull_request_closed(self):
        for change in ('unlabel', 'close'):
            with self.subTest(change):
                self.setUp()
                self.sync()
                if change == 'unlabel':
                    self.world.label(added=False)
                else:
                    self.world.pr['state'] = 'closed'
                self.assertEqual(self.sync(), 'revoked')
                self.assertNotIn(7, self.service.views)
                self.assertEqual(self.state()['state'], 'removed')
                self.assertEqual(self.sync(), 'revoked')    # idempotent; comment unchanged
                self.assertEqual(self.service.publications, ['fork-1000-1'])

    def test_label_removed_during_upload_is_revoked_before_the_comment(self):
        self.tools.during_publish.append(lambda: self.world.label(added=False))
        self.assertEqual(self.sync(), 'revoked')
        self.assertNotIn(7, self.service.views)
        self.assertEqual(self.world.comments, [])   # nothing was ever announced

    def test_closed_immediately_before_the_comment(self):
        calls = []
        def close_on_recheck(path):
            if path == f'/repos/{REPO}/pulls/7':
                calls.append(path)
                if len(calls) == 3:          # first read, validation recheck, post-publish recheck
                    self.world.pr['state'] = 'closed'
        self.world.on_get.append(close_on_recheck)
        self.assertEqual(self.sync(), 'revoked')
        self.assertNotIn(7, self.service.views)
        self.assertEqual(self.world.comments, [])

    def test_change_during_validation_restarts_and_does_not_publish(self):
        calls = []
        def push_during_validation(path):
            if path == f'/repos/{REPO}/pulls/7':
                calls.append(path)
                if len(calls) == 2:
                    self.world.push(HEAD_B)
        self.world.on_get.append(push_during_validation)
        self.assertEqual(self.sync(), 'pending')
        self.assertEqual(self.service.publications, [])

    def test_expiry_is_not_silently_revived(self):
        self.sync()
        self.world.now += cv.TTL_SECONDS
        self.world.artifacts[1000][0]['expires_at'] = iso(self.world.now + DAY)   # artifact still downloadable
        self.assertEqual(self.sync(), 'expired')
        self.assertNotIn(7, self.service.views)
        self.assertEqual(self.state()['state'], 'expired')
        self.assertEqual(self.sync(), 'expired')          # repeated events do not republish
        self.assertEqual(self.service.publications, ['fork-1000-1'])
        self.world.label(added=False)
        self.world.label(added=True)                      # a maintainer's explicit fresh label
        self.assertEqual(self.sync(), 'published')
        self.assertEqual(self.state()['expires_at'], self.world.now + cv.TTL_SECONDS)

    def test_reopen_after_close_requires_a_fresh_label(self):
        self.sync()
        self.world.pr['state'] = 'closed'
        self.sync()
        self.world.pr['state'] = 'open'
        self.assertEqual(self.sync(), 'expired')
        self.assertEqual(self.service.publications, ['fork-1000-1'])

    def test_view_outlives_its_seven_day_actions_artifact(self):
        self.sync()
        self.world.now += 8 * DAY
        self.assertEqual(self.sync(), 'unavailable')
        self.assertIn(7, self.service.views)
        self.assertEqual(self.state()['state'], 'published')

    def test_service_without_lifecycle_routes_never_receives_an_upload(self):
        self.service.lifecycle_routes = False
        with self.assertRaises(cv.Refused):
            self.sync()
        self.assertEqual((self.service.publications, self.world.downloads), ([], 0))


class Reconcile(Harness):
    def test_reconcile_removes_expired_closed_and_superseded_but_never_publishes(self):
        self.sync()
        self.assertEqual(cv.reconcile(self.ctx), {7: 'kept'})
        self.world.push(HEAD_B)
        self.world.add_run(HEAD_B, 1100)
        self.assertEqual(cv.reconcile(self.ctx), {7: 'revoked'})
        self.assertEqual(self.service.publications, ['fork-1000-1'])
        self.assertEqual(self.sync(), 'published')     # the newer head publishes normally
        self.world.now += cv.TTL_SECONDS
        self.assertEqual(cv.reconcile(self.ctx), {7: 'revoked'})
        self.assertEqual(self.state()['state'], 'expired')

    def test_cleanup_is_retried_after_an_interrupted_revocation(self):
        self.sync()
        self.world.pr['state'] = 'closed'
        self.service.fail_revocations = 1
        with self.assertRaises(ValueError):
            self.sync()
        self.assertIn(7, self.service.views)           # interruption left the view behind
        self.assertEqual(cv.reconcile(self.ctx), {7: 'revoked'})
        self.assertNotIn(7, self.service.views)

    def test_one_failing_pull_request_does_not_stop_the_others(self):
        self.service.views[8] = dict(run='fork-1-1', expires_at=T0 + DAY)
        self.service.views[7] = dict(run='fork-1000-1', expires_at=T0 + DAY)
        outcomes = cv.reconcile(self.ctx)
        self.assertEqual(outcomes[7], 'kept')
        self.assertTrue(outcomes[8].startswith('error'))


def info(name, mode=0o100644):
    entry = zipfile.ZipInfo(name)
    entry.external_attr = mode << 16
    entry.compress_type = zipfile.ZIP_DEFLATED
    return entry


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
        # Otherwise-valid entries whose only defect is their file type.
        link_target = gzip.compress(b'/etc/passwd')
        for name, entry in (('symbolic link', info('view-objects/sha256/' + 'f' * 64, 0o120777)),
                            ('directory', info('view-objects/sha256/' + 'f' * 64 + '/', 0o040755)),
                            ('device', info('view-objects/sha256/' + 'f' * 64, 0o020644))):
            with self.subTest(name), self.assertRaisesRegex(cv.Refused, 'link, directory or special file'):
                self.extract(artifact_zip(extra=[(entry, link_target if name != 'directory' else b'')]))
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
        # Set the encryption flag on every local and central header.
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

    def test_forged_summary_fields_are_refused_by_the_pinned_verifier(self):
        world = World()
        service = Service(world)
        ctx = cv.Context(world, service, Tools(world, service), 'https://view.example', 'edge-preview',
                         now=lambda: world.now, out=lambda *_: None)
        forged = summary()
        forged['programs'] = [dict(program='../../evil', status='changed')]
        world.zips[10001] = artifact_zip(value=forged)
        with tempfile.TemporaryDirectory() as d, self.assertRaises((ValueError, KeyError)):
            cv.sync(ctx, 7, Path(d))
        self.assertEqual(service.publications, [])


class Comments(unittest.TestCase):
    def test_state_is_read_only_from_a_wellformed_bot_line(self):
        record = dict(state='published', label_event=1, head=HEAD_A, run='fork-1-1', expires_at=5)
        self.assertEqual(cv.read_state('x\n' + cv.state_line(record) + '\n'), record)
        self.assertIsNone(cv.read_state(cv.STATE_PREFIX + '{not json' + cv.STATE_SUFFIX))
        self.assertIsNone(cv.read_state(cv.state_line(dict(record, state='forever'))))
        self.assertIsNone(cv.read_state(cv.state_line(dict(record, head='zz'))))

    def test_only_the_bot_marker_comment_is_considered(self):
        world = World()
        line = cv.state_line(dict(state='removed', label_event=100, head=HEAD_A, run='fork-1-1', expires_at=T0 + DAY))
        world.comments = [dict(user=dict(login='contributor'), body=Tools.MARKER + '\n' + line)]
        self.assertIsNone(cv.find_comment(world, 7, Tools.MARKER))
        service = Service(world)
        ctx = cv.Context(world, service, Tools(world, service), 'https://view.example', 'edge-preview',
                         now=lambda: world.now, out=lambda *_: None)
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(cv.sync(ctx, 7, Path(d)), 'published')   # a forged "removed" record is ignored


class Responder(http.server.BaseHTTPRequestHandler):
    routes = {}

    def log_message(self, *args):
        pass

    def answer(self):
        self.server.seen.append((self.command, self.path, self.headers.get('Authorization')))
        status, headers, body = self.routes[(self.command, self.path)].pop(0)
        self.send_response(status)
        for key, value in headers.items():
            self.send_header(key, value)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    do_GET = do_DELETE = answer


class Network(unittest.TestCase):
    def serve(self, routes):
        Responder.routes = routes
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Responder)
        server.seen = []
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return server, f'http://127.0.0.1:{server.server_address[1]}'

    class Identity:
        def __init__(self):
            self.issued = 0

        def get(self, rejected=None):
            self.issued += 1
            return f'token-{self.issued}'

    def test_service_client_revokes_lists_and_refreshes_identity_once(self):
        listing = json.dumps(dict(pull_requests=[dict(number=7, run='fork-1-1', expires_at=T0)])).encode()
        server, base = self.serve({
            ('DELETE', f'/runs/{REPO}/pr/7'): [(401, {}, b''), (204, {}, b'')],
            ('GET', f'/contributor/{REPO}'): [(200, {}, listing), (405, {}, b'')],
        })
        worker = cv.Worker(base, self.Identity(), Tools.origin)
        worker.revoke(REPO, 7)
        self.assertEqual([s[2] for s in server.seen], ['Bearer token-1', 'Bearer token-2'])
        self.assertEqual(worker.contributors(REPO)[0]['number'], 7)
        with self.assertRaisesRegex(cv.Refused, 'lifecycle routes'):
            worker.contributors(REPO)

    def test_artifact_redirect_must_be_https_and_downloads_are_bounded(self):
        server, base = self.serve({
            ('GET', '/zip-http'): [(302, {'Location': 'http://storage.example/a.zip'}, b'')],
            ('GET', '/zip-large'): [(200, {}, b'x' * 101)],
        })
        gh = cv.GitHub(base, 'gh-token', REPO)
        with self.assertRaisesRegex(ValueError, 'HTTPS'):
            gh.download('/zip-http', 100)
        with self.assertRaisesRegex(ValueError, 'size bound'):
            gh.download('/zip-large', 100)


class TrustBoundary(unittest.TestCase):
    def test_decision_code_never_executes_or_imports_artifact_content(self):
        source = (Path(cv.__file__)).read_text()
        for forbidden in ('subprocess', 'os.system', 'exec(', 'eval(', 'importlib', 'pickle', 'shutil.unpack',
                          'extractall', 'tarfile'):
            self.assertNotIn(forbidden, source)

    @unittest.skipUnless(__import__('importlib.util').util.find_spec('yaml'), 'PyYAML unavailable')
    def test_workflow_permissions_and_checkouts(self):
        import yaml
        flow = yaml.safe_load((ROOT / '.github/workflows/sim-contributor.yml').read_text())
        self.assertEqual(flow['permissions'], {})
        self.assertEqual(set(flow[True]), {'workflow_run', 'pull_request_target', 'schedule'})
        self.assertEqual(flow['jobs']['resolve']['permissions'], {'contents': 'read', 'pull-requests': 'read'})
        for name in ('sync', 'reconcile'):
            self.assertEqual(flow['jobs'][name]['permissions'], {'contents': 'read', 'actions': 'read',
                                                                 'pull-requests': 'write', 'id-token': 'write'})
        for name, job in flow['jobs'].items():
            self.assertIn("vars.G2VIEW_CONTRIBUTOR_PREVIEWS == 'true'", flow['jobs']['resolve']['if'])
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
    def test_simulation_stays_unprivileged_and_same_repository_publishing_is_unchanged(self):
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
        self.assertIn('github.event.pull_request.head.repo.full_name == github.repository', publish['if'])
        self.assertEqual(publish['permissions'], {'contents': 'read', 'id-token': 'write', 'pull-requests': 'write'})


if __name__ == '__main__':
    unittest.main()
