#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Optional gcov measurement; isolated per-program counters, merged line/branch data and HTML."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import html
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from compiler import command


def gcov_command():
    return [subprocess.check_output(command() + ["-print-prog-name=gcov"], text=True).strip()]


ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / 'build-coverage'
SOURCE = ROOT.parent / 'g2core'


def merge(target, files):
    for name, observed in files.items():
        current = target.setdefault(name, dict(lines={}, branches={}, functions={}))
        for kind in ('lines', 'branches'):
            for identity, count in observed[kind].items():
                current[kind][identity] = current[kind].get(identity, 0) + count
        for identity, function in observed['functions'].items():
            dest = current['functions'].setdefault(identity, dict(function, count=0, lines={}))
            dest['count'] += function['count']
            for line, count in function['lines'].items():
                dest['lines'][line] = dest['lines'].get(line, 0) + count


def parse_gcov(profile):
    files = {}
    for path in sorted(profile.glob('*.gcov.json.gz')):
        with gzip.open(path, 'rt') as stream:
            document = json.load(stream)
        cwd = Path(document['current_working_directory'])
        for entry in document['files']:
            source = (cwd / entry['file']).resolve()
            if not source.is_relative_to(SOURCE):
                continue
            name = str(source.relative_to(SOURCE))
            data = dict(lines={}, branches={}, functions={})
            for fn in entry['functions']:
                data['functions'][fn['name']] = dict(name=fn['demangled_name'], start=fn['start_line'],
                    end=fn['end_line'], count=fn['execution_count'], lines={})
            for line in entry['lines']:
                number = line['line_number']
                data['lines'][str(number)] = data['lines'].get(str(number), 0) + line['count']
                identity = line.get('function_name')
                if identity in data['functions']:
                    fnlines = data['functions'][identity]['lines']
                    fnlines[str(number)] = fnlines.get(str(number), 0) + line['count']
                for index, branch in enumerate(line.get('branches', [])):
                    # Function and CFG edge identify inline copies across translation units.
                    key = json.dumps([identity, number, branch.get('source_block_id', index),
                                      branch.get('destination_block_id', index), branch['fallthrough'], branch['throw']])
                    data['branches'][key] = data['branches'].get(key, 0) + branch['count']
            merge(files, {name: data})
    return files


def run_one(program, corpus, output, timeout, max_seconds):
    name = str(program.relative_to(corpus).with_suffix(''))
    profile = output / 'profiles' / name
    profile.mkdir(parents=True, exist_ok=True)
    # Separate directories prevent counter races and preserve attribution to each program.
    for notes in BUILD.glob('*.gcno'):
        link = profile / notes.name
        if not link.exists():
            link.symlink_to(notes)
    if list(profile.glob('*.gcda')):
        raise ValueError(f'{profile}: old counters exist; use a fresh output directory')
    env = dict(os.environ, GCOV_PREFIX=str(profile), GCOV_PREFIX_STRIP=str(len(BUILD.parts) - 1))
    command = [str(BUILD / 'g2core-sim'), str(program), '--setup', str(ROOT / 'corpus/_setup.gcode'),
               '--out', str(profile / 'main.jsonl'), '--max-seconds', str(max_seconds)]
    start = time.monotonic()
    with (profile / 'stderr.txt').open('w') as stderr:
        try:
            status = subprocess.run(command, env=env, stderr=stderr, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            status = 'wall-timeout'
    seconds = time.monotonic() - start
    with (profile / 'gcov.log').open('w') as log:
        gcov = subprocess.run(gcov_command() + ['-j', '-b', '-c', *map(str, sorted(profile.glob('*.gcno')))],
                              cwd=profile, stdout=log, stderr=subprocess.STDOUT).returncode
    if gcov:
        raise ValueError(f'{profile}: gcov failed ({gcov}); see gcov.log')
    files = parse_gcov(profile)
    if not files or not list(profile.glob('*.gcda')):
        raise ValueError(f'{profile}: no g2core execution counters; measurement is incomplete')
    result = dict(program=name, status=status, seconds=seconds, files=files,
                  counter_files=len(list(profile.glob('*.gcda'))))
    (profile / 'coverage.json').write_text(json.dumps(result, separators=(',', ':')) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'files'}), flush=True)
    return result


def counts(data):
    return dict(lines=len(data['lines']), lines_hit=sum(c > 0 for c in data['lines'].values()),
                branches=len(data['branches']), branches_hit=sum(c > 0 for c in data['branches'].values()))


def percentage(hit, total):
    return f'{100 * hit / total:.2f}%' if total else '—'


def render(output, merged, results):
    folder = output / 'html'
    folder.mkdir(exist_ok=True)
    rows = []
    totals = dict(lines=0, lines_hit=0, branches=0, branches_hit=0)
    cpp_totals = dict(totals)
    summaries = []
    for name, data in sorted(merged.items()):
        values = counts(data)
        for key, value in values.items():
            totals[key] += value
            if name.endswith('.cpp'):
                cpp_totals[key] += value
        summaries.append(dict(file=name, **values))
        page = name.replace('/', '__') + '.html'
        rows.append(f'<tr><td><a href="{page}">{html.escape(name)}</a></td><td>'
                    f'{values["lines_hit"]}/{values["lines"]} ({percentage(values["lines_hit"], values["lines"])})</td>'
                    f'<td>{values["branches_hit"]}/{values["branches"]} '
                    f'({percentage(values["branches_hit"], values["branches"])})</td></tr>')
        branches = {}
        for identity, count in data['branches'].items():
            line = json.loads(identity)[1]
            branches.setdefault(line, []).append(count)
        source_rows = []
        for number, text in enumerate((SOURCE / name).read_text(errors='replace').splitlines(), 1):
            count = data['lines'].get(str(number))
            klass = 'none' if count is None else 'hit' if count else 'miss'
            edges = branches.get(number, [])
            label = f'{sum(c > 0 for c in edges)}/{len(edges)}' if edges else ''
            source_rows.append(f'<tr class="{klass}" id="L{number}"><td><a href="#L{number}">{number}</a></td>'
                               f'<td>{"" if count is None else count}</td><td>{label}</td><td><pre>{html.escape(text)}</pre></td></tr>')
        (folder / page).write_text(page_html(name, '<p><a href="index.html">All files</a></p><table>' + ''.join(source_rows) + '</table>'))
    text = '<p>Instrumented host build, -O0 --coverage. Lines and conditional CFG edges; g2core sources only. '
    text += 'Inline copies merged by function/line/edge. Hardware not compiled here is outside the denominator.</p>'
    text += '<table><tr><th>Source</th><th>Lines</th><th>Branches</th></tr>' + ''.join(rows) + '</table>'
    (folder / 'index.html').write_text(page_html('g2core simulator corpus coverage', text))
    summary = dict(programs=[{k: v for k, v in r.items() if k != 'files'} for r in results],
                   files=summaries, totals=totals, cpp_totals=cpp_totals,
                   compiler=subprocess.check_output(gcov_command() + ['--version'], text=True).splitlines()[0])
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    (output / 'merged.json').write_text(json.dumps(merged, separators=(',', ':')) + '\n')
    print(json.dumps(dict(totals=totals, cpp_totals=cpp_totals)), flush=True)


def page_html(title, body):
    return ('<!doctype html><meta charset="utf-8"><title>' + html.escape(title)
            + '</title><style>body{font:15px system-ui;margin:2rem}table{border-collapse:collapse}'
              'td,th{padding:3px 12px;text-align:left;border-bottom:1px solid #ddd}pre{margin:0}'
              '.hit{background:#e7f6ea}.miss{background:#ffe1df}.none{color:#666}</style><h1>'
            + html.escape(title) + '</h1>' + body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--corpus', type=Path, default=ROOT / 'corpus')
    parser.add_argument('--output', type=Path, default=BUILD / 'results')
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--timeout', type=int, default=600)
    parser.add_argument('--max-seconds', type=int, default=1800)
    parser.add_argument('--no-build', action='store_true')
    parser.add_argument('--report-only', action='store_true')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('jobs must be positive')
    output, corpus = args.output.resolve(), args.corpus.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if args.report_only:
        results = [json.loads(p.read_text()) for p in sorted((output / 'profiles').rglob('coverage.json'))]
    else:
        if not args.no_build:
            subprocess.run(['make', '-C', str(ROOT), f'-j{args.jobs}', 'coverage'], check=True)
        programs = sorted(p for p in corpus.rglob('*.gcode') if not p.name.startswith('_'))
        if not programs:
            raise ValueError('empty corpus')
        with ThreadPoolExecutor(max_workers=args.jobs) as workers:
            results = list(workers.map(lambda p: run_one(p, corpus, output, args.timeout, args.max_seconds), programs))
    if not results:
        raise ValueError('no program measurements to report')
    merged = {}
    for result in results:
        merge(merged, result['files'])
    render(output, merged, results)
    return int(any(r['status'] != 0 for r in results))


if __name__ == '__main__':
    sys.exit(main())
