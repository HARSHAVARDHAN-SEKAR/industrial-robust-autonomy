# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Build the baseline-vs-adaptive comparison table from run JSON files.

    ros2 run ira_benchmark compare_runs --results-dir results

Writes results/comparison.md and prints the same table to stdout. Runs are
grouped by (profile, scenario label) and averaged within a mode, so repeated
runs of the same scenario are handled correctly.
"""

import argparse
import glob
import json
import os
import statistics
import sys

# (json key, printed name, 'lower' or 'higher' is better, format)
METRICS = [
    ('ate_rmse_m', 'ATE RMSE (m)', 'lower', '{:.3f}'),
    ('ate_p95_m', 'ATE p95 (m)', 'lower', '{:.3f}'),
    ('ate_max_m', 'ATE max (m)', 'lower', '{:.3f}'),
    ('final_coverage_percent', 'Coverage (%)', 'higher', '{:.1f}'),
    ('overlap_percent', 'Overlap (%)', 'lower', '{:.1f}'),
    ('mission_seconds', 'Mission time (s)', 'lower', '{:.0f}'),
    ('interventions', 'Human interventions', 'lower', '{:.2f}'),
    ('recoveries', 'Autonomous recoveries', 'higher', '{:.2f}'),
    ('relocalizations', 'Relocalizations', 'higher', '{:.2f}'),
    ('collisions', 'Collisions', 'lower', '{:.2f}'),
    ('loop_closures', 'Loop closures', 'higher', '{:.1f}'),
    ('seconds_degraded', 'Time degraded (s)', 'lower', '{:.1f}'),
]


def load(results_dir):
    """Load every run summary JSON in the directory."""
    runs = []
    for path in sorted(glob.glob(os.path.join(results_dir, '*.json'))):
        if os.path.basename(path) == 'comparison.json':
            continue
        try:
            with open(path) as handle:
                data = json.load(handle)
            if 'mode' in data and 'run_id' in data:
                runs.append(data)
        except (json.JSONDecodeError, OSError) as exc:
            print(f'skipping {path}: {exc}', file=sys.stderr)
    return runs


def scenario_of(run):
    """Recover the scenario label from the run id (label_mode_timestamp)."""
    parts = run['run_id'].split('_')
    return parts[0] if parts else run.get('profile', 'unknown')


def aggregate(runs):
    """Group runs by (profile, scenario, mode) and average each metric."""
    groups = {}
    for run in runs:
        key = (run.get('profile', '?'), scenario_of(run), run['mode'])
        groups.setdefault(key, []).append(run)

    table = {}
    for (profile, scenario, mode), items in groups.items():
        entry = table.setdefault((profile, scenario), {})
        entry[mode] = {
            'n': len(items),
            'values': {
                key: statistics.fmean([float(i.get(key, 0.0)) for i in items])
                for key, _, _, _ in METRICS
            },
            'completed': statistics.fmean(
                [1.0 if i.get('mission_completed') else 0.0 for i in items]),
        }
    return table


def render(table):
    """Render the aggregated table as markdown."""
    lines = ['# Baseline vs adaptive benchmark', '']
    if not table:
        lines.append('_No runs found. Run a scenario first._')
        return '\n'.join(lines)

    for (profile, scenario), modes in sorted(table.items()):
        base = modes.get('baseline')
        adap = modes.get('adaptive')
        lines.append(f'## {profile} / {scenario}')
        lines.append('')
        counts = ', '.join(f'{m}: n={v["n"]}' for m, v in sorted(modes.items()))
        lines.append(f'_Runs averaged -- {counts}_')
        lines.append('')
        lines.append('| Metric | Baseline | Adaptive (ours) | Change |')
        lines.append('|---|---|---|---|')

        if base and adap:
            completed = (
                f'{base["completed"] * 100:.0f}% | {adap["completed"] * 100:.0f}% | ')
            lines.append(f'| Mission completed | {completed}|')

        for key, name, better, fmt in METRICS:
            b = base['values'][key] if base else None
            a = adap['values'][key] if adap else None
            bs = fmt.format(b) if b is not None else '-'
            as_ = fmt.format(a) if a is not None else '-'
            change = '-'
            if b is not None and a is not None:
                if abs(b) > 1e-9:
                    pct = (a - b) / abs(b) * 100.0
                    arrow = ''
                    if (better == 'lower' and a < b) or (better == 'higher' and a > b):
                        arrow = ' better'
                    elif abs(a - b) > 1e-9:
                        arrow = ' worse'
                    change = f'{pct:+.1f}%{arrow}'
                elif abs(a) > 1e-9:
                    change = 'n/a (baseline 0)'
                else:
                    change = 'no change'
            lines.append(f'| {name} | {bs} | {as_} | {change} |')
        lines.append('')
    return '\n'.join(lines)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results-dir', default='results')
    parsed, _ = parser.parse_known_args(args)

    runs = load(parsed.results_dir)
    table = aggregate(runs)
    markdown = render(table)
    print(markdown)

    out = os.path.join(parsed.results_dir, 'comparison.md')
    os.makedirs(parsed.results_dir, exist_ok=True)
    with open(out, 'w') as handle:
        handle.write(markdown + '\n')
    print(f'\nwritten: {out} ({len(runs)} run(s) considered)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
