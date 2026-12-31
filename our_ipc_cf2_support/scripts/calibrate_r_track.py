#!/usr/bin/env python3
"""Offline estimate of the r_track budget from an already-recorded IPC log.

`r_track` is the tracking term of

    r_tube = r_body + r_map + r_loc + r_delay + r_track

and it must be calibrated, not guessed (scripts/../docs: "r_track=0.05
是待标定占位"). The quantity it bounds is *how far the aircraft drifts off the
reference path*, so the observable is

    e_track = ||p_measured - p_reference||

with `p_reference` = the nearest discrete A* path point.

Before 2026-11-13 the planner logged `ex/ey/ez` as
`odom_p_ - p_optimal` where `p_optimal` came from `A1*X_0_ + B1*u` with `X_0_`
loaded from the measured state -- i.e. a one-step propagation increment, ~1e-4 m
and therefore useless. Those rows are still in the archive, but the columns
`px/py/pz` and `ref_x/ref_y/ref_z` were logged all along, so the correct quantity
can be reconstructed retroactively:

    e_track = ||(px,py,pz) - (ref_x,ref_y,ref_z)||

That is what this script does. It needs **no flight and no rebuild**, so the
budget can be sized before P5-C is unblocked.

Caveats it prints rather than hides:

  * the reference is the nearest discrete path *vertex*, so this over-estimates
    the true distance to the path polyline by at most `fsm/path_dis / 2`;
  * only rows with `nav == 1` have a reference; hover rows are excluded;
  * a single static corridor, one virtual box, no wind: this bounds the *observed*
    tracking error in that condition, not a proven worst case.

    python3 calibrate_r_track.py <ipc_log.csv | profile_dir> [...]
                                 [--quantile 0.99] [--json out.json]
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
from collections import OrderedDict


def columns(path):
    with open(path, newline='') as handle:
        reader = csv.reader(handle)
        header = [name.strip() for name in next(reader)]
        rows = [dict(zip(header, [v.strip() for v in row]))
                for row in reader if len(row) == len(header)]
    return rows


def number(row, key):
    value = row.get(key, '')
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def percentile(sorted_values, q):
    if not sorted_values:
        return float('nan')
    index = min(len(sorted_values) - 1, max(0, int(round(q * (len(sorted_values) - 1)))))
    return sorted_values[index]


def analyse(path, quantile):
    rows = columns(path)
    path_error, old_error, speeds = [], [], []
    for row in rows:
        if (row.get('nav', '0') or '0').strip() != '1':
            continue
        p = [number(row, k) for k in ('px', 'py', 'pz')]
        r = [number(row, k) for k in ('ref_x', 'ref_y', 'ref_z')]
        if any(v is None for v in p + r):
            continue
        e = math.dist(p, r)
        if not math.isfinite(e):
            continue
        path_error.append(e)
        v = [number(row, k) for k in ('vx', 'vy', 'vz')]
        if all(x is not None for x in v):
            speeds.append(math.sqrt(sum(x * x for x in v)))
        old = [number(row, k) for k in ('ex', 'ey', 'ez')]
        if all(x is not None for x in old):
            old_error.append(math.sqrt(sum(x * x for x in old)))
    if not path_error:
        return None
    ordered = sorted(path_error)
    ordered_old = sorted(old_error)

    buckets = OrderedDict((label, []) for label in
                          ('0.00-0.15', '0.15-0.30', '0.30-0.45', '0.45+'))
    for e, s in zip(path_error, speeds or [float('nan')] * len(path_error)):
        if not math.isfinite(s):
            continue
        key = ('0.00-0.15' if s < 0.15 else
               '0.15-0.30' if s < 0.30 else
               '0.30-0.45' if s < 0.45 else '0.45+')
        buckets[key].append(e)

    summary = OrderedDict(
        log=os.path.basename(path),
        rows_total=len(rows),
        rows_with_reference=len(path_error),
        e_track_m=OrderedDict(
            median=percentile(ordered, 0.50),
            p90=percentile(ordered, 0.90),
            p95=percentile(ordered, 0.95),
            quantile_label='p%g' % (quantile * 100),
            quantile=percentile(ordered, quantile),
            max=ordered[-1],
        ),
        old_caliber_m=OrderedDict(
            median=percentile(ordered_old, 0.50),
            max=(ordered_old[-1] if ordered_old else float('nan')),
            note='odom_p_ - p_optimal; a one-step increment, not a tracking error',
        ),
        fraction_within=OrderedDict(
            ('<=%.2f' % m, sum(1 for e in path_error if e <= m) / len(path_error))
            for m in (0.02, 0.03, 0.05, 0.08, 0.10, 0.15)),
        by_speed=OrderedDict(
            (label, dict(n=len(v),
                         median=percentile(sorted(v), 0.50),
                         p95=percentile(sorted(v), 0.95)))
            for label, v in buckets.items() if v),
    )
    return summary


def expand(targets):
    files = []
    for target in targets:
        if os.path.isdir(target):
            files.extend(sorted(glob.glob(os.path.join(target, 'our_ipc_logs', '*.csv'))))
            files.extend(sorted(glob.glob(os.path.join(target, 'ipc_logs', '*.csv'))))
        else:
            files.extend(sorted(glob.glob(target)))
    return [f for f in files if f.lower().endswith('.csv')]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('targets', nargs='+', help='IPC CSV log(s) or a profile directory')
    parser.add_argument('--quantile', type=float, default=0.99,
                        help='quantile to report as the candidate r_track (default 0.99)')
    parser.add_argument('--json', type=argparse.FileType('w'), default=None,
                        help='also write the summary as JSON')
    args = parser.parse_args()

    files = expand(args.targets)
    if not files:
        print('no CSV found for %s' % ' '.join(args.targets), file=sys.stderr)
        return 2

    summaries = []
    for path in files:
        summary = analyse(path, args.quantile)
        if summary is None:
            print('%-46s no row with nav==1 and a reference' % os.path.basename(path))
            continue
        summaries.append(summary)
        e = summary['e_track_m']
        old = summary['old_caliber_m']
        print('%-46s n=%5d  new: p50 %.4f  p95 %.4f  %s %.4f  max %.4f m   '
              '(old caliber p50 %.4f)'
              % (summary['log'], summary['rows_with_reference'],
                 e['median'], e['p95'], e['quantile_label'], e['quantile'], e['max'],
                 old['median']))
        for label, bucket in summary['by_speed'].items():
            print('      |v| %-9s n=%5d  p50 %.4f  p95 %.4f'
                  % (label, bucket['n'], bucket['median'], bucket['p95']))

    if summaries:
        pooled = [s['e_track_m']['quantile'] for s in summaries]
        print('\ncandidate r_track = p%g over %d sortie(s): min %.4f  max %.4f m'
              % (args.quantile * 100, len(pooled), min(pooled), max(pooled)))
        print('caveat: nearest discrete path vertex, so over-estimated by at most '
              'fsm/path_dis / 2; single static corridor, no wind.')

    if args.json:
        json.dump(dict(quantile=args.quantile, sorties=summaries), args.json, indent=2)
        args.json.write('\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
