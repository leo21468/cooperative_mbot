#!/usr/bin/env python3
"""analyze_bag.py (owner: B) - one row per target from bags recorded with record_bag.sh.

  ros2 run coop_control analyze_bag.py trial_01 [trial_02 ...] [--csv results.csv]

Per target: the winner, every robot's bid in the final round (cost, cost type, straight line),
whether the path bid overruled the straight line (the winner bid a path and is not the eligible
robot with the shortest straight line), how many times it was assigned (> 1 means re-auctioned after FAILED / silence),
the outcome and the time from the target first appearing on /coop/targets (= add_target) to the
winner's REACHED on /coop/robot_status. Times are bag receive times.
"""
import argparse
import csv
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPICS = ['/coop/targets', '/coop/bids', '/coop/assignments', '/coop/robot_status']
REACHED, FAILED = 2, 3
COST_TYPE = {0: 'euclid', 1: 'path'}


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        yield topic, deserialize_message(data, get_message(types[topic])), t_ns * 1e-9


def analyze(bag):
    targets = {}   # target_id -> dict

    def tgt(tid):
        return targets.setdefault(tid, {'added': None, 'xy': None, 'round': {}, 'final_bids': {},
                                        'winner': None, 'assignments': 0, 'failed_by': [],
                                        'reached': None})

    for topic, m, t in read(bag):
        if topic == '/coop/targets':
            d = tgt(m.target_id)
            if d['added'] is None:
                d['added'], d['xy'] = t, (m.x, m.y)
            d['round'] = {}                       # every (re)broadcast opens a new bidding round
        elif topic == '/coop/bids':
            tgt(m.target_id)['round'][m.robot_id] = (m.cost, COST_TYPE.get(m.cost_type, '?'), m.straight_line)
        elif topic == '/coop/assignments':
            d = tgt(m.target_id)
            d['winner'], d['final_bids'] = m.robot_id, dict(d['round'])
            d['assignments'] += 1
        elif topic == '/coop/robot_status':
            d = targets.get(m.target_id)
            if not d or d['winner'] != m.robot_id or d['reached'] is not None:
                continue
            if m.state == REACHED:
                d['reached'] = t
            elif m.state == FAILED and (not d['failed_by'] or d['failed_by'][-1] != m.robot_id):
                d['failed_by'].append(m.robot_id)

    rows = []
    for tid, d in sorted(targets.items()):
        bids = d['final_bids']
        # robots that failed this target were not eligible, so leave them out of the comparison
        rivals = {r: b for r, b in bids.items() if r not in d['failed_by']}
        by_line = min(rivals, key=lambda r: (rivals[r][2], r)) if rivals else None
        won_by_path = d['winner'] in bids and bids[d['winner']][1] == 'path' 
        if d['reached'] is not None:
            outcome = 'REACHED'
        elif d['winner'] is None:
            outcome = 'never assigned'
        else:
            outcome = 'not reached'
        rows.append({
            'bag': bag, 'target': tid,
            'x': round(d['xy'][0], 3) if d['xy'] else '', 'y': round(d['xy'][1], 3) if d['xy'] else '',
            'winner': d['winner'] if d['winner'] is not None else '',
            'bids': ' '.join(f'r{r}:{c:.3f}/{ct}/line {sl:.3f}' for r, (c, ct, sl) in sorted(bids.items())),
            'path_overruled_line': bool(won_by_path and by_line is not None and by_line != d['winner']),
            'assignments': d['assignments'],
            'failed_by': ' '.join(f'r{r}' for r in d['failed_by']),
            'outcome': outcome,
            'time_to_reached_s': round(d['reached'] - d['added'], 2) if d['reached'] and d['added'] else '',
        })
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bags', nargs='+', help='bag directories from record_bag.sh')
    ap.add_argument('--csv', help='also write the rows to this CSV file')
    args = ap.parse_args()

    rows = [r for bag in args.bags for r in analyze(bag)]
    if not rows:
        sys.exit('no targets found in ' + ' '.join(args.bags))
    cols = list(rows[0].keys())
    w = {c: max(len(c), *(len(str(r[c])) for r in rows)) for c in cols}
    print('  '.join(c.ljust(w[c]) for c in cols))
    for r in rows:
        print('  '.join(str(r[c]).ljust(w[c]) for c in cols))
    done = [r for r in rows if r['outcome'] == 'REACHED']
    print(f'\n{len(done)}/{len(rows)} targets reached', end='')
    if done:
        print(f', mean time to REACHED {sum(r["time_to_reached_s"] for r in done) / len(done):.2f} s', end='')
    print(f', {sum(r["path_overruled_line"] for r in rows)} where the path bid overruled the straight line')
    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            wr = csv.DictWriter(f, fieldnames=cols)
            wr.writeheader()
            wr.writerows(rows)
        print(f'wrote {args.csv}')


if __name__ == '__main__':
    main()
