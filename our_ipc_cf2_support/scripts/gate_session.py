#!/usr/bin/env python3
"""One-shot session recorder for the roslaunch flight path.

The frozen-profile bash path (`launch_flight.sh` / `record_flight.sh` /
`finish_flight.sh`) produces a full evidence bundle: capture directory, rosbag,
runtime parameter snapshot, binary identity, entry trace and an exit receipt.
Plain `roslaunch` produces none of that, which is why its data cannot be cited.

This node closes most of the gap in one launch: it creates a timestamped session
directory, snapshots the live parameters, records the binary identity of the
running server, runs `rosbag record`, and on shutdown writes a `session.json`
manifest. It does **not** produce the CTBR `entry_trace.csv` (that is written by
the server's addon) nor the host/radio preflight receipt.

What you get per session directory:

    flight.bag                 rosbag (closes on Ctrl-C)
    runtime_params.yaml        full rosparam snapshot at start
    server_identity.json       path + sha256 of the running crazyswarm_server
    session.json               manifest: times, topics, binaries, exit status
    README.txt                 how to read this directory

⚠ Evidence grade: **citable for task-level results** (arrival, `min_obs`,
`sfc_reuse`, path, timing — all of these live in the IPC CSV and the bag), but it
does not include the CTBR-layer trace or the preflight/finish receipts that the
frozen-profile path adds. State that in the paper rather than implying parity.

    rosrun our_ipc_cf2_support gate_session.py --root ~/gate_sessions
"""
import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

DEFAULT_TOPICS = [
    '/mocap/odom', '/mocap_node/cf2/pose',
    '/obstacles/world_cloud', '/astar/grid_map', '/astar/path',
    '/mpc/path', '/mkr_arr',
    '/checked_frontend/goal', '/rviz_goal',
    '/cf2/cmd_bodyrate', '/planning/attitude_cmd',
    '/ego_crazyswarm_bridge/status', '/ego_crazyswarm_bridge/state',
    '/f1_deadline_guard/status', '/our_ipc/rc_in',
    '/cf2/log1', '/cf2/landing_diag', '/cf2/radio_schedule_status',
    '/cf2/bodyrate_entry_status', '/rosout',
]

README = """\
Gate interactive session
========================

flight.bag              rosbag recorded during this session
runtime_params.yaml     rosparam snapshot taken at launch
server_identity.json    path + sha256 of the running crazyswarm_server
session.json            manifest (times, topics, binaries, exit status)

Evidence grade
--------------
This directory came from `roslaunch our_ipc_cf2_support cf2_gate_interactive.launch`,
NOT from the frozen-profile `launch_flight.sh` path. It therefore lacks:

  * the CTBR entry trace (entry_trace.csv + .metadata.json + .exit.json)
  * the host/radio preflight receipt
  * the `finish_flight.sh` exit receipt and identity cross-check

Task-level results are still fully supported, because they come from the IPC CSV
in `~/.ros/our_ipc_logs/cf2_flight/` and from this bag:

  arrival / dist_goal      IPC CSV  dist_goal
  clearance                IPC CSV  min_obs   (⚠ voxel-eroded, see docs)
  cache reuse / rebuild    IPC CSV  sfc_reuse, rebuild, sfc_gen
  path length / detour     rosout   "[Local Astar] ... path cost if X m"
  cycle timing             IPC CSV  cycle_total

When writing the paper, cite the acquisition path explicitly. If a claim needs
the CTBR-layer trace or the preflight receipt, re-fly it through the frozen
profile's four-script path instead of this one.
"""


def sha256_of(path, limit=None):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        while True:
            chunk = stream.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def find_server_identity():
    """Return path + sha256 of every running crazyswarm_server, via /proc."""
    found = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            exe = (entry / 'exe').resolve(strict=True)
        except (OSError, RuntimeError):
            continue
        if exe.name != 'crazyswarm_server':
            continue
        try:
            digest = sha256_of(exe)
        except OSError:
            digest = None
        found.append(dict(pid=int(entry.name), path=str(exe), sha256=digest))
    return found


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=os.path.expanduser('~/gate_sessions'),
                    help='parent directory for timestamped sessions')
    ap.add_argument('--dir', default='',
                    help='exact session directory; overrides --root/--label')
    ap.add_argument('--label', default='', help='optional label in the directory name')
    ap.add_argument('--topics', default=','.join(DEFAULT_TOPICS),
                    help='comma separated rosbag topics')
    ap.add_argument('--no-bag', action='store_true', help='skip rosbag (params only)')
    # roslaunch appends __name:= / __log:= remapping args to every node; strip
    # them or argparse refuses to start.
    argv = sys.argv
    try:
        import rospy
        argv = rospy.myargv(argv=sys.argv)
    except Exception:
        argv = [w for w in sys.argv if ':=' not in w]
    args = ap.parse_args(argv[1:])

    if args.dir:
        # Caller already created this directory (and pointed
        # CTBR_ENTRY_TRACE_FILE into it), so reuse it instead of nesting a
        # second timestamp level.
        out = Path(args.dir).expanduser()
        out.mkdir(parents=True, exist_ok=True)
    elif os.environ.get('CTBR_ENTRY_TRACE_FILE'):
        # The launch needs CTBR_ENTRY_TRACE_FILE anyway; keep the bag, the
        # parameter snapshot and the entry trace in one directory.
        out = Path(os.environ['CTBR_ENTRY_TRACE_FILE']).expanduser().parent
        out.mkdir(parents=True, exist_ok=True)
    else:
        stamp = time.strftime('%Y%m%d_%H%M%S')
        name = stamp + ('_' + args.label if args.label else '')
        out = Path(args.root).expanduser() / name
        out.mkdir(parents=True, exist_ok=False)
    topics = [t for t in (x.strip() for x in args.topics.split(',')) if t]

    print('=' * 72, flush=True)
    print('GATE SESSION: %s' % out, flush=True)
    print('=' * 72, flush=True)

    # Parameter snapshot first: if anything later fails, this is the thing that
    # proves which configuration actually ran.
    params_ok = False
    try:
        with (out / 'runtime_params.yaml').open('w') as stream:
            subprocess.run(['rosparam', 'dump', '/'], stdout=stream,
                           check=True, timeout=30)
        params_ok = True
        print('[gate_session] runtime_params.yaml saved', flush=True)
    except (subprocess.SubprocessError, OSError) as exc:
        print('[gate_session] rosparam dump failed: %s' % exc, file=sys.stderr, flush=True)

    # Deterministic clock wait so the server process is already up.
    for _ in range(40):
        ident = find_server_identity()
        if ident:
            break
        time.sleep(0.25)
    ident = find_server_identity()
    (out / 'server_identity.json').write_text(
        json.dumps(dict(at=time.time(), servers=ident), ensure_ascii=False, indent=2) + '\n')
    if ident:
        for item in ident:
            print('[gate_session] server pid=%d %s sha=%s'
                  % (item['pid'], item['path'], (item['sha256'] or '?')[:16]), flush=True)
    else:
        print('[gate_session] ⚠ no crazyswarm_server process found', flush=True)

    (out / 'README.txt').write_text(README)

    bag = None
    bag_started = None
    if not args.no_bag:
        bag_path = out / 'flight.bag'
        cmd = ['rosbag', 'record', '-O', str(bag_path)] + topics
        try:
            bag = subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.STDOUT)
            bag_started = time.time()
            print('[gate_session] rosbag recording %d topics -> %s' % (len(topics), bag_path), flush=True)
            time.sleep(3.0)
            if bag.poll() is not None:
                print('[gate_session] ⚠ rosbag exited immediately (rc=%s)' % bag.returncode,
                      file=sys.stderr, flush=True)
                bag = None
        except OSError as exc:
            print('[gate_session] rosbag failed to start: %s' % exc, file=sys.stderr, flush=True)
            bag = None

    stopping = {'flag': False}

    def on_signal(_sig, _frame):
        stopping['flag'] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    print('[gate_session] ready. Ctrl-C ends the session and closes the bag.', flush=True)
    started = time.time()
    while not stopping['flag']:
        time.sleep(0.2)
        if bag is not None and bag.poll() is not None:
            print('[gate_session] rosbag exited unexpectedly (rc=%s)' % bag.returncode,
                  file=sys.stderr, flush=True)
            bag = None

    # Graceful bag close: SIGINT lets rosbag flush its index.
    if bag is not None:
        print('[gate_session] closing bag ...', flush=True)
        bag.send_signal(signal.SIGINT)
        try:
            bag.wait(timeout=15)
        except subprocess.TimeoutExpired:
            bag.kill()
            print('[gate_session] ⚠ bag did not close in 15 s, killed', file=sys.stderr, flush=True)

    manifest = dict(
        generator='our_ipc_cf2_support/gate_session.py',
        acquisition_path='roslaunch our_ipc_cf2_support cf2_gate_interactive.launch',
        evidence_grade='task-level citable; no CTBR entry trace / preflight receipt',
        directory=str(out),
        started_unix=started,
        ended_unix=time.time(),
        duration_s=round(time.time() - started, 3),
        topics=topics,
        bag=str(out / 'flight.bag') if bag_started else None,
        bag_started_unix=bag_started,
        params_saved=params_ok,
        server_identity=ident,
        notes=[
            'IPC per-cycle CSV lives in ~/.ros/our_ipc_logs/cf2_flight/, not in this directory',
            'min_obs is voxel-eroded (VoxelGrid leaf 0.2) and overstates true clearance',
            'path cost is printed by rosout as "[Local Astar] ... path cost if X m"',
        ],
    )
    (out / 'session.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')

    size = None
    if (out / 'flight.bag').is_file():
        size = (out / 'flight.bag').stat().st_size
    print('=' * 72, flush=True)
    print('[gate_session] session closed: %s' % out, flush=True)
    print('[gate_session] duration %.1f s   bag %s bytes' % (manifest['duration_s'], size), flush=True)
    print('[gate_session] IPC CSV: look in ~/.ros/our_ipc_logs/cf2_flight/ for the newest file', flush=True)
    print('=' * 72, flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
