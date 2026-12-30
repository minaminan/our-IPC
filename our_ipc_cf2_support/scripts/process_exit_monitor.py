#!/usr/bin/env python3
"""Observe a child exit and save its code; never turn a flushed trace into success."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--receipt',type=Path,required=True);p.add_argument('command',nargs=argparse.REMAINDER)
    a=p.parse_args();command=a.command[1:]if a.command[:1]==['--']else a.command
    if not command:p.error('Child command required')
    child=None;received=[]
    def forward(signum,_frame):
        received.append(signum)
        if child is not None and child.poll()is None:
            try:os.killpg(child.pid,signum)
            except ProcessLookupError:pass
    signal.signal(signal.SIGINT,forward);signal.signal(signal.SIGTERM,forward)
    started=time.time();child=subprocess.Popen(command,start_new_session=True)
    if received:forward(received[-1],None)
    code=child.wait()
    data=dict(process_exit_observed=True,child_pid=child.pid,child_returncode=code,clean_exit=code==0,signals_received=received,started_at=started,ended_at=time.time())
    with a.receipt.open('x')as f:json.dump(data,f,indent=2);f.write('\n')
    return code if code>=0 else 128-code


if __name__=='__main__':raise SystemExit(main())
