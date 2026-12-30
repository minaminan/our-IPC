#!/usr/bin/env python3
"""Physical goal response of the legacy G01 adapter; predictions are not a nominal reference."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def analyze(folder):
    root=Path(folder).expanduser().resolve()
    a=np.atleast_1d(np.genfromtxt(root/'trace.csv',delimiter=',',names=True))
    p=np.column_stack([a[k] for k in 'xyz']);v=np.column_stack([a['v'+k] for k in 'xyz'])
    goal=np.column_stack([a['goal_'+k] for k in 'xyz']);pred=np.column_stack([a['pred_'+k] for k in 'xyz'])
    candidates=[p for p in root.glob('*.csv') if p.name!='trace.csv' and p.open().readline().startswith('mapping,')]
    if len(candidates)!=1:raise ValueError('Expected one IPC controller CSV in the output directory; use output_dir at launch.')
    control=np.atleast_1d(np.genfromtxt(candidates[0],delimiter=',',names=True))
    summary=json.loads((root/'summary.json').read_text())
    goals=[json.loads(line) for line in (root/'goals.jsonl').read_text().splitlines()]
    first=goals[0];direction=np.array(first['goal'])-first['origin'];direction/=max(np.linalg.norm(direction),1e-9)
    active=a['t']>=first['time_s'];active_duration=float(a['t'][-1]-first['time_s'])
    clearance=np.array(a['clearance_m']);finite=np.isfinite(clearance)
    metrics=dict(summary=summary,goal_active_duration_s=active_duration,
        maximum_goal_overshoot_m=max(0.,float(((p[active]-first['goal'])@direction).max())),
        maximum_one_step_prediction_overshoot_m=max(0.,float(((pred[active]-first['goal'])@direction).max())),
        maximum_speed_m_s=float(np.linalg.norm(v,axis=1).max()),
        max_altitude_error_m=float(np.abs(p[:,2]-first['goal'][2]).max()),
        min_sampled_body_clearance_m=float(clearance[finite].min()),
        qp_failure_rows=int(np.count_nonzero(control['mpc_ok']==0)),
        max_qp_ms=float(control['mpc'].max()),p95_qp_ms=float(np.percentile(control['mpc'],95)),
        max_control_cycle_ms=float(control['cycle_total'].max()),
        note='Closed-loop MPC predictions restart from measured state; prediction error is not comparable to nominal-reference tracking RMS. Clearance uses sampled cloud and a 0.07 m body radius.')
    (root/'analysis.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    fig,axes=plt.subplots(2,2,figsize=(12,8))
    axes[0,0].plot(p[:,0],p[:,1],label='Physical flight');axes[0,0].scatter(goal[-1,0],goal[-1,1],label='Goal',marker='x');axes[0,0].axis('equal');axes[0,0].legend()
    for i,k in enumerate('xyz'):axes[0,1].plot(a['t'],p[:,i]-goal[:,i],label=k+' goal error')
    axes[0,1].set_ylabel('Goal error (m)');axes[0,1].legend()
    axes[1,0].plot(a['t'],np.linalg.norm(v,axis=1),label='Physical speed');axes[1,0].plot(a['t'],p[:,2],label='Height');axes[1,0].legend()
    axes[1,1].plot(a['t'][finite],clearance[finite],label='Sampled body clearance');axes[1,1].legend()
    for ax in axes.flat:ax.grid(alpha=.25)
    for ax in [axes[0,1],axes[1,0],axes[1,1]]:ax.set_xlabel('Time (s)')
    fig.tight_layout();fig.savefig(root/'overview.png',dpi=150);plt.close(fig)
    return metrics


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('run_dir');args=parser.parse_args()
    print(json.dumps(analyze(args.run_dir),indent=2))
