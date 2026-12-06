#!/usr/bin/env python3
"""Make a shareable figure from the recorded ROS/Isaac trial reports."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--comparison', type=Path,
                        default=ROOT/'reports/isaac_experiment_comparison.json')
    parser.add_argument('--output', type=Path,
                        default=ROOT/'reports/isaac_experiment_comparison.png')
    args = parser.parse_args()
    trials = json.loads(args.comparison.read_text())['trials']
    names = [trial['scenario'].removeprefix('ros_').replace('_',' ') for trial in trials]
    totals = np.array([trial['total'] for trial in trials])
    parts = {
        'Completed': np.array([trial['completed'] for trial in trials]),
        'Failed': np.array([trial['failed'] for trial in trials]),
        'Blocked': np.array([trial['blocked'] for trial in trials]),
    }
    parts['Unattempted'] = totals-sum(parts.values())
    colors = {'Completed':'#2a9d8f','Failed':'#e76f51',
              'Blocked':'#e9c46a','Unattempted':'#adb5bd'}
    fig,(ax1,ax2) = plt.subplots(2,1,figsize=(9,7),
                                  gridspec_kw={'height_ratios':[1,1.1]})
    left = np.zeros(len(trials))
    for label,counts in parts.items():
        pct = 100*counts/totals
        ax1.barh(names,pct,left=left,label=label,color=colors[label],height=.72)
        left += pct
    ax1.set_xlim(0,100)
    ax1.set_xlabel('Targets (%)')
    ax1.legend(ncol=4,loc='upper center',bbox_to_anchor=(.5,1.24),frameon=False)
    for i,trial in enumerate(trials):
        ax1.text(101,i,f'n={trial["total"]}',va='center',fontsize=8)
    ax1.set_xlim(0,112)
    ax1.invert_yaxis()
    ax1.set_title('X650 ROS–Isaac mission outcomes (one seed per condition)')
    ax2.axvline(.1,color='#c1121f',ls='--',lw=1,label='0.10 m tolerance')
    for i,trial in enumerate(trials):
        report = json.loads(Path(trial['report']).read_text())
        values = [attempt['error_m'] for row in report['records']
                  for attempt in row['attempts']
                  if attempt['success'] and attempt['error_m'] is not None]
        if values:
            ax2.scatter(values,[i]*len(values),s=20,color='#264653',alpha=.75)
    ax2.set_xlim(0,.115)
    ax2.set_xlabel('Verified ground mark error (m)')
    ax2.grid(axis='x',alpha=.2)
    ax2.set_yticks(range(len(names)),names)
    ax2.invert_yaxis()
    ax2.legend(loc='lower right',frameon=False)
    fig.tight_layout()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(args.output,dpi=180,bbox_inches='tight')
    fig.savefig(args.output.with_suffix('.pdf'),bbox_inches='tight')
    print(args.output)


if __name__ == '__main__':
    main()
