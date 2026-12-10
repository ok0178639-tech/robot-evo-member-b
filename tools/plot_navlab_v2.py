"""Plot actual diagnostic ablations and their paired task-cluster intervals."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
names=('navlab_v2_candidate_b6','navlab_v2_confirmation_b6')
rows=[json.loads((ROOT/'navigation_2d/results'/n/'summary.json').read_text()) for n in names]
fig,axes=plt.subplots(1,2,figsize=(11.5,4.6),constrained_layout=True)
x=np.arange(2)
for i,(method,label,color) in enumerate((('navlab_no_diagnosis','Diagnosis disabled','#dd8b64'),
    ('navlab_no_memory','Memory disabled','#9aabb3'),('navlab_agent','Full agent','#0a8190'))):
    values=[r['methods'][method]['mean_test_loss'] for r in rows]
    bars=axes[0].bar(x+(i-1)*.24,values,width=.23,color=color,label=label)
    axes[0].bar_label(bars,fmt='%.2f',fontsize=8,padding=3)
axes[0].set(xticks=x,xticklabels=('Screening','Independent confirmation'),ylabel='Composite cost (all three groups: zero failures)',title='Six-action profile')
axes[0].legend(fontsize=8)
axes[0].set_ylim(0,155)
stats=[r['comparisons']['navlab_no_diagnosis'] for r in rows]
means=[r['mean_reduction'] for r in stats]
intervals=[r['task_cluster_95_interval'] for r in stats]
axes[1].errorbar(x,means,yerr=[[m-v[0] for m,v in zip(means,intervals)],[v[1]-m for m,v in zip(means,intervals)]],fmt='o',capsize=6,color='#0a8190')
axes[1].axhline(0,color='#666',linestyle='--',linewidth=1)
axes[1].set(xticks=x,xticklabels=('Screening','Independent confirmation'),ylabel='Cost reduction versus diagnosis disabled',title='Paired 95% task-cluster intervals',xlim=(-.5,1.5))
for a in axes:
    a.grid(axis='y',alpha=.2)
fig.savefig(ROOT/'tools/navlab_v2_diagnostic_gain.png',dpi=170)
plt.close(fig)
