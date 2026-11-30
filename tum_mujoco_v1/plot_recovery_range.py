"""Scientific figures for the tested passive recovery map."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
ROOT=Path(__file__).resolve().parent;P=ROOT/'results/recovery_map'
rows=[json.loads(f.read_text()) for f in P.glob('*/summary.json') if 1<=json.loads(f.read_text())['speed']<=10]
colors={'recovered':'#24834b','ground_contact':'#c7463a','not_recovered_in_24s':'#d9a019','numerical_error':'#222222','large_lean_without_ground_contact':'#8652a5'}
outcomes={}
for r in rows:
 if r['kind']!='baseline':outcomes.setdefault((r['speed'],r['kind'],abs(r['amplitude']),r['width']),set()).add(r['status'])
sensitive={key for key,states in outcomes.items() if 'recovered' in states and len(states)>1}
for width in [.2,.5]:
 f,axs=plt.subplots(1,2,figsize=(12,5))
 for ax,kind,title,unit in zip(axs,['roll','lateral'],['Roll torque pulse','Lateral force pulse'],['Nm','N']):
  selected=[s for s in rows if s['kind']==kind and s['width']==width and s['amplitude']>0 and s.get('scale',1)==1 and not s['id'].endswith('_long')]
  for s in selected:
   ax.scatter(s['speed'],s['amplitude'],c='#8652a5' if (s['speed'],s['kind'],s['amplitude'],s['width']) in sensitive else colors.get(s['status'],'gray'),s=45,edgecolors='white',linewidth=.5,zorder=5 if (s['speed'],s['kind'],s['amplitude'],s['width']) in sensitive else 3)
  for speed in sorted(set(s['speed'] for s in selected)):
   ordered=sorted([s for s in selected if s['speed']==speed],key=lambda x:x['amplitude'])
   for lo,hi in zip(ordered,ordered[1:]):
    if lo['status']=='recovered' and hi['status'] in ['ground_contact','not_recovered_in_24s']:
     ax.plot([speed,speed],[lo['amplitude'],hi['amplitude']],c='black',lw=2,zorder=2)
  ax.set_yscale('log');ax.set(xlabel='Initial speed (m/s)',ylabel='Peak pulse amplitude ('+unit+')',title=title,xlim=(.5,10.8));ax.set_xticks(range(1,11));ax.grid(alpha=.25)
 legend=[Line2D([0],[0],marker='o',color='w',markerfacecolor=color,label=label,markersize=8) for color,label in [('#24834b','Recovered in observation window'),('#c7463a','Body/rider ground contact'),('#d9a019','Not recovered by 24 s'),('#8652a5','Outcome depends on direction / timestep')]]
 legend.append(Line2D([0],[0],color='black',label='Positive-pulse transition at 50 us'))
 f.legend(handles=legend,loc='lower center',ncol=2,fontsize=8);f.suptitle(f'Current-model recovery map: {width:g} s half-cosine pulse, no controller');f.tight_layout(rect=(0,.12,1,.95));f.savefig(P/f'recovery_map_{width:g}s.png',dpi=160);f.savefig(P/f'recovery_map_{width:g}s.pdf');plt.close(f)
