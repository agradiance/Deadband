"""Report figures (Figure 1 and Figure 2) for the individual deadband report.

Run from the repository root after deadband_surfaces.ipynb has written
results/deadband_results_all_surfaces.csv:   python make_individual_figs.py
Writes figures/fig1_thresholds.{pdf,png} and figures/fig2_breakaway_paper.{pdf,png}.
"""
import io, os, numpy as np, pandas as pd, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from scipy.optimize import minimize
D='data/'
os.makedirs('figures',exist_ok=True)
S={'smooth':'smooth/session_20261121_114106.csv','tile':'tile/session_20261127_204218.csv','desk':'desk/session_20261127_213010.csv',
   'paper 1':'paper-1/session_20261128_210917.csv','paper 2':'paper-2/session_20261129_123339.csv','rug':'rug/session_20261126_095739.csv'}
MM=2*np.pi*16/358.3
COLS=['test','case','config','stage','pwm','trial','sample','t_ms','left_cmd','right_cmd','left_count','right_count']
def load(p):
    rows=[]
    for l in open(p):
        if l.startswith('# deadband experiment complete'): break
        if l.startswith('deadband,'): rows.append(l.split(',',1)[1])
    return pd.read_csv(io.StringIO(''.join(rows)),header=None,names=COLS)
def trials(raw):
    key=['test','case','config','stage','pwm','trial']
    s=raw[raw['sample'].isin([50,100])].pivot_table(index=key,columns='sample',aggfunc='first',
        values=['left_count','right_count','left_cmd','right_cmd','t_ms']).dropna()
    out=[]
    for w in ('left','right'):
        t=pd.DataFrame(index=s.index).reset_index(); t['wheel']=w
        t['cmd']=s[(f'{w}_cmd',100)].values.astype(int)
        late=(s[(f'{w}_count',100)]-s[(f'{w}_count',50)]).abs().values
        dt=(s[('t_ms',100)]-s[('t_ms',50)]).values/1000
        t['late']=late; t['v']=late*MM/dt; out.append(t)
    t=pd.concat(out,ignore_index=True); t=t[t.cmd!=0].copy()
    t['dir']=np.where(t.cmd>0,'fwd','rev'); t['moving']=t.late>=3; return t
T={k:trials(load(D+f)) for k,f in S.items()}
res=pd.read_csv('results/deadband_results_all_surfaces.csv')
res['surface']=res.surface.replace({'smooth floor':'smooth'})

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':7,'axes.linewidth':0.6,
    'xtick.major.width':0.6,'ytick.major.width':0.6,'legend.fontsize':6,'pdf.fonttype':42})
C={('left','fwd'):'#1f77b4',('left','rev'):'#9ecae1',('right','fwd'):'#d62728',('right','rev'):'#fc9a8f'}
M={('left','fwd'):'o',('left','rev'):'s',('right','fwd'):'o',('right','rev'):'s'}
LAB={('left','fwd'):'left fwd',('left','rev'):'left rev',('right','fwd'):'right fwd',('right','rev'):'right rev'}

# Fig 1: both wheels driven (tests 5/6 upside down, 14 on surface)
order=['smooth','tile','desk','paper 1','paper 2','rug']
fig,ax=plt.subplots(figsize=(3.45,1.85))
xs=np.arange(len(order)+1)
off={('left','fwd'):-.24,('left','rev'):-.08,('right','fwd'):.08,('right','rev'):.24}
for (w,d),o in off.items():
    cfg=5 if d=='fwd' else 6
    mk=dict(marker=M[(w,d)],ms=3.4,color=C[(w,d)],mec='k' if d=='fwd' else C[(w,d)],mew=0.3,ls='none')
    # wheels free: grey bar = range over six sessions (not a confidence interval)
    up=res[(res.case=='upside down')&(res.config==cfg)&(res.test.isin([5,6]))&(res.wheel==w)]
    ax.bar(0+o,up.PWM50.max()-up.PWM50.min(),bottom=up.PWM50.min(),width=0.13,color='0.78',lw=0,zorder=1)
    ax.plot([0+o],[up.PWM50.mean()],zorder=3,**mk)
    # surfaces: whiskers = 95 % bootstrap interval
    ys=[];lo=[];hi=[]
    for s in order:
        r=res[(res.surface==s)&(res.test==14)&(res.config==cfg)&(res.wheel==w)].iloc[0]
        ys.append(r.PWM50); lo.append(r.PWM50-r.CI_low); hi.append(r.CI_high-r.PWM50)
    ax.errorbar(xs[1:]+o,ys,yerr=[lo,hi],elinewidth=0.8,capsize=1.5,zorder=3,label=LAB[(w,d)],**mk)
ax.plot([0.5,0.5],[15,30.9],color='0.5',lw=0.6)
ax.set_xticks(xs); ax.set_xticklabels(['wheels\nfree']+['smooth','tile','desk','paper\nrun 1','paper\nrun 2','rug'])
ax.set_xlim(-.5,len(order)+.5); ax.set_ylabel('start threshold PWM$_{50}$')
ax.set_ylim(15,33); ax.grid(axis='y',lw=0.3,alpha=.6)
ax.legend(ncol=4,loc='upper left',frameon=False,handletextpad=0.2,columnspacing=0.7,borderaxespad=0.2)
fig.tight_layout(pad=0.2); fig.savefig('figures/fig1_thresholds.pdf'); fig.savefig('figures/fig1_thresholds.png',dpi=300)

# Fig 2: paper, both wheels forward, pooled runs
fig,ax=plt.subplots(figsize=(3.45,1.68))
P=pd.concat([T['paper 1'].assign(run=1),T['paper 2'].assign(run=2)])
P=P[(P.test==14)&(P.config==5)&(P.pwm<=50)]
p50s={}
for w,c in (('left','#1f77b4'),('right','#d62728')):
    rr=res[(res.surface.isin(['paper 1','paper 2']))&(res.test==14)&(res.config==5)&(res.wheel==w)]
    p50s[w]=(rr.k_mm_s_per_pwm.mean(),rr.P0.mean(),rr.PWM50.mean())
ax.axvspan(p50s['left'][2],p50s['right'][2],color='#fff1c7',zorder=0,lw=0)
ax.text((p50s['left'][2]+p50s['right'][2])/2,138,'only left\nwheel moves',ha='center',va='top',fontsize=6.3,color='#8a6d00')
ax.axhline(0,color='0.5',lw=0.5)
STRIP={'left':-11,'right':-21}
for w,c in (('left','#1f77b4'),('right','#d62728')):
    g=P[P.wheel==w]
    rng=np.random.default_rng(0); jit=rng.uniform(-.25,.25,len(g))
    mv=g.moving.values
    ax.scatter(g.pwm[mv]+jit[mv],g.v[mv],s=5,color=c,lw=0,alpha=.75,label=f'{w} wheel',zorder=3)
    ax.scatter(g.pwm[~mv]+jit[~mv],np.full((~mv).sum(),STRIP[w]),s=6,facecolor='none',edgecolor=c,lw=0.45,alpha=.7,zorder=3)
    k,p0,p50=p50s[w]
    xx=np.linspace(p0,50,10); ax.plot(xx,k*(xx-p0),'--',color=c,lw=0.8,zorder=2)
    ax.axvline(p50,color=c,lw=0.6,ls=':',zorder=2)
    ax.annotate('',xy=(p50,k*(p50-p0)),xytext=(p50,0),arrowprops=dict(arrowstyle='<->',color=c,lw=0.7,shrinkA=0,shrinkB=0),zorder=4)
    print(w,'k',k,'P0',p0,'PWM50',p50,'jump',k*(p50-p0))
ax.text(18.3,42,'jump ≈25',color='#1f77b4',fontsize=6,va='center',ha='right')
ax.text(28.6,22,'jump ≈50',color='#d62728',fontsize=6,ha='left')
ax.set_xlabel('commanded PWM (both wheels forward)',labelpad=1); ax.set_ylabel('speed, last 0.5 s (mm/s)')
ax.set_xlim(8,51); ax.set_ylim(-28,150); ax.set_yticks([-16,0,50,100,150]); ax.set_yticklabels(['stopped','0','50','100','150']); ax.grid(lw=0.3,alpha=.6)
ax.legend(loc='lower right',frameon=False,handletextpad=0.2,markerscale=1.8,borderaxespad=0.3)
fig.tight_layout(pad=0.2); fig.savefig('figures/fig2_breakaway_paper.pdf'); fig.savefig('figures/fig2_breakaway_paper.png',dpi=300)
print('Saved figures/fig1_thresholds and figures/fig2_breakaway_paper (.pdf, .png)')
