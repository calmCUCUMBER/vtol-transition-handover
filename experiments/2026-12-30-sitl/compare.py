"""Build the matched-condition report from the two sets of measured trajectories."""
from pathlib import Path
import csv,statistics,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MultipleLocator
root=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
for platform in ('ap', 'px4'):
    if not any((root/platform/'validation').glob('*/trace.csv')):
        raise SystemExit(f'Need local {platform} traces. Run compare.py /path/to/results with both validation directories, or stats.py for published summaries.')
plt.rcParams.update({'font.sans-serif':['Noto Sans CJK SC','Noto Sans CJK JP','DejaVu Sans'],'font.family':'sans-serif',
'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
'font.size':10,'axes.edgecolor':'#b9c9d4','axes.labelcolor':'#31465e','axes.titlecolor':'#102c42',
'xtick.color':'#536979','ytick.color':'#536979','axes.grid':True,'grid.color':'#e6edf0',
'grid.linewidth':.7,'legend.frameon':False})
def read(k):
    with (root/k/'validation/metrics.csv').open() as f:return list(csv.DictReader(f))
systems={'ap':'ArduPilot QuadPlane','px4':'PX4 standard_vtol'}
sets={}; rows=[];summary=[];data={}
common='case wind transition_s h0 h0_down v0 min_h_all max_h_all loss_all loss5 loss30 drop5 drop30 sink30 h_rmse30 vmin30 vmax30 min_margin30 v_target max_roll_all max_pitch_all abs_roll_max max_pitch30 h_tail_error h_ptp_tail roll_ptp_tail pitch_ptp_tail sim_roll_ptp_tail sim_pitch_ptp_tail v_err_tail cross_max30 cross_tail course_tail capture_s track_held_after10 passed'.split()
for k in systems:
    rs=read(k)
    assert len(rs)==20 and len({r['case'] for r in rs})==20
    for r in rs:
        path=root/k/'validation'/r['case']
        data[k,r['case']]=np.genfromtxt(path/'trace.csv',names=True,delimiter=',')
        rows.append(dict(platform=k,**{col:r[col] for col in common}))
    for w in [0,4]:
        for cal in [False,True]:
            sel=[r for r in rs if int(float(r['wind']))==w and r['case'].startswith('calibrated')==cal]
            assert len(sel)==5
            sets[k,w,cal]=sel
            summary.append(dict(platform=k,wind=w,config=sel[0]['case'].split('_')[0],n=len(sel),passed=sum(r['passed']=='True' for r in sel),
                **{col+'_'+tag:round(func([float(r[col]) for r in sel]),5) for col in common[2:-2] for tag,func in [('min',min),('avg',statistics.mean),('max',max)]}))
for name,s in [('all_runs',rows),('summary',summary)]:
    with (root/(name+'.csv')).open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(s[0]));wr.writeheader();wr.writerows(s)
base='#b25126';tuned='#007a76';blue='#355fa0';ink='#132d43'
def lines(ax,k,w,cal,key,col,grid):
    z=[]
    for r in sets[k,w,cal]:
        a=data[k,r['case']];z.append(np.interp(grid,a['t'],a[key],left=np.nan,right=np.nan))
    z=np.array(z)
    ax.fill_between(grid,np.min(z,axis=0),np.max(z,axis=0),color=col,alpha=.15,linewidth=0)
    ax.plot(grid,np.mean(z,axis=0),lw=1.9,color=col)
def stamp(ax,x):
    ax.set_xlim(x,30);ax.xaxis.set_major_locator(MultipleLocator(5))
    ax.axvline(0,ls=(0,(4,3)),c='#536679',lw=1)
    ax.set_axisbelow(True)
def top(fig,title,note,c1,l1,c2,l2):
    fig.text(.073,.965,title,fontsize=17,fontweight='bold',color=ink,va='top')
    fig.text(.073,.91,note,fontsize=10,color='#456073',va='top')
    fig.legend([Line2D([],[],lw=2.8,color=c) for c in (c1,c2)],[l1,l2],ncol=2,columnspacing=1.5,loc='upper right',bbox_to_anchor=(.984,.977),fontsize=10)
fig,axes=plt.subplots(2,2,figsize=(12,7.2),sharex=True,sharey=True)
fig.subplots_adjust(top=.805,bottom=.128,left=.075,right=.976,hspace=.35,wspace=.105)
top(fig,'前向转换与固定翼接管  |  高度响应','实线为每组 5 架次均值，色带为实测极差。竖虚线为各自飞控确认进入固定翼的时刻。',base,'校准前',tuned,'校准后')
for i,k in enumerate(systems):
    for j,w in enumerate([0,4]):
        ax=axes[i,j];stamp(ax,-10)
        grid=np.arange(-10 if k=='ap' else -7.35,29.98,.04)
        ax.set_ylim(7.45,11.6)
        ax.axhline(10,color='#516072',lw=1,ls=':')
        ax.axhline(9.5,color='#88796b',lw=.8,ls=(0,(3,4)))
        for cal,c in [(False,base),(True,tuned)]:lines(ax,k,w,cal,'h',c,grid)
        ax.set_title(systems[k]+'   /   '+('无风' if w==0 else '4 m/s 东风'),loc='left',fontsize=11.5,fontweight='bold',pad=9)
        if not j:ax.set_ylabel('相对起飞点高度  (m)')
        if i:ax.set_xlabel('相对接管时间  (s)')
        z=min(float(r['min_h_all']) for r in sets[k,w,True])
        ax.text(.975,.88,f'校准后最低 {z:.2f} m',color=tuned,transform=ax.transAxes,ha='right',fontsize=10)
fig.text(.075,.025,'目标高度 10 m，水平虚线 9.5 m 为本轮下偏筛查线。PX4 曲线从转换前约 3 秒起显示。两平台的机模和目标空速不同。',fontsize=9,color='#456073')
fig.savefig(root/'altitude.png',dpi=144)
plt.close(fig)
fig,axes=plt.subplots(5,2,figsize=(12,11.8),sharex=True)
fig.subplots_adjust(top=.86,bottom=.085,left=.082,right=.976,hspace=.23,wspace=.19)
top(fig,'校准后的姿态、空速与航迹','按固定翼接管时刻对齐。实线为每组 5 架次均值，色带为实测极差。姿态为飞控估计，高度与航迹为仿真真值。',blue,'无风',tuned,'4 m/s 东风')
for j,k in enumerate(systems):
    axes[0,j].set_title(systems[k]+'   /   目标空速 '+('25' if j==0 else '15')+' m/s',loc='left',pad=10,fontweight='bold')
    for i,(key,label,lim) in enumerate([('h','高度 (m)',(9.45,10.95)),('pitch','俯仰角 (°)',(-5,5)),('roll','滚转角 (°)',(-10,10)),('airspeed','空速 (m/s)',(-1,28) if not j else (-1,17)),('cross','横向偏距 (m)',(-3.4,3.4))]):
        ax=axes[i,j];stamp(ax,-10)
        ax.set_ylabel(label)
        grid=np.arange(-10 if not j else -7.35,29.98,.04)
        if key=='cross':
            for value in (-3,3):ax.axhline(value,c='#927965',ls=':',lw=1)
        if key in ['h','airspeed']:ax.axhline(10 if key=='h' else (25 if not j else 15),c='#516072',ls=':',lw=1)
        for w,c in [(0,blue),(4,tuned)]:lines(ax,k,w,True,key,c,grid)
        lo,hi=ax.get_ylim()
        ax.set_ylim(min(lim[0],lo),max(lim[1],hi))
        if i==4:ax.set_xlabel('相对接管时间  (s)')
fig.text(.08,.02,'仅限正北直线航段。虚线表示接管时刻，点线表示目标高度、目标空速或横向容差。接管前的横向修正属于转换过程。',fontsize=9,color='#456073')
fig.savefig(root/'calibrated.png',dpi=144)
