from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt, matplotlib.ticker as mt
import numpy as np, csv, sys
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':10,'axes.spines.right':False,'axes.spines.top':False,'text.color':'#203748','axes.labelcolor':'#203748','axes.edgecolor':'#bcc8cd','axes.linewidth':.6,'xtick.color':'#445a68','ytick.color':'#445a68','axes.axisbelow':True,'axes.unicode_minus':False,'lines.solid_capstyle':'round','xtick.major.size':2,'ytick.major.size':2,'xtick.labelsize':9.5,'ytick.labelsize':9.5})
ink='#203748';teal='#007869';blue='#235A94';rust='#B55224'; plum='#70518e';edge='#60717a';paper='#FFFFFF'
d=np.genfromtxt('records/r3_series.csv',delimiter=',',names=True);t=d['time_from_handover_s'];s,h,p=d['airspeed_mps'],d['height_m'],d['pitch_deg']
with open('records/transition_events.csv', encoding='utf-8-sig') as file:
 times = {row['event']:float(row['relative_to_H_s']) for row in csv.DictReader(file)
          if row['run']=='calibrated_w0_r3'}
T=times['Transition started']
A=times['Transition airspeed reached']
post=np.flatnonzero((t>=0)&(t<=30))
if not T < A < 0 or not post.size:
 raise ValueError('Expected a complete r3 forward transition and handover')
f,axes=plt.subplots(3,1,figsize=(7.5,5.65),sharex=True)
f.subplots_adjust(left=.108,right=.979,top=.895,bottom=.109,hspace=.34)
for i,(ax,vals,color,yl,ytick,title) in enumerate(zip(axes,[s,h,p],[blue,teal,plum],[(-1,30),(9.62,10.43),(-4.6,1.75)],[[0,10,20,30],[9.7,9.9,10.1,10.3],[-4,-2,0]],['空速 (m/s)','高度 (m)','俯仰角 (°)'])):
 ax.set_xlim(-12,30);ax.set_ylim(*yl);ax.set_yticks(ytick)
 ax.grid(axis='y',lw=.5,c='#d9e0e6')
 ax.axvspan(T,0,color='#eaf1f6',alpha=1)
 ax.axvline(T,c='#7894a5',ls='--',lw=.95);ax.axvline(A,c='#7894a5',ls=':',lw=1.1);ax.axvline(0,c=ink,lw=1.25)
 ax.set_ylabel(title,labelpad=6,fontsize=10.5);ax.plot(t,vals,c=color,lw=1.62,zorder=3)
 if i!=2:
  tar=25 if i==0 else 10
  ax.axhline(tar,color='#a46732',lw=.95,ls=(0,(4,3)),zorder=2)
  ax.text(29.7,tar-2.3 if not i else 9.969,'巡航目标 25 m/s' if i==0 else '目标高度 10 m',ha='right',va='top',size=9.5,c='#93582b')
 else:ax.axhline(0,color='#9aa9b0',lw=.65,ls='--')
 if i==0:
  for x,y,lab in [(T,1.12,'开始转换'),(A,1.33,'达到门槛'),(0,1.12,'固定翼接管')]:
   ax.annotate(lab,(x,1),(x,y),xycoords=('data','axes fraction'),textcoords=('data','axes fraction'),ha='center',va='bottom',fontsize=9.4,color=ink,arrowprops=dict(arrowstyle='-',lw=.72,color='#617686',shrinkA=1,shrinkB=0))
 def flag(x,xytext,txt):
  ii=np.argmin(np.abs(t-x));xy=(t[ii],vals[ii])
  ax.scatter(*xy,s=21,c=color,edgecolor='white',lw=.65,zorder=4)
  ax.annotate(txt,xy,xytext,ha='left',va='center',c=color,fontsize=10,arrowprops=dict(arrowstyle='-',connectionstyle='angle3,angleA=0,angleB=90',color=color,lw=.75),zorder=5)
 index=post[(np.argmax if i==0 else np.argmin)(vals[post])]
 label=[f'空速峰值 {vals[index]:.2f} m/s',f'最低高度 {vals[index]:.3f} m',f'最低俯仰角 {vals[index]:.2f}°'][i]
 flag(t[index],[(4.5,14.3),(6.4,9.729),(5.4,-3.89)][i],label.replace('-','−'))
axes[-1].set_xticks(np.arange(-10,31,5));axes[-1].set_xlabel('相对固定翼接管时刻的时间 (s)',labelpad=5)
f.savefig('records/r3_response.png',dpi=340);f.savefig('records/r3_response.pdf');plt.close(f)
f,ax=plt.subplots(figsize=(7.5,2.68));f.subplots_adjust(left=.099,right=.977,bottom=.235,top=.805)
ax.grid(axis='y',lw=.55,c='#d9e0e6')
ax.set(xlim=(-10,30),ylim=(7.45,11.58),yticks=[8,9,10,11],ylabel='高度 (m)',xlabel='相对固定翼接管时刻的时间 (s)')
ax.axvline(0,c=ink,lw=1.1);ax.axhline(10,c=edge,ls=(0,(4,3)),lw=.9)
ts=np.arange(-10,29.975,.02)
for pre,col,tag in [('default',rust,'默认参数'),('calibrated',teal,'校准参数')]:
 H=[]
 for f1 in sorted((Path(sys.argv[1])/'validation').glob(pre+'_w0_r*/trace.csv')):
  z=np.genfromtxt(f1,delimiter=',',names=True);H.append(np.interp(ts,z['t'],z['h']))
 assert len(H)==5
 H=np.array(H)
 ax.fill_between(ts,H.min(0),H.max(0),color=col,alpha=.22,linewidth=0)
 ax.plot(ts,H.mean(0),c=col,lw=1.95,label=tag)
ax.set_xticks(np.arange(-10,31,5));ax.legend(ncol=2,loc='lower left',bbox_to_anchor=(0,1.013),frameon=False,borderaxespad=0,handlelength=2.4,columnspacing=1.8)
ax.text(1,1.09,'各 5 次无风飞行',ha='right',va='center',color=edge,transform=ax.transAxes,size=9.5)
ax.text(.4,11.30,'接管',ha='left',va='center',fontsize=9.5,c=ink)
ax.text(29.8,10.36,'目标高度 10 m',ha='right',va='center',fontsize=9.6,c=edge)
for suff in ('png','pdf'): f.savefig('records/height_comparison.'+suff,dpi=340)
