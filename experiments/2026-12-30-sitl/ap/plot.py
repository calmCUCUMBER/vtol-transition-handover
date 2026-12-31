"""Replicas of both conditions. Time zero is the firmware Transition done event."""
from pathlib import Path
import csv,sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
font=FontProperties(family=['Noto Sans CJK SC', 'Noto Sans CJK JP', 'WenQuanYi Zen Hei', 'sans-serif'])
d=Path(sys.argv[1])
data=list(csv.DictReader((d/'metrics.csv').open()))
fig,ax=plt.subplots(4,2,figsize=(12.4,10),sharex=True,sharey='row')
fig.subplots_adjust(hspace=.14,wspace=.05,left=.085,right=.984,bottom=.086,top=.868)
colors=['#bb6026','#007c82']
for col,w in enumerate(('0','4')):
 ax[0,col].set_title(['无风','4 m/s 侧风'][col],fontproperties=font,fontsize=14,pad=8)
 for r,(field,label,ref) in enumerate(zip(('h','airspeed','pitch','roll'),('相对高度 (m)','空速 (m/s)','俯仰 (°)','滚转 (°)'),(10,25,0,0))):
  a=ax[r,col]
  if not col:a.set_ylabel(label,fontproperties=font,fontsize=12)
  a.axhline(ref,color='#4a6079',ls=':',lw=1)
  a.axvline(0,color='#273e5a',ls='--',lw=1)
  a.set_xlim(-10,30)
  a.spines[['top','right']].set_visible(False)
  a.spines[['left','bottom']].set_color('#a0b5bd')
  a.tick_params(colors='#253f56')
  a.grid(axis='y',color='#dfe6eb',linewidth=.6)
 for j,group in enumerate(('default','calibrated')):
  for row in data:
   if not row['case'].startswith(group+'_w'+w+'_'):continue
   v=np.genfromtxt(d/row['case']/'trace.csv',names=True,delimiter=',')
   mask=(v['t']>=-float(row['transition_s'])) & (v['t']<=30)
   for r,k in enumerate(('h','airspeed','pitch','roll')):
    ax[r,col].plot(v['t'][mask],v[k][mask],color=colors[j],lw=1,alpha=.54)
fig.text(.085,.955,'ArduPilot QuadPlane  |  前向转换与直线接管',fontproperties=font,fontsize=20,color='#172c43')
fig.text(.085,.917,'目标高度 10 m   /   巡航空速 25 m/s   /   各组 5 次独立启动   /   竖虚线为 Transition done',fontproperties=font,fontsize=11,color='#3f5364')
fig.legend([Line2D([0],[0],lw=2.5,color=c) for c in colors],['默认参数','校准参数'],loc='upper right',bbox_to_anchor=(.984,.976),frameon=False,ncol=2,prop=font)
fig.text(.54,.032,'相对交接时间 (s)',fontproperties=font,fontsize=12,ha='center')
fig.savefig(d/'comparison.png',dpi=125)
