from parking_sim import FullCourseConfig, simulate, course
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.transforms import Affine2D
import numpy as np

fig, axes = plt.subplots(1,2,figsize=(10,5),layout="constrained")
fig.suptitle("AutoRace   /   Парковка в модели с задержкой 100 мс",fontsize=16)
for ax,bay,name in zip(axes,course.BAY_X,['Слева','Справа']):
    trace=[]
    result,t,hold=simulate(bay,.12,0,1,FullCourseConfig(),.1,trace)
    assert result=='ok'
    for b,x in course.BAY_X.items():
        ax.add_patch(Rectangle((x-.26,.48),.52,.68,facecolor='#e4f6ed' if b==bay else '#f7e9e2',edgecolor='#a1aaa9'))
        if b!=bay:
            ax.text(x,.85,'Занято',ha='center',color='#8a4023')
    for state,color,label in [('APPROACH_BAY','#1c5791','Подъезд'),('PARK_IN','#008664','Въезд'),('REVERSE','#d56900','Выезд')]:
        xy=np.array([(x,y) for x,y,a,s in trace if s==state])
        ax.plot(*xy.T,color=color,ls='--' if state=='REVERSE' else '-',lw=2,label=label)
    x,y,a,_=[r for r in trace if r[3]=='PARK_HOLD'][-1]
    ax.add_patch(Rectangle((-.213,-.11025),.279,.2205,transform=Affine2D().rotate(a).translate(x,y)+ax.transData,facecolor='#00866433',edgecolor='#008664'))
    ax.set(xlim=(-1.8,-.25),ylim=(-.24,1.25),aspect='equal',title=f'{name}   ·   {t} с   ·   стоянка {hold} с',xlabel='x, м',ylabel='y, м')
    ax.legend(loc='lower center',ncol=3,fontsize=8)
    ax.spines[['top','right']].set_visible(False)
fig.savefig('parking.png',dpi=140)
