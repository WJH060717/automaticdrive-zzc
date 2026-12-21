"""Recreate the illustrations from the same trace files used for verification."""
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
import numpy as np
from park import OUT, lanes, slot, road, loading, paths
for family in ['Noto Sans CJK SC','Microsoft YaHei','Noto Sans CJK JP','SimHei']:
    if family in {f.name for f in fm.fontManager.ttflist}:
        plt.rcParams['font.family']=family
        break
navy='#143653';teal='#007e75';red='#ba412c';steel='#416789';cloud='#dfeaf1'
plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#9ab1bf',
    'axes.labelcolor':navy,'text.color':navy,'xtick.color':navy,'ytick.color':navy,'axes.unicode_minus':False,
    'font.size':11,'legend.frameon':False,'axes.titleweight':'bold','axes.titlepad':14})
def get(r):return np.loadtxt(OUT/'traces'/(r+'.csv'),delimiter=',',skiprows=1)
def fill(ax,obj,c):
    x,y=obj.exterior.xy
    ax.fill(x,y,fc=c,ec='white',lw=1)
def paper(fig,tag,title):
    fig.text(.065,.923,tag,color=teal,size=11,weight='bold')
    fig.text(.065,.848,title,size=18,weight='bold')
def plot():
    fig,ax=plt.subplots(1,2,figsize=(12.5,5.9),gridspec_kw={'width_ratios':[1.2,1]})
    fig.subplots_adjust(left=.065,bottom=.16,right=.96,top=.735,wspace=.3)
    paper(fig,'01   /   园区仿真','同一张园区地图，分别检验道路跟踪与倒车入位')
    a=ax[0];fill(a,road,cloud);fill(a,loading,'#abdaca');fill(a,slot,'#edc3a6')
    for _,xy,_,_ in lanes:a.plot(*xy.T,'--',color=steel,lw=1)
    a.plot(*paths()['dock'][0].T,color=red,lw=2,label='倒车参考线')
    a.plot([12,12],[-3,4],color=teal,lw=1.6,ls=':')
    a.scatter([12],[0],s=28,color=teal)
    for x,y,label in [(6.5,2.4,'装卸区'),(1.,-5.6,'倒车位'),(13,4,'横穿点'),(18,15.7,'窄道掉头'),(30,1,'左转')]:
        a.text(x,y,label,fontsize=10)
    a.legend(loc='upper left')
    a.set_aspect('equal');a.set(xlabel='局部 x（米）',ylabel='局部 y（米）',xlim=(-2,35),ylim=(-6,23))
    a=ax[1]
    labels=['直行','左转']
    for i,(speed,color) in enumerate([(1.2,teal),(1.5,steel)]):
        y=[float(g['mae'])*100 for g in groups if g['scene'] in ['straight','left'] and float(g['speed'])==speed]
        bars=a.bar(np.arange(2)+(i-.5)*.32,y,.30,color=color,label=f'{speed} 米/秒')
        a.bar_label(bars,fmt='%.2f',padding=4)
    a.set_xticks([0,1],labels);a.set(ylabel='平均绝对横向误差（厘米）',ylim=(0,2.65))
    a.legend(loc='upper left')
    fig.text(.065,.04,'每档车速采用相同的五组初始条件。误差先对每次试验取绝对值的均值，再对五次试验等权平均。',color=steel)
    fig.savefig(OUT/'campus.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(2,1,figsize=(12.5,7.3),sharex=True)
    fig.subplots_adjust(left=.1,bottom=.15,right=.965,top=.745,hspace=.20)
    paper(fig,'02   /   直线倒车','加入 0.3 秒转向延迟后，同一初始偏差出现反复纠偏')
    for n,c in [(0,teal),(3,red)]:
        a=get('reverse_0.6_1_'+str(n)+'_1')
        ax[0].plot(a[:,0],a[:,6]*100,color=c,lw=2,label=['无附加延迟','延迟 0.3 秒'][n>0])
        ax[1].plot(a[:,0],np.rad2deg(a[:,10]),color=c,lw=1.8)
    ax[0].axhspan(-3,3,color=cloud,zorder=-1)
    ax[0].legend(loc='upper left',ncol=2)
    for a in ax:a.grid(axis='y',color=navy,alpha=.09);a.set_xlim(0,40)
    ax[0].set(ylabel='横向误差（厘米）',ylim=(-75,85))
    ax[1].set(ylabel='实际前轮转角（度）',xlabel='仿真时间（秒）',ylim=(-43,43))
    fig.text(.065,.042,'倒车速度 0.6 米/秒，初始横偏 +0.10 米，航向偏差 +3°。浅色带为 ±3 厘米。两条轨迹均在终点或停止条件处截断。',color=steel)
    fig.savefig(OUT/'delay.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(1,2,figsize=(12.5,5.9))
    fig.subplots_adjust(left=.085,bottom=.19,right=.97,top=.715,wspace=.3)
    paper(fig,'03   /   压力测试','窄道掉头与动态横穿需要同时检查车体边界和通行时间')
    a=ax[0];fill(a,road,cloud)
    for speed,c in [('1.0',teal),('1.2',red)]:
        t=get('uturn_'+speed+'_1_0_1')
        a.plot(t[:,1],t[:,2],color=c,lw=2,label=f'{speed} 米/秒')
    a.set(xlim=(22,33),ylim=(10,23),xlabel='局部 x（米）',ylabel='局部 y（米）')
    a.set_aspect('equal');a.legend(loc='center left',bbox_to_anchor=(1.01,.45),fontsize=9,handlelength=1.1,handletextpad=.3)
    a=ax[1]
    for giveway,c,title in [(1,teal,'定时让行'),(0,red,'保持速度')]:
        t=get('crossing_1.2_0_0_'+str(giveway))
        a.plot(t[:,0],t[:,12],color=c,lw=2,label=title)
    a.set(xlim=(2,15),ylim=(-.7,10),ylabel='车体与行人圆盘的间距（米）',xlabel='时间（秒）')
    a.axhline(0,color=navy,alpha=.4,ls='--')
    a.legend()
    fig.text(.065,.04,'左图曲线表示后轴中心，越界按整车矩形判断。右图取零偏差初态，间距小于等于零时记为接触。',color=steel)
    fig.savefig(OUT/'stress.png',dpi=150);plt.close(fig)
if __name__=='__main__':
    with (OUT/'groups.csv').open() as f:groups=list(csv.DictReader(f))
    plot()
