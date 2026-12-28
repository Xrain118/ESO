"""Regenerate the 18 Chinese figures from the locked data."""
from pathlib import Path
import csv
import sys
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from .analyze import read,loadraw,write
from .metrics import data
from .model import TIME,ID

font='/mnt/c/Windows/Fonts/msyh.ttc'
font_manager.fontManager.addfont(font)
colors=['#006f77','#d7522f','#3b59ad','#974784','#967321']
ink='#142f46'
mpl.rcParams.update({'font.family':'Microsoft YaHei','axes.spines.top':False,'axes.spines.right':False,
    'axes.edgecolor':'#cbd5dc','axes.grid':True,'axes.axisbelow':True,'grid.color':'#e2e8eb',
    'axes.labelcolor':ink,'text.color':ink,'axes.titlecolor':ink,'axes.unicode_minus':False,
    'axes.prop_cycle':mpl.cycler(color=colors),'font.size':10,'svg.hashsalt':'d3','legend.frameon':False})
units=['m/s²','rad/s²']

def records(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))

def canvas(num,title,caption,rows=1,cols=1,height=5.8):
    fig,axes=plt.subplots(rows,cols,figsize=(11,height),squeeze=False)
    fig.subplots_adjust(left=.105,right=.955,bottom=.84/height,top=1-1.13/height,wspace=.3,hspace=.58)
    fig.text(.055,1-.38/height,f'{num:02}    {title}',fontsize=17,fontweight='bold')
    fig.text(.055,1-.73/height,caption,fontsize=10,color='#496578')
    fig.text(.055,.15/height,'M9-D3    /    synthetic_test_only    /    D0 test_only.json + D1 quad.json    /    1.700 kg    /    世界 NED · 机体 FRD',color='#526778',fontsize=9)
    return fig,axes.flatten()

def lines(ax,x,ys,labels,xlabel,ylabel):
    for y,label in zip(ys,labels):
        ax.plot(x,y,label=label,lw=1.6)
    ax.set(xlabel=xlabel,ylabel=ylabel)
    if labels:
        ax.legend(ncol=min(len(labels),4),fontsize=8,loc='best')

def figures(folder,tables,out):
    out.mkdir()
    model=read(tables/'model.json')
    rows={r['name']:r for r in records(tables/'standard.csv')}
    def raw(key):
        return loadraw(folder/'standard'/rows[key]['section']/(key+'.npz'))
    index=[]
    def save(f):
        name=f'{len(index)+1:02}.svg'
        f.savefig(out/name,metadata={'Date':None})
        f.savefig(out/(name[:-3]+'png'),dpi=95)
        index.append((name,f.texts[0].get_text()))
        plt.close(f)
    f,(ax,)=canvas(1,'机体几何与旋向','俯视图，机头朝上。FRD 的正 z 轴指向纸内，电机位置相对几何中心。')
    ax.set_aspect('equal')
    for i,(x,y,_) in enumerate(model['geometry']):
        color=colors[i//2]
        ax.plot([0,y],[0,x],lw=6,color=ink)
        ax.add_patch(plt.Circle((y,x),.065,ec=color,fc='#f5fafb',lw=2,zorder=2.5))
        ax.text(y,x,f'M{i+1} / R{i}\n'+('逆时针' if i<2 else '顺时针'),ha='center',va='center',fontsize=9,color=color)
    ax.arrow(0,0,0,.105,width=.003,color=colors[1])
    ax.set(xlim=(-.31,.31),ylim=(-.25,.25),xlabel='右 y  /  m',ylabel='前 x  /  m')
    ax.text(.096,.45,'对角轴距   0.450 m\n径向力臂   0.225 m\n投影力臂   0.159 m\n\nM 为电机编号\nR 为分配器序号',transform=f.transFigure)
    save(f)
    f,(ax,)=canvas(2,'从归一化指令到误差评价','蓝绿色为物理仿真，蓝色为采样与估计。真值只进入评价和传感器模型，ESO 不参与反馈。')
    ax.axis('off')
    def node(x,y,t,c):
        ax.text(x,y,t,ha='center',va='center',color='white',fontsize=10,transform=ax.transAxes,
                bbox=dict(boxstyle='round,pad=0.85',fc=c,ec='none'))
    def arrow(x,y,u,v,label=''):
        ax.annotate('',(u,v),(x,y),xycoords='axes fraction',arrowprops=dict(arrowstyle='->',color=ink,lw=1.5))
        ax.text((x+u)/2,(y+v)/2+.035,label,ha='center',fontsize=8,transform=ax.transAxes)
    for x,t in zip([.08,.36,.64,.91],['规定输入或 PD\n100 Hz','混控与反解\n四路驱动','电机响应\nN  /  N·m','刚体 RK4\n1 ms']):
        node(x,.8,t,colors[0])
    for x,t in zip([.91,.64,.36,.08],['虚拟传感器\n50 / 100 Hz','接收与源时钟\n因果历史','D0 观测器\nA 与 B','双目标误差\nm/s²  /  rad/s²']):
        node(x,.28,t,colors[2] if x>.1 else colors[1])
    for x in [.08,.36,.64]:
        arrow(x+.09,.8,x+.19,.8)
        arrow(x+.19,.28,x+.09,.28)
    arrow(.91,.66,.91,.42)
    ax.plot([.08,.08,.64,.64],[.67,.55,.55,.42],c=ink,transform=ax.transAxes)
    ax.text(.35,.58,'原生推力和力矩指令',transform=ax.transAxes,ha='center')
    ax.plot([.982,.998,.998,.08,.08],[.8,.8,.02,.02,.14],c=colors[1],ls='--',transform=ax.transAxes)
    ax.text(.52,.05,'外扰、实际加速度和电机作用量仅供事后对照',transform=ax.transAxes,ha='center',color=colors[1])
    save(f)
    for num,key,unit,title in [(3,'measured_N','N','单桨推力'),(4,'q_residual_Nm','N·m','单桨反扭矩幅值')]:
        f,(ax,)=canvas(num,title+'随驱动信号变化','有效区间 1100–1900，点为夹具原值，线为拟合值。低于怠速的上锁区间不参与计算。')
        for j,v in enumerate(model['fit']):
            signal=np.linspace(0,1,201)
            y=np.polynomial.polynomial.polyval(signal,v['q_coeff_Nm']) if num==4 else v['idle_N']+(v['full_N']-v['idle_N'])*signal*(.6+.4*signal)
            lab='reaction' if num==4 else 'thrust'
            ax.plot(1100+800*signal,y,color=colors[j],label=str(v['voltage'])+' V')
            ax.scatter([r['drive'] for r in v['evidence']],[r[lab] for r in v['evidence']],color=colors[j])
        ax.set(xlabel='驱动信号 / 夹具码值',ylabel=title+' / '+unit)
        ax.legend()
        save(f)
    f,axes=canvas(5,'带载电压与悬停工作点','系数 0，14 V 与 16 V 来自夹具，15 V 由曲线插值。',1,3)
    for ax,k,label in zip(axes,['h','DT','extra_N'],['集体指令 h / 无量纲','推力分母 / N 每单位','向上推力储备 / N']):
        x=[14,15,16]
        ax.plot(x,[float(rows[f'V{v}_b0_1'][k]) for v in x],'-o')
        ax.set(xlabel='电压 / V',ylabel=label,xticks=x)
    save(f)
    d=raw('reference')
    z=d['plant']
    f,axes=canvas(6,'多轴跟踪的状态历程','名义 16 V，6–16 s 同时加载多轴外扰并跟踪正弦参考。四元数按 wxyz。',2,2,7.2)
    for ax,x,labels,lab in zip(axes,[z[:,:3],z[:,3:6],z[:,6:10],z[:,10:13]],
            ['NED','NED','wxyz','FRD'],['位置 / m','速度 / m/s','姿态 / 无量纲','角速度 / rad/s']):
        lines(ax,TIME,x.T,labels,'时间 / s',lab)
    save(f)
    f,axes=canvas(7,'四路指令与电机响应','16 V，多轴跟踪，无外扰，四桨上升时间常数为 5 / 10 / 20 / 40 ms。',2,2,7.2)
    z=raw('different')['plant']
    for ax,i,lab in zip(axes,[17,21,29,33],['混控输出 / 无量纲','驱动目标 / 无量纲','响应状态 / 无量纲','单桨推力 / N']):
        lines(ax,TIME[1550:1680],z[1550:1680,i:i+4].T,['M1','M2','M3','M4'],'时间 / s',lab)
    save(f)
    for ch in range(2):
        f,axes=canvas(8+ch,('平动 NED','转动 FRD')[ch]+'的两种扰动与估计','16 V，多轴激励，执行器物理延迟 20 ms。真值按测量产生时间取值，无事后移位。',3,1,8.6)
        _,k,h,x,q=data(raw('physical20'),ch)
        for j,ax in enumerate(axes):
            lines(ax,TIME[k],[q[:,j],x[:,j],h[:,j]],['等效扰动','真实外扰','ESO'],'时间 / s','xyz'[j]+' / '+units[ch])
        save(f)
    f,axes=canvas(10,'加载、跟踪与卸载','16 V 正阶跃，水平和垂向各 2% 重力，滚转为相应余量的 0.5%。灰带为真实外扰的 ±5%。',1,3)
    for ax,key,ch,j,title in zip(axes,['step0p','step2p','step3p'],[0,0,1],[0,2,0],['北向','向下','滚转']):
        _,k,h,x,q=data(raw(key),ch)
        ax.axhspan(.95,1.05,color='#e0e8ed')
        amp=x[:,j].max()
        lines(ax,TIME[k],[x[:,j]/amp,h[:,j]/amp],['外扰','ESO'],'时间 / s',title+' / 加载幅值')
        ax.set_xlim(4,21)
    save(f)
    def select(side,key,label):
        points=sorted((int(r['x']),float(r[label])) for r in rows.values() if r['side']==side and r['key']==key and r[label])
        return np.array(points).T
    f,axes=canvas(11,'标定偏差对估计的影响','机体与激励固定。取 6–16 s 三维估计相对名义估计的增量 RMS，非法点不参与。',1,2)
    for ch,ax,keys in zip(['NED','FRD'],axes,[['mass','DT','opposite'],['Jxx','Jxy','DR','DP','DY']]):
        for key in keys:
            ax.plot(*select('eso',key,ch+'_dynamic_delta'),'.-',label={'mass':'质量','opposite':'质量与 DT 反向'}.get(key,key))
        ax.set(xlabel='相对偏差 / %',ylabel=ch+' 增量 RMS / '+units[int(ch=='FRD')])
        ax.legend(fontsize=8)
    save(f)
    f,(ax,)=canvas(12,'水平质心偏移引起的角扰动','闭环，16 V，6–16 s 多轴激励。正 z 为向下，固定竖直桨轴下 z 偏移不改变推力矩。')
    for key in ('cgx','cgy','cgz'):
        ax.plot(*select('body',key,'FRD_dynamic_delta'),'.-',label=key)
    ax.set(xlabel='质心偏移 / mm',ylabel='FRD 估计增量 RMS / rad/s²')
    ax.legend()
    save(f)
    f,axes=canvas(13,'电机响应时间与虚假扰动','16 V，对称一阶响应，正弦跟踪，无外扰。总窗为 4–24 s。',1,2)
    for ax,ch,unit in zip(axes,['NED','FRD'],units):
        x=[0,5,10,20,40,80]
        for k,label in zip(['external','equivalent'],['相对零外扰','相对等效扰动']):
            ax.plot(x,[float(rows['tau'+str(ms)][ch+'_'+k+'_total']) for ms in x],'.-',label=label)
        ax.set(xlabel='时间常数 / ms',ylabel=ch+' RMSE / '+unit)
        ax.legend(fontsize=9)
    save(f)
    f,axes=canvas(14,'输入延迟与丢帧的不同后果','16 V 多轴工况。100 ms 指令到达延迟使两通道均无有效积分。',1,2)
    for ax,key,x,xlab in zip(axes,['input','loss'],[[0,5,10,20,40,60,100],[0,1,3,5,10]],['指令附加到达延迟 / ms','随机丢帧率 / %']):
        for ch in ('NED','FRD'):
            ax.plot(x,[float(rows[key+str(v)][ch+'_rate'])*100 for v in x],'.-',label=ch)
        ax.set(xlabel=xlab,ylabel='全程有效积分率 / %')
        ax.legend()
    save(f)
    f,(ax,)=canvas(15,'质量与推力分母的共同误差','16 V，多轴激励，6–16 s。横纵坐标是离散扫描点，主对角线为同比误差。')
    grid=[-20,-10,-5,0,5,10,20]
    heat=np.array([[float(rows[f'grid_{x}_{y}']['NED_dynamic_delta']) for y in grid] for x in grid])
    ax.grid(False)
    im=ax.imshow(heat,origin='lower',cmap='YlGnBu')
    ax.set_xticks(range(7),grid)
    ax.set_yticks(range(7),grid)
    ax.set(xlabel='推力分母偏差 / %',ylabel='质量偏差 / %')
    for (i,j),v in np.ndenumerate(heat):
        ax.text(j,i,f'{v:.2f}',ha='center',va='center',color='white' if v>2.5 else ink,fontsize=8)
    with mpl.rc_context({'axes.grid':False}):
        f.colorbar(im,ax=ax,label='平动估计增量 RMS / m/s²')
    save(f)
    f,axes=canvas(16,'正式蒙特卡洛的条件分布','总窗等效误差，A 标定 199，B 动力、C 通信测量、D 联合、E 同比各 200。A 组另拒绝 1 个非法张量。',2,2,7.6)
    trials=records(tables/'trials.csv')
    for j,ch in enumerate(('NED','FRD')):
        a,b=axes[j],axes[j+2]
        for group in 'ABCDE':
            x=np.sort([float(r[ch+'_equivalent_total']) for r in trials if r['completed']=='True' and r['stage']=='formal' and r['group']==group])
            a.hist(x,bins=np.geomspace(.04 if j==0 else .1,4 if j==0 else 10,42),histtype='step',lw=1.6,label=group)
            b.step(np.r_[x[0],x],np.arange(len(x)+1)/len(x),label=group,where='post')
        for ax,lab in [(a,'次数'),(b,'累计比例')]:
            ax.set(xscale='log',xlabel=ch+' RMSE / '+units[j],ylabel=lab)
            ax.legend(ncol=3,fontsize=8)
    save(f)
    f,axes=canvas(17,'联合组的主要关联因素','正式 D 组 200 次，按 Spearman 系数绝对值取前五。符号表示方向，相关性不证明因果。',2,2,7.5)
    names=dict(voltage='电压',eta_spread='效率离散',rise='上升常数',fall='下降常数',
        jitter='抖动',physical='执行延迟',loss='丢帧率',ratio='标度比',scale='曲线标度',
        mass='质量偏差',part_xy='横向位移',angle='姿态误差',v='速度噪声',eta_common='效率共模',gyro='陀螺噪声')
    for ax,key,lab in zip(axes,['NED_external','FRD_external','NED_equivalent','FRD_equivalent'],['平动外扰','转动外扰','平动等效','转动等效']):
        items=[r for r in records(tables/'association.csv') if r['stage']=='formal' and r['target']==key+'_total'][:5][::-1]
        vals=[float(r['rho']) for r in items]
        ax.barh([names.get(r['factor'],r['factor']) for r in items],vals,color=[colors[int(v<0)] for v in vals])
        ax.set(xlabel=lab+' RMSE 的秩相关系数 / 无量纲',xlim=(-.85,.85))
        ax.axvline(0,c=ink,lw=.8)
    save(f)
    f,axes=canvas(18,'单因素测量精度与探索预算','6–16 s 多轴，正负两向较大增量。虚线为示例预算，未测区间不作插值验收。',1,2)
    for ax,ch,keys,b,unit in zip(axes,('NED','FRD'),[['mass','DT'],['Jxx','Jxy','Jxz','DR','DY']],[.1,.01],units):
        for key in keys:
            xx,yy=select('eso',key,ch+'_dynamic_delta')
            x=np.unique(abs(xx))
            ax.plot(x,[max(yy[abs(xx)==v]) for v in x],'.-',label=key if key!='mass' else '质量')
        ax.axhline(b,ls='--',color=ink)
        ax.set(yscale='log',xscale='log',xlabel='双向相对误差 / %',ylabel=ch+' 估计增量 RMS / '+unit)
        ax.legend(fontsize=8,ncol=2)
    save(f)
    html='''<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8">
<title>M9-D3 数值实验图册</title>
<style>body{margin:3rem auto;max-width:1060px;background:#eef3f6;font:16px/1.8 "Microsoft YaHei",sans-serif;color:#142f46}img{width:100%;display:block;margin:24px 0}a{color:#006f77;margin-right:1em;display:inline-block}h1{margin:0}</style>
<h1>M9-D3　六自由度数字模型与影子观测</h1>
<p>synthetic_test_only　·　实机标定 INCOMPLETE　·　主机离线分析</p>'''
    html+=''.join(f'<a href="#f{i}">{t}</a>' for i,(n,t) in enumerate(index))
    html+=''.join(f'<img id="f{i}" src="{n}" alt="{t}">' for i,(n,t) in enumerate(index))
    (out/'index.html').write_text(html+'</html>')

if __name__=='__main__':
    figures(*map(Path,sys.argv[1:]))
