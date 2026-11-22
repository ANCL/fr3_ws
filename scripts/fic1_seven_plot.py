#!/usr/bin/env python3
"""IEEE-sized LaTeX figures and a seven-joint replay of recorded Gazebo motion."""
import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from PIL import Image
from fic1_compare import load
from fic1_seven_compare import DEFAULT_ODE


def chain(root, q):
    h = np.eye(4)
    points = [np.zeros(3)]
    for i in range(1,9):
        origin = root.find(f"joint[@name='joint{i}']/origin")
        r,p,y = map(float,origin.get('rpy','0 0 0').split())
        cr,sr,cp,sp,cy,sy=np.cos(r),np.sin(r),np.cos(p),np.sin(p),np.cos(y),np.sin(y)
        a=np.eye(4)
        a[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                    [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
        a[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()))
        h=h@a
        if i<=7:
            angle=q[i-1]; c,s=np.cos(angle),np.sin(angle)
            rotation=np.eye(4); rotation[:2,:2]=[[c,-s],[s,c]]
            h=h@rotation
        points.append(h[:3,3].copy())
    return np.array(points)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--ode',type=Path,default=DEFAULT_ODE)
    p.add_argument('--figures',type=Path,default=Path('docs/figures/fic1_fr3_preload_startup'))
    args=p.parse_args(); args.figures.mkdir(parents=True,exist_ok=True)
    g,c,o=load(args.run/'fic1_controller.csv'),load(args.run/'fic1_contact.csv'),load(args.ode)
    t,to=g['time_s'],o['time_s']
    f=np.interp(g['sim_time_s'],c['sim_time_s'],c['force_N'])
    px=0.45+o['x_t_m']; vx=o['dx_t_mps']
    plt.rcParams.update({'text.usetex':True,'font.family':'serif','font.size':8,'axes.labelsize':8,
        'legend.fontsize':7,'xtick.labelsize':7,'ytick.labelsize':7,'lines.linewidth':0.9,
        'axes.linewidth':0.6,'savefig.dpi':300,'pdf.fonttype':42})
    files=[]
    def save(fig,name):
        fig.tight_layout(pad=0.6)
        for ext in ('pdf','png'):
            path=args.figures/f'{name}.{ext}';fig.savefig(path);files.append(str(path))
        plt.close(fig)
    def axis(ax,label):
        ax.set(xlim=(0,36),xlabel=r'$t\;[\mathrm{s}]$',ylabel=label);ax.grid(alpha=0.3,linewidth=0.3)
    for name,cols,refs,labels in [
        ('position',['px_m','pz_m'],[px,np.full(to.size,0.2)], [r'$p_x\;[\mathrm{m}]$',r'$p_z\;[\mathrm{m}]$']),
        ('velocity',['vx_mps','vz_mps'],[vx,np.zeros(to.size)], [r'$\dot p_x\;[\mathrm{m/s}]$',r'$\dot p_z\;[\mathrm{m/s}]$'])]:
        fig,axes=plt.subplots(2,1,figsize=(3.5,2.8))
        for k,(col,ref,label) in enumerate(zip(cols,refs,labels)):
            scale,offset=(1e6,0.2) if col=='pz_m' else (1,0)
            if col=='pz_m':label=r'$(p_z-0.200)\;[\mathrm{\mu m}]$'
            axes[k].plot(t,(g[col]-offset)*scale,label=r'$\mathrm{Gazebo}$')
            axes[k].plot(to[::10],(ref[::10]-offset)*scale,'--',label=r'$\mathrm{hmfc\ ODE}$');axis(axes[k],label)
            desired={'px_m':'pdx_m','pz_m':'pdz_m','vx_mps':'vdx_mps','vz_mps':'vdz_mps'}[col]
            axes[k].plot(t,(g[desired]-offset)*scale,':',label=r'$\mathrm{Reference}$')
        axes[0].legend(frameon=False,ncol=3);save(fig,name)
    fig,axes=plt.subplots(2,1,figsize=(3.5,2.8))
    for ax in axes:
        ax.plot(t,f,label=r'$f_{\mathrm{truth}}$');ax.plot(t,g['wrench_z'],'--',label=r'$\hat f_O$')
        ax.plot(t,g['force_command_N'],'-.',label=r'$f_c$')
        ax.axhline(10,color='k',linestyle=':',label=r'$f_{\mathrm{ODE}}=f_d$');axis(ax,r'$f\;[\mathrm{N}]$')
    axes[0].set_title(r'$0\leq t\leq36\,\mathrm{s}$')
    axes[1].set_title(r'$0\leq t\leq2\,\mathrm{s}$')
    axes[1].set(xlim=(0,2));axes[0].legend(frameon=False,ncol=2);save(fig,'contact_force')
    fig,axes=plt.subplots(2,1,figsize=(3.5,2.8))
    for ax,col,label in zip(axes,['upx','upz'],[r'$u_x\;[\mathrm{m/s^2}]$',r'$u_z\;[\mathrm{m/s^2}]$']):
        ax.plot(t,g[col]);axis(ax,label)
    save(fig,'control_input')
    for name,prefix,label in [('joint_position','q',r'q'),('joint_velocity','dq',r'\dot q'),('joint_torque','tau',r'\tau')]:
        fig,axes=plt.subplots(4,2,figsize=(7.16,5.6))
        for i,ax in enumerate(axes.flat[:7],1):
            legend = rf'$\tau_{{\mathrm{{c}},{i}}}$' if prefix=='tau' else rf'${label}_{{{i}}}$'
            ax.plot(t,g[f'{prefix}{i}'],label=legend)
            if prefix=='tau':
                ax.plot(t,g[f'total{i}'],'--',label=rf'$\tau_{{\mathrm{{total}},{i}}}$')
                if i in (2,4):
                    ref=(-1 if i==2 else 1)*o[f'tau{1 if i==2 else 2}_Nm']
                    ax.plot(to[::10],ref[::10],':',label=r'$\tau_{\mathrm{ODE}}$')
                ax.legend(frameon=False,ncol=3)
            unit=r'\mathrm{N\,m}' if prefix=='tau' else r'\mathrm{rad/s}' if prefix=='dq' else r'\mathrm{rad}'
            axis(ax,rf'${label}_{{{i}}}\;[{unit}]$')
        axes.flat[7].set_visible(False);save(fig,name)
    fig,axes=plt.subplots(2,1,figsize=(3.5,2.8))
    for i in (1,3,5,6,7):axes[0].plot(t,1e3*(g[f'q{i}']-g[f'q{i}'][0]),label=rf'$e_{{q,{i}}}$')
    axis(axes[0],r'$e_q\;[\mathrm{mrad}]$');axes[0].legend(frameon=False,ncol=5)
    axes[1].plot(t,g['sigma']);axis(axes[1],r'$\sigma_{\min}(A)$');save(fig,'posture')
    fig,axes=plt.subplots(2,1,figsize=(3.5,2.8))
    delta=g['px_m']-np.interp(t,to,px)
    for ax in axes:ax.plot(t,delta*1e3);axis(ax,r'$p_x-p_x^{\mathrm{ODE}}\;[\mathrm{mm}]$')
    axes[1].set_xlim(8,36);save(fig,'ode_difference')
    root=ET.parse(args.run/'fic1_model.urdf').getroot()
    times=np.linspace(0,36,121)
    q=np.column_stack([np.interp(times,t,g[f'q{i}']) for i in range(1,8)])
    xyz=np.array([chain(root,row) for row in q])
    fk_error=max(float(np.max(np.abs(xyz[:,-1,col]-np.interp(times,t,g[name]))))
                 for col,name in [(0,'px_m'),(2,'pz_m')])
    assert fk_error<1e-10, f'Replay kinematics mismatch: {fk_error}'
    fig=plt.figure(figsize=(6.4,4.8));ax=fig.add_subplot(projection='3d')
    ax.set(xlim=(-0.1,0.85),ylim=(-0.3,0.3),zlim=(0,0.9),
           xlabel=r'$x_b\;[\mathrm{m}]$',ylabel=r'$y_b\;[\mathrm{m}]$',zlabel=r'$z_b\;[\mathrm{m}]$')
    ax.view_init(20,-60)
    xx,yy=np.meshgrid([0.3,0.85],[-0.22,0.22]);ax.plot_surface(xx,yy,xx*0+0.2,alpha=0.25,color='#429aab')
    ax.plot([0.45,0.75],[0,0],[0.2,0.2],'--',color='#b34b17')
    line,=ax.plot([],[],[],'o-',linewidth=4,color='#1764a0',markersize=5)
    tip,=ax.plot([],[],[],'o',color='#b34b17');annotation=ax.text2D(0.04,0.93,'',transform=ax.transAxes,usetex=False)
    def frame(k):
        points=xyz[k];line.set_data_3d(points[:,0],points[:,1],points[:,2]);tip.set_data_3d(*points[-1:, :].T)
        annotation.set_text(rf'$t={times[k]:.1f}\;\mathrm{{s}}$');return line,tip,annotation
    frame(60);fig.savefig(args.figures/'scene.png',dpi=160)
    animation=FuncAnimation(fig,frame,frames=len(times),interval=100,blit=False)
    path=args.figures/'motion.gif';temporary=args.figures/'motion.tmp.gif'
    animation.save(temporary,writer=PillowWriter(fps=10));temporary.replace(path);plt.close(fig)
    with Image.open(path) as im:
        assert im.n_frames==121
        media={'frames':im.n_frames,'size':list(im.size),'playback_speed':3,'kinematics_max_error_m':fk_error,
               'source':str(args.run),'description':'Recorded seven-axis joint trajectory replay; all joints active',
               'figures':files}
    (args.figures/'media_validation.json').write_text(json.dumps(media,indent=2)+'\n')
    print(json.dumps(media,indent=2))


if __name__=='__main__':main()
